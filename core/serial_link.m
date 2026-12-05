function [output, latencyMs] = serial_link(action, varargin)
%SERIAL_LINK Multi-port fail-fast ASCII line transport for ESP32, AVR, and STM32 nodes.

    persistent connections
    if isempty(connections), connections = struct(); end
    output = [];
    latencyMs = 0;
    if nargin < 1 || isempty(action), action = 'state'; end

    switch lower(strtrim(char(action)))
        case 'scan'
            ports = serialportlist("available");
            if isempty(ports)
                logger('warning', 'SERIAL', 'SCAN', 'No available serial ports');
            else
                logger('normal', 'SERIAL', 'SCAN', sprintf('Found %d port(s): %s', numel(ports), strjoin(ports, ', ')));
            end
            output = ports(:).';

        case 'state'
            if ~isempty(varargin) && ~isempty(varargin{1})
                targetPort = configuration('normalize_port', varargin{1});
                key = matlab.lang.makeValidName(targetPort);
                if isfield(connections, key)
                    output = connections.(key);
                else
                    output = struct('Connected', false, 'Target', targetPort, 'Baud', 0, ...
                        'Architecture', '', 'NodeTag', '', 'SerialObject', [], 'Busy', false, 'LastLatencyMs', 0);
                end
                return;
            end
            keys = fieldnames(connections);
            openPorts = cellfun(@(field) connections.(field).Target, keys, 'UniformOutput', false).';
            output = struct('Connected', ~isempty(keys), 'OpenPorts', {openPorts}, 'Connections', connections);

        case 'connect'
            if isempty(varargin) || isempty(varargin{1})
                error('Workbench:MissingPort', 'Explicit serial port required (e.g. COM8 or /dev/ttyUSB0).');
            end
            targetPort = configuration('normalize_port', varargin{1});
            key = matlab.lang.makeValidName(targetPort);
            if isfield(connections, key)
                error('Workbench:AlreadyConnected', '%s is already connected.', targetPort);
            end

            cfg = configuration();
            baud = [];
            optIdx = 2;
            if numel(varargin) >= 2 && isnumeric(varargin{2})
                if ~isempty(varargin{2}), baud = double(varargin{2}); end
                optIdx = 3;
            end
            while optIdx <= numel(varargin)
                optName = lower(strtrim(char(varargin{optIdx})));
                if ismember(optName, {'board', 'target'}) && optIdx + 1 <= numel(varargin)
                    cfg = configuration(varargin{optIdx + 1});
                    optIdx = optIdx + 2;
                else
                    error('Workbench:BadSerialOption', 'Unknown connect option: %s', char(varargin{optIdx}));
                end
            end
            if isempty(baud), baud = cfg.serial.defaultBaud; end

            stale = serialportfind('Port', targetPort);
            if ~isempty(stale)
                logger('warning', 'SERIAL', 'STALE_HANDLE', sprintf('Closing stale handle on %s', targetPort));
                delete(stale);
            end

            logger('normal', 'SERIAL', 'CONNECT', sprintf('Opening %s at %d baud', targetPort, baud));
            sp = serialport(targetPort, baud, 'Timeout', cfg.serial.connectTimeoutSeconds);
            configureTerminator(sp, "LF");
            pause(cfg.serial.bootDrainSeconds);
            if sp.NumBytesAvailable > 0
                read(sp, sp.NumBytesAvailable, 'uint8');
            end

            maxTries = max(1, double(cfg.serial.handshakeRetries));
            response = '';
            latencyMs = 0;
            lastErr = [];
            for attempt = 1:maxTries
                try
                    [response, latencyMs] = transmit_receive(sp, targetPort, 'STATUS');
                    if is_ready_handshake(response)
                        lastErr = [];
                        break;
                    end
                catch ME
                    lastErr = ME;
                end
                if attempt < maxTries
                    pause(0.35);
                    if sp.NumBytesAvailable > 0
                        read(sp, sp.NumBytesAvailable, 'uint8');
                    end
                end
            end
            if ~isempty(lastErr) || ~is_ready_handshake(response)
                delete(sp);
                if ~isempty(lastErr), rethrow(lastErr); end
                error('Workbench:BadHandshake', 'Expected WORKBENCH_READY, ESP32_READY, or WB_READY on %s, got "%s".', targetPort, response);
            end

            [arch, nodeTag] = parse_handshake(response, cfg.architecture);
            connections.(key) = struct('Connected', true, 'Target', targetPort, 'Baud', baud, ...
                'Architecture', arch, 'NodeTag', nodeTag, ...
                'SerialObject', sp, 'Busy', false, 'LastLatencyMs', latencyMs);
            logger('normal', 'SERIAL', 'CONNECTED', sprintf('%s ready (%.1f ms) | %s', targetPort, latencyMs, response));
            output = true;

        case 'disconnect'
            keys = fieldnames(connections);
            if isempty(keys), output = false; return; end
            if ~isempty(varargin) && strcmpi(strtrim(char(varargin{1})), 'all')
                for i = 1:numel(keys)
                    close_port(connections.(keys{i}));
                end
                connections = struct();
                output = true;
                return;
            end
            targetArgument = '';
            if ~isempty(varargin), targetArgument = varargin{1}; end
            key = resolve_key(connections, targetArgument);
            close_port(connections.(key));
            connections = rmfield(connections, key);
            output = true;

        case 'command'
            if numel(varargin) >= 2
                targetArgument = varargin{1};
                rawCommand = strtrim(char(varargin{2}));
            else
                targetArgument = '';
                rawCommand = strtrim(char(varargin{1}));
            end
            key = resolve_key(connections, targetArgument);
            if connections.(key).Busy
                error('Workbench:PortBusy', '%s is busy.', connections.(key).Target);
            end
            connections.(key).Busy = true;
            try
                [output, latencyMs] = transmit_receive(connections.(key).SerialObject, connections.(key).Target, rawCommand);
                connections.(key).LastLatencyMs = latencyMs;
                connections.(key).Busy = false;
            catch ME
                connections.(key).Busy = false;
                logger('error', 'SERIAL', 'COMMAND_FAIL', sprintf('%s "%s": %s', connections.(key).Target, rawCommand, ME.message));
                rethrow(ME);
            end

        otherwise
            error('Workbench:BadSerialAction', 'Unknown serial_link action: %s', char(action));
    end
end

function ok = is_ready_handshake(response)
    ok = contains(response, 'WORKBENCH_READY') || contains(response, 'ESP32_READY') || contains(response, 'WB_READY');
end

function [arch, nodeTag] = parse_handshake(response, fallbackArch)
    arch = lower(strtrim(char(fallbackArch)));
    nodeTag = '';
    tokens = strsplit(strtrim(char(response)));
    if numel(tokens) >= 2, nodeTag = tokens{2}; end
    archMatch = regexp(response, 'ARCH=([A-Za-z0-9_]+)', 'tokens', 'once');
    if ~isempty(archMatch)
        arch = lower(strtrim(archMatch{1}));
    elseif contains(response, 'ESP32_READY')
        arch = 'esp32';
    end
end

function key = resolve_key(connections, explicitPort)
    keys = fieldnames(connections);
    if isempty(keys), error('Workbench:NotConnected', 'No serial ports connected.'); end
    if ~isempty(explicitPort)
        normalizedPort = configuration('normalize_port', explicitPort);
        key = matlab.lang.makeValidName(normalizedPort);
        if ~isfield(connections, key)
            error('Workbench:NotConnected', 'Port %s is not connected.', normalizedPort);
        end
        return;
    end
    if numel(keys) > 1
        error('Workbench:AmbiguousPort', 'Multiple ports open; specify port explicitly.');
    end
    key = keys{1};
end

function close_port(entry)
    if ~isempty(entry.SerialObject) && isvalid(entry.SerialObject)
        flush(entry.SerialObject);
        delete(entry.SerialObject);
    end
    logger('normal', 'SERIAL', 'DISCONNECT', sprintf('Closed %s', entry.Target));
end

function [response, ms] = transmit_receive(sp, targetPort, rawCommand)
    logger('normal', 'SERIAL', 'TX', sprintf('[%s] %s', targetPort, rawCommand));
    t0 = tic;
    if sp.NumBytesAvailable > 0
        read(sp, sp.NumBytesAvailable, 'uint8');
    end
    writeline(sp, rawCommand);
    response = strtrim(char(readline(sp)));
    if isempty(response)
        error('Workbench:SerialTimeout', 'Timeout on %s for "%s".', targetPort, rawCommand);
    end
    ms = toc(t0) * 1000.0;
    logger('normal', 'SERIAL', 'RX', sprintf('[%s] (%.1f ms) %s', targetPort, ms, response));
end
