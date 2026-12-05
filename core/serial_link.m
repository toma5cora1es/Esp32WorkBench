function [output, latencyMs] = serial_link(action, varargin)
%SERIAL_LINK Multi-port fail-fast ASCII line transport for ESP32 nodes.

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
                targetPort = upper(strtrim(char(varargin{1})));
                key = matlab.lang.makeValidName(targetPort);
                if isfield(connections, key)
                    output = connections.(key);
                else
                    output = struct('Connected', false, 'Target', targetPort, 'Baud', 0, ...
                        'SerialObject', [], 'Busy', false, 'LastLatencyMs', 0);
                end
                return;
            end
            keys = fieldnames(connections);
            openPorts = cellfun(@(field) connections.(field).Target, keys, 'UniformOutput', false).';
            output = struct('Connected', ~isempty(keys), 'OpenPorts', {openPorts}, 'Connections', connections);

        case 'connect'
            if isempty(varargin) || isempty(varargin{1})
                error('ESP32:MissingPort', 'Explicit serial port required (e.g. COM8).');
            end
            targetPort = upper(strtrim(char(varargin{1})));
            key = matlab.lang.makeValidName(targetPort);
            if isfield(connections, key)
                error('ESP32:AlreadyConnected', '%s is already connected.', targetPort);
            end

            cfg = configuration();
            baud = cfg.serial.defaultBaud;
            if numel(varargin) >= 2 && ~isempty(varargin{2}), baud = double(varargin{2}); end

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

            [response, latencyMs] = transmit_receive(sp, targetPort, 'STATUS');
            if ~(contains(response, 'ESP32_READY') || contains(response, 'WORKBENCH_READY'))
                delete(sp);
                error('ESP32:BadHandshake', 'Expected ESP32_READY on %s, got "%s".', targetPort, response);
            end
            connections.(key) = struct('Connected', true, 'Target', targetPort, 'Baud', baud, ...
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
                error('ESP32:Busy', '%s is busy.', connections.(key).Target);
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
            error('ESP32:BadSerialAction', 'Unknown serial_link action: %s', char(action));
    end
end

function key = resolve_key(connections, explicitPort)
    keys = fieldnames(connections);
    if isempty(keys), error('ESP32:NotConnected', 'No serial ports connected.'); end
    if ~isempty(explicitPort)
        key = matlab.lang.makeValidName(upper(strtrim(char(explicitPort))));
        if ~isfield(connections, key)
            error('ESP32:NotConnected', 'Port %s is not connected.', upper(char(explicitPort)));
        end
        return;
    end
    if numel(keys) > 1
        error('ESP32:AmbiguousPort', 'Multiple ports open; specify port explicitly.');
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
        error('ESP32:SerialTimeout', 'Timeout on %s for "%s".', targetPort, rawCommand);
    end
    ms = toc(t0) * 1000.0;
    logger('normal', 'SERIAL', 'RX', sprintf('[%s] (%.1f ms) %s', targetPort, ms, response));
end
