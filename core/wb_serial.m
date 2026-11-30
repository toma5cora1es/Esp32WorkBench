function [out, latencyMs] = wb_serial(action, varargin)
%WB_SERIAL Multi-port fail-fast ASCII line transport for ESP32 nodes.

    persistent conns
    if isempty(conns), conns = struct(); end
    out = [];
    latencyMs = 0;
    if nargin < 1 || isempty(action), action = 'state'; end

    switch lower(strtrim(char(action)))
        case 'scan'
            ports = serialportlist("available");
            if isempty(ports)
                wb_log('warn', 'SERIAL', 'SCAN', 'No available serial ports');
            else
                wb_log('normal', 'SERIAL', 'SCAN', sprintf('Found %d port(s): %s', numel(ports), strjoin(ports, ', ')));
            end
            out = ports(:).';

        case 'state'
            if ~isempty(varargin) && ~isempty(varargin{1})
                t = upper(strtrim(char(varargin{1})));
                k = matlab.lang.makeValidName(t);
                if isfield(conns, k)
                    out = conns.(k);
                else
                    out = struct('Connected', false, 'Target', t, 'Baud', 0, 'SerialObj', [], 'Busy', false, 'LastLatencyMs', 0);
                end
                return;
            end
            ks = fieldnames(conns);
            openPorts = cellfun(@(f) conns.(f).Target, ks, 'UniformOutput', false).';
            out = struct('Connected', ~isempty(ks), 'OpenPorts', {openPorts}, 'Connections', conns);

        case 'connect'
            if isempty(varargin) || isempty(varargin{1})
                error('ESP32:MissingPort', 'Explicit serial port required (e.g. COM8).');
            end
            target = upper(strtrim(char(varargin{1})));
            key = matlab.lang.makeValidName(target);
            if isfield(conns, key)
                error('ESP32:AlreadyConnected', '%s is already connected.', target);
            end

            cfg = wb_cfg();
            baud = cfg.serial.defaultBaud;
            if numel(varargin) >= 2 && ~isempty(varargin{2}), baud = double(varargin{2}); end

            stale = serialportfind('Port', target);
            if ~isempty(stale)
                wb_log('warn', 'SERIAL', 'STALE_HANDLE', sprintf('Closing stale handle on %s', target));
                delete(stale);
            end

            wb_log('normal', 'SERIAL', 'CONNECT', sprintf('Opening %s at %d baud', target, baud));
            sp = serialport(target, baud, 'Timeout', cfg.serial.connectTimeoutSec);
            configureTerminator(sp, "LF");
            pause(cfg.serial.bootDrainSec);
            if sp.NumBytesAvailable > 0
                read(sp, sp.NumBytesAvailable, 'uint8');
            end

            [resp, latencyMs] = tx_rx(sp, target, 'STATUS');
            if ~contains(resp, 'ESP32_READY')
                delete(sp);
                error('ESP32:BadHandshake', 'Expected ESP32_READY on %s, got "%s".', target, resp);
            end
            conns.(key) = struct('Connected', true, 'Target', target, 'Baud', baud, ...
                'SerialObj', sp, 'Busy', false, 'LastLatencyMs', latencyMs);
            wb_log('normal', 'SERIAL', 'CONNECTED', sprintf('%s ready (%.1f ms) | %s', target, latencyMs, resp));
            out = true;

        case 'disconnect'
            ks = fieldnames(conns);
            if isempty(ks), out = false; return; end
            if ~isempty(varargin) && strcmpi(strtrim(char(varargin{1})), 'all')
                for i = 1:numel(ks), close_port(conns.(ks{i})); end
                conns = struct();
                out = true;
                return;
            end
            tgt = '';
            if ~isempty(varargin), tgt = varargin{1}; end
            k = resolve_key(conns, tgt);
            close_port(conns.(k));
            conns = rmfield(conns, k);
            out = true;

        case 'cmd'
            if numel(varargin) >= 2
                tgt = varargin{1}; rawCmd = strtrim(char(varargin{2}));
            else
                tgt = ''; rawCmd = strtrim(char(varargin{1}));
            end
            k = resolve_key(conns, tgt);
            if conns.(k).Busy, error('ESP32:Busy', '%s is busy.', conns.(k).Target); end
            conns.(k).Busy = true;
            try
                [out, latencyMs] = tx_rx(conns.(k).SerialObj, conns.(k).Target, rawCmd);
                conns.(k).LastLatencyMs = latencyMs;
                conns.(k).Busy = false;
            catch ME
                conns.(k).Busy = false;
                wb_log('error', 'SERIAL', 'CMD_FAIL', sprintf('%s "%s": %s', conns.(k).Target, rawCmd, ME.message));
                rethrow(ME);
            end

        otherwise
            error('ESP32:BadSerialAction', 'Unknown wb_serial action: %s', char(action));
    end
end

function k = resolve_key(conns, explicit)
    ks = fieldnames(conns);
    if isempty(ks), error('ESP32:NotConnected', 'No serial ports connected.'); end
    if ~isempty(explicit)
        k = matlab.lang.makeValidName(upper(strtrim(char(explicit))));
        if ~isfield(conns, k), error('ESP32:NotConnected', 'Port %s is not connected.', upper(char(explicit))); end
        return;
    end
    if numel(ks) > 1, error('ESP32:AmbiguousPort', 'Multiple ports open; specify port explicitly.'); end
    k = ks{1};
end

function close_port(e)
    if ~isempty(e.SerialObj) && isvalid(e.SerialObj)
        flush(e.SerialObj);
        delete(e.SerialObj);
    end
    wb_log('normal', 'SERIAL', 'DISCONNECT', sprintf('Closed %s', e.Target));
end

function [resp, ms] = tx_rx(sp, target, rawCmd)
    wb_log('normal', 'SERIAL', 'TX', sprintf('[%s] %s', target, rawCmd));
    t0 = tic;
    if sp.NumBytesAvailable > 0
        read(sp, sp.NumBytesAvailable, 'uint8');
    end
    writeline(sp, rawCmd);
    resp = strtrim(char(readline(sp)));
    if isempty(resp)
        error('ESP32:SerialTimeout', 'Timeout on %s for "%s".', target, rawCmd);
    end
    ms = toc(t0) * 1000.0;
    wb_log('normal', 'SERIAL', 'RX', sprintf('[%s] (%.1f ms) %s', target, ms, resp));
end
