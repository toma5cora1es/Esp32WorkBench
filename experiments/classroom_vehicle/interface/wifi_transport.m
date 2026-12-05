function out = wifi_transport(action, varargin)
%WIFI_TRANSPORT TCP line register transport for wifi_master (native uint32 addresses).

    persistent tc busy
    if isempty(busy), busy = false; end
    out = [];

    switch lower(strtrim(char(action)))
        case 'state'
            out = struct('Connected', ~isempty(tc) && isvalid(tc), 'Client', tc);
        case 'connect'
            ip = char(varargin{1}); port = double(varargin{2});
            stale = tcpclientfind("Address", ip);
            if ~isempty(stale), delete(stale); end
            if ~isempty(tc) && isvalid(tc), delete(tc); end
            tc = tcpclient(ip, port, "Timeout", 2.0, "EnableTransferDelay", false);
            configureTerminator(tc, "LF"); flush(tc);
            writeline(tc, 'STATUS');
            resp = strtrim(char(readline(tc)));
            if ~(contains(resp, 'WORKBENCH_READY') || contains(resp, 'ESP32_READY') || contains(resp, 'WB_READY'))
                delete(tc); tc = [];
                error('WifiTransport:BadHandshake', 'Expected WORKBENCH_READY or ESP32_READY, got "%s".', resp);
            end
            logger('normal', 'WIFI_IO', 'CONNECTED', resp);
            out = true;
        case 'disconnect'
            if ~isempty(tc) && isvalid(tc), delete(tc); end
            tc = []; busy = false; out = true;
        case 'read'
            out = hex_u32(tx_rx(sprintf('R %08X', to_addr(varargin{1}))));
        case 'write'
            out = hex_u32(tx_rx(sprintf('W %08X %08X', to_addr(varargin{1}), uint32(varargin{2}))));
        case 'dump'
            toks = strsplit(strtrim(tx_rx(sprintf('D %08X %d', to_addr(varargin{1}), double(varargin{2})))));
            out = zeros(1, numel(toks), 'uint32');
            for k = 1:numel(toks), out(k) = hex_u32(toks{k}); end
        case 'command'
            out = tx_rx(char(varargin{1}));
        otherwise
            error('WifiTransport:BadAction', 'Unknown action: %s', char(action));
    end

    function resp = tx_rx(rawCmd)
        if isempty(tc) || ~isvalid(tc), error('WifiTransport:NotConnected', 'TCP not connected.'); end
        if busy, error('WifiTransport:Busy', 'TCP busy.'); end
        busy = true;
        try
            if tc.NumBytesAvailable > 0, flush(tc); end
            writeline(tc, rawCmd);
            resp = strtrim(char(readline(tc)));
            if isempty(resp), error('WifiTransport:Timeout', 'TCP timeout on "%s".', rawCmd); end
            busy = false;
        catch ME
            busy = false;
            rethrow(ME);
        end
    end
end

function a = to_addr(in)
    if isnumeric(in), a = uint32(in); else, a = uint32(hex2dec(regexprep(upper(strtrim(char(in))), '^0X', ''))); end
end

function v = hex_u32(s)
    v = uint32(hex2dec(regexprep(strtrim(char(s)), '^0[xX]', '')));
end
