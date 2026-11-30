function varargout = wb_reg(action, port, varargin)
%WB_REG Generic 32-bit ESP32 register read/write/dump/bits over wb_serial.

    switch lower(strtrim(char(action)))
        case 'read'
            target = varargin{1};
            showFields = numel(varargin) >= 3 && logical(varargin{3});
            if numel(varargin) >= 2 && ~isempty(varargin{2}) && isnumeric(varargin{2})
                n = double(varargin{2});
                [addr, ~, ~] = wb_sfr('resolve', target);
                vals = zeros(1, n, 'uint32');
                t = zeros(1, n);
                cmd = sprintf('R %08X', addr);
                t0 = tic;
                for k = 1:n
                    t(k) = toc(t0);
                    vals(k) = hex_to_u32(send_port(port, cmd));
                end
                varargout = {vals, t};
                return;
            end
            [addr, sym, rm] = wb_sfr('resolve', target);
            val = hex_to_u32(send_port(port, sprintf('R %08X', addr)));
            wb_log('normal', 'REG', 'READ', sprintf('%s = 0x%08X (%u)', reg_lbl(sym, addr), val, val));
            if showFields && ~isempty(rm), wb_sfr('print_fields', rm.bitfields, val); end
            varargout = {val, []};

        case 'write'
            [addr, sym, ~] = wb_sfr('resolve', varargin{1});
            nv = to_u32(varargin{2});
            rb = hex_to_u32(send_port(port, sprintf('W %08X %08X', addr, nv)));
            if rb ~= nv
                wb_log('warn', 'REG', 'MISMATCH', sprintf('Wrote 0x%08X to %s, read 0x%08X', nv, reg_lbl(sym, addr), rb));
            else
                wb_log('normal', 'REG', 'WRITE', sprintf('%s <= 0x%08X', reg_lbl(sym, addr), nv));
            end
            varargout{1} = rb;

        case 'dump'
            [baseAddr, sym, ~] = wb_sfr('resolve', varargin{1});
            n = double(varargin{2});
            showTbl = numel(varargin) >= 3 && logical(varargin{3});
            toks = strsplit(strtrim(send_port(port, sprintf('D %08X %d', baseAddr, n))));
            vals = zeros(1, numel(toks), 'uint32');
            for k = 1:numel(toks), vals(k) = hex_to_u32(toks{k}); end
            wb_log('normal', 'REG', 'DUMP', sprintf('%s x%d words', reg_lbl(sym, baseAddr), numel(vals)));
            if showTbl
                for k = 1:numel(vals)
                    fprintf(1, '    0x%08X : 0x%08X\n', baseAddr + uint32((k - 1) * 4), vals(k));
                end
            end
            varargout{1} = vals;

        case 'bits'
            [addr, sym, rm] = wb_sfr('resolve', varargin{1});
            bf = wb_sfr('bitfield', rm, varargin{2});
            lsb = double(bf.offset); w = double(bf.width);
            mask = bitshift(uint32(2^w - 1), lsb);
            cur = hex_to_u32(send_port(port, sprintf('R %08X', addr)));
            if numel(varargin) < 3
                fv = bitshift(bitand(cur, mask), -lsb);
                wb_log('normal', 'REG', 'BITS_READ', sprintf('%s.%s = %u', sym, upper(char(varargin{2})), fv));
                varargout{1} = fv;
                return;
            end
            nf = bitand(to_u32(varargin{3}), uint32(2^w - 1));
            nw = bitor(bitand(cur, bitcmp(mask, 'uint32')), bitshift(nf, lsb));
            varargout{1} = hex_to_u32(send_port(port, sprintf('W %08X %08X', addr, nw)));

        otherwise
            error('ESP32:BadRegAction', 'Unknown wb_reg action: %s', char(action));
    end
end

function resp = send_port(port, cmd)
    if isempty(port), resp = wb_serial('cmd', cmd); else, resp = wb_serial('cmd', port, cmd); end
end

function n = to_u32(v)
    if isnumeric(v), n = uint32(v); return; end
    s = strtrim(char(v));
    if startsWith(s, '0x', 'IgnoreCase', true), n = uint32(hex2dec(s(3:end))); else, n = uint32(str2double(s)); end
end

function n = hex_to_u32(resp)
    s = regexprep(strtrim(char(resp)), '^0[xX]', '');
    if isempty(s) || ~all(isstrprop(s, 'xdigit'))
        error('ESP32:BadHexWord', 'Expected hex word from firmware, got "%s".', char(resp));
    end
    n = uint32(hex2dec(s));
end

function s = reg_lbl(sym, addr)
    if strlength(sym) > 0, s = sprintf('%s (0x%08X)', sym, addr); else, s = sprintf('0x%08X', addr); end
end
