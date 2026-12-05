function varargout = registers(action, port, varargin)
%REGISTERS Generic 32-bit ESP32 register read, write, dump, and bitfield read-modify-write over serial_link.

    switch lower(strtrim(char(action)))
        case 'read'
            target = varargin{1};
            showFields = numel(varargin) >= 3 && logical(varargin{3});
            if numel(varargin) >= 2 && ~isempty(varargin{2}) && isnumeric(varargin{2})
                sampleCount = double(varargin{2});
                [address, ~, ~] = register_map('resolve', target);
                values = zeros(1, sampleCount, 'uint32');
                timestamps = zeros(1, sampleCount);
                cmd = sprintf('R %08X', address);
                t0 = tic;
                for k = 1:sampleCount
                    timestamps(k) = toc(t0);
                    values(k) = hex_to_uint32(send_port(port, cmd));
                end
                varargout = {values, timestamps};
                return;
            end
            [address, symbolName, regMeta] = register_map('resolve', target);
            value = hex_to_uint32(send_port(port, sprintf('R %08X', address)));
            logger('normal', 'REG', 'READ', sprintf('%s = 0x%08X (%u)', format_label(symbolName, address), value, value));
            if showFields && ~isempty(regMeta), register_map('print_fields', regMeta.bitfields, value); end
            varargout = {value, []};

        case 'write'
            [address, symbolName, ~] = register_map('resolve', varargin{1});
            newValue = to_uint32(varargin{2});
            readBack = hex_to_uint32(send_port(port, sprintf('W %08X %08X', address, newValue)));
            if readBack ~= newValue
                logger('warning', 'REG', 'MISMATCH', sprintf('Wrote 0x%08X to %s, read 0x%08X', newValue, format_label(symbolName, address), readBack));
            else
                logger('normal', 'REG', 'WRITE', sprintf('%s <= 0x%08X', format_label(symbolName, address), newValue));
            end
            varargout{1} = readBack;

        case 'dump'
            [baseAddress, symbolName, ~] = register_map('resolve', varargin{1});
            wordCount = double(varargin{2});
            showTable = numel(varargin) >= 3 && logical(varargin{3});
            tokens = strsplit(strtrim(send_port(port, sprintf('D %08X %d', baseAddress, wordCount))));
            values = zeros(1, numel(tokens), 'uint32');
            for k = 1:numel(tokens), values(k) = hex_to_uint32(tokens{k}); end
            logger('normal', 'REG', 'DUMP', sprintf('%s x%d words', format_label(symbolName, baseAddress), numel(values)));
            if showTable
                for k = 1:numel(values)
                    fprintf(1, '    0x%08X : 0x%08X\n', baseAddress + uint32((k - 1) * 4), values(k));
                end
            end
            varargout{1} = values;

        case 'bits'
            [address, symbolName, regMeta] = register_map('resolve', varargin{1});
            bf = register_map('bitfield', regMeta, varargin{2});
            lsb = double(bf.offset);
            width = double(bf.width);
            mask = bitmask_uint32(width, lsb);
            current = hex_to_uint32(send_port(port, sprintf('R %08X', address)));
            if numel(varargin) < 3
                fieldValue = bitshift(bitand(current, mask), -lsb);
                logger('normal', 'REG', 'BITS_READ', sprintf('%s.%s = %u', symbolName, upper(char(varargin{2})), fieldValue));
                varargout{1} = fieldValue;
                return;
            end
            newField = bitand(to_uint32(varargin{3}), bitmask_uint32(width, 0));
            newWord = bitor(bitand(current, bitcmp(mask, 'uint32')), bitshift(newField, lsb));
            varargout{1} = hex_to_uint32(send_port(port, sprintf('W %08X %08X', address, newWord)));

        otherwise
            error('ESP32:BadRegAction', 'Unknown registers action: %s', char(action));
    end
end

function mask = bitmask_uint32(width, offset)
    if width >= 32
        baseMask = uint32(0xFFFFFFFF);
    else
        baseMask = uint32(2^width - 1);
    end
    mask = bitshift(baseMask, offset);
end

function response = send_port(port, cmd)
    if isempty(port)
        response = serial_link('command', cmd);
    else
        response = serial_link('command', port, cmd);
    end
end

function value = to_uint32(inputValue)
    if isnumeric(inputValue), value = uint32(inputValue); return; end
    text = strtrim(char(inputValue));
    if startsWith(text, '0x', 'IgnoreCase', true)
        value = uint32(hex2dec(text(3:end)));
    else
        value = uint32(str2double(text));
    end
end

function value = hex_to_uint32(response)
    stripped = regexprep(strtrim(char(response)), '^0[xX]', '');
    if isempty(stripped) || ~all(isstrprop(stripped, 'xdigit'))
        error('ESP32:BadHexWord', 'Expected hex word from firmware, got "%s".', char(response));
    end
    value = uint32(hex2dec(stripped));
end

function label = format_label(symbolName, address)
    if strlength(symbolName) > 0
        label = sprintf('%s (0x%08X)', symbolName, address);
    else
        label = sprintf('0x%08X', address);
    end
end
