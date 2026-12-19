function varargout = registers(action, port, varargin)
%REGISTERS Generic 32-bit ESP32 memory-mapped read, write, and burst dump over serial_link.

    switch lower(strtrim(char(action)))
        case 'read'
            address = resolve_address(varargin{1});
            if numel(varargin) >= 2 && ~isempty(varargin{2}) && isnumeric(varargin{2})
                sampleCount = double(varargin{2});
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
            value = hex_to_uint32(send_port(port, sprintf('R %08X', address)));
            logger('normal', 'REG', 'READ', sprintf('0x%08X = 0x%08X (%u)', address, value, value));
            varargout = {value, []};

        case 'write'
            address = resolve_address(varargin{1});
            newValue = to_uint32(varargin{2});
            readBack = hex_to_uint32(send_port(port, sprintf('W %08X %08X', address, newValue)));
            if readBack ~= newValue
                logger('warning', 'REG', 'MISMATCH', sprintf('Wrote 0x%08X to 0x%08X, read 0x%08X', newValue, address, readBack));
            else
                logger('normal', 'REG', 'WRITE', sprintf('0x%08X <= 0x%08X', address, newValue));
            end
            varargout{1} = readBack;

        case 'dump'
            baseAddress = resolve_address(varargin{1});
            wordCount = double(varargin{2});
            showTable = numel(varargin) >= 3 && logical(varargin{3});
            tokens = strsplit(strtrim(send_port(port, sprintf('D %08X %d', baseAddress, wordCount))));
            values = zeros(1, numel(tokens), 'uint32');
            for k = 1:numel(tokens), values(k) = hex_to_uint32(tokens{k}); end
            logger('normal', 'REG', 'DUMP', sprintf('0x%08X x%d words', baseAddress, numel(values)));
            if showTable
                for k = 1:numel(values)
                    fprintf(1, '    0x%08X : 0x%08X\n', baseAddress + uint32((k - 1) * 4), values(k));
                end
            end
            varargout{1} = values;

        otherwise
            error('ESP32:BadRegAction', 'Unknown registers action: %s', char(action));
    end
end

function address = resolve_address(inputValue)
    if isnumeric(inputValue)
        address = uint32(inputValue);
        return;
    end
    text = upper(strtrim(char(inputValue)));
    if startsWith(text, '0X')
        address = uint32(hex2dec(text(3:end)));
        return;
    end
    error('ESP32:BadAddress', 'Expected uint32 or hex address (0x...), got "%s".', char(inputValue));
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
