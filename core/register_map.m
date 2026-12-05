function varargout = register_map(action, varargin)
%REGISTER_MAP ESP32 Special Function Register symbol/bitfield resolver and SDK compiler.

    persistent databaseCache
    if nargin < 1 || isempty(action), action = 'load'; end

    switch lower(strtrim(char(action)))
        case 'load'
            if isempty(databaseCache)
                dbPath = paths('registerDatabase');
                if ~isfile(dbPath)
                    error('RegisterMap:DatabaseMissing', 'Missing %s; run command_line(''registers'', ''compile'').', dbPath);
                end
                databaseCache = jsondecode(fileread(dbPath));
                logger('normal', 'REGISTERS', 'LOAD', sprintf('%d registers loaded', numel(fieldnames(databaseCache.registers))));
            end
            varargout{1} = databaseCache;

        case 'compile'
            databaseCache = compile_database(paths('registerDatabase'));
            varargout{1} = databaseCache;

        case 'resolve'
            [varargout{1}, varargout{2}, varargout{3}] = resolve_register(varargin{1});

        case 'bitfield'
            regMeta = varargin{1};
            fieldName = upper(strtrim(char(varargin{2})));
            if isempty(regMeta) || ~isfield(regMeta, 'bitfields') || ~isfield(regMeta.bitfields, fieldName)
                error('RegisterMap:InvalidBitfield', 'Bitfield "%s" not found.', fieldName);
            end
            varargout{1} = regMeta.bitfields.(fieldName);

        case 'query'
            pattern = '';
            if ~isempty(varargin), pattern = upper(strtrim(char(varargin{1}))); end
            varargout{1} = query_database(pattern);

        case 'print_fields'
            bitfields = varargin{1};
            value = varargin{2};
            fieldNames = fieldnames(bitfields);
            for k = 1:numel(fieldNames)
                bf = bitfields.(fieldNames{k});
                width = double(bf.width);
                offset = double(bf.offset);
                if width >= 32
                    rawMask = uint32(0xFFFFFFFF);
                else
                    rawMask = uint32(2^width - 1);
                end
                fieldValue = bitshift(bitand(value, bitshift(rawMask, offset)), -offset);
                if fieldValue ~= 0
                    fprintf(1, '    %-26s = 0x%X (%u)\n', fieldNames{k}, fieldValue, fieldValue);
                end
            end

        otherwise
            error('RegisterMap:BadAction', 'Unknown register_map action: %s', char(action));
    end
end

function [address, symbolName, regMeta] = resolve_register(inputValue)
    symbolName = "";
    regMeta = [];
    if isnumeric(inputValue)
        address = uint32(inputValue);
        return;
    end
    upperText = upper(strtrim(char(inputValue)));
    if startsWith(upperText, '0X')
        address = uint32(hex2dec(upperText(3:end)));
        return;
    end
    db = register_map('load');
    if ~isfield(db.registers, upperText)
        error('RegisterMap:UnknownRegister', 'Unknown register "%s" (pass uint32 0x...u32 or exact symbol).', upperText);
    end
    symbolName = string(upperText);
    regMeta = db.registers.(upperText);
    address = uint32(hex2dec(regexprep(char(regMeta.address), '^0X', '')));
end

function output = query_database(pattern)
    db = register_map('load');
    regNames = string(fieldnames(db.registers));
    if isempty(pattern)
        output = regNames(:).';
        return;
    end
    if isfield(db.registers, pattern)
        regMeta = db.registers.(pattern);
        fprintf(1, '\n  === %s (%s) ===\n', pattern, regMeta.address);
        fieldNames = fieldnames(regMeta.bitfields);
        for k = 1:numel(fieldNames)
            bf = regMeta.bitfields.(fieldNames{k});
            fprintf(1, '    %-28s [%2d:%2d] %s\n', fieldNames{k}, bf.offset + bf.width - 1, bf.offset, bf.access);
        end
        output = regMeta;
        return;
    end
    matches = regNames(contains(regNames, pattern, 'IgnoreCase', true));
    for k = 1:min(numel(matches), 40)
        fprintf(1, '    %-34s %s\n', matches(k), db.registers.(matches(k)).address);
    end
    output = matches(:).';
end

function db = compile_database(outputPath)
    cfg = configuration();
    hits = dir(fullfile(cfg.toolchain.sdkRoot, '**', 'soc', 'esp32', 'register', 'soc', 'gpio_reg.h'));
    if isempty(hits)
        error('RegisterMap:MissingHeaders', 'ESP32 SDK headers not found under %s', cfg.toolchain.sdkRoot);
    end
    socDirectory = hits(1).folder;
    baseMap = containers.Map('KeyType', 'char', 'ValueType', 'uint32');
    tokens = regexp(fileread(fullfile(socDirectory, 'soc.h')), '#define\s+(DR_REG_\w+_BASE)\s+\(?0x([0-9a-fA-F]+)\)?', 'tokens');
    for k = 1:numel(tokens)
        baseMap(tokens{k}{1}) = uint32(hex2dec(tokens{k}{2}));
    end

    regFiles = dir(fullfile(socDirectory, '*_reg.h'));
    regStruct = struct();
    for f = 1:numel(regFiles)
        lines = splitlines(string(fileread(fullfile(regFiles(f).folder, regFiles(f).name))));
        current = '';
        for k = 1:numel(lines)
            line = lines(k);
            matchBase = regexp(line, '^\s*#define\s+([A-Z0-9_]+_REG)\s+\(\s*(DR_REG_\w+_BASE)\s*\+\s*0x([0-9a-fA-F]+)\s*\)', 'tokens', 'once');
            matchAbs  = regexp(line, '^\s*#define\s+([A-Z0-9_]+_REG)\s+\(?0x([0-9a-fA-F]{8})\)?', 'tokens', 'once');
            if ~isempty(matchBase) && isKey(baseMap, matchBase{2})
                current = char(matchBase{1});
                regStruct.(current) = struct('address', sprintf('0x%08X', baseMap(matchBase{2}) + uint32(hex2dec(matchBase{3}))), 'bitfields', struct());
            elseif ~isempty(matchAbs)
                current = char(matchAbs{1});
                regStruct.(current) = struct('address', ['0x' upper(char(matchAbs{2}))], 'bitfields', struct());
            elseif ~isempty(current)
                matchField = regexp(line, '/\*\s*([A-Z0-9_]+)\s*:\s*([A-Z/]+)\s*;bitpos:\[(\d+):(\d+)\]', 'tokens', 'once');
                if ~isempty(matchField)
                    access = 'RW';
                    if upper(matchField{2}) == "RO", access = 'R'; elseif upper(matchField{2}) == "WO", access = 'W'; end
                    msb = str2double(matchField{3});
                    lsb = str2double(matchField{4});
                    regStruct.(current).bitfields.(char(matchField{1})) = struct('offset', lsb, 'width', msb - lsb + 1, 'access', access);
                end
            end
        end
    end
    if ~isfolder(fileparts(outputPath)), mkdir(fileparts(outputPath)); end
    db = struct('derivative', 'ESP32_D0WD_V3', 'registers', regStruct);
    fileId = fopen(outputPath, 'w', 'n', 'UTF-8');
    fwrite(fileId, jsonencode(db, 'PrettyPrint', true), 'char');
    fclose(fileId);
    logger('normal', 'REGISTERS', 'COMPILED', sprintf('%d registers -> %s', numel(fieldnames(regStruct)), paths('relative', outputPath)));
end
