function varargout = register_map(action, varargin)
%REGISTER_MAP Multi-target Special Function Register symbol/bitfield resolver and SDK/CMSIS compiler.

    persistent databaseCache
    if isempty(databaseCache), databaseCache = struct(); end
    if nargin < 1 || isempty(action), action = 'load'; end

    switch lower(strtrim(char(action)))
        case 'load'
            targetBoard = '';
            if ~isempty(varargin), targetBoard = varargin{1}; end
            dbPath = paths('register_database', targetBoard);
            cacheKey = matlab.lang.makeValidName(dbPath);
            if ~isfield(databaseCache, cacheKey)
                if ~isfile(dbPath)
                    error('RegisterMap:DatabaseMissing', 'Missing %s; run command_line(''registers'', ''compile'').', dbPath);
                end
                loaded = jsondecode(fileread(dbPath));
                databaseCache.(cacheKey) = loaded;
                logger('normal', 'REGISTERS', 'LOAD', sprintf('%d registers loaded (%s)', ...
                    numel(fieldnames(loaded.registers)), loaded.derivative));
            end
            varargout{1} = databaseCache.(cacheKey);

        case 'compile'
            targetBoard = '';
            if ~isempty(varargin), targetBoard = varargin{1}; end
            if isempty(targetBoard), cfg = configuration(); else, cfg = configuration(targetBoard); end
            dbPath = paths('register_database', cfg.target);
            switch cfg.architecture
                case 'esp32'
                    compiled = compile_esp32_registers(cfg, dbPath);
                case 'stm32'
                    compiled = compile_stm32_registers(cfg, dbPath);
                otherwise
                    error('RegisterMap:UnsupportedCompile', ...
                        'Register header compile supports ESP32 and STM32; %s uses bundled %s.', ...
                        cfg.target, cfg.registerDatabaseFile);
            end
            databaseCache.(matlab.lang.makeValidName(dbPath)) = compiled;
            varargout{1} = compiled;

        case 'resolve'
            targetBoard = '';
            if numel(varargin) >= 2 && ~isempty(varargin{2}), targetBoard = varargin{2}; end
            [varargout{1}, varargout{2}, varargout{3}] = resolve_register(varargin{1}, targetBoard);

        case 'bitfield'
            regMeta = varargin{1};
            fieldName = upper(strtrim(char(varargin{2})));
            if isempty(regMeta) || ~isfield(regMeta, 'bitfields') || ~isfield(regMeta.bitfields, fieldName)
                error('RegisterMap:InvalidBitfield', 'Bitfield "%s" not found.', fieldName);
            end
            varargout{1} = regMeta.bitfields.(fieldName);

        case 'query'
            pattern = '';
            targetBoard = '';
            if ~isempty(varargin) && ~isempty(varargin{1}), pattern = upper(strtrim(char(varargin{1}))); end
            if numel(varargin) >= 2 && ~isempty(varargin{2}), targetBoard = varargin{2}; end
            varargout{1} = query_database(pattern, targetBoard);

        case 'print_fields'
            bitfields = varargin{1};
            value = varargin{2};
            fieldNames = fieldnames(bitfields);
            for k = 1:numel(fieldNames)
                bf = bitfields.(fieldNames{k});
                width = double(bf.width);
                offset = double(bf.offset);
                if width >= 32, rawMask = uint32(0xFFFFFFFF); else, rawMask = uint32(2^width - 1); end
                fieldValue = bitshift(bitand(value, bitshift(rawMask, offset)), -offset);
                if fieldValue ~= 0
                    fprintf(1, '    %-28s = 0x%X (%u)\n', fieldNames{k}, fieldValue, fieldValue);
                end
            end

        otherwise
            error('RegisterMap:BadAction', 'Unknown register_map action: %s', char(action));
    end
end

function [address, symbolName, regMeta] = resolve_register(inputValue, targetBoard)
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
    db = register_map('load', targetBoard);
    if ~isfield(db.registers, upperText)
        error('RegisterMap:UnknownRegister', ...
            'Unknown register "%s" for %s (pass uint32 0x...u32 or exact symbol).', upperText, db.derivative);
    end
    symbolName = string(upperText);
    regMeta = db.registers.(upperText);
    address = uint32(hex2dec(regexprep(char(regMeta.address), '^0X', '')));
end

function output = query_database(pattern, targetBoard)
    db = register_map('load', targetBoard);
    regNames = string(fieldnames(db.registers));
    if isempty(pattern), output = regNames(:).'; return; end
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

function db = compile_esp32_registers(cfg, outputPath)
    hits = dir(fullfile(cfg.toolchain.sdkRoot, '**', 'soc', 'esp32', 'register', 'soc', 'gpio_reg.h'));
    if isempty(hits), error('RegisterMap:MissingHeaders', 'ESP32 SDK headers not found under %s', cfg.toolchain.sdkRoot); end
    socDir = hits(1).folder;
    baseMap = containers.Map('KeyType', 'char', 'ValueType', 'uint32');
    tokens = regexp(fileread(fullfile(socDir, 'soc.h')), '#define\s+(DR_REG_\w+_BASE)\s+\(?0x([0-9a-fA-F]+)\)?', 'tokens');
    for k = 1:numel(tokens), baseMap(tokens{k}{1}) = uint32(hex2dec(tokens{k}{2})); end

    regFiles = dir(fullfile(socDir, '*_reg.h'));
    regStruct = struct();
    for f = 1:numel(regFiles)
        lines = splitlines(string(fileread(fullfile(regFiles(f).folder, regFiles(f).name))));
        current = '';
        for k = 1:numel(lines)
            line = lines(k);
            mB = regexp(line, '^\s*#define\s+([A-Z0-9_]+_REG)\s+\(\s*(DR_REG_\w+_BASE)\s*\+\s*0x([0-9a-fA-F]+)\s*\)', 'tokens', 'once');
            mA = regexp(line, '^\s*#define\s+([A-Z0-9_]+_REG)\s+\(?0x([0-9a-fA-F]{8})\)?', 'tokens', 'once');
            if ~isempty(mB) && isKey(baseMap, mB{2})
                current = char(mB{1});
                regStruct.(current) = struct('address', sprintf('0x%08X', baseMap(mB{2}) + uint32(hex2dec(mB{3}))), 'bitfields', struct());
            elseif ~isempty(mA)
                current = char(mA{1});
                regStruct.(current) = struct('address', ['0x' upper(char(mA{2}))], 'bitfields', struct());
            elseif ~isempty(current)
                mF = regexp(line, '/\*\s*([A-Z0-9_]+)\s*:\s*([A-Z/]+)\s*;bitpos:\[(\d+):(\d+)\]', 'tokens', 'once');
                if ~isempty(mF)
                    acc = 'RW'; if upper(mF{2}) == "RO", acc = 'R'; elseif upper(mF{2}) == "WO", acc = 'W'; end
                    msb = str2double(mF{3}); lsb = str2double(mF{4});
                    regStruct.(current).bitfields.(char(mF{1})) = struct('offset', lsb, 'width', msb - lsb + 1, 'access', acc);
                end
            end
        end
    end
    db = write_database('ESP32_D0WD_V3', regStruct, outputPath);
end

function db = compile_stm32_registers(cfg, outputPath)
    hits = dir(fullfile(cfg.toolchain.sdkRoot, '**', 'stm32f446xx.h'));
    if isempty(hits), error('RegisterMap:MissingHeaders', 'STM32 CMSIS header stm32f446xx.h not found under %s', cfg.toolchain.sdkRoot); end
    lines = splitlines(string(fileread(fullfile(hits(1).folder, hits(1).name))));

    rawDefines = containers.Map('KeyType', 'char', 'ValueType', 'char');
    for k = 1:numel(lines)
        tok = regexp(lines(k), '^\s*#define\s+([A-Za-z0-9_]+)\s+([^\r\n/]+)', 'tokens', 'once');
        if ~isempty(tok), rawDefines(char(tok{1})) = strtrim(char(tok{2})); end
    end

    addressMap = containers.Map('KeyType', 'char', 'ValueType', 'uint32');
    for pass = 1:6
        defineKeys = keys(rawDefines);
        for k = 1:numel(defineKeys)
            name = defineKeys{k};
            if isKey(addressMap, name), continue; end
            expr = rawDefines(name);
            mHex = regexp(expr, '^\(?\s*0x([0-9a-fA-F]+)[ULul]*\s*\)?$', 'tokens', 'once');
            if ~isempty(mHex), addressMap(name) = uint32(hex2dec(mHex{1})); continue; end
            mAlias = regexp(expr, '^\(?\s*([A-Za-z0-9_]+)\s*\)?$', 'tokens', 'once');
            if ~isempty(mAlias) && isKey(addressMap, mAlias{1}), addressMap(name) = addressMap(mAlias{1}); continue; end
            mAdd = regexp(expr, '^\(?\s*([A-Za-z0-9_]+)\s*\+\s*0x([0-9a-fA-F]+)[ULul]*\s*\)?$', 'tokens', 'once');
            if ~isempty(mAdd) && isKey(addressMap, mAdd{1})
                addressMap(name) = addressMap(mAdd{1}) + uint32(hex2dec(mAdd{2}));
            end
        end
    end

    structMap = containers.Map('KeyType', 'char', 'ValueType', 'any');
    inStruct = false; byteOffset = uint32(0); fields = struct('name', {}, 'offset', {});
    for k = 1:numel(lines)
        ln = strtrim(lines(k));
        if startsWith(ln, "typedef struct")
            inStruct = true; byteOffset = uint32(0); fields = struct('name', {}, 'offset', {}); continue;
        end
        if ~inStruct, continue; end
        mEnd = regexp(ln, '^\}\s*([A-Za-z0-9_]+_TypeDef)\s*;', 'tokens', 'once');
        if ~isempty(mEnd), structMap(char(mEnd{1})) = fields; inStruct = false; continue; end
        mFld = regexp(char(ln), '^(?:__IO|__I|__O)?\s*(?:const\s+)?(uint32_t|uint16_t|uint8_t)\s+([A-Za-z0-9_\[\]]+)\s*;', 'tokens', 'once');
        if ~isempty(mFld)
            typeName = char(mFld{1}); rawField = char(mFld{2}); fieldName = rawField; arrayLength = 1;
            mArr = regexp(rawField, '^([A-Za-z0-9_]+)\[(\d+)\]$', 'tokens', 'once');
            if ~isempty(mArr), fieldName = char(mArr{1}); arrayLength = str2double(mArr{2}); end
            elemSize = uint32(4);
            if strcmp(typeName, 'uint16_t'), elemSize = uint32(2); elseif strcmp(typeName, 'uint8_t'), elemSize = uint32(1); end
            if ~startsWith(upper(fieldName), 'RESERVED')
                if arrayLength == 1
                    fields(end + 1) = struct('name', fieldName, 'offset', byteOffset); %#ok<AGROW>
                elseif strcmp(fieldName, 'AFR') && arrayLength == 2
                    fields(end + 1) = struct('name', 'AFRL', 'offset', byteOffset); %#ok<AGROW>
                    fields(end + 1) = struct('name', 'AFRH', 'offset', byteOffset + uint32(4)); %#ok<AGROW>
                else
                    for idx = 1:arrayLength
                        fields(end + 1) = struct('name', sprintf('%s%d', fieldName, idx), 'offset', byteOffset + uint32((idx - 1) * elemSize)); %#ok<AGROW>
                    end
                end
            end
            byteOffset = byteOffset + uint32(arrayLength) * elemSize;
        end
    end

    posMap = containers.Map('KeyType', 'char', 'ValueType', 'double');
    mskMap = containers.Map('KeyType', 'char', 'ValueType', 'uint32');
    for k = 1:numel(lines)
        ln = lines(k);
        mPos = regexp(ln, '^\s*#define\s+([A-Z0-9_]+)_Pos\s+\((\d+)U\)', 'tokens', 'once');
        if ~isempty(mPos), posMap(char(mPos{1})) = str2double(mPos{2}); continue; end
        mMsk = regexp(ln, '^\s*#define\s+([A-Z0-9_]+)_Msk\s+\(0x([0-9a-fA-F]+)UL\s*<<', 'tokens', 'once');
        if ~isempty(mMsk), mskMap(char(mMsk{1})) = uint32(hex2dec(mMsk{2})); end
    end

    bfIndex = containers.Map('KeyType', 'char', 'ValueType', 'any');
    posKeys = keys(posMap);
    for k = 1:numel(posKeys)
        fullKey = posKeys{k};
        mParts = regexp(fullKey, '^([A-Z0-9]+)_([A-Z0-9]+)_([A-Z0-9_]+)$', 'tokens', 'once');
        if isempty(mParts), continue; end
        if strcmp(mParts{1}, 'FLASH') && strcmp(mParts{2}, 'ACR') && ~isKey(mskMap, fullKey), continue; end
        groupKey = [mParts{1} '_' mParts{2}];
        width = 1;
        if isKey(mskMap, fullKey), width = max(1, round(log2(double(mskMap(fullKey)) + 1))); end
        if isKey(bfIndex, groupKey), bucket = bfIndex(groupKey); else, bucket = struct(); end
        bucket.(mParts{3}) = struct('offset', posMap(fullKey), 'width', width, 'access', 'RW');
        bfIndex(groupKey) = bucket;
    end

    allowedPrefixes = {'GPIOA','GPIOB','GPIOC','GPIOD','GPIOE','GPIOF','GPIOG','GPIOH', ...
        'RCC','USART1','USART2','USART3','UART4','UART5','USART6', ...
        'TIM1','TIM2','TIM3','TIM4','TIM5','TIM6','TIM7','TIM8','TIM9','TIM10','TIM11','TIM12','TIM13','TIM14', ...
        'ADC1','ADC2','ADC3','DAC','SPI1','SPI2','SPI3','SPI4','I2C1','I2C2','I2C3', ...
        'EXTI','SYSCFG','PWR','FLASH','IWDG','WWDG','RTC','CRC'};
    regStruct = struct();
    for k = 1:numel(lines)
        mInst = regexp(lines(k), '^\s*#define\s+([A-Z0-9_]+)\s+\(\(([A-Za-z0-9_]+_TypeDef)\s*\*\)\s*([A-Za-z0-9_]+)\s*\)', 'tokens', 'once');
        if isempty(mInst), continue; end
        instName = char(mInst{1}); typeDefName = char(mInst{2}); baseName = char(mInst{3});
        if ~ismember(instName, allowedPrefixes) || ~isKey(addressMap, baseName) || ~isKey(structMap, typeDefName), continue; end
        baseAddress = addressMap(baseName);
        typePrefix = regexprep(typeDefName, '_TypeDef$', '');
        structFields = structMap(typeDefName);
        for f = 1:numel(structFields)
            fld = structFields(f);
            bfKey = [typePrefix '_' fld.name];
            if isKey(bfIndex, bfKey), bfs = bfIndex(bfKey); else, bfs = struct(); end
            regStruct.([instName '_' fld.name]) = struct('address', sprintf('0x%08X', baseAddress + fld.offset), 'bitfields', bfs);
        end
    end
    db = write_database('STM32F446RE', regStruct, outputPath);
end

function db = write_database(derivativeName, regStruct, outputPath)
    if ~isfolder(fileparts(outputPath)), mkdir(fileparts(outputPath)); end
    db = struct('derivative', derivativeName, 'registers', regStruct);
    fid = fopen(outputPath, 'w', 'n', 'UTF-8');
    fwrite(fid, jsonencode(db, 'PrettyPrint', true), 'char');
    fclose(fid);
    logger('normal', 'REGISTERS', 'COMPILED', sprintf('%d registers -> %s', numel(fieldnames(regStruct)), paths('relative', outputPath)));
end
