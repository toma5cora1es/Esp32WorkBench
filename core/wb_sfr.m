function varargout = wb_sfr(action, varargin)
%WB_SFR ESP32 Special Function Register symbol/bitfield resolver and SDK compiler.

    persistent dbCache
    if nargin < 1 || isempty(action), action = 'load'; end

    switch lower(strtrim(char(action)))
        case 'load'
            if isempty(dbCache)
                p = wb_paths('sfrDb');
                if ~isfile(p), error('SFR:DatabaseMissing', 'Missing %s; run esp32_cli(''sfr'',''compile'').', p); end
                dbCache = jsondecode(fileread(p));
                wb_log('normal', 'SFR', 'LOAD', sprintf('%d registers loaded', numel(fieldnames(dbCache.registers))));
            end
            varargout{1} = dbCache;

        case 'compile'
            dbCache = compile_sfr_db(wb_paths('sfrDb'));
            varargout{1} = dbCache;

        case 'resolve'
            [varargout{1}, varargout{2}, varargout{3}] = resolve_reg(varargin{1});

        case 'bitfield'
            rm = varargin{1};
            fn = upper(strtrim(char(varargin{2})));
            if isempty(rm) || ~isfield(rm, 'bitfields') || ~isfield(rm.bitfields, fn)
                error('SFR:InvalidBitfield', 'Bitfield "%s" not found.', fn);
            end
            varargout{1} = rm.bitfields.(fn);

        case 'query'
            q = '';
            if ~isempty(varargin), q = upper(strtrim(char(varargin{1}))); end
            varargout{1} = query_sfr(q);

        case 'print_fields'
            bfs = varargin{1}; val = varargin{2};
            fns = fieldnames(bfs);
            for k = 1:numel(fns)
                bf = bfs.(fns{k});
                fv = bitshift(bitand(val, bitshift(uint32(2^double(bf.width) - 1), double(bf.offset))), -double(bf.offset));
                if fv ~= 0, fprintf(1, '    %-26s = 0x%X (%u)\n', fns{k}, fv, fv); end
            end

        otherwise
            error('SFR:BadAction', 'Unknown wb_sfr action: %s', char(action));
    end
end

function [addr, sym, rm] = resolve_reg(in)
    sym = ""; rm = [];
    if isnumeric(in)
        addr = uint32(in);
        return;
    end
    u = upper(strtrim(char(in)));
    if startsWith(u, '0X')
        addr = uint32(hex2dec(u(3:end)));
        return;
    end
    db = wb_sfr('load');
    if ~isfield(db.registers, u)
        error('SFR:UnknownRegister', 'Unknown SFR "%s" (pass uint32 0x...u32 or exact SFR symbol).', u);
    end
    sym = string(u);
    rm = db.registers.(u);
    addr = uint32(hex2dec(regexprep(char(rm.address), '^0X', '')));
end

function out = query_sfr(q)
    db = wb_sfr('load');
    regs = string(fieldnames(db.registers));
    if isempty(q), out = regs(:).'; return; end
    if isfield(db.registers, q)
        rm = db.registers.(q);
        fprintf(1, '\n  === %s (%s) ===\n', q, rm.address);
        bfs = fieldnames(rm.bitfields);
        for k = 1:numel(bfs)
            bf = rm.bitfields.(bfs{k});
            fprintf(1, '    %-28s [%2d:%2d] %s\n', bfs{k}, bf.offset + bf.width - 1, bf.offset, bf.access);
        end
        out = rm;
        return;
    end
    matches = regs(contains(regs, q, 'IgnoreCase', true));
    for k = 1:min(numel(matches), 40)
        fprintf(1, '    %-34s %s\n', matches(k), db.registers.(matches(k)).address);
    end
    out = matches(:).';
end

function db = compile_sfr_db(outPath)
    cfg = wb_cfg();
    hits = dir(fullfile(cfg.toolchain.sdkRoot, '**', 'soc', 'esp32', 'register', 'soc', 'gpio_reg.h'));
    if isempty(hits), error('SFR:MissingHeaders', 'ESP32 SDK headers not found under %s', cfg.toolchain.sdkRoot); end
    socDir = hits(1).folder;
    baseMap = containers.Map('KeyType', 'char', 'ValueType', 'uint32');
    toks = regexp(fileread(fullfile(socDir, 'soc.h')), '#define\s+(DR_REG_\w+_BASE)\s+\(?0x([0-9a-fA-F]+)\)?', 'tokens');
    for k = 1:numel(toks), baseMap(toks{k}{1}) = uint32(hex2dec(toks{k}{2})); end

    regFiles = dir(fullfile(socDir, '*_reg.h'));
    registers = struct();
    for f = 1:numel(regFiles)
        lines = splitlines(string(fileread(fullfile(regFiles(f).folder, regFiles(f).name))));
        cur = '';
        for k = 1:numel(lines)
            ln = lines(k);
            mB = regexp(ln, '^\s*#define\s+([A-Z0-9_]+_REG)\s+\(\s*(DR_REG_\w+_BASE)\s*\+\s*0x([0-9a-fA-F]+)\s*\)', 'tokens', 'once');
            mA = regexp(ln, '^\s*#define\s+([A-Z0-9_]+_REG)\s+\(?0x([0-9a-fA-F]{8})\)?', 'tokens', 'once');
            if ~isempty(mB) && isKey(baseMap, mB{2})
                cur = char(mB{1});
                registers.(cur) = struct('address', sprintf('0x%08X', baseMap(mB{2}) + uint32(hex2dec(mB{3}))), 'bitfields', struct());
            elseif ~isempty(mA)
                cur = char(mA{1});
                registers.(cur) = struct('address', ['0x' upper(char(mA{2}))], 'bitfields', struct());
            elseif ~isempty(cur)
                mF = regexp(ln, '/\*\s*([A-Z0-9_]+)\s*:\s*([A-Z/]+)\s*;bitpos:\[(\d+):(\d+)\]', 'tokens', 'once');
                if ~isempty(mF)
                    acc = 'RW'; if upper(mF{2}) == "RO", acc = 'R'; elseif upper(mF{2}) == "WO", acc = 'W'; end
                    msb = str2double(mF{3}); lsb = str2double(mF{4});
                    registers.(cur).bitfields.(char(mF{1})) = struct('offset', lsb, 'width', msb - lsb + 1, 'access', acc);
                end
            end
        end
    end
    if ~isfolder(fileparts(outPath)), mkdir(fileparts(outPath)); end
    db = struct('derivative', 'ESP32_D0WD_V3', 'registers', registers);
    fid = fopen(outPath, 'w', 'n', 'UTF-8'); fwrite(fid, jsonencode(db, 'PrettyPrint', true), 'char'); fclose(fid);
    wb_log('normal', 'SFR', 'COMPILED', sprintf('%d registers -> %s', numel(fieldnames(registers)), wb_paths('rel', outPath)));
end
