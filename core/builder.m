function report = builder(action, varargin)
%BUILDER Generic arduino-cli compiler, esptool USB uploader, and pipeline logger.
%   Sketches are standard self-contained C++ (.ino + companion .h/.cpp in same folder).

    cfg = configuration();
    act = lower(strtrim(char(action)));

    switch act
        case 'update'
            report = run_update(cfg);
            return;
        case 'parse_logs'
            report = struct('compile', parse_compile(varargin{1}, 1.0), ...
                            'upload',  parse_upload(varargin{2}, 'COM_TEST', 1.0));
            return;
    end

    if ~ismember(act, {'compile', 'flash'})
        error('ESP32:BadBuildAction', 'Action must be compile, flash, or update.');
    end

    sketchPath = paths('sketch', varargin{1});
    if strcmp(act, 'flash')
        port = upper(strtrim(char(varargin{2})));
        if serial_link('state', port).Connected
            error('ESP32:PortInUse', '%s is open in serial_link; disconnect before flashing.', port);
        end
        optArgs = varargin(3:end);
    else
        port = '';
        optArgs = varargin(2:end);
    end

    partitions = cfg.toolchain.partitions;
    for k = 1:2:numel(optArgs)
        if strcmpi(strtrim(char(optArgs{k})), 'partitions')
            partitions = char(optArgs{k + 1});
        else
            error('ESP32:BadBuildOpt', 'Unknown option: %s', char(optArgs{k}));
        end
    end

    [~, sketchName] = fileparts(sketchPath);
    cacheDir  = fullfile(paths('build'), '_cache', sketchName);
    buildId   = sprintf('BUILD_%s', char(datetime('now', 'Format', 'yyyyMMdd_HHmmss')));
    buildRoot = fullfile(paths('build'), buildId);
    sketchDir = fullfile(cacheDir, 'sketch');
    binDir    = fullfile(buildRoot, 'bin');
    logDir    = fullfile(buildRoot, 'logs');
    if ~isfolder(sketchDir), mkdir(sketchDir); end
    if ~isfolder(cacheDir), mkdir(cacheDir); end
    mkdir(binDir); mkdir(logDir);

    clean_sketch_staging(sketchDir);
    copy_companions(fileparts(sketchPath), sketchDir);
    write_utf8(fullfile(sketchDir, 'sketch.ino'), fileread(sketchPath));

    acli = find_arduino_cli(cfg);
    cmdCompile = sprintf('"%s" compile -v --fqbn %s --libraries "%s" --build-path "%s" --build-property "build.partitions=%s" --build-property "upload.maximum_size=%d" --output-dir "%s" "%s"', ...
        acli, cfg.toolchain.fqbn, paths('libraries'), fullfile(cacheDir, 'obj'), partitions, cfg.toolchain.maxAppBytes, binDir, sketchDir);

    logger('normal', 'BUILD', 'PHASE_A', sprintf('arduino-cli compile | %s', paths('relative', sketchPath)));
    t0 = tic;
    [st, compileOutput] = system(cmdCompile);
    compSec = toc(t0);
    write_utf8(fullfile(logDir, 'compile.log'), compileOutput);
    if st ~= 0
        logger('error', 'BUILD', 'COMPILE_FAIL', sprintf('Exit %d (%.1fs)', st, compSec));
        fprintf(2, '%s\n', compileOutput);
        error('ESP32:CompileFail', 'arduino-cli compile failed.');
    end
    compStages = parse_compile(compileOutput, compSec);

    upSec = 0; upStages = struct(); uploaded = false;
    if strcmp(act, 'flash')
        stale = serialportfind('Port', port);
        if ~isempty(stale), delete(stale); end

        cmdUpload = sprintf('"%s" upload -v -p %s --fqbn %s --input-dir "%s"', acli, port, cfg.toolchain.fqbn, binDir);
        logger('normal', 'BUILD', 'PHASE_B', sprintf('arduino-cli upload -> %s (esptool)', port));
        t1 = tic;
        [st, uploadOutput] = system(cmdUpload);
        upSec = toc(t1);
        write_utf8(fullfile(logDir, 'upload.log'), uploadOutput);
        if st ~= 0
            logger('error', 'BUILD', 'UPLOAD_FAIL', sprintf('%s exit %d (%.1fs)', port, st, upSec));
            fprintf(2, '%s\n', uploadOutput);
            error('ESP32:UploadFail', 'USB upload failed on %s.', port);
        end
        upStages = parse_upload(uploadOutput, port, upSec);
        pause(1.0);
        uploaded = true;
    end

    report = struct('buildId', buildId, 'action', act, 'source', paths('relative', sketchPath), ...
        'compileSeconds', compSec, 'uploadSeconds', upSec, ...
        'compileStages', compStages, 'uploadStages', upStages, 'uploaded', uploaded);
end

function rep = run_update(cfg)
    acli = find_arduino_cli(cfg);
    logger('normal', 'BUILD', 'UPDATE_NOTE', 'Updates PC board/library index ONLY (does not touch ESP32)');
    t0 = tic;
    [st, out] = system(sprintf('"%s" core update-index', acli));
    if st ~= 0, error('ESP32:UpdateFail', 'core update-index failed: %s', out); end
    logger('normal', 'BUILD', 'UPDATE_DONE', sprintf('Index refreshed in %.2fs', toc(t0)));
    rep = struct('action', 'update', 'output', strtrim(out));
end

function s = parse_compile(compileOutput, sec)
    lines   = splitlines(string(compileOutput));
    libs    = lines(startsWith(strtrim(lines), "Using library "));
    nObj    = sum(contains(lines, "xtensa-esp32-elf-g") & contains(lines, " -c "));
    nCached = sum(contains(lines, "Using previously compiled file:"));
    elf2img = any(contains(lines, "elf2image"));
    partGen = any(contains(lines, "gen_esp32part"));

    mF = regexp(compileOutput, 'Sketch uses\s+(\d+)\s+bytes.*?Maximum is\s+(\d+)\s+bytes', 'tokens', 'once');
    mR = regexp(compileOutput, 'Global variables use\s+(\d+)\s+bytes.*?Maximum is\s+(\d+)\s+bytes', 'tokens', 'once');
    fUsed = NaN; fMax = NaN; rUsed = NaN; rMax = NaN;
    if ~isempty(mF), fUsed = str2double(mF{1}); fMax = str2double(mF{2}); end
    if ~isempty(mR), rUsed = str2double(mR{1}); rMax = str2double(mR{2}); end

    logger('normal', 'BUILD', 'A1_PREPROC', sprintf('Sketch .ino -> .cpp | %d libraries resolved', numel(libs)));
    for k = 1:numel(libs), logger('normal', 'BUILD', 'LIB', strtrim(char(libs(k)))); end
    logger('normal', 'BUILD', 'A2_GCC_LINK', sprintf('Xtensa GCC: %d compiled .o | %d cached .o | elf2image=%d | partGen=%d (%.1fs)', ...
        nObj, nCached, elf2img, partGen, sec));
    if ~isnan(fUsed)
        logger('normal', 'BUILD', 'A3_SIZE', sprintf('Flash: %d / %d B (%.1f%%) | RAM: %d / %d B (%.1f%%)', ...
            fUsed, fMax, 100 * fUsed / fMax, rUsed, rMax, 100 * rUsed / rMax));
    end
    s = struct('libraries', {cellstr(strtrim(libs))}, 'compiledObj', nObj, 'cachedObj', nCached, ...
        'elf2image', elf2img, 'partGen', partGen, 'flashUsed', fUsed, 'flashMax', fMax, 'ramUsed', rUsed, 'ramMax', rMax);
end

function s = parse_upload(uploadOutput, port, sec)
    lines = strtrim(splitlines(string(uploadOutput)));
    chip  = first_match(lines, ["Chip type:", "Chip is "]);
    mac   = first_match(lines, "MAC:");
    baud  = first_match(lines, "Changing baud rate to ");
    stub  = any(contains(lines, ["Running stub", "Stub running", "Stub flasher running"]));
    segs  = lines(startsWith(lines, "Wrote ") & contains(lines, " at 0x"));
    nVer  = sum(contains(lines, "Hash of data verified"));
    rst   = any(contains(lines, "Hard resetting via RTS pin"));

    logger('normal', 'BUILD', 'B1_ROM_STUB', sprintf('%s DTR/RTS -> %s | %s | stub=%d | %s', port, chip, mac, stub, baud));
    for k = 1:numel(segs)
        ln = char(segs(k));
        logger('normal', 'BUILD', 'B2_FLASH_SEG', sprintf('%s | %s', offset_tag(ln), ln));
    end
    logger('normal', 'BUILD', 'B3_VERIFY_RST', sprintf('MD5 verified=%d segments | RTS hard-reset=%d (%.1fs)', nVer, rst, sec));
    s = struct('chip', chip, 'mac', mac, 'stubRunning', stub, 'baudChange', baud, ...
        'segments', {cellstr(segs)}, 'verifiedCount', nVer, 'hardReset', rst);
end

function m = first_match(lines, prefixes)
    idx = find(startsWith(lines, prefixes), 1);
    if isempty(idx), m = ''; else, m = regexprep(char(lines(idx)), '\s+', ' '); end
end

function tag = offset_tag(ln)
    if contains(ln, {'0x00001000','0x1000'}), tag = '0x1000  bootloader.bin';
    elseif contains(ln, {'0x00008000','0x8000'}), tag = '0x8000  partitions.bin';
    elseif contains(ln, {'0x0000e000','0xe000'}), tag = '0xe000  boot_app0.bin ';
    elseif contains(ln, {'0x00010000','0x10000'}), tag = '0x10000 sketch.ino.bin';
    else, tag = 'flash segment         ';
    end
end

function clean_sketch_staging(sketchDir)
    patterns = {'*.ino', '*.h', '*.hpp', '*.cpp', '*.c'};
    for p = 1:numel(patterns)
        files = dir(fullfile(sketchDir, patterns{p}));
        for k = 1:numel(files)
            delete(fullfile(files(k).folder, files(k).name));
        end
    end
end

function copy_companions(srcDir, dstDir)
    exts = {'*.h', '*.hpp', '*.cpp', '*.c'};
    for e = 1:numel(exts)
        d = dir(fullfile(srcDir, exts{e}));
        for k = 1:numel(d)
            copyfile(fullfile(d(k).folder, d(k).name), fullfile(dstDir, d(k).name));
        end
    end
end

function acli = find_arduino_cli(cfg)
    [st, ~] = system('where arduino-cli >nul 2>&1');
    if st == 0, acli = cfg.toolchain.arduinoCliBinary; return; end
    for k = 1:numel(cfg.toolchain.arduinoCliSearchPaths)
        if isfile(cfg.toolchain.arduinoCliSearchPaths{k}), acli = cfg.toolchain.arduinoCliSearchPaths{k}; return; end
    end
    error('ESP32:NoArduinoCli', 'arduino-cli binary not found.');
end

function write_utf8(p, txt)
    fid = fopen(p, 'w', 'n', 'UTF-8');
    fwrite(fid, txt, 'char');
    fclose(fid);
end
