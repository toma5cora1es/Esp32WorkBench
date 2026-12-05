function report = builder(action, varargin)
%BUILDER Cross-platform arduino-cli compiler, multi-protocol uploader, and pipeline logger.
%   Sketches are standard self-contained C++ (.ino + companion .h/.cpp/.c files in same folder).

    cfg = configuration();
    act = lower(strtrim(char(action)));

    switch act
        case 'update'
            report = run_update(cfg);
            return;
        case 'detect_mass_storage'
            labels = cfg.toolchain.massStorageVolumeLabels;
            if ~isempty(varargin) && ~isempty(varargin{1})
                labels = cellstr(string(varargin{1}));
            elseif isempty(labels)
                allTargets = configuration('targets');
                collected = {};
                for k = 1:numel(allTargets)
                    tLabels = configuration(allTargets{k}).toolchain.massStorageVolumeLabels;
                    if ~isempty(tLabels), collected = [collected, tLabels]; end %#ok<AGROW>
                end
                labels = unique(collected, 'stable');
            end
            report = find_mass_storage_mount(labels);
            return;
        case 'parse_logs'
            report = struct('compile', parse_compile(varargin{1}, 1.0), ...
                            'upload',  parse_upload(varargin{2}, 'PORT_TEST', 1.0));
            return;
    end

    if ~ismember(act, {'compile', 'flash'})
        error('Workbench:BadBuildAction', 'Action must be compile, flash, update, or detect_mass_storage.');
    end

    sketchPath = paths('sketch', varargin{1});
    if strcmp(act, 'flash')
        portOrMount = strtrim(char(varargin{2}));
        if ~isfolder(portOrMount) && ~strcmpi(portOrMount, 'auto')
            portOrMount = configuration('normalize_port', portOrMount);
            if serial_link('state', portOrMount).Connected
                error('Workbench:PortInUse', '%s is open in serial_link; disconnect before flashing.', portOrMount);
            end
        end
        optArgs = varargin(3:end);
    else
        portOrMount = '';
        optArgs = varargin(2:end);
    end

    fqbnOverride = '';
    partOverride = '';
    uploadMethodOverride = '';
    for k = 1:2:numel(optArgs)
        optName = lower(strtrim(char(optArgs{k})));
        optVal  = strtrim(char(optArgs{k + 1}));
        switch optName
            case {'board', 'target'}
                cfg = configuration(optVal);
            case 'fqbn'
                fqbnOverride = optVal;
            case 'partitions'
                partOverride = optVal;
            case 'upload_method'
                uploadMethodOverride = lower(optVal);
            otherwise
                error('Workbench:BadBuildOpt', 'Unknown option: %s', char(optArgs{k}));
        end
    end

    fqbn = cfg.toolchain.fqbn;
    if ~isempty(fqbnOverride), fqbn = fqbnOverride; end
    uploadProtocol = cfg.toolchain.uploadProtocol;
    if strcmp(uploadMethodOverride, 'swd')
        fqbn = regexprep(fqbn, 'upload_method=[^,]+', 'upload_method=swdMethod');
        uploadProtocol = 'stm32_programmer';
    elseif strcmp(uploadMethodOverride, 'mass_storage')
        fqbn = regexprep(fqbn, 'upload_method=[^,]+', 'upload_method=MassStorage');
        uploadProtocol = 'mass_storage';
    end
    partitions = cfg.toolchain.partitions;
    if ~isempty(partOverride), partitions = partOverride; end
    isEsp32 = startsWith(fqbn, 'esp32:', 'IgnoreCase', true);

    [~, sketchName] = fileparts(sketchPath);
    cacheTag  = matlab.lang.makeValidName(sprintf('%s_%s', sketchName, cfg.target));
    cacheDir  = fullfile(paths('build'), '_cache', cacheTag);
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
    extraProps = '';
    if isEsp32 && ~isempty(partitions)
        extraProps = sprintf(' --build-property "build.partitions=%s" --build-property "upload.maximum_size=%d"', ...
            partitions, cfg.toolchain.maxAppBytes);
    end
    cmdCompile = sprintf('"%s" compile -v --fqbn %s --libraries "%s" --build-path "%s"%s --output-dir "%s" "%s"', ...
        acli, fqbn, paths('libraries'), fullfile(cacheDir, 'obj'), extraProps, binDir, sketchDir);

    logger('normal', 'BUILD', 'PHASE_A', sprintf('arduino-cli compile [%s] | %s', fqbn, paths('relative', sketchPath)));
    t0 = tic;
    [st, compileOutput] = run_host_command(cmdCompile);
    compSec = toc(t0);
    write_utf8(fullfile(logDir, 'compile.log'), compileOutput);
    if st ~= 0
        logger('error', 'BUILD', 'COMPILE_FAIL', sprintf('Exit %d (%.1fs)', st, compSec));
        if contains(compileOutput, {'Platform', 'not found', 'not installed'}, 'IgnoreCase', true)
            logger('warning', 'BUILD', 'CORE_HINT', sprintf('Ensure core %s is installed via arduino-cli.', cfg.toolchain.corePackage));
        end
        fprintf(2, '%s\n', compileOutput);
        error('Workbench:CompileFail', 'arduino-cli compile failed.');
    end
    compStages = parse_compile(compileOutput, compSec);

    upSec = 0; upStages = struct(); uploaded = false;
    if strcmp(act, 'flash')
        t1 = tic;
        if strcmp(uploadProtocol, 'mass_storage')
            [uploadOutput, targetLabel] = upload_mass_storage(cfg, binDir, portOrMount);
            upSec = toc(t1);
            write_utf8(fullfile(logDir, 'upload.log'), uploadOutput);
            upStages = parse_upload(uploadOutput, targetLabel, upSec);
        else
            if ~isempty(portOrMount) && ~strcmpi(portOrMount, 'auto')
                stale = serialportfind('Port', portOrMount);
                if ~isempty(stale), delete(stale); end
            end
            portFlag = '';
            if ~isempty(portOrMount) && ~strcmpi(portOrMount, 'auto')
                portFlag = sprintf('-p "%s" ', portOrMount);
            end
            cmdUpload = sprintf('"%s" upload -v %s--fqbn %s --input-dir "%s"', acli, portFlag, fqbn, binDir);
            logger('normal', 'BUILD', 'PHASE_B', sprintf('arduino-cli upload -> %s (%s)', portOrMount, uploadProtocol));
            [st, uploadOutput] = run_host_command(cmdUpload);
            upSec = toc(t1);
            write_utf8(fullfile(logDir, 'upload.log'), uploadOutput);
            if st ~= 0
                logger('error', 'BUILD', 'UPLOAD_FAIL', sprintf('%s exit %d (%.1fs)', portOrMount, st, upSec));
                fprintf(2, '%s\n', uploadOutput);
                error('Workbench:UploadFail', 'Upload failed on %s.', portOrMount);
            end
            upStages = parse_upload(uploadOutput, portOrMount, upSec);
            pause(1.0);
        end
        uploaded = true;
    end

    report = struct('buildId', buildId, 'action', act, 'target', cfg.target, 'fqbn', fqbn, ...
        'source', paths('relative', sketchPath), 'compileSeconds', compSec, 'uploadSeconds', upSec, ...
        'compileStages', compStages, 'uploadStages', upStages, 'uploaded', uploaded);
end

function [uploadLog, mountPath] = upload_mass_storage(cfg, binDir, portOrMount)
    if ~isempty(portOrMount) && ~strcmpi(portOrMount, 'auto') && ~isfolder(portOrMount)
        stale = serialportfind('Port', portOrMount);
        if ~isempty(stale), delete(stale); end
    end
    if isfolder(portOrMount)
        mountPath = portOrMount;
    else
        mountPath = find_mass_storage_mount(cfg.toolchain.massStorageVolumeLabels);
        if isempty(mountPath)
            error('Workbench:MassStorageNotFound', ...
                'No Nucleo mass-storage drive (%s) found.', strjoin(cfg.toolchain.massStorageVolumeLabels, '/'));
        end
    end

    bins = dir(fullfile(binDir, '*.bin'));
    if isempty(bins), error('Workbench:MissingBinary', 'No compiled .bin file found in %s.', binDir); end
    srcBin = fullfile(bins(1).folder, bins(1).name);
    dstBin = fullfile(mountPath, 'sketch.ino.bin');
    logger('normal', 'BUILD', 'PHASE_B', sprintf('Mass Storage copy -> %s (%d B)', mountPath, bins(1).bytes));
    copyfile(srcBin, dstBin, 'f');
    pause(2.5);

    failFile = fullfile(mountPath, 'FAIL.TXT');
    failMsg = '';
    if isfile(failFile), failMsg = strtrim(fileread(failFile)); end
    uploadLog = sprintf('UPLOADER=mass_storage\nMOUNT=%s\nSOURCE=%s\nBYTES=%d\nFAIL=%s\n', ...
        mountPath, srcBin, bins(1).bytes, failMsg);
    if ~isempty(failMsg)
        error('Workbench:UploadFail', 'ST-LINK mass-storage programming failed (%s): %s', mountPath, failMsg);
    end
end

function mountPath = find_mass_storage_mount(labels)
    mountPath = '';
    if isempty(labels), return; end
    if ispc
        labelFilter = strjoin(cellfun(@(s) sprintf('''%s''', char(s)), labels, 'UniformOutput', false), ',');
        psCmd = sprintf('powershell -NoProfile -Command "Get-Volume | Where-Object { $_.FileSystemLabel -in @(%s) -and $_.DriveLetter } | Select-Object -First 1 -ExpandProperty DriveLetter"', labelFilter);
        [st, out] = system(psCmd);
        letter = strtrim(out);
        if st == 0 && ~isempty(letter)
            cand = [letter(1) ':\'];
            if isfolder(cand), mountPath = cand; end
        end
    else
        searchRoots = {'/media/*/*', '/run/media/*/*', '/mnt/*', '/Volumes/*'};
        for r = 1:numel(searchRoots)
            entries = dir(searchRoots{r});
            for m = 1:numel(entries)
                if ~entries(m).isdir, continue; end
                for l = 1:numel(labels)
                    if strcmpi(entries(m).name, labels{l})
                        mountPath = fullfile(entries(m).folder, entries(m).name);
                        return;
                    end
                end
            end
        end
    end
end

function rep = run_update(cfg)
    acli = find_arduino_cli(cfg);
    logger('normal', 'BUILD', 'UPDATE_NOTE', 'Updates PC board/library index ONLY (does not touch connected hardware)');
    t0 = tic;
    [st, out] = run_host_command(sprintf('"%s" core update-index', acli));
    if st ~= 0, error('Workbench:UpdateFail', 'core update-index failed: %s', out); end
    logger('normal', 'BUILD', 'UPDATE_DONE', sprintf('Index refreshed in %.2fs', toc(t0)));
    rep = struct('action', 'update', 'output', strtrim(out));
end

function s = parse_compile(compileOutput, sec)
    lines   = splitlines(string(compileOutput));
    libs    = lines(startsWith(strtrim(lines), "Using library "));
    isAvr   = any(contains(lines, "avr-g")) || any(contains(lines, "avr-objcopy"));
    isArm   = any(contains(lines, "arm-none-eabi-g")) || any(contains(lines, "arm-none-eabi-objcopy"));
    arch    = 'esp32';
    compilerLabel = 'Xtensa GCC';
    if isAvr, arch = 'avr'; compilerLabel = 'AVR GCC';
    elseif isArm, arch = 'stm32'; compilerLabel = 'ARM Cortex-M GCC';
    end

    nObj    = sum((contains(lines, "xtensa-esp32-elf-g") | contains(lines, "avr-g") | contains(lines, "arm-none-eabi-g")) & contains(lines, " -c "));
    nCached = sum(contains(lines, "Using previously compiled file:"));
    elf2img = any(contains(lines, "elf2image"));
    partGen = any(contains(lines, "gen_esp32part"));
    hexGen  = any(contains(lines, "avr-objcopy"));
    binGen  = any(contains(lines, "arm-none-eabi-objcopy") & contains(lines, " -O binary"));

    mF = regexp(compileOutput, 'Sketch uses\s+(\d+)\s+bytes.*?Maximum is\s+(\d+)\s+bytes', 'tokens', 'once');
    mR = regexp(compileOutput, 'Global variables use\s+(\d+)\s+bytes.*?Maximum is\s+(\d+)\s+bytes', 'tokens', 'once');
    fUsed = NaN; fMax = NaN; rUsed = NaN; rMax = NaN;
    if ~isempty(mF), fUsed = str2double(mF{1}); fMax = str2double(mF{2}); end
    if ~isempty(mR), rUsed = str2double(mR{1}); rMax = str2double(mR{2}); end

    logger('normal', 'BUILD', 'A1_PREPROC', sprintf('Sketch .ino -> .cpp | %d libraries resolved', numel(libs)));
    for k = 1:numel(libs), logger('normal', 'BUILD', 'LIB', strtrim(char(libs(k)))); end
    logger('normal', 'BUILD', 'A2_GCC_LINK', sprintf('%s: %d compiled .o | %d cached .o (%.1fs)', compilerLabel, nObj, nCached, sec));
    if ~isnan(fUsed)
        logger('normal', 'BUILD', 'A3_SIZE', sprintf('Flash: %d / %d B (%.1f%%) | RAM: %d / %d B (%.1f%%)', ...
            fUsed, fMax, 100 * fUsed / fMax, rUsed, rMax, 100 * rUsed / rMax));
    end
    s = struct('architecture', arch, 'libraries', {cellstr(strtrim(libs))}, 'compiledObj', nObj, 'cachedObj', nCached, ...
        'elf2image', elf2img, 'partGen', partGen, 'hexGen', hexGen, 'binGen', binGen, ...
        'flashUsed', fUsed, 'flashMax', fMax, 'ramUsed', rUsed, 'ramMax', rMax);
end

function s = parse_upload(uploadOutput, portLabel, sec)
    lines = strtrim(splitlines(string(uploadOutput)));
    if any(contains(lines, "UPLOADER=mass_storage"))
        mountLine = first_match(lines, "MOUNT=");
        bytesLine = first_match(lines, "BYTES=");
        bytesCopied = str2double(extractAfter(string(bytesLine), "BYTES="));
        mountPath = char(extractAfter(string(mountLine), "MOUNT="));
        logger('normal', 'BUILD', 'B1_MASS_STORE', sprintf('Copied %d B -> %s (%.1fs)', bytesCopied, mountPath, sec));
        s = struct('uploader', 'mass_storage', 'chip', 'STM32F446RE', 'mac', '', 'stubRunning', false, ...
            'baudChange', '', 'mountPath', mountPath, 'bytesCopied', bytesCopied, ...
            'segments', {{sprintf('%d bytes -> %s', bytesCopied, mountPath)}}, 'verifiedCount', 1, 'hardReset', true);
        return;
    end

    if any(contains(lines, "STM32_Programmer")) || any(contains(lines, "STM32CubeProgrammer"))
        chip = first_match(lines, ["Device name", "Device ID"]);
        segs = lines(contains(lines, "Download verified successfully") | contains(lines, "File download complete"));
        nVer = sum(contains(lines, "Download verified successfully"));
        rst  = any(contains(lines, ["Running", "Reset", "Start operation achieved"]));
        logger('normal', 'BUILD', 'B1_STM32_SWD', sprintf('%s | %s | verified=%d (%.1fs)', portLabel, chip, nVer, sec));
        s = struct('uploader', 'stm32_programmer', 'chip', chip, 'mac', '', 'stubRunning', false, ...
            'baudChange', '', 'mountPath', '', 'bytesCopied', 0, ...
            'segments', {cellstr(segs)}, 'verifiedCount', nVer, 'hardReset', rst);
        return;
    end

    if any(contains(lines, "avrdude", 'IgnoreCase', true))
        chip = first_match(lines, ["avrdude: Device signature =", "Device signature =", "AVR part", "avrdude: AVR device initialized"]);
        baud = first_match(lines, ["Overriding Baud Rate", "Setting baud rate"]);
        segs = lines(contains(lines, "bytes of flash written"));
        nVer = sum(contains(lines, "bytes of flash verified"));
        done = any(contains(lines, "avrdude done", 'IgnoreCase', true));
        logger('normal', 'BUILD', 'B1_AVRDUDE', sprintf('%s | %s | %s', portLabel, chip, baud));
        for k = 1:numel(segs), logger('normal', 'BUILD', 'B2_FLASH_SEG', char(segs(k))); end
        logger('normal', 'BUILD', 'B3_VERIFY_RST', sprintf('Flash verified=%d | avrdude_done=%d (%.1fs)', nVer, done, sec));
        s = struct('uploader', 'avrdude', 'chip', chip, 'mac', '', 'stubRunning', false, ...
            'baudChange', baud, 'mountPath', '', 'bytesCopied', 0, ...
            'segments', {cellstr(segs)}, 'verifiedCount', nVer, 'hardReset', done);
        return;
    end

    chip = first_match(lines, ["Chip type:", "Chip is "]);
    mac  = first_match(lines, "MAC:");
    baud = first_match(lines, "Changing baud rate to ");
    stub = any(contains(lines, ["Running stub", "Stub running", "Stub flasher running"]));
    segs = lines(startsWith(lines, "Wrote ") & contains(lines, " at 0x"));
    nVer = sum(contains(lines, "Hash of data verified"));
    rst  = any(contains(lines, "Hard resetting via RTS pin"));

    logger('normal', 'BUILD', 'B1_ROM_STUB', sprintf('%s DTR/RTS -> %s | %s | stub=%d | %s', portLabel, chip, mac, stub, baud));
    for k = 1:numel(segs)
        ln = char(segs(k));
        logger('normal', 'BUILD', 'B2_FLASH_SEG', sprintf('%s | %s', offset_tag(ln), ln));
    end
    logger('normal', 'BUILD', 'B3_VERIFY_RST', sprintf('MD5 verified=%d segments | RTS hard-reset=%d (%.1fs)', nVer, rst, sec));
    s = struct('uploader', 'esptool', 'chip', chip, 'mac', mac, 'stubRunning', stub, ...
        'baudChange', baud, 'mountPath', '', 'bytesCopied', 0, ...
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
    if ispc
        [st, ~] = system('where arduino-cli >nul 2>&1');
    else
        [st, ~] = run_host_command('command -v arduino-cli >/dev/null 2>&1');
    end
    if st == 0, acli = cfg.toolchain.arduinoCliBinary; return; end
    for k = 1:numel(cfg.toolchain.arduinoCliSearchPaths)
        if isfile(cfg.toolchain.arduinoCliSearchPaths{k}), acli = cfg.toolchain.arduinoCliSearchPaths{k}; return; end
    end
    error('Workbench:NoArduinoCli', 'arduino-cli binary not found. Install arduino-cli or add it to PATH.');
end

function [st, out] = run_host_command(cmd)
    if isunix, [st, out] = system(['env -u LD_LIBRARY_PATH ' cmd]); else, [st, out] = system(cmd); end
end

function write_utf8(p, txt)
    fid = fopen(p, 'w', 'n', 'UTF-8');
    fwrite(fid, txt, 'char');
    fclose(fid);
end
