function test_workbench()
%TEST_WORKBENCH Offline assert-based verification of standalone core/, naming invariants, and isolated experiments.

    % 1. Standalone core/ check (experiments NOT on MATLAB path)
    restoredefaultpath;
    wsPaths = initialize_workbench();
    assert(isfolder(wsPaths.core) && isfile(wsPaths.registerDatabase), 'Core paths invalid');
    assert(isempty(which('room_mapper')), 'initialize_workbench leaked experiment path into global MATLAB path');
    assert(register_map('resolve', 0x50001800u32) == 0x50001800u32, 'uint32 register resolve failed');
    assert(register_map('resolve', 'GPIO_OUT_REG') == 0x3FF44004u32, 'GPIO_OUT_REG resolve failed');

    % 2. Zero experiment/board/JSON leaks inside core/
    coreFiles = dir(fullfile(wsPaths.core, '*.m'));
    for k = 1:numel(coreFiles)
        src = fileread(fullfile(coreFiles(k).folder, coreFiles(k).name));
        assert(~contains(src, {'agv_', 'AGV_', 'vehicle_', 'VEHICLE_', 'digital_twin_', 'twin_', 'TWIN_', 'board_pins'}, 'IgnoreCase', false), ...
            sprintf('Core experiment boundary violation in %s', coreFiles(k).name));
        assert(~contains(src, 'jsondecode') || strcmp(coreFiles(k).name, 'register_map.m'), ...
            sprintf('Unauthorized jsondecode in %s', coreFiles(k).name));
    end

    % 3. Naming invariants: every .m file basename <= 63 chars and matches primary function name
    matlabFolders = { ...
        wsPaths.root, ...
        wsPaths.core, ...
        fullfile(wsPaths.root, 'experiments', 'classroom_vehicle', 'interface'), ...
        fullfile(wsPaths.root, 'experiments', 'digital_twin', 'interface')};
    for f = 1:numel(matlabFolders)
        mFiles = dir(fullfile(matlabFolders{f}, '*.m'));
        for k = 1:numel(mFiles)
            [~, baseName] = fileparts(mFiles(k).name);
            assert(strlength(baseName) <= 63, sprintf('MATLAB identifier exceeds 63 chars: %s', baseName));
            firstLine = strtrim(splitlines(string(fileread(fullfile(mFiles(k).folder, mFiles(k).name)))));
            funcMatch = regexp(firstLine(1), 'function\s+(?:[^=]*=\s*)?([A-Za-z0-9_]+)\s*\(', 'tokens', 'once');
            assert(~isempty(funcMatch) && strcmp(char(funcMatch{1}), baseName), ...
                sprintf('Primary function name mismatch in %s', mFiles(k).name));
        end
    end

    % 4. arduino-cli + esptool v5 pipeline parser
    fakeComp = sprintf(['Using library WiFi at version 3.3.12\nxtensa-esp32-elf-g++ -c a.cpp\n' ...
        'esptool elf2image\ngen_esp32part.py\nSketch uses 900000 bytes (45%%) of program storage space. Maximum is 1966080 bytes.\n' ...
        'Global variables use 46000 bytes (14%%) of dynamic memory. Maximum is 327680 bytes.\n']);
    fakeUp = sprintf(['Chip type: ESP32-D0WD-V3\nMAC: ac:15:18:d6:4e:08\nStub flasher running.\n' ...
        'Changing baud rate to 921600...\nWrote 24992 bytes at 0x00001000 in 0.4s\nHash of data verified.\n' ...
        'Wrote 906512 bytes at 0x00010000 in 8.8s\nHash of data verified.\nHard resetting via RTS pin...\n']);
    pl = builder('parse_logs', fakeComp, fakeUp);
    assert(pl.compile.flashUsed == 900000 && pl.compile.elf2image && pl.compile.partGen);
    assert(pl.upload.stubRunning && pl.upload.verifiedCount == 2 && pl.upload.hardReset);

    % 5. Self-contained C++ firmware headers & library.properties check
    vPins = fileread(fullfile(wsPaths.root, 'experiments', 'classroom_vehicle', 'firmware', 'vehicle_pins.h'));
    assert(contains(vPins, '#define VEHICLE_PIN_MOTOR_LEFT_FORWARD    4'));
    assert(contains(vPins, '#define VEHICLE_PIN_MOTOR_RIGHT_FORWARD   12'));
    assert(contains(vPins, '#define VEHICLE_PIN_ULTRASONIC_TRIGGER    26'));
    assert(contains(vPins, '#define VEHICLE_PIN_ULTRASONIC_ECHO       27'));
    tPins = fileread(fullfile(wsPaths.root, 'experiments', 'digital_twin', 'firmware', 'twin_pins.h'));
    assert(contains(tPins, '#define TWIN_PIN_ULTRASONIC_TRIGGER       26'));
    assert(contains(tPins, '#define TWIN_PIN_ULTRASONIC_ECHO          27'));
    assert(isfile(fullfile(wsPaths.libraries, 'serial_register', 'library.properties')));
    assert(isfile(fullfile(wsPaths.libraries, 'wifi_register', 'library.properties')));
    assert(isfile(fullfile(wsPaths.libraries, 'esp_now_link', 'library.properties')));

    % 6. Isolated classroom_vehicle/interface codec & report math
    addpath(fullfile(wsPaths.root, 'experiments', 'classroom_vehicle', 'interface'));
    assert(vehicle_bus('pack', 15, 2, 5, -45, 45) == 0xF205D32Du32);
    tWords = uint32([ ...
        bitor(bitshift(uint32(typecast(int16(-12), 'uint16')), 16), uint32(34)), ...
        bitor(bitshift(uint32(420), 16), bitor(bitshift(uint32(0x2D), 8), uint32(4))), ...
        bitor(bitshift(uint32(typecast(int16(-150), 'uint16')), 16), uint32(250)), ...
        bitor(bitshift(uint32(typecast(int16(-1571), 'uint16')), 16), uint32(typecast(int16(-80), 'uint16')))]);
    d = vehicle_bus('decode', tWords);
    assert(d.encL == -12 && d.encR == 34 && d.us_mm == 420 && d.fsm == 4 && d.buzzerOn == 1 && d.vel_mms == -80);

    rows = [0 0 0 0 0 0 800 1 0 0 0 20 2.4 15 0; 1 30 40 -175 100 100 600 2 45 45 200 30 2.6 18 0];
    s = run_report('compute', rows, [0 0; 0.3 0.4], [0.8 0], -0.5:0.5:2, -0.5:0.5:2, zeros(6), [0 0 175], 1, 0);
    assert(abs(s.posErrCm - 50.0) < 1e-6 && abs(s.headingErrDeg - 10.0) < 1e-6 && abs(s.pathLenCm - 50.0) < 1e-6);

    % 7. Isolated digital_twin/interface maps
    addpath(fullfile(wsPaths.root, 'experiments', 'digital_twin', 'interface'));
    for m = ["workshop", "corridor", "lab"]
        wm = twin_maps(m);
        assert(size(wm.segments, 2) == 4 && size(wm.segments, 1) >= 4);
    end

    logger('normal', 'TEST', 'ALL_PASS', '7/7 core + isolated experiment checks passed');
end
