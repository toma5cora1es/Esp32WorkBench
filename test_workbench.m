function test_workbench()
%TEST_WORKBENCH Offline assert-based verification of standalone core/ and isolated experiments.

    % 1. Standalone core/ check (experiments NOT on MATLAB path)
    restoredefaultpath;
    p = init_workbench();
    assert(isfolder(p.core) && isfile(p.sfrDb), 'Core paths invalid');
    assert(isempty(which('agv_mapper')), 'init_workbench leaked experiment path into global MATLAB path');
    assert(wb_sfr('resolve', 0x50001800u32) == 0x50001800u32, 'uint32 SFR resolve failed');
    assert(wb_sfr('resolve', 'GPIO_OUT_REG') == 0x3FF44004u32, 'GPIO_OUT_REG resolve failed');

    % 2. Zero experiment/board/JSON leaks inside core/
    coreFiles = dir(fullfile(p.core, '*.m'));
    for k = 1:numel(coreFiles)
        src = fileread(fullfile(coreFiles(k).folder, coreFiles(k).name));
        assert(~contains(src, {'agv_', 'AGV_', 'board_pins', 'jsondecode'}, 'IgnoreCase', false) || strcmp(coreFiles(k).name, 'wb_sfr.m'), ...
            sprintf('Core boundary violation in %s', coreFiles(k).name));
    end

    % 3. arduino-cli + esptool v5 pipeline parser
    fakeComp = sprintf(['Using library WiFi at version 3.3.12\nxtensa-esp32-elf-g++ -c a.cpp\n' ...
        'esptool elf2image\ngen_esp32part.py\nSketch uses 900000 bytes (45%%) of program storage space. Maximum is 1966080 bytes.\n' ...
        'Global variables use 46000 bytes (14%%) of dynamic memory. Maximum is 327680 bytes.\n']);
    fakeUp = sprintf(['Chip type: ESP32-D0WD-V3\nMAC: ac:15:18:d6:4e:08\nStub flasher running.\n' ...
        'Changing baud rate to 921600...\nWrote 24992 bytes at 0x00001000 in 0.4s\nHash of data verified.\n' ...
        'Wrote 906512 bytes at 0x00010000 in 8.8s\nHash of data verified.\nHard resetting via RTS pin...\n']);
    pl = wb_build('parse_logs', fakeComp, fakeUp);
    assert(pl.compile.flashUsed == 900000 && pl.compile.elf2image && pl.compile.partGen);
    assert(pl.upload.stubRunning && pl.upload.verifiedCount == 2 && pl.upload.hardReset);

    % 4. Self-contained C++ firmware headers check
    agvHdr = fileread(fullfile(p.root, 'experiments', 'classroom_agv', 'firmware', 'agv_pins.h'));
    assert(contains(agvHdr, '#define AGV_PIN_MOT_L_A       4') && contains(agvHdr, '#define AGV_PIN_MOT_R_A       12'));

    % 5. Isolated classroom_agv/ui codec & report math
    addpath(fullfile(p.root, 'experiments', 'classroom_agv', 'ui'));
    assert(agv_bus('pack', 15, 2, 5, -45, 45) == 0xF205D32Du32);
    tWords = uint32([ ...
        bitor(bitshift(uint32(typecast(int16(-12), 'uint16')), 16), uint32(34)), ...
        bitor(bitshift(uint32(420), 16), bitor(bitshift(uint32(0x2D), 8), uint32(4))), ...
        bitor(bitshift(uint32(typecast(int16(-150), 'uint16')), 16), uint32(250)), ...
        bitor(bitshift(uint32(typecast(int16(-1571), 'uint16')), 16), uint32(typecast(int16(-80), 'uint16')))]);
    d = agv_bus('decode', tWords);
    assert(d.encL == -12 && d.encR == 34 && d.us_mm == 420 && d.fsm == 4 && d.buzzerOn == 1 && d.vel_mms == -80);

    rows = [0 0 0 0 0 0 800 1 0 0 0 20 2.4 15 0; 1 30 40 -175 100 100 600 2 45 45 200 30 2.6 18 0];
    s = agv_report('compute', rows, [0 0; 0.3 0.4], [0.8 0], -0.5:0.5:2, -0.5:0.5:2, zeros(6), [0 0 175], 1, 0);
    assert(abs(s.posErrCm - 50.0) < 1e-6 && abs(s.headingErrDeg - 10.0) < 1e-6 && abs(s.pathLenCm - 50.0) < 1e-6);

    % 6. Isolated digital_twin/ui maps
    addpath(fullfile(p.root, 'experiments', 'digital_twin', 'ui'));
    for m = ["workshop", "corridor", "lab"]
        wm = twin_maps(m);
        assert(size(wm.segments, 2) == 4 && size(wm.segments, 1) >= 4);
    end

    wb_log('normal', 'TEST', 'ALL_PASS', '6/6 core + isolated experiment checks passed');
end
