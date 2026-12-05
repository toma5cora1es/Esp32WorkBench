function test_workbench()
%TEST_WORKBENCH Offline assert-based verification of multi-board core/, naming invariants, and isolated experiments.

    % 1. Standalone core/ check (experiments NOT on MATLAB path)
    restoredefaultpath;
    wsPaths = initialize_workbench();
    assert(isfolder(wsPaths.core) && isfile(wsPaths.registerDatabase), 'Core paths invalid');
    assert(isempty(which('room_mapper')), 'initialize_workbench leaked experiment path into global MATLAB path');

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

    % 4. ESP32 target config, register resolution, and esptool parser
    configuration('set', 'esp32');
    assert(strcmp(configuration('get'), 'esp32'));
    assert(register_map('resolve', 0x50001800u32) == 0x50001800u32, 'uint32 register resolve failed');
    assert(register_map('resolve', 'GPIO_OUT_REG') == 0x3FF44004u32, 'GPIO_OUT_REG resolve failed');

    fakeEspComp = sprintf(['Using library WiFi at version 3.3.12\nxtensa-esp32-elf-g++ -c a.cpp\n' ...
        'esptool elf2image\ngen_esp32part.py\nSketch uses 900000 bytes (45%%) of program storage space. Maximum is 1966080 bytes.\n' ...
        'Global variables use 46000 bytes (14%%) of dynamic memory. Maximum is 327680 bytes.\n']);
    fakeEspUp = sprintf(['Chip type: ESP32-D0WD-V3\nMAC: ac:15:18:d6:4e:08\nStub flasher running.\n' ...
        'Changing baud rate to 921600...\nWrote 24992 bytes at 0x00001000 in 0.4s\nHash of data verified.\n' ...
        'Wrote 906512 bytes at 0x00010000 in 8.8s\nHash of data verified.\nHard resetting via RTS pin...\n']);
    plEsp = builder('parse_logs', fakeEspComp, fakeEspUp);
    assert(strcmp(plEsp.compile.architecture, 'esp32') && plEsp.compile.flashUsed == 900000 && plEsp.compile.elf2image && plEsp.compile.partGen);
    assert(strcmp(plEsp.upload.uploader, 'esptool') && plEsp.upload.stubRunning && plEsp.upload.verifiedCount == 2 && plEsp.upload.hardReset);

    % 5. Arduino Nano (ATmega328P) config, register resolution, and avrdude parser
    cfgNano = configuration('set', 'arduino_nano');
    assert(strcmp(cfgNano.architecture, 'avr') && cfgNano.registerWidthBits == 8 && cfgNano.registerStrideBytes == 1);
    assert(strcmp(cfgNano.toolchain.fqbn, 'arduino:avr:nano:cpu=atmega328'));
    cfgNanoOld = configuration('arduino_nano_old_bootloader');
    assert(strcmp(cfgNanoOld.toolchain.fqbn, 'arduino:avr:nano:cpu=atmega328old'));
    assert(register_map('resolve', 'PORTB') == 0x25u32, 'AVR PORTB resolve failed');
    assert(register_map('resolve', 'DDRB')  == 0x24u32, 'AVR DDRB resolve failed');
    assert(register_map('resolve', 'PINB')  == 0x23u32, 'AVR PINB resolve failed');

    fakeAvrComp = sprintf(['Using library serial_register at version 1.0.0\navr-g++ -c a.cpp\n' ...
        'avr-objcopy -O ihex a.elf a.hex\nSketch uses 3844 bytes (12%%) of program storage space. Maximum is 30720 bytes.\n' ...
        'Global variables use 244 bytes (11%%) of dynamic memory. Maximum is 2048 bytes.\n']);
    fakeAvrUp = sprintf(['avrdude: AVR device initialized and ready to accept instructions\n' ...
        'AVR part : ATmega328P\nSetting baud rate : 115200\n' ...
        '3844 bytes of flash written\n3844 bytes of flash verified\nAvrdude done. Thank you.\n']);
    plAvr = builder('parse_logs', fakeAvrComp, fakeAvrUp);
    assert(strcmp(plAvr.compile.architecture, 'avr') && plAvr.compile.flashUsed == 3844 && plAvr.compile.hexGen);
    assert(strcmp(plAvr.upload.uploader, 'avrdude') && plAvr.upload.verifiedCount == 1 && plAvr.upload.hardReset);

    % 6. STM32 Nucleo-F446RE config, register resolution, and MassStorage / SWD parsers
    cfgStm = configuration('set', 'stm32_nucleo_f446re');
    assert(strcmp(cfgStm.architecture, 'stm32') && cfgStm.registerWidthBits == 32 && cfgStm.registerStrideBytes == 4);
    assert(register_map('resolve', 'GPIOA_MODER') == 0x40020000u32, 'STM32 GPIOA_MODER resolve failed');
    assert(register_map('resolve', 'GPIOA_ODR')   == 0x40020014u32, 'STM32 GPIOA_ODR resolve failed');
    assert(register_map('resolve', 'RCC_AHB1ENR') == 0x40023830u32, 'STM32 RCC_AHB1ENR resolve failed');

    fakeStmComp = sprintf(['Using library serial_register at version 1.0.0\narm-none-eabi-g++ -c a.cpp\n' ...
        'arm-none-eabi-objcopy -O binary a.elf a.bin\nSketch uses 18240 bytes (3%%) of program storage space. Maximum is 524288 bytes.\n' ...
        'Global variables use 1820 bytes (1%%) of dynamic memory. Maximum is 131072 bytes.\n']);
    fakeStmMass = sprintf('UPLOADER=mass_storage\nMOUNT=D:\\\nBYTES=18240\n');
    plStmMass = builder('parse_logs', fakeStmComp, fakeStmMass);
    assert(strcmp(plStmMass.compile.architecture, 'stm32') && plStmMass.compile.flashUsed == 18240 && plStmMass.compile.binGen);
    assert(strcmp(plStmMass.upload.uploader, 'mass_storage') && plStmMass.upload.bytesCopied == 18240);

    fakeStmSwd = sprintf(['STM32CubeProgrammer v2.18.0\nDevice name : STM32F446xx\n' ...
        'Download verified successfully\nStart operation achieved successfully\n']);
    plStmSwd = builder('parse_logs', fakeStmComp, fakeStmSwd);
    assert(strcmp(plStmSwd.upload.uploader, 'stm32_programmer') && plStmSwd.upload.verifiedCount == 1 && plStmSwd.upload.hardReset);

    % 7. Cross-platform serial port case sensitivity
    if ispc
        assert(strcmp(configuration('normalize_port', 'com8'), 'COM8'), 'Windows port upper-casing failed');
        assert(strcmp(serial_link('state', 'com8').Target, 'COM8'), 'serial_link Windows port normalization failed');
    else
        assert(strcmp(configuration('normalize_port', '/dev/ttyUSB0'), '/dev/ttyUSB0'), 'Unix port case was mutated');
        assert(strcmp(serial_link('state', '/dev/ttyACM0').Target, '/dev/ttyACM0'), 'serial_link Unix port case was mutated');
    end

    % 8. Self-contained C++ firmware headers & library.properties check
    vPins = fileread(fullfile(wsPaths.root, 'experiments', 'classroom_vehicle', 'firmware', 'vehicle_pins.h'));
    assert(contains(vPins, '#define VEHICLE_PIN_MOTOR_LEFT_FORWARD    4'));
    assert(contains(vPins, '#define VEHICLE_PIN_MOTOR_RIGHT_FORWARD   12'));
    assert(contains(vPins, '#define VEHICLE_PIN_ULTRASONIC_TRIGGER    26'));
    assert(contains(vPins, '#define VEHICLE_PIN_ULTRASONIC_ECHO       27'));
    tPins = fileread(fullfile(wsPaths.root, 'experiments', 'digital_twin', 'firmware', 'twin_pins.h'));
    assert(~isempty(regexp(tPins, '#define\s+TWIN_PIN_ULTRASONIC_TRIGGER\s+26(?:\s|$)', 'once')));
    assert(~isempty(regexp(tPins, '#define\s+TWIN_PIN_ULTRASONIC_ECHO\s+27(?:\s|$)', 'once')));
    assert(~isempty(regexp(tPins, '#define\s+TWIN_PIN_ULTRASONIC_TRIGGER\s+7(?:\s|$)', 'once')));
    assert(~isempty(regexp(tPins, '#define\s+TWIN_PIN_ULTRASONIC_ECHO\s+4(?:\s|$)', 'once')));
    assert(isfile(fullfile(wsPaths.libraries, 'serial_register', 'library.properties')));
    assert(isfile(fullfile(wsPaths.libraries, 'wifi_register', 'library.properties')));
    assert(isfile(fullfile(wsPaths.libraries, 'esp_now_link', 'library.properties')));

    % 9. Isolated classroom_vehicle/interface codec & report math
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

    % 10. Isolated digital_twin/interface maps & default ESP32 restore
    addpath(fullfile(wsPaths.root, 'experiments', 'digital_twin', 'interface'));
    for m = ["workshop", "corridor", "lab"]
        wm = twin_maps(m);
        assert(size(wm.segments, 2) == 4 && size(wm.segments, 1) >= 4);
    end
    configuration('set', 'esp32');

    logger('normal', 'TEST', 'ALL_PASS', '10/10 multi-board core + isolated experiment checks passed');
end
