function output = configuration(action, argument)
%CONFIGURATION Plain-MATLAB cross-platform toolchain and serial settings (zero JSON).
%   configuration()                      -> active board configuration ('esp32' default)
%   configuration(targetName)            -> configuration struct for specified board
%   configuration('set', targetName)     -> switch active board target
%   configuration('get')                 -> active board target name
%   configuration('targets')             -> cell array of supported board target names
%   configuration('profiles')            -> struct array summarizing all board profiles
%   configuration('for_architecture', a) -> default board configuration for architecture
%   configuration('normalize_port', p)   -> case-safe serial port name for current OS

    persistent activeTarget
    if isempty(activeTarget), activeTarget = 'esp32'; end

    if nargin == 0 || isempty(action)
        output = build_configuration(activeTarget);
        return;
    end

    normalizedAction = lower(strtrim(char(action)));
    switch normalizedAction
        case 'get'
            output = activeTarget;
        case 'targets'
            output = supported_targets();
        case 'profiles'
            names = supported_targets();
            output = repmat(summarize_profile(build_configuration(names{1})), 1, numel(names));
            for k = 2:numel(names)
                output(k) = summarize_profile(build_configuration(names{k}));
            end
        case 'set'
            if nargin < 2 || isempty(argument)
                error('Workbench:MissingTarget', 'Specify target: %s.', strjoin(supported_targets(), ', '));
            end
            targetName = lower(strtrim(char(argument)));
            output = build_configuration(targetName);
            activeTarget = targetName;
        case 'for_architecture'
            if nargin < 2 || isempty(argument)
                error('Workbench:MissingArchitecture', 'Specify architecture: esp32, avr, or stm32.');
            end
            switch lower(strtrim(char(argument)))
                case 'esp32'
                    output = build_configuration('esp32');
                case 'avr'
                    output = build_configuration('arduino_nano');
                case 'stm32'
                    output = build_configuration('stm32_nucleo_f446re');
                otherwise
                    error('Workbench:UnknownArchitecture', 'Unknown architecture "%s".', char(argument));
            end
        case 'normalize_port'
            if nargin < 2 || isempty(argument)
                output = '';
                return;
            end
            portText = strtrim(char(argument));
            if ispc
                output = upper(portText);
            else
                output = portText;
            end
        otherwise
            output = build_configuration(normalizedAction);
    end
end

function names = supported_targets()
    names = {'esp32', 'arduino_nano', 'arduino_nano_old_bootloader', 'stm32_nucleo_f446re'};
end

function summary = summarize_profile(cfg)
    summary = struct( ...
        'target',              cfg.target, ...
        'displayName',         cfg.displayName, ...
        'architecture',        cfg.architecture, ...
        'registerWidthBits',   cfg.registerWidthBits, ...
        'registerStrideBytes', cfg.registerStrideBytes, ...
        'fqbn',                cfg.toolchain.fqbn, ...
        'uploadProtocol',      cfg.toolchain.uploadProtocol);
end

function cfg = build_configuration(targetName)
    [acliPaths, arduino15Dir] = host_toolchain_paths();

    switch targetName
        case 'esp32'
            cfg.target       = 'esp32';
            cfg.displayName  = 'ESP32-WROOM-32';
            cfg.architecture = 'esp32';
            cfg.registerWidthBits    = 32;
            cfg.registerStrideBytes  = 4;
            cfg.registerDatabaseFile = 'esp32_registers.json';
            cfg.toolchain = struct( ...
                'arduinoCliBinary',        'arduino-cli', ...
                'arduinoCliSearchPaths',   {acliPaths}, ...
                'corePackage',             'esp32:esp32', ...
                'boardManagerIndexUrl',    'https://espressif.github.io/arduino-esp32/package_esp32_index.json', ...
                'fqbn',                    'esp32:esp32:esp32:PartitionScheme=min_spiffs', ...
                'partitions',              'min_spiffs', ...
                'maxAppBytes',             1966080, ...
                'uploadProtocol',          'esptool', ...
                'massStorageVolumeLabels', {{}}, ...
                'sdkRoot',                 fullfile(arduino15Dir, 'packages', 'esp32'));
            cfg.serial = struct( ...
                'defaultBaud',           115200, ...
                'connectTimeoutSeconds', 2.0, ...
                'bootDrainSeconds',      0.35, ...
                'handshakeRetries',      2);

        case {'arduino_nano', 'arduino_nano_old_bootloader'}
            fqbn = 'arduino:avr:nano:cpu=atmega328';
            displayName = 'Arduino Nano (ATmega328P)';
            bootDrain = 1.8;
            if strcmp(targetName, 'arduino_nano_old_bootloader')
                fqbn = 'arduino:avr:nano:cpu=atmega328old';
                displayName = 'Arduino Nano (ATmega328P, Old Bootloader)';
                bootDrain = 2.0;
            end
            cfg.target       = targetName;
            cfg.displayName  = displayName;
            cfg.architecture = 'avr';
            cfg.registerWidthBits    = 8;
            cfg.registerStrideBytes  = 1;
            cfg.registerDatabaseFile = 'atmega328p_registers.json';
            cfg.toolchain = struct( ...
                'arduinoCliBinary',        'arduino-cli', ...
                'arduinoCliSearchPaths',   {acliPaths}, ...
                'corePackage',             'arduino:avr', ...
                'boardManagerIndexUrl',    '', ...
                'fqbn',                    fqbn, ...
                'partitions',              '', ...
                'maxAppBytes',             30720, ...
                'uploadProtocol',          'avrdude', ...
                'massStorageVolumeLabels', {{}}, ...
                'sdkRoot',                 fullfile(arduino15Dir, 'packages', 'arduino'));
            cfg.serial = struct( ...
                'defaultBaud',           115200, ...
                'connectTimeoutSeconds', 3.0, ...
                'bootDrainSeconds',      bootDrain, ...
                'handshakeRetries',      5);

        case 'stm32_nucleo_f446re'
            cfg.target       = 'stm32_nucleo_f446re';
            cfg.displayName  = 'STMicroelectronics Nucleo-F446RE (STM32F446RE)';
            cfg.architecture = 'stm32';
            cfg.registerWidthBits    = 32;
            cfg.registerStrideBytes  = 4;
            cfg.registerDatabaseFile = 'stm32f446re_registers.json';
            cfg.toolchain = struct( ...
                'arduinoCliBinary',        'arduino-cli', ...
                'arduinoCliSearchPaths',   {acliPaths}, ...
                'corePackage',             'STMicroelectronics:stm32', ...
                'boardManagerIndexUrl',    'https://github.com/stm32duino/BoardManagerFiles/raw/main/package_stmicroelectronics_index.json', ...
                'fqbn',                    'STMicroelectronics:stm32:Nucleo_64:pnum=NUCLEO_F446RE,upload_method=MassStorage', ...
                'partitions',              '', ...
                'maxAppBytes',             524288, ...
                'uploadProtocol',          'mass_storage', ...
                'massStorageVolumeLabels', {{'NOD_F446RE', 'NODE_F446RE'}}, ...
                'sdkRoot',                 fullfile(arduino15Dir, 'packages', 'STMicroelectronics'));
            cfg.serial = struct( ...
                'defaultBaud',           115200, ...
                'connectTimeoutSeconds', 2.5, ...
                'bootDrainSeconds',      0.5, ...
                'handshakeRetries',      3);

        otherwise
            error('Workbench:UnknownTarget', 'Unknown target "%s". Supported: %s.', ...
                targetName, strjoin(supported_targets(), ', '));
    end
end

function [searchPaths, arduinoDataDir] = host_toolchain_paths()
    envData = getenv('ARDUINO_DIRECTORIES_DATA');
    if ispc
        localApp = getenv('LOCALAPPDATA');
        searchPaths = { ...
            'C:\Program Files\Arduino CLI\arduino-cli.exe', ...
            fullfile(localApp, 'Programs', 'Arduino CLI', 'arduino-cli.exe')};
        arduinoDataDir = fullfile(localApp, 'Arduino15');
    else
        homeDir = getenv('HOME');
        searchPaths = { ...
            '/usr/local/bin/arduino-cli', ...
            '/usr/bin/arduino-cli', ...
            fullfile(homeDir, '.local', 'bin', 'arduino-cli'), ...
            fullfile(homeDir, 'bin', 'arduino-cli'), ...
            '/snap/bin/arduino-cli'};
        if ismac
            arduinoDataDir = fullfile(homeDir, 'Library', 'Arduino15');
        else
            arduinoDataDir = fullfile(homeDir, '.arduino15');
        end
    end
    if ~isempty(envData) && isfolder(envData)
        arduinoDataDir = envData;
    end
end
