function wsPaths = initialize_workbench()
%INITIALIZE_WORKBENCH Initialize standalone generic ESP32 core (zero experiment coupling).

    rootDirectory = fileparts(mfilename('fullpath'));
    setenv('WORKBENCH_ROOT', rootDirectory);
    addpath(fullfile(rootDirectory, 'core'));

    enabledLevels = logger('set_level', 'all');
    wsPaths = paths();
    logger('normal', 'INIT', 'READY', sprintf('Root=%s | Log=%s', wsPaths.root, upper(strjoin(enabledLevels, ','))));
end
