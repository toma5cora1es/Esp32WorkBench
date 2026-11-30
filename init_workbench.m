function paths = init_workbench()
%INIT_WORKBENCH Initialize standalone generic ESP32 core (zero experiment coupling).

    rootDir = fileparts(mfilename('fullpath'));
    setenv('ESP32_WB_ROOT', rootDir);
    addpath(fullfile(rootDir, 'core'));

    lvls = wb_log('set_level', 'all');
    paths = wb_paths();
    wb_log('normal', 'INIT', 'READY', sprintf('Root=%s | Log=%s', paths.root, upper(strjoin(lvls, ','))));
end
