function wsPaths = initialize_workbench()
%INITIALIZE_WORKBENCH Initialize standalone generic workbench core across all supported boards.

    rootDirectory = fileparts(mfilename('fullpath'));
    setenv('WORKBENCH_ROOT', rootDirectory);
    addpath(fullfile(rootDirectory, 'core'));

    enabledLevels = logger('set_level', 'all');
    wsPaths = paths();
    cfg = configuration();
    logger('normal', 'INIT', 'READY', sprintf('Root=%s | Board=%s | Log=%s', ...
        wsPaths.root, cfg.target, upper(strjoin(enabledLevels, ','))));
end
