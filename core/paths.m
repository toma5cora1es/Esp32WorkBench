function output = paths(kind, argument)
%PATHS Workspace directory map and relative or sketch path helpers.

    rootDirectory = getenv('WORKBENCH_ROOT');
    if isempty(rootDirectory) || ~isfolder(rootDirectory)
        rootDirectory = fileparts(fileparts(mfilename('fullpath')));
    end

    cfg = configuration();
    map = struct( ...
        'root',             rootDirectory, ...
        'core',             fullfile(rootDirectory, 'core'), ...
        'firmware',         fullfile(rootDirectory, 'firmware'), ...
        'libraries',        fullfile(rootDirectory, 'firmware', 'libraries'), ...
        'templates',        fullfile(rootDirectory, 'firmware', 'templates'), ...
        'databases',        fullfile(rootDirectory, 'databases'), ...
        'build',            fullfile(rootDirectory, 'build'), ...
        'registerDatabase', fullfile(rootDirectory, 'databases', cfg.registerDatabaseFile));

    if nargin == 0 || isempty(kind)
        output = map;
        return;
    end

    switch lower(strtrim(char(kind)))
        case 'register_database'
            if nargin >= 2 && ~isempty(argument)
                targetCfg = configuration(argument);
                output = fullfile(map.databases, targetCfg.registerDatabaseFile);
            else
                output = map.registerDatabase;
            end
        case 'resolve'
            sanitized = strrep(strrep(strtrim(char(argument)), '/', filesep), '\', filesep);
            if isfile(sanitized) || isfolder(sanitized)
                output = sanitized;
            else
                output = fullfile(map.root, sanitized);
            end
        case 'sketch'
            candidate = paths('resolve', argument);
            if isfolder(candidate)
                [~, baseName] = fileparts(candidate);
                candidate = fullfile(candidate, [baseName '.ino']);
            end
            if ~isfile(candidate)
                error('Workbench:SketchNotFound', 'Sketch not found: %s', char(argument));
            end
            output = candidate;
        case 'relative'
            relativePath = strrep(char(argument), '\', '/');
            prefix = [strrep(map.root, '\', '/') '/'];
            if startsWith(relativePath, prefix, 'IgnoreCase', ispc)
                relativePath = extractAfter(relativePath, strlength(prefix));
            end
            output = relativePath;
        otherwise
            output = map.(char(kind));
    end
end
