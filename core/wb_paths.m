function out = wb_paths(kind, arg)
%WB_PATHS Workspace directory map and relative/sketch path helpers.

    rootDir = getenv('ESP32_WB_ROOT');
    if isempty(rootDir) || ~isfolder(rootDir)
        rootDir = fileparts(fileparts(mfilename('fullpath')));
    end

    p = struct( ...
        'root',      rootDir, ...
        'core',      fullfile(rootDir, 'core'), ...
        'firmware',  fullfile(rootDir, 'firmware'), ...
        'lib',       fullfile(rootDir, 'firmware', 'lib'), ...
        'templates', fullfile(rootDir, 'firmware', 'templates'), ...
        'databases', fullfile(rootDir, 'databases'), ...
        'build',     fullfile(rootDir, 'build'), ...
        'sfrDb',     fullfile(rootDir, 'databases', 'esp32_sfr.json'));

    if nargin == 0 || isempty(kind)
        out = p;
        return;
    end

    switch lower(strtrim(char(kind)))
        case 'resolve'
            s = strrep(strrep(strtrim(char(arg)), '/', filesep), '\', filesep);
            if isfile(s) || isfolder(s), out = s; else, out = fullfile(p.root, s); end
        case 'sketch'
            cand = wb_paths('resolve', arg);
            if isfolder(cand)
                [~, base] = fileparts(cand);
                cand = fullfile(cand, [base '.ino']);
            end
            if ~isfile(cand)
                error('WB:SketchNotFound', 'Sketch not found: %s', char(arg));
            end
            out = cand;
        case 'rel'
            rel = strrep(char(arg), '\', '/');
            pre = [strrep(p.root, '\', '/') '/'];
            if startsWith(rel, pre, 'IgnoreCase', true)
                rel = extractAfter(rel, strlength(pre));
            end
            out = rel;
        otherwise
            out = p.(char(kind));
    end
end
