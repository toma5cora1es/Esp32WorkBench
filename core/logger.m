function output = logger(action, varargin)
%LOGGER Plain-text 3-level logger ('normal' | 'warning' | 'error') with 1000-line history.

    persistent logState
    if isempty(logState)
        logState = struct('Enabled', struct('normal', true, 'warning', true, 'error', true), 'History', strings(0, 1));
    end

    normalizedAction = lower(strtrim(char(action)));
    if strcmp(normalizedAction, 'warn')
        normalizedAction = 'warning';
    end

    switch normalizedAction
        case 'set_level'
            logState.Enabled = parse_levels(varargin{:});
            output = enabled_level_names(logState.Enabled);
            return;
        case 'get_level'
            output = enabled_level_names(logState.Enabled);
            return;
        case 'history'
            fprintf(1, '\n=== LOG HISTORY (%d) ===\n', numel(logState.History));
            for k = 1:numel(logState.History)
                fprintf(1, '  %s\n', logState.History(k));
            end
            output = logState.History;
            return;
    end

    if ~isfield(logState.Enabled, normalizedAction)
        error('Workbench:InvalidLogLevel', 'Log level must be normal, warning, or error (got "%s").', normalizedAction);
    end

    timestamp = char(datetime('now', 'Format', 'HH:mm:ss.SSS'));
    displayLevel = upper(normalizedAction);
    if strcmp(normalizedAction, 'warning')
        displayLevel = 'WARN';
    end
    line = sprintf('[%s] [%-6s] [%-8s] %-14s | %s', timestamp, displayLevel, upper(char(varargin{1})), char(varargin{2}), char(varargin{3}));
    logState.History(end + 1) = string(line);
    if numel(logState.History) > 1000
        logState.History = logState.History(end - 999:end);
    end

    if ~logState.Enabled.(normalizedAction)
        output = false;
        return;
    end
    if strcmp(normalizedAction, 'error')
        fprintf(2, '  %s\n', line);
    else
        fprintf(1, '  %s\n', line);
    end
    output = true;
end

function enabled = parse_levels(varargin)
    tokens = lower(strtrim(regexp(strjoin(string(varargin), ' '), '[\s,;]+', 'split')));
    tokens(strlength(tokens) == 0) = [];
    if isempty(tokens)
        error('Workbench:InvalidLogLevel', 'Specify all, off, normal, warning, or error.');
    end
    if isscalar(tokens) && tokens == "all"
        enabled = struct('normal', true, 'warning', true, 'error', true);
    elseif isscalar(tokens) && any(tokens == ["off", "none"])
        enabled = struct('normal', false, 'warning', false, 'error', false);
    else
        tokens(tokens == "warn") = "warning";
        enabled = struct('normal', ismember("normal", tokens), 'warning', ismember("warning", tokens), 'error', ismember("error", tokens));
        if any(~ismember(tokens, ["normal", "warning", "error"]))
            error('Workbench:InvalidLogLevel', 'Unknown log level in: %s', strjoin(tokens, ', '));
        end
    end
end

function list = enabled_level_names(enabled)
    names = ["normal", "warning", "error"];
    list = names([enabled.normal, enabled.warning, enabled.error]);
end
