function out = wb_log(action, varargin)
%WB_LOG Plain-text 3-level logger ('normal' | 'warn' | 'error') with 1000-line history.

    persistent st
    if isempty(st)
        st = struct('Enabled', struct('normal', true, 'warn', true, 'error', true), 'History', strings(0, 1));
    end

    act = lower(strtrim(char(action)));
    switch act
        case 'set_level'
            st.Enabled = parse_levels(varargin{:});
            out = enabled_names(st.Enabled);
            return;
        case 'get_level'
            out = enabled_names(st.Enabled);
            return;
        case 'history'
            fprintf(1, '\n=== LOG HISTORY (%d) ===\n', numel(st.History));
            for k = 1:numel(st.History), fprintf(1, '  %s\n', st.History(k)); end
            out = st.History;
            return;
    end

    if ~isfield(st.Enabled, act)
        error('WB:InvalidLogLevel', 'Log level must be normal, warn, or error (got "%s").', act);
    end

    ts = char(datetime('now', 'Format', 'HH:mm:ss.SSS'));
    line = sprintf('[%s] [%-6s] [%-8s] %-14s | %s', ts, upper(act), upper(char(varargin{1})), char(varargin{2}), char(varargin{3}));
    st.History(end + 1) = string(line);
    if numel(st.History) > 1000, st.History = st.History(end - 999:end); end

    if ~st.Enabled.(act), out = false; return; end
    if strcmp(act, 'error'), fprintf(2, '  %s\n', line); else, fprintf(1, '  %s\n', line); end
    out = true;
end

function en = parse_levels(varargin)
    toks = lower(strtrim(regexp(strjoin(string(varargin), ' '), '[\s,;]+', 'split')));
    toks(strlength(toks) == 0) = [];
    if isempty(toks), error('WB:InvalidLogLevel', 'Specify all, off, normal, warn, or error.'); end
    if isscalar(toks) && toks == "all"
        en = struct('normal', true, 'warn', true, 'error', true);
    elseif isscalar(toks) && any(toks == ["off", "none"])
        en = struct('normal', false, 'warn', false, 'error', false);
    else
        en = struct('normal', ismember("normal", toks), 'warn', ismember("warn", toks), 'error', ismember("error", toks));
        if any(~ismember(toks, ["normal", "warn", "error"]))
            error('WB:InvalidLogLevel', 'Unknown log level in: %s', strjoin(toks, ', '));
        end
    end
end

function list = enabled_names(en)
    names = ["normal", "warn", "error"];
    list = names([en.normal, en.warn, en.error]);
end
