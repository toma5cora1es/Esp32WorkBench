function varargout = esp32_cli(cmd, varargin)
%ESP32_CLI Thin generic CLI dispatcher over wb_serial, wb_reg, wb_sfr, wb_build, and wb_log.

    if nargin == 0 || strcmpi(strtrim(char(cmd)), 'help')
        print_help();
        return;
    end

    port = '';
    act = lower(strtrim(char(cmd)));
    args = varargin;
    if strcmp(act, 'on')
        port = upper(strtrim(char(args{1})));
        act  = lower(strtrim(char(args{2})));
        args = args(3:end);
    end

    switch act
        case 'log'
            if isempty(args), out = wb_log('get_level');
            elseif strcmpi(char(args{1}), 'history'), out = wb_log('history');
            else, out = wb_log('set_level', args{:});
            end
        case 'scan'
            out = wb_serial('scan');
        case 'connect'
            out = wb_serial('connect', args{:});
        case 'disconnect'
            if ~isempty(port), out = wb_serial('disconnect', port);
            else, out = wb_serial('disconnect', args{:});
            end
        case 'status'
            if isempty(port) && ~isempty(args), port = upper(strtrim(char(args{1}))); end
            out = query_status(port);
        case {'compile', 'flash', 'update'}
            out = wb_build(act, args{:});
        case 'sfr'
            if isempty(args), out = wb_sfr('query', '');
            elseif strcmpi(char(args{1}), 'compile'), out = wb_sfr('compile');
            else, out = wb_sfr('query', args{1});
            end
        case 'read'
            [v, t] = wb_reg('read', port, args{1}, arg_or(args, 2, []), nargout == 0);
            if nargout > 0, varargout{1} = v; end
            if nargout > 1, varargout{2} = t; end
            return;
        case 'write'
            out = wb_reg('write', port, args{1}, args{2});
        case 'dump'
            out = wb_reg('dump', port, args{1}, args{2}, nargout == 0);
        case 'bits'
            out = wb_reg('bits', port, args{:});
        case 'cmd'
            if isempty(port), out = wb_serial('cmd', args{1});
            else, out = wb_serial('cmd', port, args{1});
            end
        otherwise
            error('ESP32:UnknownCmd', 'Unknown command "%s". Run esp32_cli help.', act);
    end

    if nargout > 0, varargout{1} = out; end
end

function v = arg_or(c, idx, def)
    if numel(c) >= idx, v = c{idx}; else, v = def; end
end

function st = query_status(port)
    if ~isempty(port)
        st = wb_serial('state', port);
        if st.Connected
            [st.ChipStatus, st.LastLatencyMs] = wb_serial('cmd', port, 'STATUS');
            wb_log('normal', 'CLI', 'STATUS', sprintf('%s | %.1f ms | %s', port, st.LastLatencyMs, st.ChipStatus));
        end
        return;
    end
    st = wb_serial('state');
    for k = 1:numel(st.OpenPorts)
        p = st.OpenPorts{k};
        [resp, rtt] = wb_serial('cmd', p, 'STATUS');
        wb_log('normal', 'CLI', 'STATUS', sprintf('%s | %.1f ms | %s', p, rtt, resp));
    end
end

function print_help()
    fprintf(1, [ ...
        '\n=== ESP32 GENERIC WORKBENCH CLI ===\n' ...
        '  esp32_cli scan | connect(port,[baud]) | disconnect([port|''all'']) | status([port])\n' ...
        '  esp32_cli compile(sketchPath, [''partitions'', scheme])\n' ...
        '  esp32_cli flash(sketchPath, port, [''partitions'', scheme])\n' ...
        '  esp32_cli update\n' ...
        '  esp32_cli sfr [query | ''compile'']\n' ...
        '  esp32_cli read(reg,[n]) | write(reg,val) | dump(reg,n) | bits(reg,field,[val]) | cmd(str)\n' ...
        '  esp32_cli(''on'', port, subcmd, ...) | esp32_cli log [''all''|''off''|''warn''|''history'']\n\n']);
end
