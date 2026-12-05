function varargout = command_line(cmd, varargin)
%COMMAND_LINE Thin generic CLI dispatcher over serial_link, registers, register_map, builder, and logger.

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
            if isempty(args), out = logger('get_level');
            elseif strcmpi(char(args{1}), 'history'), out = logger('history');
            else, out = logger('set_level', args{:});
            end
        case 'scan'
            out = serial_link('scan');
        case 'connect'
            out = serial_link('connect', args{:});
        case 'disconnect'
            if ~isempty(port), out = serial_link('disconnect', port);
            else, out = serial_link('disconnect', args{:});
            end
        case 'status'
            if isempty(port) && ~isempty(args), port = upper(strtrim(char(args{1}))); end
            out = query_status(port);
        case {'compile', 'flash', 'update'}
            out = builder(act, args{:});
        case {'registers', 'register_map'}
            if isempty(args), out = register_map('query', '');
            elseif strcmpi(char(args{1}), 'compile'), out = register_map('compile');
            else, out = register_map('query', args{1});
            end
        case 'read'
            [v, t] = registers('read', port, args{1}, arg_or(args, 2, []), nargout == 0);
            if nargout > 0, varargout{1} = v; end
            if nargout > 1, varargout{2} = t; end
            return;
        case 'write'
            out = registers('write', port, args{1}, args{2});
        case 'dump'
            out = registers('dump', port, args{1}, args{2}, nargout == 0);
        case 'bits'
            out = registers('bits', port, args{:});
        case 'command'
            if isempty(port), out = serial_link('command', args{1});
            else, out = serial_link('command', port, args{1});
            end
        otherwise
            error('ESP32:UnknownCmd', 'Unknown command "%s". Run command_line help.', act);
    end

    if nargout > 0, varargout{1} = out; end
end

function v = arg_or(c, idx, def)
    if numel(c) >= idx, v = c{idx}; else, v = def; end
end

function st = query_status(port)
    if ~isempty(port)
        st = serial_link('state', port);
        if st.Connected
            [st.ChipStatus, st.LastLatencyMs] = serial_link('command', port, 'STATUS');
            logger('normal', 'CLI', 'STATUS', sprintf('%s | %.1f ms | %s', port, st.LastLatencyMs, st.ChipStatus));
        end
        return;
    end
    st = serial_link('state');
    for k = 1:numel(st.OpenPorts)
        p = st.OpenPorts{k};
        [resp, rtt] = serial_link('command', p, 'STATUS');
        logger('normal', 'CLI', 'STATUS', sprintf('%s | %.1f ms | %s', p, rtt, resp));
    end
end

function print_help()
    fprintf(1, [ ...
        '\n=== ESP32 GENERIC WORKBENCH COMMAND LINE ===\n' ...
        '  command_line scan | connect(port,[baud]) | disconnect([port|''all'']) | status([port])\n' ...
        '  command_line compile(sketchPath, [''partitions'', scheme])\n' ...
        '  command_line flash(sketchPath, port, [''partitions'', scheme])\n' ...
        '  command_line update\n' ...
        '  command_line registers [query | ''compile'']\n' ...
        '  command_line read(reg,[n]) | write(reg,val) | dump(reg,n) | bits(reg,field,[val]) | command(str)\n' ...
        '  command_line(''on'', port, subcmd, ...) | command_line log [''all''|''off''|''warning''|''history'']\n\n']);
end
