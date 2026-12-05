function summaryOut = room_mapper(endpoint)
%ROOM_MAPPER Isolated 2D Room Mapper UI for Green-AGV ('COM8' Master Bridge or 'wifi'/IP).

    addpath(fileparts(mfilename('fullpath')));
    prev = findall(0, 'Type', 'figure', 'Tag', 'ROOM_MAPPER');
    if ~isempty(prev), close(prev); drawnow; end

    BOUNDS_M    = [-0.5, 2.0, -0.5, 2.0];
    RES_M       = 0.05;
    US_OFFSET_M = 0.095;
    US_MIN_MM   = 40;
    US_MAX_MM   = 2500;
    MAX_AGE_MS  = 400;
    MAX_OMEGA   = 55.0;

    bus    = vehicle_bus('open', endpoint);
    regMap = bus.reg;
    xVec   = BOUNDS_M(1):RES_M:BOUNDS_M(2);
    yVec   = BOUNDS_M(3):RES_M:BOUNDS_M(4);
    logOdds = zeros(numel(yVec), numel(xVec));

    st = struct('Running', true, 'Mode', 1, 'Aux', 0, 'Speed', 45, ...
        'CmdL', 0, 'CmdR', 0, 'Magic', 1, 'KeyDriving', false, 'Keys', struct(), ...
        'PrevTheta', 0.0, 'PrevTickT', tic, 'RunT0', tic, 'PoseTrail', zeros(0, 2), ...
        'Hits', zeros(0, 2), 'LogRows', zeros(0, 15), 'ObstCnt', 0, 'WdCnt', 0, ...
        'PrevFsm', 1, 'ErrCnt', 0, 'Saved', false);
    busy = false;

    bg = [0.08 0.10 0.14]; pnl = [0.06 0.08 0.11];
    fig = figure('Name', sprintf('Green-AGV 2D Mapper (%s)', bus.label), 'NumberTitle', 'off', ...
        'MenuBar', 'none', 'ToolBar', 'none', 'Color', bg, 'Position', [40 40 1320 750], ...
        'Tag', 'ROOM_MAPPER', 'WindowKeyPressFcn', @onKeyDown, 'WindowKeyReleaseFcn', @onKeyUp, 'CloseRequestFcn', @onClose);

    pMap = uipanel(fig, 'Title', 'Green-AGV 2D Room Mapper (150x150 cm Arena)', 'Units', 'normalized', ...
        'Position', [0.01 0.03 0.63 0.94], 'BackgroundColor', pnl, 'ForegroundColor', [0 0.95 1], 'FontWeight', 'bold');
    ax = axes('Parent', pMap, 'Units', 'normalized', 'Position', [0.08 0.09 0.88 0.86], ...
        'Color', [0.03 0.04 0.07], 'XColor', 'w', 'YColor', 'w');
    hold(ax, 'on'); axis(ax, 'equal'); xlim(ax, BOUNDS_M(1:2)); ylim(ax, BOUNDS_M(3:4)); grid(ax, 'on');
    xlabel(ax, 'X (m) — [WASD/Arrows=Drive | C=Scan | Space=IDLE/Clear | R=Reset | E=Save]', 'Color', 'w');
    ylabel(ax, 'Y (m)', 'Color', 'w');

    hGrid = imagesc(ax, xVec, yVec, 0.5 * ones(size(logOdds))); set(ax, 'YDir', 'normal');
    colormap(ax, [linspace(0.10,0.03,128)' linspace(0.24,0.04,128)' linspace(0.30,0.07,128)'; ...
                  linspace(0.03,0.98,128)' linspace(0.04,0.92,128)' linspace(0.07,0.55,128)']);
    caxis(ax, [0 1]);

    plot(ax, [0 1.5 1.5 0 0], [0 0 1.5 1.5 0], ':', 'Color', [0.45 0.65 0.85], 'LineWidth', 1.2);
    plot(ax, 0, 0, '+', 'Color', [0.2 1 0.4], 'MarkerSize', 10, 'LineWidth', 1.6);
    hTrail = plot(ax, NaN, NaN, '-', 'Color', [0.15 0.72 1.0], 'LineWidth', 2.0);
    hHits  = scatter(ax, NaN, NaN, 26, [1 0.25 0.25], 'filled');
    hRay   = plot(ax, NaN, NaN, '--', 'Color', [1 0.85 0.2], 'LineWidth', 1.5);
    hBot   = plot(ax, 0, 0, 'o', 'MarkerSize', 9, 'MarkerFaceColor', [0 0.95 0.5], 'MarkerEdgeColor', 'w');
    hHead  = plot(ax, [0 0.14], [0 0], '-', 'Color', [0 1 0.5], 'LineWidth', 2.4);

    pCtrl = uipanel(fig, 'Title', 'FSM, Telemetry & Export', 'Units', 'normalized', ...
        'Position', [0.65 0.03 0.34 0.94], 'BackgroundColor', pnl, 'ForegroundColor', [0 0.95 0.55], 'FontWeight', 'bold');

    lblLink   = txt(pCtrl, [0.04 0.92  0.92 0.045], 'Link: --', [1 0.9 0.3], 'bold');
    lblState  = txt(pCtrl, [0.04 0.865 0.92 0.045], 'FSM [1]: IDLE_SAFE', [0.65 0.85 1], 'bold');
    lblPose   = txt(pCtrl, [0.04 0.81  0.92 0.045], 'Pose: (0, 0 cm, 0 deg)', [1 1 1], 'bold');
    lblSensor = txt(pCtrl, [0.04 0.755 0.92 0.045], 'US: -- mm | Enc: 0/0', [0.5 0.95 0.6], 'normal');
    lblStats  = txt(pCtrl, [0.04 0.70  0.92 0.045], 'Hits: 0 | Obst: 0 | WD: 0', [0.75 0.85 1], 'normal');

    lblSpd = txt(pCtrl, [0.04 0.64 0.38 0.04], sprintf('Speed: %d%%', st.Speed), [1 0.9 0.3], 'bold');
    uicontrol(pCtrl, 'Style', 'slider', 'Units', 'normalized', 'Position', [0.44 0.645 0.52 0.032], ...
        'Min', 15, 'Max', 100, 'Value', st.Speed, 'Callback', @(s,~) setSpd(round(get(s, 'Value'))));

    btn(pCtrl, [0.04 0.555 0.29 0.06], 'Front White', [0.22 0.26 0.32], @() togAux(1));
    btn(pCtrl, [0.35 0.555 0.29 0.06], 'Rear Red',    [0.45 0.16 0.18], @() togAux(2));
    btn(pCtrl, [0.66 0.555 0.30 0.06], 'Buzzer Test', [0.42 0.34 0.14], @() togAux(4));

    btn(pCtrl, [0.35 0.465 0.30 0.075], 'FWD (W)',   [0.16 0.55 0.35], @() drv(1, 1));
    btn(pCtrl, [0.04 0.38  0.29 0.075], 'LEFT (A)',  [0.20 0.40 0.75], @() drv(-1, 1));
    btn(pCtrl, [0.35 0.38  0.30 0.075], 'STOP',      [0.30 0.30 0.35], @() drv(0, 0));
    btn(pCtrl, [0.67 0.38  0.29 0.075], 'RIGHT (D)', [0.20 0.40 0.75], @() drv(1, -1));
    btn(pCtrl, [0.35 0.295 0.30 0.075], 'REV (S)',   [0.60 0.30 0.20], @() drv(-1, -1));

    btn(pCtrl, [0.04 0.22 0.44 0.06], 'ARM MANUAL (M)', [0.14 0.52 0.42], @() setMode(2));
    btn(pCtrl, [0.52 0.22 0.44 0.06], 'RADAR SCAN (C)', [0.18 0.45 0.65], @() togScan());

    txt(pCtrl, [0.04 0.165 0.32 0.035], 'GT (cm,cm,deg):', [0.85 0.9 1], 'normal');
    edGtX  = editBox(pCtrl, [0.37 0.165 0.18 0.038], '0');
    edGtY  = editBox(pCtrl, [0.57 0.165 0.18 0.038], '0');
    edGtTh = editBox(pCtrl, [0.77 0.165 0.19 0.038], '0');

    btn(pCtrl, [0.04 0.095 0.44 0.055], 'RESET MAP (R)',     [0.25 0.30 0.38], @() resetRun());
    btn(pCtrl, [0.52 0.095 0.44 0.055], 'SAVE & REPORT (E)', [0.22 0.48 0.28], @() exportRun(true));
    btn(pCtrl, [0.04 0.02  0.92 0.065], 'IDLE_SAFE / CLEAR FAULT (SPACE)', [0.80 0.12 0.16], @() setMode(1));

    drawnow;
    logger('normal', 'MAPPER', 'START', sprintf('%s ready in IDLE_SAFE', bus.label));
    logger('set_level', 'warning', 'error');
    bus.write(regMap.command, vehicle_bus('pack', 15, 1, 0, 0, 0));
    st.RunT0 = tic;

    timerHandle = timer('ExecutionMode', 'fixedSpacing', 'Period', 0.06, 'BusyMode', 'drop', 'TimerFcn', @(~,~) onTick());
    start(timerHandle);

    if nargout > 0
        waitfor(fig);
        summaryOut = run_report('compute', st.LogRows, st.PoseTrail, st.Hits, xVec, yVec, logOdds, [0 0 0], st.ObstCnt, st.WdCnt);
    end

    function onTick()
        if busy || ~st.Running || ~ishandle(fig), return; end
        busy = true;
        try
            updKeys();
            if st.Magic ~= 15, st.Magic = 3 - st.Magic; end
            w0 = vehicle_bus('pack', st.Magic, st.Mode, st.Aux, st.CmdL, st.CmdR);
            if st.Magic == 15, st.Magic = 1; end

            t0 = tic;
            bus.write(regMap.command, w0);
            fw = bus.dump(regMap.telemetry, regMap.frameWords);
            d = vehicle_bus('decode', fw(1:4));
            rttUs = double(fw(5));
            ageMs = double(fw(6));
            loopMs = toc(t0) * 1000.0;

            dt = max(toc(st.PrevTickT), 0.02); st.PrevTickT = tic;
            omega = abs(rad2deg(atan2(sin(d.theta_rad - st.PrevTheta), cos(d.theta_rad - st.PrevTheta)))) / dt;
            st.PrevTheta = d.theta_rad;

            if d.fsm == 4 && st.PrevFsm ~= 4
                st.ObstCnt = st.ObstCnt + 1;
                logger('warning', 'MAPPER', 'OBSTACLE_STOP', sprintf('d=%d mm -> PWM=0 + Buzzer', d.us_mm));
            elseif d.fsm == 5 && st.PrevFsm ~= 5
                st.WdCnt = st.WdCnt + 1;
                logger('error', 'MAPPER', 'WATCHDOG_FAULT', sprintf('Age=%d ms -> PWM=0', ageMs));
            end
            st.PrevFsm = d.fsm;

            xM = d.x_mm / 1000.0; yM = d.y_mm / 1000.0; th = d.theta_rad;
            sX = xM + US_OFFSET_M * cos(th);
            sY = yM + US_OFFSET_M * sin(th);
            uM = min(d.us_mm, US_MAX_MM) / 1000.0;
            eX = sX + uM * cos(th); eY = sY + uM * sin(th);

            if ageMs <= MAX_AGE_MS && omega <= MAX_OMEGA
                [r0, c0] = w2g(sX, sY, xVec(1), yVec(1), RES_M, numel(xVec), numel(yVec));
                [r1, c1] = w2g(eX, eY, xVec(1), yVec(1), RES_M, numel(xVec), numel(yVec));
                nP = max(abs(r1 - r0), abs(c1 - c0)) + 1;
                rr = round(linspace(r0, r1, nP)); cc = round(linspace(c0, c1, nP));
                for k = 1:(nP - 1)
                    logOdds(rr(k), cc(k)) = max(-4.0, logOdds(rr(k), cc(k)) - 0.25);
                end
                if d.us_mm >= US_MIN_MM && d.us_mm <= US_MAX_MM
                    logOdds(r1, c1) = min(4.0, logOdds(r1, c1) + 0.75);
                    st.Hits(end + 1, :) = [eX, eY];
                end
            end

            st.PoseTrail(end + 1, :) = [xM, yM];
            st.LogRows(end + 1, :) = [toc(st.RunT0), xM * 100, yM * 100, rad2deg(th), d.encL, d.encR, ...
                d.us_mm, d.fsm, st.CmdL, st.CmdR, d.vel_mms, loopMs, rttUs / 1000.0, ageMs, d.buzzerOn];

            set(hGrid, 'CData', 1.0 - (1.0 ./ (1.0 + exp(logOdds))));
            set(hTrail, 'XData', st.PoseTrail(:, 1), 'YData', st.PoseTrail(:, 2));
            set(hBot, 'XData', xM, 'YData', yM);
            set(hHead, 'XData', [xM, xM + 0.14 * cos(th)], 'YData', [yM, yM + 0.14 * sin(th)]);
            set(hRay, 'XData', [sX, eX], 'YData', [sY, eY]);
            if ~isempty(st.Hits), set(hHits, 'XData', st.Hits(:, 1), 'YData', st.Hits(:, 2)); end

            [fName, fCol] = vehicle_bus('fsm_info', d.fsm);
            set(lblLink, 'String', sprintf('Loop: %.1f ms (Air %.1f ms) | Age: %d ms', loopMs, rttUs / 1000.0, ageMs));
            set(lblState, 'String', sprintf('FSM [%d]: %s | Cmd=(%d%%, %d%%)', d.fsm, fName, st.CmdL, st.CmdR), 'ForegroundColor', fCol);
            set(lblPose, 'String', sprintf('Pose: (%.1f, %.1f cm, %.1f deg) | %d mm/s', xM * 100, yM * 100, rad2deg(th), d.vel_mms));
            set(lblSensor, 'String', sprintf('US: %d mm | Enc: %d/%d | T1/T2: %d/%d | BUZ: %d', d.us_mm, d.encL, d.encR, d.t1, d.t2, d.buzzerOn));
            set(lblStats, 'String', sprintf('Hits: %d | ObstStop: %d | WD: %d', size(st.Hits, 1), st.ObstCnt, st.WdCnt));
            st.ErrCnt = 0;
            drawnow limitrate;
        catch ME
            st.ErrCnt = st.ErrCnt + 1;
            logger('warning', 'MAPPER', 'TICK_ERR', ME.message);
            if st.ErrCnt >= 5, st.Running = false; stop(timerHandle); end
        end
        busy = false;
    end

    function setSpd(v), st.Speed = v; set(lblSpd, 'String', sprintf('Speed: %d%%', v)); end
    function drv(l, r), st.KeyDriving = false; st.Mode = 2; st.CmdL = round(l * st.Speed); st.CmdR = round(r * st.Speed); end
    function togScan(), if st.Mode == 3, setMode(1); else, setMode(3); end; end
    function setMode(m), st.KeyDriving = false; st.Mode = m; if m ~= 2, st.CmdL = 0; st.CmdR = 0; end; end
    function togAux(b), st.Aux = bitxor(st.Aux, b); end

    function onKeyDown(~, e)
        k = lower(char(e.Key));
        if strcmp(k, 'space'), setMode(1); return;
        elseif strcmp(k, 'm'), setMode(2); return;
        elseif strcmp(k, 'c'), togScan(); return;
        elseif strcmp(k, 'r'), resetRun(); return;
        elseif strcmp(k, 'e'), exportRun(true); return;
        end
        if ismember(k, {'w','a','s','d','uparrow','downarrow','leftarrow','rightarrow'}) && st.Mode == 1
            st.Mode = 2;
        end
        st.Keys.(matlab.lang.makeValidName(['k_' k])) = true;
    end
    function onKeyUp(~, e), st.Keys.(matlab.lang.makeValidName(['k_' lower(char(e.Key))])) = false; end

    function updKeys()
        if st.Mode ~= 2, return; end
        vy = double(kOn('w') || kOn('uparrow')) - double(kOn('s') || kOn('downarrow'));
        vx = double(kOn('d') || kOn('rightarrow')) - double(kOn('a') || kOn('leftarrow'));
        if vy ~= 0 || vx ~= 0
            st.KeyDriving = true;
            st.CmdL = max(-100, min(100, round((vy + 0.75 * vx) * st.Speed)));
            st.CmdR = max(-100, min(100, round((vy - 0.75 * vx) * st.Speed)));
        elseif st.KeyDriving
            st.KeyDriving = false; st.CmdL = 0; st.CmdR = 0;
        end
    end
    function ok = kOn(k), fn = matlab.lang.makeValidName(['k_' k]); ok = isfield(st.Keys, fn) && st.Keys.(fn); end

    function resetRun()
        st.Magic = 15; setMode(1); logOdds(:) = 0;
        st.PoseTrail = zeros(0, 2); st.Hits = zeros(0, 2); st.LogRows = zeros(0, 15);
        st.ObstCnt = 0; st.WdCnt = 0; st.RunT0 = tic; st.Saved = false;
        set(hHits, 'XData', NaN, 'YData', NaN); set(hTrail, 'XData', NaN, 'YData', NaN);
    end

    function exportRun(showFig)
        if isempty(st.LogRows), return; end
        setMode(1);
        try bus.write(regMap.command, vehicle_bus('pack', 1, 1, st.Aux, 0, 0)); catch, end
        gt = [str2double(get(edGtX, 'String')), str2double(get(edGtY, 'String')), str2double(get(edGtTh, 'String'))];
        if any(isnan(gt)), gt = [0 0 0]; end
        s = run_report('compute', st.LogRows, st.PoseTrail, st.Hits, xVec, yVec, logOdds, gt, st.ObstCnt, st.WdCnt);
        run_report('save', s, showFig);
        st.Saved = true;
    end

    function onClose(~, ~)
        st.Running = false;
        if isvalid(timerHandle), stop(timerHandle); delete(timerHandle); end
        logger('set_level', 'all');
        if ~isempty(st.LogRows) && ~st.Saved
            try exportRun(false); catch, end
        end
        bus.close();
        delete(fig);
    end
end

function [r, c] = w2g(x, y, x0, y0, res, nx, ny)
    c = min(max(round((x - x0) / res) + 1, 1), nx);
    r = min(max(round((y - y0) / res) + 1, 1), ny);
end

function h = txt(p, pos, s, fg, fw)
    h = uicontrol(p, 'Style', 'text', 'Units', 'normalized', 'Position', pos, 'String', s, ...
        'BackgroundColor', [0.06 0.08 0.11], 'ForegroundColor', fg, 'FontWeight', fw, 'HorizontalAlignment', 'left', 'FontSize', 10);
end

function btn(p, pos, s, bg, cb)
    uicontrol(p, 'Style', 'pushbutton', 'Units', 'normalized', 'Position', pos, 'String', s, ...
        'BackgroundColor', bg, 'ForegroundColor', 'w', 'FontWeight', 'bold', 'Callback', @(~,~) cb());
end

function h = editBox(p, pos, s)
    h = uicontrol(p, 'Style', 'edit', 'Units', 'normalized', 'Position', pos, 'String', s, ...
        'BackgroundColor', [0.14 0.17 0.22], 'ForegroundColor', 'w');
end
