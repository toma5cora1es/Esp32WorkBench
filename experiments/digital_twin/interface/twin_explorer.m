function twin_explorer(devicePort, simulatorPort, mapName, revealTruth)
%TWIN_EXPLORER Self-contained Hardware-in-the-Loop Digital Twin UI.

    addpath(fileparts(mfilename('fullpath')));
    if nargin < 3 || isempty(mapName), mapName = 'workshop'; end
    if nargin < 4, revealTruth = false; end

    prev = findall(0, 'Type', 'figure', 'Tag', 'TWIN_EXPLORER');
    if ~isempty(prev), close(prev); drawnow; end

    CMD_ADDR    = 0x50001800u32;
    TELEM_ADDR  = 0x50001804u32;
    US_OFFSET_M = 0.095;

    world    = twin_maps(mapName);
    nCells   = round((2 * world.halfM) / world.resM);
    logOdds  = zeros(nCells, nCells);
    axCoords = linspace(-world.halfM, world.halfM, nCells);

    devicePort    = configuration('normalize_port', devicePort);
    simulatorPort = configuration('normalize_port', simulatorPort);

    serial_link('connect', devicePort, 115200);
    serial_link('connect', simulatorPort, 115200);
    logger('set_level', 'warning', 'error');
    registers('write', devicePort, CMD_ADDR, pack_dut(15, 1, 0, 0, 0));

    st = struct('Running', true, 'Mode', 1, 'Aux', 0, 'Speed', 65, 'CmdL', 0, 'CmdR', 0, 'Magic', 1, ...
        'Reveal', logical(revealTruth), 'KeyDriving', false, 'Keys', struct(), ...
        'Trail', zeros(0, 2), 'Hits', zeros(0, 2), 'ErrCnt', 0);
    busy = false;

    pnl = [0.06 0.08 0.11];
    fig = figure('Name', sprintf('Green-AGV Twin (%s <-> %s | %s)', devicePort, simulatorPort, world.name), ...
        'NumberTitle', 'off', 'MenuBar', 'none', 'ToolBar', 'none', 'Color', [0.08 0.10 0.14], ...
        'Position', [40 40 1280 720], 'Tag', 'TWIN_EXPLORER', ...
        'WindowKeyPressFcn', @onKeyDown, 'WindowKeyReleaseFcn', @onKeyUp, 'CloseRequestFcn', @onClose);

    pMap = uipanel(fig, 'Title', world.name, 'Units', 'normalized', 'Position', [0.01 0.03 0.63 0.94], ...
        'BackgroundColor', pnl, 'ForegroundColor', [0 0.95 1], 'FontWeight', 'bold');
    ax = axes('Parent', pMap, 'Units', 'normalized', 'Position', [0.08 0.09 0.88 0.86], ...
        'Color', [0.03 0.04 0.07], 'XColor', 'w', 'YColor', 'w');
    hold(ax, 'on'); axis(ax, 'equal'); xlim(ax, [-world.halfM world.halfM]); ylim(ax, [-world.halfM world.halfM]); grid(ax, 'on');

    hGrid = imagesc(ax, axCoords, axCoords, 0.5 * ones(nCells)); set(ax, 'YDir', 'normal');
    colormap(ax, [linspace(0.10,0.03,128)' linspace(0.24,0.04,128)' linspace(0.30,0.07,128)'; ...
                  linspace(0.03,0.98,128)' linspace(0.04,0.92,128)' linspace(0.07,0.55,128)']);
    caxis(ax, [0 1]);

    vis = 'off'; if st.Reveal, vis = 'on'; end
    hTruth = hggroup('Parent', ax, 'Visible', vis);
    thTrk = linspace(0, 2 * pi, 120);
    plot(hTruth, world.rx * cos(thTrk), world.ry * sin(thTrk), ':', 'Color', [0.2 0.85 0.45], 'LineWidth', 1.4);
    for w = 1:size(world.segments, 1)
        plot(hTruth, world.segments(w, [1 3]), world.segments(w, [2 4]), '--', 'Color', [0 0.85 1], 'LineWidth', 1.4);
    end

    hTrail = plot(ax, NaN, NaN, '-', 'Color', [0.15 0.72 1.0], 'LineWidth', 2.0);
    hHits  = scatter(ax, NaN, NaN, 26, [1 0.22 0.25], 'filled');
    hRay   = plot(ax, NaN, NaN, '--', 'Color', [1 0.85 0.2], 'LineWidth', 1.5);
    hBot   = plot(ax, 0, 0, 'o', 'MarkerSize', 9, 'MarkerFaceColor', [0 0.95 0.5], 'MarkerEdgeColor', 'w');
    hHead  = plot(ax, [0 0.16], [0 0], '-', 'Color', [0 1 0.5], 'LineWidth', 2.4);

    pCtrl = uipanel(fig, 'Title', 'Twin Controls [WASD | L=Line | G=Truth | R=Reset | Space=Stop]', ...
        'Units', 'normalized', 'Position', [0.65 0.03 0.34 0.94], 'BackgroundColor', pnl, 'ForegroundColor', [0 0.95 0.55], 'FontWeight', 'bold');
    lblPose   = uicontrol(pCtrl, 'Style', 'text', 'Units', 'normalized', 'Position', [0.05 0.86 0.9 0.06], 'String', 'Pose: (0,0)', 'BackgroundColor', pnl, 'ForegroundColor', 'w', 'HorizontalAlignment', 'left', 'FontSize', 10);
    lblSensor = uicontrol(pCtrl, 'Style', 'text', 'Units', 'normalized', 'Position', [0.05 0.78 0.9 0.06], 'String', 'US: --', 'BackgroundColor', pnl, 'ForegroundColor', [0.5 0.95 0.6], 'HorizontalAlignment', 'left', 'FontSize', 10);
    lblSim    = uicontrol(pCtrl, 'Style', 'text', 'Units', 'normalized', 'Position', [0.05 0.70 0.9 0.06], 'String', 'SIM PWM: --', 'BackgroundColor', pnl, 'ForegroundColor', [0.85 0.7 1], 'HorizontalAlignment', 'left', 'FontSize', 10);

    uicontrol(pCtrl, 'Style', 'pushbutton', 'Units', 'normalized', 'Position', [0.35 0.45 0.30 0.08], 'String', 'FWD (W)',   'BackgroundColor', [0.16 0.55 0.35], 'ForegroundColor', 'w', 'Callback', @(~,~) drv(1, 1));
    uicontrol(pCtrl, 'Style', 'pushbutton', 'Units', 'normalized', 'Position', [0.04 0.35 0.29 0.08], 'String', 'LEFT (A)',  'BackgroundColor', [0.2 0.4 0.75],   'ForegroundColor', 'w', 'Callback', @(~,~) drv(-1, 1));
    uicontrol(pCtrl, 'Style', 'pushbutton', 'Units', 'normalized', 'Position', [0.35 0.35 0.30 0.08], 'String', 'STOP',      'BackgroundColor', [0.3 0.3 0.35],   'ForegroundColor', 'w', 'Callback', @(~,~) drv(0, 0));
    uicontrol(pCtrl, 'Style', 'pushbutton', 'Units', 'normalized', 'Position', [0.67 0.35 0.29 0.08], 'String', 'RIGHT (D)', 'BackgroundColor', [0.2 0.4 0.75],   'ForegroundColor', 'w', 'Callback', @(~,~) drv(1, -1));
    uicontrol(pCtrl, 'Style', 'pushbutton', 'Units', 'normalized', 'Position', [0.35 0.25 0.30 0.08], 'String', 'REV (S)',   'BackgroundColor', [0.6 0.3 0.2],    'ForegroundColor', 'w', 'Callback', @(~,~) drv(-1, -1));
    uicontrol(pCtrl, 'Style', 'pushbutton', 'Units', 'normalized', 'Position', [0.04 0.13 0.44 0.07], 'String', 'TRUTH (G)', 'BackgroundColor', [0.35 0.32 0.15], 'ForegroundColor', 'w', 'Callback', @(~,~) togTruth());
    uicontrol(pCtrl, 'Style', 'pushbutton', 'Units', 'normalized', 'Position', [0.52 0.13 0.44 0.07], 'String', 'RESET (R)', 'BackgroundColor', [0.25 0.30 0.38], 'ForegroundColor', 'w', 'Callback', @(~,~) rst());
    uicontrol(pCtrl, 'Style', 'pushbutton', 'Units', 'normalized', 'Position', [0.04 0.03 0.92 0.07], 'String', 'E-STOP (SPACE)', 'BackgroundColor', [0.8 0.12 0.16], 'ForegroundColor', 'w', 'Callback', @(~,~) drv(0, 0));

    timerHandle = timer('ExecutionMode', 'fixedSpacing', 'Period', 0.10, 'BusyMode', 'drop', 'TimerFcn', @(~,~) onTick());
    start(timerHandle);

    function onTick()
        if busy || ~st.Running || ~ishandle(fig), return; end
        busy = true;
        try
            updKeys();
            registers('write', devicePort, CMD_ADDR, pack_dut(st.Magic, st.Mode, st.Aux, st.CmdL, st.CmdR));
            st.Magic = 1;
            dutW = registers('dump', devicePort, TELEM_ADDR, 4);
            encL = s16(bitshift(dutW(1), -16)); encR = s16(bitand(dutW(1), 65535));
            usMm = double(bitshift(dutW(2), -16)); lineM = double(bitand(bitshift(dutW(2), -8), 7));
            xM   = s16(bitshift(dutW(3), -16)) / 1000.0; yM = s16(bitand(dutW(3), 65535)) / 1000.0;
            th   = s16(bitshift(dutW(4), -16)) / 1000.0; vel = s16(bitand(dutW(4), 65535));

            sX = xM + US_OFFSET_M * cos(th); sY = yM + US_OFFSET_M * sin(th);
            vDist = twin_raycast_mm(sX, sY, th, world.segments);
            vLine = sample_oval(xM, yM, th, world.rx, world.ry);

            registers('write', simulatorPort, CMD_ADDR, bitor(bitshift(uint32(vLine), 16), uint32(min(max(vDist, 40), 3000))));
            simW = registers('dump', simulatorPort, TELEM_ADDR, 4);

            uM = min(usMm, 2200) / 1000.0;
            eX = sX + uM * cos(th); eY = sY + uM * sin(th);
            [r0, c0] = gIdx(sX, sY, world.halfM, world.resM, nCells);
            [r1, c1] = gIdx(eX, eY, world.halfM, world.resM, nCells);
            nP = max(abs(r1 - r0), abs(c1 - c0)) + 1;
            rr = round(linspace(r0, r1, nP)); cc = round(linspace(c0, c1, nP));
            for k = 1:(nP - 1), logOdds(rr(k), cc(k)) = max(-4.0, logOdds(rr(k), cc(k)) - 0.35); end
            if usMm > 25 && usMm < 2150
                logOdds(r1, c1) = min(4.0, logOdds(r1, c1) + 0.85);
                st.Hits(end + 1, :) = [eX, eY];
            end
            st.Trail(end + 1, :) = [xM, yM];

            set(hGrid, 'CData', 1.0 - (1.0 ./ (1.0 + exp(logOdds))));
            set(hTrail, 'XData', st.Trail(:, 1), 'YData', st.Trail(:, 2));
            set(hBot, 'XData', xM, 'YData', yM);
            set(hHead, 'XData', [xM, xM + 0.16 * cos(th)], 'YData', [yM, yM + 0.16 * sin(th)]);
            set(hRay, 'XData', [sX, eX], 'YData', [sY, eY]);
            if ~isempty(st.Hits), set(hHits, 'XData', st.Hits(:, 1), 'YData', st.Hits(:, 2)); end

            set(lblPose,   'String', sprintf('Pose: (%.2fm, %.2fm, %.0f deg) | %d mm/s', xM, yM, rad2deg(th), vel));
            set(lblSensor, 'String', sprintf('US: %d mm | Line: %s | Enc: %d/%d', usMm, dec2bin(lineM, 3), encL, encR));
            set(lblSim,    'String', sprintf('SIM PWM: L=%d%% R=%d%% | Trig=%u', s16(bitshift(simW(1), -16)), s16(bitand(simW(1), 65535)), bitand(simW(3), 65535)));
            st.ErrCnt = 0; drawnow limitrate;
        catch ME
            st.ErrCnt = st.ErrCnt + 1;
            logger('warning', 'TWIN', 'TICK_ERR', ME.message);
            if st.ErrCnt >= 5, st.Running = false; stop(timerHandle); end
        end
        busy = false;
    end

    function drv(l, r), st.KeyDriving = false; st.Mode = 1; st.CmdL = round(l * st.Speed); st.CmdR = round(r * st.Speed); end
    function togTruth(), st.Reveal = ~st.Reveal; v = 'off'; if st.Reveal, v = 'on'; end; set(hTruth, 'Visible', v); end
    function rst(), st.Magic = 15; logOdds(:) = 0; st.Trail = zeros(0, 2); st.Hits = zeros(0, 2); end
    function onKeyDown(~, e)
        k = lower(char(e.Key));
        if strcmp(k, 'space'), st.Mode = 0; st.CmdL = 0; st.CmdR = 0; return;
        elseif strcmp(k, 'l'), st.Mode = 3 - max(1, st.Mode); return;
        elseif strcmp(k, 'g'), togTruth(); return;
        elseif strcmp(k, 'r'), rst(); return;
        end
        st.Keys.(matlab.lang.makeValidName(['k_' k])) = true;
    end
    function onKeyUp(~, e), st.Keys.(matlab.lang.makeValidName(['k_' lower(char(e.Key))])) = false; end
    function updKeys()
        if st.Mode ~= 1, return; end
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
    function onClose(~, ~)
        st.Running = false;
        if isvalid(timerHandle), stop(timerHandle); delete(timerHandle); end
        logger('set_level', 'all');
        serial_link('disconnect', 'all');
        delete(fig);
    end
end

function w = pack_dut(magic, mode, aux, l, r)
    bL = uint32(typecast(int8(max(-100, min(100, round(l)))), 'uint8'));
    bR = uint32(typecast(int8(max(-100, min(100, round(r)))), 'uint8'));
    w  = bitor(bitor(bitshift(uint32(magic), 28), bitshift(uint32(mode), 24)), ...
               bitor(bitshift(bitand(uint32(aux), 255), 16), bitor(bitshift(bL, 8), bR)));
end

function v = s16(u), v = double(typecast(uint16(u), 'int16')); end

function [r, c] = gIdx(x, y, hM, res, n)
    c = min(max(round((x + hM) / res) + 1, 1), n);
    r = min(max(round((y + hM) / res) + 1, 1), n);
end

function dMm = twin_raycast_mm(ox, oy, th, segs)
    dx = cos(th); dy = sin(th); bestT = 2.50;
    for k = 1:size(segs, 1)
        x1 = segs(k, 1); y1 = segs(k, 2); sx = segs(k, 3) - x1; sy = segs(k, 4) - y1;
        den = dx * sy - dy * sx;
        if abs(den) < 1e-6, continue; end
        t = ((x1 - ox) * sy - (y1 - oy) * sx) / den;
        u = ((x1 - ox) * dy - (y1 - oy) * dx) / den;
        if t > 0.02 && t < bestT && u >= 0 && u <= 1, bestT = t; end
    end
    dMm = round(bestT * 1000.0);
end

function msk = sample_oval(x, y, th, rx, ry)
    msk = 0; offs = [0.022, 0.0, -0.022]; bits = [4, 2, 1];
    for k = 1:3
        px = x + 0.07 * cos(th) - offs(k) * sin(th);
        py = y + 0.07 * sin(th) + offs(k) * cos(th);
        if abs(hypot(px / rx, py / ry) - 1.0) < 0.06, msk = bitor(msk, bits(k)); end
    end
end
