function out = run_report(action, varargin)
%RUN_REPORT Compute start-goal odometry error & latency stats, export MAT/CSV, and plot summary.

    switch lower(strtrim(char(action)))
        case 'compute'
            [rows, trail, hits, xVec, yVec, logOdds, gt, obstCnt, wdCnt] = deal(varargin{:});
            prob = 1.0 - (1.0 ./ (1.0 + exp(logOdds)));
            if isempty(rows)
                out = struct('xVec', xVec, 'yVec', yVec, 'probGrid', prob, 'poseTrail', trail, 'hits', hits);
                return;
            end
            endPose  = rows(end, 2:4);
            posErrCm = hypot(endPose(1) - gt(1), endPose(2) - gt(2));
            headErr  = mod((endPose(3) - gt(3)) + 180.0, 360.0) - 180.0;
            dXY      = diff(trail, 1, 1);
            pathCm   = sum(hypot(dXY(:, 1), dXY(:, 2))) * 100.0;
            sLoop    = sort(rows(:, 12));
            sAir     = sort(rows(:, 13));

            out = struct( ...
                'xVec', xVec, 'yVec', yVec, 'probGrid', prob, 'poseTrail', trail, 'hits', hits, ...
                'logRows', rows, 'endPoseCmDeg', endPose, 'groundTruthCmDeg', gt, ...
                'posErrCm', posErrCm, 'headingErrDeg', headErr, 'pathLenCm', pathCm, ...
                'loopRttMeanMs', mean(rows(:, 12)), 'loopRttP95Ms', sLoop(ceil(0.95 * numel(sLoop))), ...
                'airRttMeanMs', mean(rows(:, 13)), 'airRttP95Ms', sAir(ceil(0.95 * numel(sAir))), ...
                'maxLinkAgeMs', max(rows(:, 14)), 'obstacleStopCount', obstCnt, 'watchdogFaultCount', wdCnt);

        case 'save'
            [summary, showPlot] = deal(varargin{1}, varargin{2});
            expRoot = fileparts(fileparts(mfilename('fullpath')));
            outDir  = fullfile(expRoot, 'logs');
            if ~isfolder(outDir), mkdir(outDir); end

            stamp   = char(datetime('now', 'Format', 'yyyyMMdd_HHmmss'));
            matPath = fullfile(outDir, sprintf('agv_run_%s.mat', stamp));
            csvPath = fullfile(outDir, sprintf('agv_run_%s.csv', stamp));
            save(matPath, 'summary');

            hdr = {'t_s','x_cm','y_cm','theta_deg','encL','encR','us_mm','fsm', ...
                   'cmdL','cmdR','vel_mms','loopRtt_ms','airRtt_ms','linkAge_ms','buzzerOn'};
            writetable(array2table(summary.logRows, 'VariableNames', hdr), csvPath);
            if ~isempty(summary.hits)
                writetable(array2table(summary.hits * 100.0, 'VariableNames', {'wall_x_cm','wall_y_cm'}), ...
                    fullfile(outDir, sprintf('agv_run_%s_hits.csv', stamp)));
            end

            prevLvl = logger('get_level');
            logger('set_level', 'all');
            logger('normal', 'REPORT', 'SAVED', sprintf('%s | %s', paths('relative', matPath), paths('relative', csvPath)));
            logger('normal', 'REPORT', 'SUMMARY', sprintf( ...
                'End=(%.1f, %.1f cm, %.1f deg) | PosErr=%.2f cm | HeadErr=%.1f deg | Path=%.1f cm | Loop=%.1f ms (p95=%.1f) | Air=%.2f ms | Obst=%d WD=%d', ...
                summary.endPoseCmDeg(1), summary.endPoseCmDeg(2), summary.endPoseCmDeg(3), ...
                summary.posErrCm, summary.headingErrDeg, summary.pathLenCm, ...
                summary.loopRttMeanMs, summary.loopRttP95Ms, summary.airRttMeanMs, ...
                summary.obstacleStopCount, summary.watchdogFaultCount));
            logger('set_level', prevLvl);

            if showPlot, draw_summary(summary); end
            out = struct('matPath', matPath, 'csvPath', csvPath, 'summary', summary);
    end
end

function draw_summary(s)
    f = figure('Name', 'Green-AGV End-of-Run Summary', 'NumberTitle', 'off', 'Color', 'w', 'Position', [100 80 1100 540]);
    subplot(1, 2, 1); hold on; axis equal; grid on;
    plot([0 150 150 0 0], [0 0 150 150 0], 'k--', 'LineWidth', 1.1, 'DisplayName', '150x150 cm Arena');
    if ~isempty(s.poseTrail), plot(s.poseTrail(:, 1) * 100, s.poseTrail(:, 2) * 100, 'b-', 'LineWidth', 2.0, 'DisplayName', 'Odometry'); end
    if ~isempty(s.hits), scatter(s.hits(:, 1) * 100, s.hits(:, 2) * 100, 22, 'r', 'filled', 'DisplayName', 'Wall Hits'); end
    plot(0, 0, 'go', 'MarkerFaceColor', 'g', 'DisplayName', 'Start');
    plot(s.groundTruthCmDeg(1), s.groundTruthCmDeg(2), 'ks', 'LineWidth', 1.6, 'DisplayName', 'GT End');
    plot(s.endPoseCmDeg(1), s.endPoseCmDeg(2), 'm^', 'MarkerFaceColor', 'm', 'DisplayName', 'Odom End');
    xlabel('X (cm)'); ylabel('Y (cm)'); legend('Location', 'best');
    title(sprintf('PosErr=%.2f cm | HeadErr=%.1f deg', s.posErrCm, s.headingErrDeg));

    t = s.logRows(:, 1);
    subplot(2, 2, 2); plot(t, s.logRows(:, 7) / 10.0, 'b-', 'LineWidth', 1.3); hold on;
    yline(50.0, 'r--', 'd_{min} (50 cm)'); grid on; ylabel('HC-SR04 (cm)');
    title(sprintf('Ultrasonic Range (ObstStops=%d)', s.obstacleStopCount));

    subplot(2, 2, 4);
    plot(t, s.logRows(:, 12), 'b-', t, s.logRows(:, 13), 'g-', 'LineWidth', 1.3);
    grid on; xlabel('Time (s)'); ylabel('ms'); legend('Loop RTT', 'Air RTT', 'Location', 'best');
    title(sprintf('Loop=%.1f ms (p95=%.1f) | Air=%.2f ms | WD=%d', s.loopRttMeanMs, s.loopRttP95Ms, s.airRttMeanMs, s.watchdogFaultCount));
    figure(f);
end
