function out = agv_bench_test(testName, endpoint)
%AGV_BENCH_TEST Assert-backed hardware tests: 'all'|'link'|'leds_buzzer'|'watchdog'|'ultrasonic'|'sonar_live'|'motors'|'straight'|'deadband'.

    addpath(fileparts(mfilename('fullpath')));
    bus = agv_bus('open', endpoint);
    out = struct();

    try
        name = lower(strtrim(char(testName)));
        if strcmp(name, 'all')
            out.link       = run_one('link', bus);
            out.ledsBuzzer = run_one('leds_buzzer', bus);
            out.watchdog   = run_one('watchdog', bus);
            out.ultrasonic = run_one('ultrasonic', bus);
            out.motors     = run_one('motors', bus);
            out.straight   = run_one('straight', bus);
        else
            out = run_one(name, bus);
        end
        bus.close();
    catch ME
        bus.close();
        rethrow(ME);
    end
end

function r = run_one(name, bus)
    R = bus.regs;
    switch name
        case 'link'
            n = 100; loopMs = zeros(1, n); airMs = zeros(1, n); ageMs = zeros(1, n);
            wb_log('set_level', 'warn', 'error');
            % Warm up link after serial DTR/RTS reset so boot-default age=9999 clears first
            for wIdx = 1:6
                bus.write(R.cmd, agv_bus('pack', mod(wIdx, 2) + 1, 1, 0, 0, 0));
                pause(0.05);
                fw = bus.dump(R.telem, R.frameWords);
                if double(fw(6)) < 400, break; end
            end
            for k = 1:n
                t0 = tic;
                bus.write(R.cmd, agv_bus('pack', mod(k, 2) + 1, 1, 0, 0, 0));
                fw        = bus.dump(R.telem, R.frameWords);
                airMs(k)  = double(fw(5)) / 1000.0;
                ageMs(k)  = double(fw(6));
                loopMs(k) = toc(t0) * 1000.0;
            end
            wb_log('set_level', 'all');
            sL = sort(loopMs); sA = sort(airMs);
            p95L = sL(ceil(0.95 * n)); p95A = sA(ceil(0.95 * n));
            wb_log('normal', 'TEST', 'LINK', sprintf('Loop=%.1f ms (p95=%.1f) | Air=%.2f ms (p95=%.2f) | MaxAge=%d ms', ...
                mean(loopMs), p95L, mean(airMs), p95A, max(ageMs)));
            assert(max(ageMs) < 400, 'AGV:LinkAgeHigh', 'Link age exceeded 400 ms (Slave off or out of range?)');
            r = struct('loopMeanMs', mean(loopMs), 'loopP95Ms', p95L, 'airMeanMs', mean(airMs), 'airP95Ms', p95A);

        case 'leds_buzzer'
            steps = {'FRONT_WHITE', 1; 'REAR_RED', 2; 'BUZZER', 4; 'OFF', 0};
            for s = 1:size(steps, 1)
                wb_log('normal', 'TEST', steps{s, 1}, sprintf('aux=0x%02X', steps{s, 2}));
                wb_log('set_level', 'warn', 'error');
                t0 = tic;
                while toc(t0) < 0.55
                    bus.write(R.cmd, agv_bus('pack', 1, 1, steps{s, 2}, 0, 0));
                    pause(0.05);
                end
                wb_log('set_level', 'all');
            end
            r = true;

        case 'watchdog'
            wb_log('set_level', 'warn', 'error');
            bus.write(R.cmd, agv_bus('pack', 15, 1, 0, 0, 0)); pause(0.05);
            bus.write(R.cmd, agv_bus('pack', 1, 2, 0, 25, 25)); pause(0.08);
            dArmed = agv_bus('decode', bus.dump(R.telem, R.telemWords));
            pause(0.45);
            dFault = agv_bus('decode', bus.dump(R.telem, R.telemWords));
            bus.write(R.cmd, agv_bus('pack', 1, 1, 0, 0, 0)); pause(0.08);
            dClear = agv_bus('decode', bus.dump(R.telem, R.telemWords));
            wb_log('set_level', 'all');

            wb_log('normal', 'TEST', 'WATCHDOG', sprintf('Armed=%d -> 450ms silence=%d (exp 5) -> Clear=%d (exp 1)', ...
                dArmed.fsm, dFault.fsm, dClear.fsm));
            assert(dFault.fsm == 5 && dClear.fsm == 1, 'AGV:WatchdogFail', ...
                'Expected [2 -> 5 -> 1], got [%d -> %d -> %d]', dArmed.fsm, dFault.fsm, dClear.fsm);
            r = struct('armedFsm', dArmed.fsm, 'faultFsm', dFault.fsm, 'clearedFsm', dClear.fsm);

        case 'motors'
            wb_log('warn', 'TEST', 'WHEELS_UP', 'Lift AGV wheels OFF the floor and keep path clear > 60 cm ahead!');
            wb_log('set_level', 'warn', 'error');
            bus.write(R.cmd, agv_bus('pack', 15, 1, 0, 0, 0)); pause(0.06);
            seq = {'L_FWD', 45, 0; 'L_REV', -45, 0; 'R_FWD', 0, 45; 'R_REV', 0, -45};
            r = struct('step', {}, 'dEncL', {}, 'dEncR', {}, 'fsm', {}, 'us_mm', {});
            for s = 1:size(seq, 1)
                d0 = agv_bus('decode', bus.dump(R.telem, R.telemWords));
                t0 = tic;
                while toc(t0) < 0.85
                    bus.write(R.cmd, agv_bus('pack', mod(round(toc(t0) * 20), 2) + 1, 2, 0, seq{s, 2}, seq{s, 3}));
                    pause(0.05);
                end
                d1 = agv_bus('decode', bus.dump(R.telem, R.telemWords));
                bus.write(R.cmd, agv_bus('pack', 1, 1, 0, 0, 0)); pause(0.25);
                r(s) = struct('step', seq{s, 1}, 'dEncL', d1.encL - d0.encL, 'dEncR', d1.encR - d0.encR, ...
                    'fsm', d1.fsm, 'us_mm', d1.us_mm);
                wb_log('set_level', 'all');
                wb_log('normal', 'TEST', seq{s, 1}, sprintf('dEncL=%d | dEncR=%d | FSM=%d | US=%d mm', ...
                    r(s).dEncL, r(s).dEncR, r(s).fsm, r(s).us_mm));
                wb_log('set_level', 'warn', 'error');
            end
            wb_log('set_level', 'all');
            assert(r(1).fsm ~= 4 && r(3).fsm ~= 4, 'AGV:BlockedByObstacle', ...
                'Forward motor test blocked by OBSTACLE_STOP (US=%d mm < 500 mm)! Move object to 65-120 cm ahead and retry.', min(r(1).us_mm, r(3).us_mm));
            assert(r(1).dEncL > 5 && abs(r(1).dEncR) <= 2, 'AGV:MotorLFail', ...
                'L_FWD expected dEncL>5 & dEncR=0 (got %d/%d, FSM=%d). Lift wheels, check 18650 ON (~9V) & agv_pins.h.', r(1).dEncL, r(1).dEncR, r(1).fsm);
            assert(r(3).dEncR > 5 && abs(r(3).dEncL) <= 2, 'AGV:MotorRFail', ...
                'R_FWD expected dEncR>5 & dEncL=0 (got %d/%d, FSM=%d). Lift wheels, check 18650 ON (~9V) & agv_pins.h.', r(3).dEncL, r(3).dEncR, r(3).fsm);

        case 'straight'
            wb_log('set_level', 'warn', 'error');
            bus.write(R.cmd, agv_bus('pack', 15, 1, 0, 0, 0)); pause(0.06);
            d0 = agv_bus('decode', bus.dump(R.telem, R.telemWords));
            t0 = tic;
            while toc(t0) < 1.0
                bus.write(R.cmd, agv_bus('pack', mod(round(toc(t0) * 20), 2) + 1, 2, 0, 45, 45));
                pause(0.05);
            end
            d1 = agv_bus('decode', bus.dump(R.telem, R.telemWords));
            bus.write(R.cmd, agv_bus('pack', 1, 1, 0, 0, 0));
            wb_log('set_level', 'all');
            dL = d1.encL - d0.encL; dR = d1.encR - d0.encR;
            wb_log('normal', 'TEST', 'STRAIGHT', sprintf('dEncL=%d | dEncR=%d | L/R=%.2f | dTheta=%.1f deg | FSM=%d | US=%d mm', ...
                dL, dR, dL / max(1, dR), rad2deg(d1.theta_rad), d1.fsm, d1.us_mm));
            assert(d1.fsm ~= 4, 'AGV:BlockedByObstacle', ...
                'Straight test blocked by OBSTACLE_STOP (US=%d mm < 500 mm)! Move object > 60 cm ahead.', d1.us_mm);
            assert(dL > 10 && dR > 10, 'AGV:StraightStall', 'Wheel stalled (%d/%d). Lift wheels & turn 18650 switch ON!', dL, dR);
            r = struct('dEncL', dL, 'dEncR', dR, 'ratioLR', dL / max(1, dR));

        case 'ultrasonic'
            n = 40; us = zeros(1, n);
            wb_log('set_level', 'warn', 'error');
            for k = 1:n
                bus.write(R.cmd, agv_bus('pack', mod(k, 2) + 1, 1, 0, 0, 0));
                d = agv_bus('decode', bus.dump(R.telem, R.telemWords));
                us(k) = d.us_mm;
                pause(0.06);
            end
            wb_log('set_level', 'all');
            nValid = sum(us < 3000);
            wb_log('normal', 'TEST', 'SONAR', sprintf('Valid=%d/%d | Mean=%.1f mm | Std=%.1f mm | Min=%d mm | Max=%d mm', ...
                nValid, n, mean(us), std(us), min(us), max(us)));
            assert(any(us < 3000), 'AGV:SonarDead', ...
                'HC-SR04 stuck at 3000 mm! Place a flat target 60-120 cm straight ahead (3.3V HC-SR04 range) and check Sens JP1/JP2=1-2.');
            r = struct('us_mm', us, 'meanMm', mean(us), 'stdMm', std(us), 'validCount', nValid);

        case 'sonar_live'
            wb_log('normal', 'TEST', 'SONAR_LIVE', 'Sweep a flat hand/notebook from 10 cm to 150 cm over 8 seconds...');
            wb_log('set_level', 'warn', 'error');
            n = 40; us = zeros(1, n);
            for k = 1:n
                bus.write(R.cmd, agv_bus('pack', mod(k, 2) + 1, 1, 0, 0, 0));
                d = agv_bus('decode', bus.dump(R.telem, R.telemWords));
                us(k) = d.us_mm;
                wb_log('set_level', 'all');
                wb_log('normal', 'SONAR', sprintf('T+%04.1fs', k * 0.2), sprintf('US = %4d mm (%.1f cm) | FSM=%d', d.us_mm, d.us_mm / 10.0, d.fsm));
                wb_log('set_level', 'warn', 'error');
                pause(0.20);
            end
            wb_log('set_level', 'all');
            r = struct('us_mm', us, 'minMm', min(us), 'maxValidMm', max([0, us(us < 3000)]));

        case 'deadband'
            pwms = 10:10:100; dL = zeros(size(pwms)); dR = zeros(size(pwms));
            wb_log('set_level', 'warn', 'error');
            for i = 1:numel(pwms)
                d0 = agv_bus('decode', bus.dump(R.telem, R.telemWords));
                t0 = tic;
                while toc(t0) < 0.6
                    bus.write(R.cmd, agv_bus('pack', mod(i, 2) + 1, 2, 0, pwms(i), pwms(i)));
                    pause(0.05);
                end
                d1 = agv_bus('decode', bus.dump(R.telem, R.telemWords));
                dL(i) = d1.encL - d0.encL; dR(i) = d1.encR - d0.encR;
                bus.write(R.cmd, agv_bus('pack', 1, 1, 0, 0, 0)); pause(0.25);
            end
            wb_log('set_level', 'all');
            figure('Name', 'Motor Deadband & Balance'); plot(pwms, dL, '-o', pwms, dR, '-s');
            legend('Left Edges', 'Right Edges'); xlabel('Cmd (%)'); ylabel('Edges / 0.6s'); grid on;
            r = struct('cmdPct', pwms, 'dEncL', dL, 'dEncR', dR);

        otherwise
            error('AGV:UnknownTest', 'Unknown test "%s".', name);
    end
end
