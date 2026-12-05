function out = vehicle_bench_test(testName, endpoint)
%VEHICLE_BENCH_TEST Assert-backed hardware tests: 'all'|'link'|'leds_buzzer'|'watchdog'|'ultrasonic'|'sonar_live'|'motors'|'straight'|'deadband'.

    addpath(fileparts(mfilename('fullpath')));
    bus = vehicle_bus('open', endpoint);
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
    regMap = bus.reg;
    switch name
        case 'link'
            n = 100; loopMs = zeros(1, n); airMs = zeros(1, n); ageMs = zeros(1, n);
            logger('set_level', 'warning', 'error');
            for wIdx = 1:6
                bus.write(regMap.command, vehicle_bus('pack', mod(wIdx, 2) + 1, 1, 0, 0, 0));
                pause(0.05);
                fw = bus.dump(regMap.telemetry, regMap.frameWords);
                if double(fw(6)) < 400, break; end
            end
            for k = 1:n
                t0 = tic;
                bus.write(regMap.command, vehicle_bus('pack', mod(k, 2) + 1, 1, 0, 0, 0));
                fw        = bus.dump(regMap.telemetry, regMap.frameWords);
                airMs(k)  = double(fw(5)) / 1000.0;
                ageMs(k)  = double(fw(6));
                loopMs(k) = toc(t0) * 1000.0;
            end
            logger('set_level', 'all');
            sL = sort(loopMs); sA = sort(airMs);
            p95L = sL(ceil(0.95 * n)); p95A = sA(ceil(0.95 * n));
            logger('normal', 'TEST', 'LINK', sprintf('Loop=%.1f ms (p95=%.1f) | Air=%.2f ms (p95=%.2f) | MaxAge=%d ms', ...
                mean(loopMs), p95L, mean(airMs), p95A, max(ageMs)));
            assert(max(ageMs) < 400, 'Vehicle:LinkAgeHigh', 'Link age exceeded 400 ms (Slave off or out of range?)');
            r = struct('loopMeanMs', mean(loopMs), 'loopP95Ms', p95L, 'airMeanMs', mean(airMs), 'airP95Ms', p95A);

        case 'leds_buzzer'
            steps = {'FRONT_WHITE', 1; 'REAR_RED', 2; 'BUZZER', 4; 'OFF', 0};
            for s = 1:size(steps, 1)
                logger('normal', 'TEST', steps{s, 1}, sprintf('aux=0x%02X', steps{s, 2}));
                logger('set_level', 'warning', 'error');
                t0 = tic;
                while toc(t0) < 0.55
                    bus.write(regMap.command, vehicle_bus('pack', 1, 1, steps{s, 2}, 0, 0));
                    pause(0.05);
                end
                logger('set_level', 'all');
            end
            r = true;

        case 'watchdog'
            logger('set_level', 'warning', 'error');
            bus.write(regMap.command, vehicle_bus('pack', 15, 1, 0, 0, 0)); pause(0.05);
            bus.write(regMap.command, vehicle_bus('pack', 1, 2, 0, 25, 25)); pause(0.08);
            dArmed = vehicle_bus('decode', bus.dump(regMap.telemetry, regMap.telemWords));
            pause(0.45);
            dFault = vehicle_bus('decode', bus.dump(regMap.telemetry, regMap.telemWords));
            bus.write(regMap.command, vehicle_bus('pack', 1, 1, 0, 0, 0)); pause(0.08);
            dClear = vehicle_bus('decode', bus.dump(regMap.telemetry, regMap.telemWords));
            logger('set_level', 'all');

            logger('normal', 'TEST', 'WATCHDOG', sprintf('Armed=%d -> 450ms silence=%d (exp 5) -> Clear=%d (exp 1)', ...
                dArmed.fsm, dFault.fsm, dClear.fsm));
            assert(dFault.fsm == 5 && dClear.fsm == 1, 'Vehicle:WatchdogFail', ...
                'Expected [2 -> 5 -> 1], got [%d -> %d -> %d]', dArmed.fsm, dFault.fsm, dClear.fsm);
            r = struct('armedFsm', dArmed.fsm, 'faultFsm', dFault.fsm, 'clearedFsm', dClear.fsm);

        case 'motors'
            logger('warning', 'TEST', 'WHEELS_UP', 'Lift AGV wheels OFF the floor and keep path clear > 60 cm ahead!');
            logger('set_level', 'warning', 'error');
            bus.write(regMap.command, vehicle_bus('pack', 15, 1, 0, 0, 0)); pause(0.06);
            seq = {'L_FWD', 45, 0; 'L_REV', -45, 0; 'R_FWD', 0, 45; 'R_REV', 0, -45};
            r = struct('step', {}, 'dEncL', {}, 'dEncR', {}, 'fsm', {}, 'us_mm', {});
            for s = 1:size(seq, 1)
                d0 = vehicle_bus('decode', bus.dump(regMap.telemetry, regMap.telemWords));
                t0 = tic;
                while toc(t0) < 0.85
                    bus.write(regMap.command, vehicle_bus('pack', mod(round(toc(t0) * 20), 2) + 1, 2, 0, seq{s, 2}, seq{s, 3}));
                    pause(0.05);
                end
                d1 = vehicle_bus('decode', bus.dump(regMap.telemetry, regMap.telemWords));
                bus.write(regMap.command, vehicle_bus('pack', 1, 1, 0, 0, 0)); pause(0.25);
                r(s) = struct('step', seq{s, 1}, 'dEncL', d1.encL - d0.encL, 'dEncR', d1.encR - d0.encR, ...
                    'fsm', d1.fsm, 'us_mm', d1.us_mm);
                logger('set_level', 'all');
                logger('normal', 'TEST', seq{s, 1}, sprintf('dEncL=%d | dEncR=%d | FSM=%d | US=%d mm', ...
                    r(s).dEncL, r(s).dEncR, r(s).fsm, r(s).us_mm));
                logger('set_level', 'warning', 'error');
            end
            logger('set_level', 'all');
            assert(r(1).fsm ~= 4 && r(3).fsm ~= 4, 'Vehicle:BlockedByObstacle', ...
                'Forward motor test blocked by OBSTACLE_STOP (US=%d mm < 500 mm)!', min(r(1).us_mm, r(3).us_mm));
            assert(r(1).dEncL > 5 && abs(r(1).dEncR) <= 2, 'Vehicle:MotorLFail', ...
                'L_FWD expected dEncL>5 & dEncR=0 (got %d/%d, FSM=%d).', r(1).dEncL, r(1).dEncR, r(1).fsm);
            assert(r(3).dEncR > 5 && abs(r(3).dEncL) <= 2, 'Vehicle:MotorRFail', ...
                'R_FWD expected dEncR>5 & dEncL=0 (got %d/%d, FSM=%d).', r(3).dEncL, r(3).dEncR, r(3).fsm);

        case 'straight'
            logger('set_level', 'warning', 'error');
            bus.write(regMap.command, vehicle_bus('pack', 15, 1, 0, 0, 0)); pause(0.06);
            d0 = vehicle_bus('decode', bus.dump(regMap.telemetry, regMap.telemWords));
            t0 = tic;
            while toc(t0) < 1.0
                bus.write(regMap.command, vehicle_bus('pack', mod(round(toc(t0) * 20), 2) + 1, 2, 0, 45, 45));
                pause(0.05);
            end
            d1 = vehicle_bus('decode', bus.dump(regMap.telemetry, regMap.telemWords));
            bus.write(regMap.command, vehicle_bus('pack', 1, 1, 0, 0, 0));
            logger('set_level', 'all');
            dL = d1.encL - d0.encL; dR = d1.encR - d0.encR;
            logger('normal', 'TEST', 'STRAIGHT', sprintf('dEncL=%d | dEncR=%d | L/R=%.2f | dTheta=%.1f deg | FSM=%d | US=%d mm', ...
                dL, dR, dL / max(1, dR), rad2deg(d1.theta_rad), d1.fsm, d1.us_mm));
            assert(d1.fsm ~= 4, 'Vehicle:BlockedByObstacle', ...
                'Straight test blocked by OBSTACLE_STOP (US=%d mm < 500 mm)!', d1.us_mm);
            assert(dL > 10 && dR > 10, 'Vehicle:StraightStall', 'Wheel stalled (%d/%d). Lift wheels & turn 18650 switch ON!', dL, dR);
            r = struct('dEncL', dL, 'dEncR', dR, 'ratioLR', dL / max(1, dR));

        case 'ultrasonic'
            n = 40; us = zeros(1, n);
            logger('set_level', 'warning', 'error');
            for k = 1:n
                bus.write(regMap.command, vehicle_bus('pack', mod(k, 2) + 1, 1, 0, 0, 0));
                d = vehicle_bus('decode', bus.dump(regMap.telemetry, regMap.telemWords));
                us(k) = d.us_mm;
                pause(0.06);
            end
            logger('set_level', 'all');
            nValid = sum(us < 3000);
            logger('normal', 'TEST', 'SONAR', sprintf('Valid=%d/%d | Mean=%.1f mm | Std=%.1f mm | Min=%d mm | Max=%d mm', ...
                nValid, n, mean(us), std(us), min(us), max(us)));
            assert(any(us < 3000), 'Vehicle:SonarDead', ...
                'HC-SR04 stuck at 3000 mm! Place a flat target 60-120 cm straight ahead.');
            r = struct('us_mm', us, 'meanMm', mean(us), 'stdMm', std(us), 'validCount', nValid);

        case 'sonar_live'
            logger('normal', 'TEST', 'SONAR_LIVE', 'Sweep a flat hand/notebook from 10 cm to 150 cm over 8 seconds...');
            logger('set_level', 'warning', 'error');
            n = 40; us = zeros(1, n);
            for k = 1:n
                bus.write(regMap.command, vehicle_bus('pack', mod(k, 2) + 1, 1, 0, 0, 0));
                d = vehicle_bus('decode', bus.dump(regMap.telemetry, regMap.telemWords));
                us(k) = d.us_mm;
                logger('set_level', 'all');
                logger('normal', 'SONAR', sprintf('T+%04.1fs', k * 0.2), sprintf('US = %4d mm (%.1f cm) | FSM=%d', d.us_mm, d.us_mm / 10.0, d.fsm));
                logger('set_level', 'warning', 'error');
                pause(0.20);
            end
            logger('set_level', 'all');
            r = struct('us_mm', us, 'minMm', min(us), 'maxValidMm', max([0, us(us < 3000)]));

        case 'deadband'
            pwms = 10:10:100; dL = zeros(size(pwms)); dR = zeros(size(pwms));
            logger('set_level', 'warning', 'error');
            for i = 1:numel(pwms)
                d0 = vehicle_bus('decode', bus.dump(regMap.telemetry, regMap.telemWords));
                t0 = tic;
                while toc(t0) < 0.6
                    bus.write(regMap.command, vehicle_bus('pack', mod(i, 2) + 1, 2, 0, pwms(i), pwms(i)));
                    pause(0.05);
                end
                d1 = vehicle_bus('decode', bus.dump(regMap.telemetry, regMap.telemWords));
                dL(i) = d1.encL - d0.encL; dR(i) = d1.encR - d0.encR;
                bus.write(regMap.command, vehicle_bus('pack', 1, 1, 0, 0, 0)); pause(0.25);
            end
            logger('set_level', 'all');
            figure('Name', 'Motor Deadband & Balance'); plot(pwms, dL, '-o', pwms, dR, '-s');
            legend('Left Edges', 'Right Edges'); xlabel('Cmd (%)'); ylabel('Edges / 0.6s'); grid on;
            r = struct('cmdPct', pwms, 'dEncL', dL, 'dEncR', dR);

        otherwise
            error('Vehicle:UnknownTest', 'Unknown test "%s".', name);
    end
end
