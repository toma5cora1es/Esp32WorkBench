classdef GreenAgv < handle
%GREENAGV Minimal MATLAB arduino() controller for the CUAS Green-AGV Rev 5.2a robot.
%
%   Usage:
%     agv = GreenAgv('COM16');          % or GreenAgv() to auto-detect, or GreenAgv(arduinoObj)
%     agv.status();
%     agv.drive(45, 45, 1.5);           % 45% L/R for 1.5 s (<500 mm obstacle stop, T2 E-Stop)
%     agv.driveDistance(40, 45);        % +40 cm straight
%     agv.turnAngle(90, 40);            % +90 deg CCW
%     agv.stop();
%     agv.disconnect();

    properties (SetAccess = private)
        Arduino         = []
        Ultrasonic      = []
        HasUltrasonic   = false
        OwnsConnection  = true
        EncL            = 0
        EncR            = 0
        Pose            = [0, 0, 0]     % [x_m, y_m, theta_rad]
    end

    properties
        MinPwm          = 28            % Deadband floor (%)
        MaxPwm          = 60            % Hard safety cap (%)
        ObstacleStopMm  = 500           % Forward auto-brake threshold (mm)
        ObstacleHystMm  = 30            % Release hysteresis (mm)
        SensorPollMs    = 150           % Ultrasonic & button cadence inside drive loops (ms)
        WheelDiameterMm = 65.0
        WheelBaseMm     = 145.0
        EdgesPerRev     = 40            % 20-slot optical disc, both edges
    end

    properties (Constant)
        Pins = struct( ...
            'motorLeftFwd',  'D4', ...  % TC78H611 IN2A
            'motorLeftRev',  'D2', ...  % TC78H611 IN1A
            'motorRightFwd', 'D12', ... % TC78H611 IN2B (must stay LOW at boot)
            'motorRightRev', 'D13', ... % TC78H611 IN1B
            'encLeft',       'D19', ... % ITR9608 + 74HC14D
            'encRight',      'D18', ... % ITR9608 + 74HC14D
            'usTrig',        'D26', ... % Sensorboard JP2 1-2
            'usEcho',        'D27', ... % Sensorboard JP1 1-2
            'btn1',          'D5', ...  % T1
            'btn2',          'D15', ... % T2 E-Stop (Mainboard JP5 1-2)
            'lineLeft',      'D34', ... % Floor sensor L (JP1 1-2)
            'lineMiddle',    'D32', ... % Floor sensor M (JP3 1-2)
            'lineRight',     'D35')     % Floor sensor R (JP2 1-2)
    end

    properties (Access = private)
        LastDuty        = [0, 0, 0, 0]
        PrevEncPinL     = 0
        PrevEncPinR     = 0
        DirL            = 1
        DirR            = 1
        UsHist          = [3000, 3000, 3000]
        UsIdx           = 1
        ObstacleLatched = false
        LastSensorT
    end

    methods
        function obj = GreenAgv(portOrArduino, board)
            if nargin < 1 || isempty(portOrArduino)
                obj.Arduino = arduino();
                obj.OwnsConnection = true;
            elseif isa(portOrArduino, 'arduino')
                obj.Arduino = portOrArduino;
                obj.OwnsConnection = false;
            else
                port = strtrim(char(portOrArduino));
                if nargin >= 2 && ~isempty(board)
                    obj.Arduino = arduino(port, strtrim(char(board)), 'Libraries', {'Ultrasonic'});
                else
                    obj.Arduino = GreenAgv.connectWithFallback(port);
                end
                obj.OwnsConnection = true;
            end

            % Configure and zero all 4 motor legs immediately (keeps D12 safe).
            p = obj.Pins;
            motorPins = {p.motorLeftFwd, p.motorLeftRev, p.motorRightFwd, p.motorRightRev};
            for k = 1:4
                configurePin(obj.Arduino, motorPins{k}, 'PWM');
                writePWMDutyCycle(obj.Arduino, motorPins{k}, 0);
            end
            configurePin(obj.Arduino, p.encLeft,  'DigitalInput');
            configurePin(obj.Arduino, p.encRight, 'DigitalInput');
            configurePin(obj.Arduino, p.btn1,     'DigitalInput');
            configurePin(obj.Arduino, p.btn2,     'DigitalInput');

            if any(strcmpi(cellstr(obj.Arduino.Libraries), 'Ultrasonic'))
                try
                    obj.Ultrasonic = ultrasonic(obj.Arduino, p.usTrig, p.usEcho, 'OutputFormat', 'double');
                    obj.HasUltrasonic = true;
                catch
                end
            end

            obj.PrevEncPinL = double(readDigitalPin(obj.Arduino, p.encLeft));
            obj.PrevEncPinR = double(readDigitalPin(obj.Arduino, p.encRight));
            usMm = obj.readDistanceMm();
            obj.UsHist = [usMm, usMm, usMm];
            obj.LastSensorT = tic;
        end

        function setMotors(obj, leftPct, rightPct)
            pwmL = obj.calibratePwm(leftPct);
            pwmR = obj.calibratePwm(rightPct);
            if pwmL > 0, obj.DirL = 1; elseif pwmL < 0, obj.DirL = -1; end
            if pwmR > 0, obj.DirR = 1; elseif pwmR < 0, obj.DirR = -1; end
            duties = [max(0, pwmL), max(0, -pwmL), max(0, pwmR), max(0, -pwmR)] / 100.0;
            obj.writeMotorDuties(duties, false);
        end

        function stop(obj)
            if ~isempty(obj.Arduino) && isvalid(obj.Arduino)
                obj.writeMotorDuties([0, 0, 0, 0], true);
            end
        end

        function resetPose(obj)
            obj.stop();
            obj.EncL = 0;
            obj.EncR = 0;
            obj.Pose = [0, 0, 0];
            obj.ObstacleLatched = false;
            obj.PrevEncPinL = double(readDigitalPin(obj.Arduino, obj.Pins.encLeft));
            obj.PrevEncPinR = double(readDigitalPin(obj.Arduino, obj.Pins.encRight));
        end

        function mm = readDistanceMm(obj)
            if ~obj.HasUltrasonic || isempty(obj.Ultrasonic)
                mm = 3000;
                return;
            end
            d = readDistance(obj.Ultrasonic);
            if isempty(d) || ~isfinite(d)
                mm = 3000;
            else
                mm = round(double(d) * 1000.0);
                if mm < 20 || mm > 3000, mm = 3000; end
            end
        end

        function [t1, t2] = readButtons(obj)
            t1 = double(readDigitalPin(obj.Arduino, obj.Pins.btn1));
            t2 = double(readDigitalPin(obj.Arduino, obj.Pins.btn2));
        end

        function [l, m, r] = readFloor(obj)
            l = double(readDigitalPin(obj.Arduino, obj.Pins.lineLeft));
            m = double(readDigitalPin(obj.Arduino, obj.Pins.lineMiddle));
            r = double(readDigitalPin(obj.Arduino, obj.Pins.lineRight));
        end

        function info = status(obj)
            obj.pollEncoders();
            usMm = obj.readDistanceMm();
            [t1, t2] = obj.readButtons();
            info = struct( ...
                'port', char(obj.Arduino.Port), 'board', char(obj.Arduino.Board), ...
                'x_cm', obj.Pose(1) * 100.0, 'y_cm', obj.Pose(2) * 100.0, ...
                'theta_deg', rad2deg(obj.Pose(3)), ...
                'encL', obj.EncL, 'encR', obj.EncR, 'us_mm', usMm, 't1', t1, 't2', t2);
            fprintf('GreenAgv [%s] | Pose=(%.1f, %.1f cm, %.1f deg) | Enc=%d/%d | US=%d mm | T1/T2=%d/%d\n', ...
                info.port, info.x_cm, info.y_cm, info.theta_deg, info.encL, info.encR, info.us_mm, info.t1, info.t2);
        end

        function drive(obj, leftPct, rightPct, durationSec)
            t0 = tic;
            try
                while toc(t0) < durationSec
                    if obj.stepControl(leftPct, rightPct), break; end
                end
                obj.stop();
            catch ME
                obj.stop();
                rethrow(ME);
            end
        end

        function driveDistance(obj, distCm, speedPct, maxTimeSec)
            if nargin < 3 || isempty(speedPct),   speedPct   = 45;   end
            if nargin < 4 || isempty(maxTimeSec), maxTimeSec = 15.0; end
            sgn = 1; if distCm < 0, sgn = -1; end
            cmd = sgn * abs(speedPct);
            startXY = obj.Pose(1:2);
            targetM = abs(distCm) / 100.0;
            t0 = tic;
            try
                while toc(t0) < maxTimeSec
                    if obj.stepControl(cmd, cmd), break; end
                    if hypot(obj.Pose(1) - startXY(1), obj.Pose(2) - startXY(2)) >= targetM
                        break;
                    end
                end
                obj.stop();
            catch ME
                obj.stop();
                rethrow(ME);
            end
        end

        function turnAngle(obj, angleDeg, speedPct, maxTimeSec)
            if nargin < 3 || isempty(speedPct),   speedPct   = 40;   end
            if nargin < 4 || isempty(maxTimeSec), maxTimeSec = 10.0; end
            if angleDeg >= 0
                cmdL = -abs(speedPct); cmdR = abs(speedPct);
            else
                cmdL = abs(speedPct);  cmdR = -abs(speedPct);
            end
            targetRad = deg2rad(abs(angleDeg));
            prevTh = obj.Pose(3);
            accRad = 0.0;
            t0 = tic;
            try
                while toc(t0) < maxTimeSec
                    if obj.stepControl(cmdL, cmdR), break; end
                    dTh = atan2(sin(obj.Pose(3) - prevTh), cos(obj.Pose(3) - prevTh));
                    accRad = accRad + abs(dTh);
                    prevTh = obj.Pose(3);
                    if accRad >= targetRad, break; end
                end
                obj.stop();
            catch ME
                obj.stop();
                rethrow(ME);
            end
        end

        function disconnect(obj)
            try obj.stop(); catch, end
            if obj.OwnsConnection
                if ~isempty(obj.Ultrasonic), try delete(obj.Ultrasonic); catch, end; end
                if ~isempty(obj.Arduino),    try delete(obj.Arduino);    catch, end; end
            end
            obj.Ultrasonic = [];
            obj.Arduino = [];
        end

        function delete(obj)
            obj.disconnect();
        end
    end

    methods (Access = private)
        function estop = stepControl(obj, leftPct, rightPct)
            estop = false;
            obj.pollEncoders();

            if toc(obj.LastSensorT) * 1000.0 >= obj.SensorPollMs
                obj.LastSensorT = tic;
                obj.UsHist(obj.UsIdx) = obj.readDistanceMm();
                obj.UsIdx = mod(obj.UsIdx, 3) + 1;
                usMed = median(obj.UsHist);
                if usMed >= 40 && usMed < obj.ObstacleStopMm
                    obj.ObstacleLatched = true;
                elseif usMed >= (obj.ObstacleStopMm + obj.ObstacleHystMm)
                    obj.ObstacleLatched = false;
                end
                [~, t2] = obj.readButtons();
                if t2 == 1
                    obj.stop();
                    estop = true;
                    return;
                end
            end

            if obj.ObstacleLatched && (leftPct + rightPct) > 0
                obj.stop();
            else
                obj.setMotors(leftPct, rightPct);
            end
        end

        function pollEncoders(obj)
            pL = double(readDigitalPin(obj.Arduino, obj.Pins.encLeft));
            pR = double(readDigitalPin(obj.Arduino, obj.Pins.encRight));
            dEncL = 0; dEncR = 0;
            if pL ~= obj.PrevEncPinL
                dEncL = obj.DirL;
                obj.EncL = obj.EncL + dEncL;
                obj.PrevEncPinL = pL;
            end
            if pR ~= obj.PrevEncPinR
                dEncR = obj.DirR;
                obj.EncR = obj.EncR + dEncR;
                obj.PrevEncPinR = pR;
            end
            if dEncL == 0 && dEncR == 0, return; end

            mPerEdge = (pi * (obj.WheelDiameterMm / 1000.0)) / obj.EdgesPerRev;
            dL = dEncL * mPerEdge;
            dR = dEncR * mPerEdge;
            dC = 0.5 * (dL + dR);
            dTh = (dR - dL) / (obj.WheelBaseMm / 1000.0);
            mid = obj.Pose(3) + 0.5 * dTh;
            obj.Pose(1) = obj.Pose(1) + dC * cos(mid);
            obj.Pose(2) = obj.Pose(2) + dC * sin(mid);
            obj.Pose(3) = atan2(sin(obj.Pose(3) + dTh), cos(obj.Pose(3) + dTh));
        end

        function pwm = calibratePwm(obj, reqPct)
            req = round(double(reqPct));
            if req == 0, pwm = 0; return; end
            sgn = 1; if req < 0, sgn = -1; end
            mag = min(max(abs(req), 1), 100);
            pwm = sgn * (obj.MinPwm + fix((mag * max(0, obj.MaxPwm - obj.MinPwm)) / 100));
        end

        function writeMotorDuties(obj, duties, forceWrite)
            p = obj.Pins;
            pins = {p.motorLeftFwd, p.motorLeftRev, p.motorRightFwd, p.motorRightRev};
            % Zero opposing legs first so IN1/IN2 never overlap across USB calls.
            for k = 1:4
                if duties(k) == 0 && (forceWrite || obj.LastDuty(k) ~= 0)
                    writePWMDutyCycle(obj.Arduino, pins{k}, 0);
                    obj.LastDuty(k) = 0;
                end
            end
            for k = 1:4
                if duties(k) > 0 && (forceWrite || abs(duties(k) - obj.LastDuty(k)) > 1e-4)
                    writePWMDutyCycle(obj.Arduino, pins{k}, duties(k));
                    obj.LastDuty(k) = duties(k);
                end
            end
        end
    end

    methods (Static, Access = private)
        function a = connectWithFallback(port)
            boards = {'ESP32-WROOM-DevKitV1', 'ESP32-WROOM-DevKitC'};
            lastErr = [];
            for k = 1:numel(boards)
                try
                    a = arduino(port, boards{k}, 'Libraries', {'Ultrasonic'});
                    return;
                catch ME
                    lastErr = ME;
                end
            end
            try
                a = arduino(port);
            catch
                rethrow(lastErr);
            end
        end
    end
end
