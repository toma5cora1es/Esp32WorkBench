function checks = wire_audit(devicePort, simulatorPort)
%WIRE_AUDIT Self-contained GPIO jumper audit between Board A (Device) and Board B (Simulator).

    CMD_ADDR   = 0x50001800u32;
    TELEM_ADDR = 0x50001804u32;

    serial_link('connect', devicePort, 115200);
    serial_link('connect', simulatorPort, 115200);

    try
        registers('write', simulatorPort, CMD_ADDR, bitor(bitshift(uint32(5), 16), uint32(350)));
        registers('write', devicePort, CMD_ADDR, uint32(0x11033C3C));
        pause(0.30);

        simW = registers('dump', simulatorPort, TELEM_ADDR, 4);
        dutW = registers('dump', devicePort, TELEM_ADDR, 4);
        registers('write', devicePort, CMD_ADDR, uint32(0x10000000));

        pwmL  = double(typecast(uint16(bitshift(simW(1), -16)), 'int16'));
        pwmR  = double(typecast(uint16(bitand(simW(1), 65535)), 'int16'));
        freqL = double(bitshift(simW(2), -16));
        freqR = double(bitand(simW(2), 65535));
        leds  = double(bitand(bitshift(simW(3), -16), 15));
        trig  = double(bitand(simW(3), 65535));
        usMm  = double(bitshift(dutW(2), -16));
        lineM = double(bitand(bitshift(dutW(2), -8), 7));

        checks = {
            'Motor L PWM (D4)',   abs(pwmL - 60) <= 5 && freqL > 1500, sprintf('%d%% @ %d Hz', pwmL, freqL);
            'Motor R PWM (D12)',  abs(pwmR - 60) <= 5 && freqR > 1500, sprintf('%d%% @ %d Hz', pwmR, freqR);
            'LEDs (FL/FR/RR/RL)', leds == 15,                          sprintf('Mask=0x%X', leds);
            'Line L/M/R',         lineM == 5,                          sprintf('Read=%s', dec2bin(lineM, 3));
            'Sonar (D26/D27)',    trig > 0 && abs(usMm - 350) <= 35,   sprintf('Trig=%d Meas=%d mm', trig, usMm)
        };

        for k = 1:size(checks, 1)
            lvl = 'error'; tag = 'FAIL';
            if checks{k, 2}, lvl = 'normal'; tag = 'PASS'; end
            logger(lvl, 'AUDIT', checks{k, 1}, [tag ' | ' checks{k, 3}]);
        end
        serial_link('disconnect', 'all');
    catch ME
        serial_link('disconnect', 'all');
        rethrow(ME);
    end
end
