function checks = run_wire_audit(dutPort, simPort)
%RUN_WIRE_AUDIT Self-contained GPIO jumper audit between Board A (DUT) and Board B (SIM).

    CMD_ADDR   = 0x50001800u32;
    TELEM_ADDR = 0x50001804u32;

    wb_serial('connect', dutPort, 115200);
    wb_serial('connect', simPort, 115200);

    try
        wb_reg('write', simPort, CMD_ADDR, bitor(bitshift(uint32(5), 16), uint32(350)));
        wb_reg('write', dutPort, CMD_ADDR, uint32(0x11033C3C)); % mode=1, aux=3 (LEDs), L=60%, R=60%
        pause(0.30);

        simW = wb_reg('dump', simPort, TELEM_ADDR, 4);
        dutW = wb_reg('dump', dutPort, TELEM_ADDR, 4);
        wb_reg('write', dutPort, CMD_ADDR, uint32(0x10000000));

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
            wb_log(lvl, 'AUDIT', checks{k, 1}, [tag ' | ' checks{k, 3}]);
        end
        wb_serial('disconnect', 'all');
    catch ME
        wb_serial('disconnect', 'all');
        rethrow(ME);
    end
end
