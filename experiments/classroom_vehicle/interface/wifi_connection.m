function prevOut = wifi_connection(action, arg)
%WIFI_CONNECTION Cross-platform Wi-Fi helper to join GreenAGV_AP (192.168.4.1) or restore previous Wi-Fi.

    persistent savedSsid
    if nargin < 1 || isempty(action), action = 'join'; end
    ssid = 'GreenAGV_AP'; pass = 'greenagv1234'; ip = '192.168.4.1';
    prevOut = '';

    switch lower(strtrim(char(action)))
        case 'status'
            cur = active_ssid(); ok = ping_ok(ip);
            logger('normal', 'WIFI', 'STATUS', sprintf('SSID="%s" | Ping(%s)=%d', cur, ip, ok));
            prevOut = struct('ssid', cur, 'reachable', ok);

        case {'back', 'restore'}
            tgt = savedSsid;
            if nargin >= 2 && ~isempty(arg), tgt = strtrim(char(arg)); end
            if isempty(tgt), prevOut = ''; return; end
            if ispc
                system(sprintf('netsh wlan connect name="%s" >nul 2>&1', tgt));
            else
                run_unix(sprintf('nmcli connection up "%s" >/dev/null 2>&1', tgt));
            end
            for k = 1:16
                pause(0.5);
                if strcmpi(active_ssid(), tgt), prevOut = tgt; return; end
            end
            prevOut = tgt;

        case 'join'
            if ~ispc && ~isunix
                error('WifiConnection:UnsupportedPlatform', 'Wi-Fi CLI join requires Windows or Linux.');
            end
            cur = active_ssid();
            if ~isempty(cur) && ~strcmpi(cur, ssid), savedSsid = cur; end
            prevOut = savedSsid;
            if strcmpi(cur, ssid) && ping_ok(ip), return; end

            if ispc
                xml = sprintf([ ...
                    '<?xml version="1.0"?><WLANProfile xmlns="http://www.microsoft.com/networking/WLAN/profile/v1">' ...
                    '<name>%s</name><SSIDConfig><SSID><name>%s</name></SSID></SSIDConfig>' ...
                    '<connectionType>ESS</connectionType><connectionMode>manual</connectionMode><MSM><security>' ...
                    '<authEncryption><authentication>WPA2PSK</authentication><encryption>AES</encryption><useOneX>false</useOneX></authEncryption>' ...
                    '<sharedKey><keyType>passPhrase</keyType><protected>false</protected><keyMaterial>%s</keyMaterial></sharedKey>' ...
                    '</security></MSM></WLANProfile>'], ssid, ssid, pass);
                xmlFile = fullfile(tempdir, 'vehicle_wifi_profile.xml');
                fid = fopen(xmlFile, 'w', 'n', 'UTF-8'); fwrite(fid, xml, 'char'); fclose(fid);

                system(sprintf('netsh wlan add profile filename="%s" >nul 2>&1', xmlFile));
                system(sprintf('netsh wlan connect name="%s" >nul 2>&1', ssid));
            else
                [nmSt, ~] = run_unix('command -v nmcli >/dev/null 2>&1');
                if nmSt ~= 0
                    error('WifiConnection:MissingNmcli', 'nmcli is required on Linux to join "%s".', ssid);
                end
                run_unix(sprintf('nmcli device wifi connect "%s" password "%s" >/dev/null 2>&1', ssid, pass));
            end
            for k = 1:24
                pause(0.45);
                if strcmpi(active_ssid(), ssid) && ping_ok(ip)
                    logger('normal', 'WIFI', 'READY', sprintf('Joined %s (%s)', ssid, ip));
                    return;
                end
            end
            error('WifiConnection:JoinTimeout', 'Timed out joining "%s" (%s).', ssid, ip);
    end
end

function [st, out] = run_unix(cmd)
    [st, out] = system(['env -u LD_LIBRARY_PATH ' cmd]);
end

function ssid = active_ssid()
    ssid = '';
    if ispc
        [~, out] = system('netsh wlan show interfaces');
        t = regexp(out, 'Profile\s*:\s*([^\r\n]+)', 'tokens', 'once');
        if isempty(t), t = regexp(out, 'SSID\s*:\s*([^\r\n]+)', 'tokens', 'once'); end
        if ~isempty(t), ssid = strtrim(t{1}); end
    else
        [st, out] = run_unix('nmcli -t -f ACTIVE,SSID dev wifi | grep "^yes:"');
        if st == 0 && ~isempty(out)
            lines = splitlines(strtrim(string(out)));
            if ~isempty(lines) && strlength(lines(1)) > 4
                ssid = char(extractAfter(lines(1), 4));
            end
        end
    end
end

function ok = ping_ok(ip)
    if ispc
        [st, o] = system(sprintf('ping -n 1 -w 350 %s', ip));
        ok = (st == 0) && contains(o, 'TTL=', 'IgnoreCase', true);
    else
        [st, ~] = system(sprintf('ping -c 1 -W 1 %s >/dev/null 2>&1', ip));
        ok = (st == 0);
    end
end
