function prevOut = agv_wifi_join(action, arg)
%AGV_WIFI_JOIN Windows netsh helper to join GreenAGV_AP (192.168.4.1) or restore previous Wi-Fi.

    persistent savedSsid
    if nargin < 1 || isempty(action), action = 'join'; end
    ssid = 'GreenAGV_AP'; pass = 'greenagv1234'; ip = '192.168.4.1';

    switch lower(strtrim(char(action)))
        case 'status'
            cur = active_ssid(); ok = ping_ok(ip);
            wb_log('normal', 'WIFI', 'STATUS', sprintf('SSID="%s" | Ping(%s)=%d', cur, ip, ok));
            prevOut = struct('ssid', cur, 'agvReachable', ok);

        case {'back', 'restore'}
            tgt = savedSsid;
            if nargin >= 2 && ~isempty(arg), tgt = strtrim(char(arg)); end
            if isempty(tgt), prevOut = ''; return; end
            system(sprintf('netsh wlan connect name="%s" >nul 2>&1', tgt));
            for k = 1:16
                pause(0.5);
                if strcmpi(active_ssid(), tgt), prevOut = tgt; return; end
            end
            prevOut = tgt;

        case 'join'
            if ~ispc, error('WIFI:WindowsOnly', 'agv_wifi_join requires Windows netsh.'); end
            cur = active_ssid();
            if ~isempty(cur) && ~strcmpi(cur, ssid), savedSsid = cur; end
            prevOut = savedSsid;
            if strcmpi(cur, ssid) && ping_ok(ip), return; end

            xml = sprintf([ ...
                '<?xml version="1.0"?><WLANProfile xmlns="http://www.microsoft.com/networking/WLAN/profile/v1">' ...
                '<name>%s</name><SSIDConfig><SSID><name>%s</name></SSID></SSIDConfig>' ...
                '<connectionType>ESS</connectionType><connectionMode>manual</connectionMode><MSM><security>' ...
                '<authEncryption><authentication>WPA2PSK</authentication><encryption>AES</encryption><useOneX>false</useOneX></authEncryption>' ...
                '<sharedKey><keyType>passPhrase</keyType><protected>false</protected><keyMaterial>%s</keyMaterial></sharedKey>' ...
                '</security></MSM></WLANProfile>'], ssid, ssid, pass);
            xmlFile = fullfile(tempdir, 'agv_wifi_profile.xml');
            fid = fopen(xmlFile, 'w', 'n', 'UTF-8'); fwrite(fid, xml, 'char'); fclose(fid);

            system(sprintf('netsh wlan add profile filename="%s" >nul 2>&1', xmlFile));
            system(sprintf('netsh wlan connect name="%s" >nul 2>&1', ssid));
            for k = 1:24
                pause(0.45);
                if strcmpi(active_ssid(), ssid) && ping_ok(ip)
                    wb_log('normal', 'WIFI', 'READY', sprintf('Joined %s (%s)', ssid, ip));
                    return;
                end
            end
            error('WIFI:JoinTimeout', 'Timed out joining "%s" (%s).', ssid, ip);
    end
end

function ssid = active_ssid()
    ssid = '';
    [~, out] = system('netsh wlan show interfaces');
    t = regexp(out, 'Profile\s*:\s*([^\r\n]+)', 'tokens', 'once');
    if isempty(t), t = regexp(out, 'SSID\s*:\s*([^\r\n]+)', 'tokens', 'once'); end
    if ~isempty(t), ssid = strtrim(t{1}); end
end

function ok = ping_ok(ip)
    [st, o] = system(sprintf('ping -n 1 -w 350 %s', ip));
    ok = (st == 0) && contains(o, 'TTL=', 'IgnoreCase', true);
end
