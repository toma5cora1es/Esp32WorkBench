# Green-AGV MATLAB `arduino()` Controller

Standalone MATLAB controller for the CUAS **Green-AGV Rev 5.2a** robot using the official **MATLAB Support Package for Arduino Hardware (`arduino()`)**.

Everything lives in a single class, [GreenAgv.m](GreenAgv.m) — no custom C++ firmware, no CLI wrapper, and no external workbench dependencies.

## 1. One-Time ESP32 Setup (`arduinosetup`)

1. Connect the Green-AGV ESP32 via Micro-USB.
2. Run `arduinosetup` in the MATLAB Command Window.
3. Choose **USB**, board **`ESP32-WROOM-DevKitV1`**, and your COM port (e.g. `COM16`).
4. Check **`Ultrasonic`** under server libraries (leave `Motor Carrier` and `Adafruit/MotorShieldV2` unchecked).
5. Click **Program** and wait for `Success!`.

## 2. Hardware Pinout & Jumpers (Rev 5.2a)

| Subsystem | Pin | Jumper | Notes |
|---|---|---|---|
| Motor Left (`TC78H611` A) | `'D4'` (fwd), `'D2'` (rev) | Direct | PWM clamped `<= 0.60`; 18650 switch ON |
| Motor Right (`TC78H611` B) | `'D12'` (fwd), `'D13'` (rev) | Direct | `'D12'` forced LOW immediately; opposing leg zeroed before reversing |
| Encoders L / R (`ITR9608`) | `'D19'` (L), `'D18'` (R) | Direct (`74HC14D`) | 40 edges/rev, polled via `readDigitalPin` |
| HC-SR04 Ultrasonic | `'D26'` (TRIG), `'D27'` (ECHO) | Sensorboard `JP2=1-2`, `JP1=1-2` | `< 500 mm` forward auto-brake (3-sample median) |
| Buttons `T1` / `T2` | `'D5'` (`T1`), `'D15'` (`T2`) | Mainboard `JP5=1-2` | `T2` triggers immediate E-Stop in drive loops |
| Floor Sensors (optional) | `'D34'` (L), `'D32'` (M), `'D35'` (R) | Mainboard `JP1/2/3=1-2` | On-demand via `agv.readFloor()` |

## 3. Usage (MATLAB)

```matlab
agv = GreenAgv('COM16');        % or GreenAgv() to auto-detect, or GreenAgv(existingArduino)
agv.status();                   % live Pose, Encoders, Ultrasonic mm, T1/T2

agv.resetPose();
agv.drive(45, 45, 1.5);         % 45% L/R for 1.5 s (obstacle stop + T2 E-Stop)
agv.driveDistance(40, 45);      % +40 cm straight
agv.turnAngle(90, 40);          % +90 deg CCW

[l, m, r] = agv.readFloor();    % optional floor sensors
agv.stop();
agv.disconnect();
```
