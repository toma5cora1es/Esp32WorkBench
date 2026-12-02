#pragma once
// Green-AGV Rev 5.2a (Carinthia UAS) Hardware & Calibration Constants

#define AGV_SERIAL_BAUD       460800
#define AGV_ESPNOW_CH         6
#define AGV_PEER_MAC          {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF}
#define AGV_WIFI_SSID         "GreenAGV_AP"
#define AGV_WIFI_PASS         "greenagv1234"
#define AGV_WIFI_CH           6
#define AGV_WIFI_PORT         3333

// TC78H611 H-bridge: Left=D4(fwd)/D2(rev), Right=D12(fwd)/D13(rev)
#define AGV_PIN_MOT_L_A       4
#define AGV_PIN_MOT_L_B       2
#define AGV_PIN_MOT_R_A       12
#define AGV_PIN_MOT_R_B       13

// ITR9608 optical encoders (20 slots/rev = 40 edges/rev on CHANGE ISR)
#define AGV_PIN_ENC_L         19
#define AGV_PIN_ENC_R         18

// Sensorboard Rev 1.0 HC-SR04 (Schematic p.8 & MATLAB ultrasonic('D26','D27'):
//   Sens JP2 1-2 = TRIG D26, Sens JP1 1-2 = ECHO D27)
#define AGV_PIN_US_TRIG       26
#define AGV_PIN_US_ECHO       27

// Floor sensors & Pushbuttons (Main JP5 1-2 = T2 E-Stop D15)
#define AGV_PIN_LINE_L        34
#define AGV_PIN_LINE_M        32
#define AGV_PIN_LINE_R        35
#define AGV_PIN_BTN_T1        5
#define AGV_PIN_BTN_T2        15

// Status LEDs: Front White = D25/D33, Rear Red = D14(Main JP4 1-2)/D23
#define AGV_PIN_LED_FL        25
#define AGV_PIN_LED_FR        33
#define AGV_PIN_LED_RR        14
#define AGV_PIN_LED_RL        23

// Sensorboard Buzzer on D32 (Main JP3 2-3 + Sens JP5 1-2)
#define AGV_PIN_BUZZER        32
#define AGV_BUZZER_EN         1

// Motor PWM, Safety Cutoffs (<= 400 ms total), and Kinematics
#define AGV_PWM_FREQ_HZ       2000
#define AGV_PWM_RES_BITS      10
#define AGV_MIN_PWM_L         28
#define AGV_MIN_PWM_R         28
#define AGV_MAX_SAFE_PWM      60
#define AGV_TRIM_L_PCT        100
#define AGV_TRIM_R_PCT        100
#define AGV_SLEW_PCT_TICK     8
#define AGV_WATCHDOG_MS       250
#define AGV_HOST_WATCHDOG_MS  120
#define AGV_AUTO_BRAKE_MM     500
#define AGV_SCAN_TURN_PCT     22
#define AGV_US_POLL_MS        60
#define AGV_WHEEL_DIAM_MM     65.0000f
#define AGV_WHEEL_BASE_MM     145.0000f
#define AGV_EDGES_PER_REV     40
