#pragma once
// Green-AGV Rev 5.2a (CUAS) pinout, PWM limits, watchdogs, and kinematics constants.

#define VEHICLE_SERIAL_BAUD               460800
#define VEHICLE_ESP_NOW_CHANNEL           6
#define VEHICLE_PEER_MAC                  {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF}
#define VEHICLE_WIFI_SSID                 "GreenAGV_AP"
#define VEHICLE_WIFI_PASSWORD             "greenagv1234"
#define VEHICLE_WIFI_CHANNEL              6
#define VEHICLE_WIFI_PORT                 3333

// TC78H611 H-bridge. WARNING: GPIO12 is a boot strapping pin — keep it LOW at power-up (controls flash voltage).
#define VEHICLE_PIN_MOTOR_LEFT_FORWARD    4
#define VEHICLE_PIN_MOTOR_LEFT_REVERSE    2
#define VEHICLE_PIN_MOTOR_RIGHT_FORWARD   12
#define VEHICLE_PIN_MOTOR_RIGHT_REVERSE   13

// ITR9608 single-channel optical encoders (20 slots/rev = 40 edges/rev on CHANGE ISR).
#define VEHICLE_PIN_ENCODER_LEFT          19
#define VEHICLE_PIN_ENCODER_RIGHT         18

// Sensorboard Rev 1.0 HC-SR04 (Sens JP2 1-2 = TRIG D26, Sens JP1 1-2 = ECHO D27).
#define VEHICLE_PIN_ULTRASONIC_TRIGGER    26
#define VEHICLE_PIN_ULTRASONIC_ECHO       27

// Floor sensors & buttons. GPIO34/GPIO35 are input-only with no internal pull-up/pull-down.
#define VEHICLE_PIN_LINE_LEFT             34
#define VEHICLE_PIN_LINE_MIDDLE           32
#define VEHICLE_PIN_LINE_RIGHT            35
#define VEHICLE_PIN_BUTTON_ONE            5
#define VEHICLE_PIN_BUTTON_TWO            15

// Status LEDs: Front White = D25/D33, Rear Red = D14(Main JP4 1-2)/D23.
#define VEHICLE_PIN_LED_FRONT_LEFT        25
#define VEHICLE_PIN_LED_FRONT_RIGHT       33
#define VEHICLE_PIN_LED_REAR_RIGHT        14
#define VEHICLE_PIN_LED_REAR_LEFT         23

// GPIO32 is shared between Buzzer (Main JP3 2-3 + Sens JP5 1-2) and middle line sensor; set 0 to read LINE_MIDDLE instead.
#define VEHICLE_PIN_BUZZER                32
#define VEHICLE_BUZZER_ENABLED            1

// Motor PWM & safety cutoffs: 120 ms host watchdog + 250 ms robot watchdog = 370 ms worst-case stop (<= 400 ms budget).
#define VEHICLE_PWM_FREQUENCY_HZ          2000
#define VEHICLE_PWM_RESOLUTION_BITS       10
#define VEHICLE_MIN_PWM_LEFT              28
#define VEHICLE_MIN_PWM_RIGHT             28
#define VEHICLE_MAX_SAFE_PWM              60
#define VEHICLE_TRIM_LEFT_PERCENT         100
#define VEHICLE_TRIM_RIGHT_PERCENT        100
#define VEHICLE_SLEW_PERCENT_PER_TICK     8
#define VEHICLE_WATCHDOG_MS               250
#define VEHICLE_HOST_WATCHDOG_MS          120
#define VEHICLE_AUTO_BRAKE_MM             500
#define VEHICLE_SCAN_TURN_PERCENT         22
#define VEHICLE_ULTRASONIC_POLL_MS        60
#define VEHICLE_WHEEL_DIAMETER_MM         65.0000f
#define VEHICLE_WHEEL_BASE_MM             145.0000f
#define VEHICLE_EDGES_PER_REV             40
