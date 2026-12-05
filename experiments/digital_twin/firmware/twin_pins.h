#pragma once
// Hardware-in-the-Loop Digital Twin Pinout (Board A = Device, Board B = Simulator, 1:1 Rev 5.2a wiring).

// Board A (Device under test): matches Green-AGV Rev 5.2a pinout (note GPIO12 strapping pin & GPIO34/35 input-only).
#define TWIN_PIN_MOTOR_LEFT_FORWARD       4
#define TWIN_PIN_MOTOR_LEFT_REVERSE       2
#define TWIN_PIN_MOTOR_RIGHT_FORWARD      12
#define TWIN_PIN_MOTOR_RIGHT_REVERSE      13
#define TWIN_PIN_ENCODER_LEFT             19
#define TWIN_PIN_ENCODER_RIGHT            18
#define TWIN_PIN_ULTRASONIC_TRIGGER       26
#define TWIN_PIN_ULTRASONIC_ECHO          27
#define TWIN_PIN_LINE_LEFT                34
#define TWIN_PIN_LINE_MIDDLE              32
#define TWIN_PIN_LINE_RIGHT               35
#define TWIN_PIN_BUTTON_ONE               5
#define TWIN_PIN_BUTTON_TWO               15
#define TWIN_PIN_LED_FRONT_LEFT           25
#define TWIN_PIN_LED_FRONT_RIGHT          33
#define TWIN_PIN_LED_REAR_RIGHT           14
#define TWIN_PIN_LED_REAR_LEFT            23

#define TWIN_PWM_FREQUENCY_HZ             2000
#define TWIN_PWM_RESOLUTION_BITS          10
#define TWIN_WHEEL_DIAMETER_MM            65.0000f
#define TWIN_WHEEL_BASE_MM                145.0000f
#define TWIN_TICKS_PER_REV                40

// Board B (Simulator): mirrors Board A pins with directions reversed.
// GPIO16/17 replace GPIO34/35 because ESP32 34/35 are input-only and Simulator must drive line-sensor outputs.
#define SIMULATOR_PIN_LINE_LEFT_OUT       16
#define SIMULATOR_PIN_LINE_MIDDLE_OUT     32
#define SIMULATOR_PIN_LINE_RIGHT_OUT      17
#define SIMULATOR_PIN_BUTTON_ONE_OUT      5
#define SIMULATOR_PIN_BUTTON_TWO_OUT      15
#define SIMULATOR_PIN_ENCODER_LEFT_OUT    19
#define SIMULATOR_PIN_ENCODER_RIGHT_OUT   18
#define SIMULATOR_PIN_ULTRASONIC_TRIG_IN  26
#define SIMULATOR_PIN_ULTRASONIC_ECHO_OUT 27
#define SIMULATOR_PIN_MOTOR_LEFT_FWD_IN   4
#define SIMULATOR_PIN_MOTOR_LEFT_REV_IN   2
#define SIMULATOR_PIN_MOTOR_RIGHT_FWD_IN  12
#define SIMULATOR_PIN_MOTOR_RIGHT_REV_IN  13
#define SIMULATOR_PIN_LED_FRONT_LEFT_IN   25
#define SIMULATOR_PIN_LED_FRONT_RIGHT_IN  33
#define SIMULATOR_PIN_LED_REAR_RIGHT_IN   14
#define SIMULATOR_PIN_LED_REAR_LEFT_IN    23
