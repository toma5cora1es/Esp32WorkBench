#pragma once
// Green-AGV real-time hardware core: encoder/ultrasonic ISRs, 6-state safety FSM,
// PWM slew limiting, midpoint differential odometry, and RTC mailbox telemetry.
#include <Arduino.h>
#include <math.h>
#include <serial_register.h>
#include "vehicle_pins.h"
#include "driver/gpio.h"
#include "esp_timer.h"

enum VehicleState : uint8_t {
    STATE_INITIALIZING   = 0,
    STATE_IDLE_SAFE      = 1,
    STATE_MANUAL_DRIVE   = 2,
    STATE_SCAN           = 3,
    STATE_OBSTACLE_STOP  = 4,
    STATE_WATCHDOG_FAULT = 5
};

static volatile uint32_t* const VEHICLE_REG_COMMAND   = mailbox_pointer(0);
static volatile uint32_t* const VEHICLE_REG_TELEMETRY = mailbox_pointer(1);
static volatile uint32_t* const VEHICLE_REG_RTT       = mailbox_pointer(5);
static volatile uint32_t* const VEHICLE_REG_AGE       = mailbox_pointer(6);
static volatile uint32_t* const VEHICLE_REG_STATS     = mailbox_pointer(7);

// Spinlock protecting variables shared between dual-core ISRs and loop().
static portMUX_TYPE _vehicleMux = portMUX_INITIALIZER_UNLOCKED;
static volatile int32_t  _encoderLeft = 0, _encoderRight = 0;
// Single-channel optical encoders lack quadrature B, so direction is inferred from last PWM sign.
static volatile int8_t   _directionLeft = 1, _directionRight = 1;
static volatile int64_t  _echoRiseUs = 0;
static volatile uint32_t _echoDurUs = 0;

// IRAM_ATTR keeps ISRs in SRAM so interrupts keep running even during flash cache misses.
static void IRAM_ATTR _isr_encoder_left() {
    portENTER_CRITICAL_ISR(&_vehicleMux);
    _encoderLeft += _directionLeft;
    portEXIT_CRITICAL_ISR(&_vehicleMux);
}

static void IRAM_ATTR _isr_encoder_right() {
    portENTER_CRITICAL_ISR(&_vehicleMux);
    _encoderRight += _directionRight;
    portEXIT_CRITICAL_ISR(&_vehicleMux);
}

static void IRAM_ATTR _isr_ultrasonic_echo() {
    int level = gpio_get_level((gpio_num_t)VEHICLE_PIN_ULTRASONIC_ECHO);
    int64_t nowUs = esp_timer_get_time();
    if (level == 1) {
        _echoRiseUs = nowUs;
    } else if (_echoRiseUs > 0) {
        uint32_t duration = (uint32_t)(nowUs - _echoRiseUs);
        _echoRiseUs = 0;
        portENTER_CRITICAL_ISR(&_vehicleMux);
        _echoDurUs = duration;
        portEXIT_CRITICAL_ISR(&_vehicleMux);
    }
}

static uint16_t _ultrasonicHist[3] = {3000, 3000, 3000};
static uint8_t  _ultrasonicIdx = 0, _velocityWinIdx = 0;
static float    _posX = 0.0f, _posY = 0.0f, _headingRad = 0.0f, _distWindow[5] = {0};
static int32_t  _prevEncoderLeft = 0, _prevEncoderRight = 0;
static int16_t  _curPwmLeft = 0, _curPwmRight = 0, _velMillimetersPerSec = 0;
static uint32_t _lastCtrlMs = 0, _lastTrigMs = 0, _faultEnterMs = 0;
static bool     _watchdogLatched = false, _obstacleLatched = false;

// 3-sample median filter rejects single-ping ultrasonic outliers without lagging response.
static inline uint16_t _median3(uint16_t a, uint16_t b, uint16_t c) {
    if (a > b) { uint16_t t = a; a = b; b = t; }
    if (b > c) { uint16_t t = b; b = c; c = t; }
    if (a > b) { uint16_t t = a; a = b; b = t; }
    return b;
}

// Map 1..100% speed request linearly onto [minPwm, VEHICLE_MAX_SAFE_PWM] to skip motor stall deadband.
static inline int _calibrated_pwm(int8_t reqPct, int minPwm, int trimPct) {
    if (reqPct == 0) return 0;
    int sign = (reqPct > 0) ? 1 : -1;
    int mag  = constrain(abs((int)reqPct), 1, 100);
    int pwm  = minPwm + (mag * max(0, VEHICLE_MAX_SAFE_PWM - minPwm)) / 100;
    return sign * constrain((pwm * trimPct) / 100, 0, VEHICLE_MAX_SAFE_PWM);
}

// Drive one TC78H611 H-bridge channel (coast on 0%) and record signed encoder direction.
static inline void _drive_motor_pair(int pinForward, int pinReverse, int pct, volatile int8_t& dirFlag) {
    uint32_t maxDuty = (1UL << VEHICLE_PWM_RESOLUTION_BITS) - 1;
    uint32_t duty = (uint32_t)((abs(pct) * (int32_t)maxDuty) / 100);
    if (pct > 0)      { dirFlag = 1;  ledcWrite(pinForward, duty); ledcWrite(pinReverse, 0); }
    else if (pct < 0) { dirFlag = -1; ledcWrite(pinForward, 0);    ledcWrite(pinReverse, duty); }
    else              { ledcWrite(pinForward, 0); ledcWrite(pinReverse, 0); }
}

static inline void _set_buzzer(bool on) {
#if defined(VEHICLE_BUZZER_ENABLED) && (VEHICLE_BUZZER_ENABLED == 1)
    uint32_t maxDuty = (1UL << VEHICLE_PWM_RESOLUTION_BITS) - 1;
    ledcWrite(VEHICLE_PIN_BUZZER, on ? ((maxDuty * 40UL) / 100UL) : 0UL);
#else
    (void)on;
#endif
}

// Harvest previous HC-SR04 echo on a 60 ms cadence (avoids acoustic cross-echo) and emit a new trigger.
static inline void _poll_ultrasonic(uint32_t nowMs) {
    if (nowMs - _lastTrigMs < VEHICLE_ULTRASONIC_POLL_MS) return;
    _lastTrigMs = nowMs;

    uint32_t durUs;
    portENTER_CRITICAL(&_vehicleMux);
    durUs = _echoDurUs;
    _echoDurUs = 0; // clear so missing echoes become 3000 mm instead of freezing
    portEXIT_CRITICAL(&_vehicleMux);

    // Distance mm = (echo_us * 343 m/s) / 2000 (factor of 2 for sound round-trip).
    uint16_t rawMm = (uint16_t)((durUs * 343UL) / 2000UL);
    if (rawMm < 20 || rawMm > 3000) rawMm = 3000;
    _ultrasonicHist[_ultrasonicIdx] = rawMm;
    _ultrasonicIdx = (_ultrasonicIdx + 1) % 3;

    digitalWrite(VEHICLE_PIN_ULTRASONIC_TRIGGER, LOW);
    delayMicroseconds(2);
    digitalWrite(VEHICLE_PIN_ULTRASONIC_TRIGGER, HIGH);
    delayMicroseconds(12);
    digitalWrite(VEHICLE_PIN_ULTRASONIC_TRIGGER, LOW);
}

// Magic nibble 0xF clears encoders, odometry, and fault latches, then clears magic to 0x1 (one-shot).
static inline void _reset_pose_and_faults(uint32_t cmd) {
    if (((cmd >> 28) & 0x0F) != 0x0F) return;
    portENTER_CRITICAL(&_vehicleMux);
    _encoderLeft = 0; _encoderRight = 0;
    portEXIT_CRITICAL(&_vehicleMux);
    _prevEncoderLeft = 0; _prevEncoderRight = 0;
    _posX = 0.0f; _posY = 0.0f; _headingRad = 0.0f;
    for (int i = 0; i < 5; i++) _distWindow[i] = 0.0f;
    _watchdogLatched = false; _obstacleLatched = false;
    *VEHICLE_REG_COMMAND = (cmd & 0x0FFFFFFFUL) | 0x10000000UL;
}

// Latch obstacle (<500 mm with 30 mm hysteresis) and link watchdog fault while armed.
static inline void _update_safety_latches(uint32_t nowMs, uint16_t usMm, bool linkSeen, uint32_t linkAgeMs, uint8_t mode, uint8_t btn1) {
    if (usMm >= 40 && usMm < VEHICLE_AUTO_BRAKE_MM) _obstacleLatched = true;
    else if (usMm >= (VEHICLE_AUTO_BRAKE_MM + 30))  _obstacleLatched = false;

    bool linkExpired = linkSeen && (linkAgeMs > VEHICLE_WATCHDOG_MS);
    bool wasArmed    = (mode == STATE_MANUAL_DRIVE || mode == STATE_SCAN);
    if (linkExpired && wasArmed) {
        if (!_watchdogLatched) _faultEnterMs = nowMs;
        _watchdogLatched = true;
    } else if (!linkExpired && _watchdogLatched && (mode == STATE_IDLE_SAFE || mode == STATE_INITIALIZING || btn1 == HIGH)) {
        _watchdogLatched = false;
    }
}

// Arbitrate FSM state priority (Watchdog > E-Stop/Idle > Obstacle Stop > Drive/Scan) and compute PWM targets.
static inline uint8_t _evaluate_fsm(bool linkSeen, uint8_t mode, uint8_t btn2, int8_t reqL, int8_t reqR, int& tgtL, int& tgtR) {
    tgtL = 0; tgtR = 0;
    if (_watchdogLatched) return STATE_WATCHDOG_FAULT;
    if (!linkSeen || btn2 == HIGH || mode == STATE_INITIALIZING || mode == STATE_IDLE_SAFE) return STATE_IDLE_SAFE;

    if (mode == STATE_MANUAL_DRIVE) {
        if (_obstacleLatched && (reqL + reqR) > 0) return STATE_OBSTACLE_STOP;
        tgtL = _calibrated_pwm(reqL, VEHICLE_MIN_PWM_LEFT, VEHICLE_TRIM_LEFT_PERCENT);
        tgtR = _calibrated_pwm(reqR, VEHICLE_MIN_PWM_RIGHT, VEHICLE_TRIM_RIGHT_PERCENT);
        return STATE_MANUAL_DRIVE;
    }

    if (mode == STATE_SCAN) {
        int8_t scanL = (reqL != 0 || reqR != 0) ? reqL : (int8_t)(-VEHICLE_SCAN_TURN_PERCENT);
        int8_t scanR = (reqL != 0 || reqR != 0) ? reqR : (int8_t)(VEHICLE_SCAN_TURN_PERCENT);
        tgtL = _calibrated_pwm(scanL, VEHICLE_MIN_PWM_LEFT, VEHICLE_TRIM_LEFT_PERCENT);
        tgtR = _calibrated_pwm(scanR, VEHICLE_MIN_PWM_RIGHT, VEHICLE_TRIM_RIGHT_PERCENT);
        return STATE_SCAN;
    }

    return STATE_IDLE_SAFE;
}

// Cut motors immediately in stop/fault states; otherwise slew-ramp to avoid chassis brownouts.
static inline void _apply_motor_slew(uint8_t state, int tgtL, int tgtR) {
    if (state == STATE_IDLE_SAFE || state == STATE_OBSTACLE_STOP || state == STATE_WATCHDOG_FAULT) {
        _curPwmLeft = 0; _curPwmRight = 0;
    } else {
        _curPwmLeft  = (int16_t)constrain(tgtL, _curPwmLeft - VEHICLE_SLEW_PERCENT_PER_TICK, _curPwmLeft + VEHICLE_SLEW_PERCENT_PER_TICK);
        _curPwmRight = (int16_t)constrain(tgtR, _curPwmRight - VEHICLE_SLEW_PERCENT_PER_TICK, _curPwmRight + VEHICLE_SLEW_PERCENT_PER_TICK);
    }
    _drive_motor_pair(VEHICLE_PIN_MOTOR_LEFT_FORWARD, VEHICLE_PIN_MOTOR_LEFT_REVERSE, _curPwmLeft, _directionLeft);
    _drive_motor_pair(VEHICLE_PIN_MOTOR_RIGHT_FORWARD, VEHICLE_PIN_MOTOR_RIGHT_REVERSE, _curPwmRight, _directionRight);
}

static inline bool _update_indicators(uint32_t nowMs, uint8_t state, uint8_t aux) {
    bool blinkSlow = ((nowMs / 250UL) % 2UL) == 0;
    bool blinkFast = ((nowMs / 125UL) % 2UL) == 0;
    bool frontLed = (aux & 0x01) != 0, rearLed = (aux & 0x02) != 0, buzzer = (aux & 0x04) != 0;

    if (state == STATE_MANUAL_DRIVE)        { frontLed = true; if (_curPwmLeft < 0 && _curPwmRight < 0) rearLed = true; }
    else if (state == STATE_SCAN)           { frontLed = _obstacleLatched ? blinkFast : blinkSlow; if (_obstacleLatched) buzzer = blinkFast; }
    else if (state == STATE_OBSTACLE_STOP)  { rearLed = true; buzzer = blinkSlow; }
    else if (state == STATE_WATCHDOG_FAULT) { frontLed = false; rearLed = blinkFast; if ((nowMs - _faultEnterMs) < 450UL) buzzer = blinkFast; }

    digitalWrite(VEHICLE_PIN_LED_FRONT_LEFT, frontLed ? HIGH : LOW);
    digitalWrite(VEHICLE_PIN_LED_FRONT_RIGHT, frontLed ? HIGH : LOW);
    digitalWrite(VEHICLE_PIN_LED_REAR_RIGHT, rearLed ? HIGH : LOW);
    digitalWrite(VEHICLE_PIN_LED_REAR_LEFT, rearLed ? HIGH : LOW);
    _set_buzzer(buzzer);
    return buzzer;
}

// Differential-drive midpoint integration + 5-tick (100 ms) rolling average speed in mm/s.
static inline void _update_odometry(int32_t& encLOut, int32_t& encROut) {
    int32_t encL, encR;
    portENTER_CRITICAL(&_vehicleMux);
    encL = _encoderLeft; encR = _encoderRight;
    portEXIT_CRITICAL(&_vehicleMux);

    float mPerEdge = (3.1415926f * (VEHICLE_WHEEL_DIAMETER_MM / 1000.0f)) / (float)VEHICLE_EDGES_PER_REV;
    float dL = (float)(encL - _prevEncoderLeft) * mPerEdge;
    float dR = (float)(encR - _prevEncoderRight) * mPerEdge;
    _prevEncoderLeft = encL; _prevEncoderRight = encR;

    float dC  = 0.5f * (dL + dR);
    float dTh = (dR - dL) / (VEHICLE_WHEEL_BASE_MM / 1000.0f);
    float mid = _headingRad + 0.5f * dTh;
    _posX += dC * cosf(mid);
    _posY += dC * sinf(mid);
    _headingRad = atan2f(sinf(_headingRad + dTh), cosf(_headingRad + dTh));

    _distWindow[_velocityWinIdx] = dC;
    _velocityWinIdx = (_velocityWinIdx + 1) % 5;
    _velMillimetersPerSec = (int16_t)(((_distWindow[0] + _distWindow[1] + _distWindow[2] + _distWindow[3] + _distWindow[4]) / 0.100f) * 1000.0f);

    encLOut = encL;
    encROut = encR;
}

// Pack TELEMETRY[0..3]: [encL|encR], [us_mm|mask|fsm], [x_mm|y_mm], [theta_mrad|vel_mms].
static inline void _publish_telemetry(int32_t encL, int32_t encR, uint16_t usMm,
                                      uint8_t lineL, uint8_t lineM, uint8_t lineR,
                                      uint8_t btn1, uint8_t btn2, bool buzzer, uint8_t state) {
    uint8_t mask = (lineL << 2) | (lineM << 1) | lineR | (btn1 << 3) | (btn2 << 4) | (buzzer ? 0x20 : 0x00);
    VEHICLE_REG_TELEMETRY[0] = ((uint32_t)(uint16_t)(int16_t)encL << 16) | (uint16_t)(int16_t)encR;
    VEHICLE_REG_TELEMETRY[1] = ((uint32_t)usMm << 16) | ((uint32_t)mask << 8) | state;
    VEHICLE_REG_TELEMETRY[2] = ((uint32_t)(uint16_t)(int16_t)(_posX * 1000.0f) << 16) | (uint16_t)(int16_t)(_posY * 1000.0f);
    VEHICLE_REG_TELEMETRY[3] = ((uint32_t)(uint16_t)(int16_t)(_headingRad * 1000.0f) << 16) | (uint16_t)_velMillimetersPerSec;
}

static inline void vehicle_hardware_init() {
    // 1. Seed safe RTC mailbox defaults before interrupts or MATLAB host attach.
    *VEHICLE_REG_COMMAND = 0x11000000UL;
    for (int i = 0; i < 4; i++) VEHICLE_REG_TELEMETRY[i] = 0;
    VEHICLE_REG_TELEMETRY[1] = (3000UL << 16) | (uint32_t)STATE_IDLE_SAFE;
    *VEHICLE_REG_RTT = 0;
    *VEHICLE_REG_AGE = 9999;
    *VEHICLE_REG_STATS = 0;

    // 2. Configure digital LEDs, HC-SR04 pins, floor sensors, buttons, and encoders.
    pinMode(VEHICLE_PIN_LED_FRONT_LEFT, OUTPUT);
    pinMode(VEHICLE_PIN_LED_FRONT_RIGHT, OUTPUT);
    pinMode(VEHICLE_PIN_LED_REAR_RIGHT, OUTPUT);
    pinMode(VEHICLE_PIN_LED_REAR_LEFT, OUTPUT);
    pinMode(VEHICLE_PIN_ULTRASONIC_TRIGGER, OUTPUT);
    digitalWrite(VEHICLE_PIN_ULTRASONIC_TRIGGER, LOW);
    pinMode(VEHICLE_PIN_ULTRASONIC_ECHO, INPUT_PULLDOWN);
    pinMode(VEHICLE_PIN_LINE_LEFT, INPUT);
    pinMode(VEHICLE_PIN_LINE_RIGHT, INPUT);
#if defined(VEHICLE_BUZZER_ENABLED) && (VEHICLE_BUZZER_ENABLED == 1)
    ledcAttach(VEHICLE_PIN_BUZZER, VEHICLE_PWM_FREQUENCY_HZ, VEHICLE_PWM_RESOLUTION_BITS);
    ledcWrite(VEHICLE_PIN_BUZZER, 0);
#else
    pinMode(VEHICLE_PIN_LINE_MIDDLE, INPUT);
#endif
    pinMode(VEHICLE_PIN_BUTTON_ONE, INPUT_PULLDOWN);
    pinMode(VEHICLE_PIN_BUTTON_TWO, INPUT_PULLDOWN);
    pinMode(VEHICLE_PIN_ENCODER_LEFT, INPUT_PULLDOWN);
    pinMode(VEHICLE_PIN_ENCODER_RIGHT, INPUT_PULLDOWN);

    // 3. Attach LEDC PWM channels (Core 3.x ledcAttach binds pins directly) and drive zero torque.
    ledcAttach(VEHICLE_PIN_MOTOR_LEFT_FORWARD, VEHICLE_PWM_FREQUENCY_HZ, VEHICLE_PWM_RESOLUTION_BITS);
    ledcAttach(VEHICLE_PIN_MOTOR_LEFT_REVERSE, VEHICLE_PWM_FREQUENCY_HZ, VEHICLE_PWM_RESOLUTION_BITS);
    ledcAttach(VEHICLE_PIN_MOTOR_RIGHT_FORWARD, VEHICLE_PWM_FREQUENCY_HZ, VEHICLE_PWM_RESOLUTION_BITS);
    ledcAttach(VEHICLE_PIN_MOTOR_RIGHT_REVERSE, VEHICLE_PWM_FREQUENCY_HZ, VEHICLE_PWM_RESOLUTION_BITS);
    _drive_motor_pair(VEHICLE_PIN_MOTOR_LEFT_FORWARD, VEHICLE_PIN_MOTOR_LEFT_REVERSE, 0, _directionLeft);
    _drive_motor_pair(VEHICLE_PIN_MOTOR_RIGHT_FORWARD, VEHICLE_PIN_MOTOR_RIGHT_REVERSE, 0, _directionRight);

    // 4. Arm edge interrupts for both wheel encoders and ultrasonic echo.
    attachInterrupt(VEHICLE_PIN_ENCODER_LEFT, _isr_encoder_left, CHANGE);
    attachInterrupt(VEHICLE_PIN_ENCODER_RIGHT, _isr_encoder_right, CHANGE);
    attachInterrupt(VEHICLE_PIN_ULTRASONIC_ECHO, _isr_ultrasonic_echo, CHANGE);
}

// Returns true when 20ms control tick ran; sets activeStateOut.
static inline bool vehicle_hardware_step(uint32_t nowMs, bool linkSeen, uint32_t linkAgeMs, uint8_t& activeStateOut) {
    _poll_ultrasonic(nowMs);

    if (nowMs - _lastCtrlMs < 20) return false;
    _lastCtrlMs = nowMs;

    uint32_t cmd = *VEHICLE_REG_COMMAND;
    uint8_t mode = (cmd >> 24) & 0x0F;
    uint8_t aux  = (cmd >> 16) & 0xFF;
    int8_t  reqL = (int8_t)((cmd >> 8) & 0xFF);
    int8_t  reqR = (int8_t)(cmd & 0xFF);

    _reset_pose_and_faults(cmd);

    uint8_t lineL = digitalRead(VEHICLE_PIN_LINE_LEFT);
#if defined(VEHICLE_BUZZER_ENABLED) && (VEHICLE_BUZZER_ENABLED == 1)
    uint8_t lineM = 0;
#else
    uint8_t lineM = digitalRead(VEHICLE_PIN_LINE_MIDDLE);
#endif
    uint8_t lineR = digitalRead(VEHICLE_PIN_LINE_RIGHT);
    uint8_t btn1  = digitalRead(VEHICLE_PIN_BUTTON_ONE);
    uint8_t btn2  = digitalRead(VEHICLE_PIN_BUTTON_TWO);

    uint16_t usMm = _median3(_ultrasonicHist[0], _ultrasonicHist[1], _ultrasonicHist[2]);
    _update_safety_latches(nowMs, usMm, linkSeen, linkAgeMs, mode, btn1);

    int tgtL = 0, tgtR = 0;
    uint8_t st = _evaluate_fsm(linkSeen, mode, btn2, reqL, reqR, tgtL, tgtR);
    _apply_motor_slew(st, tgtL, tgtR);
    bool buzzer = _update_indicators(nowMs, st, aux);

    int32_t encL = 0, encR = 0;
    _update_odometry(encL, encR);
    _publish_telemetry(encL, encR, usMm, lineL, lineM, lineR, btn1, btn2, buzzer, st);
    activeStateOut = st;
    return true;
}
