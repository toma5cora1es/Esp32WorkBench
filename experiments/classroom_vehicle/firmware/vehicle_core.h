#pragma once
// Green-AGV real-time hardware core: encoder/ultrasonic ISRs, 6-state safety FSM,
// PWM slew limiting, midpoint differential odometry, and plain-variable RTC mailbox telemetry.
#include <Arduino.h>
#include <math.h>
#include "vehicle_pins.h"
#include "vehicle_mailbox.h"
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
static uint32_t _lastCtrlMs = 0, _lastTrigMs = 0;
static bool     _watchdogLatched = false, _obstacleLatched = false;

// 3-sample median filter rejects single-ping ultrasonic outliers without lagging response.
static inline uint16_t _median3(uint16_t a, uint16_t b, uint16_t c) {
    if (a > b) { uint16_t t = a; a = b; b = t; }
    if (b > c) { uint16_t t = b; b = c; c = t; }
    if (a > b) { uint16_t t = a; a = b; b = t; }
    return b;
}

// Map 1..100% speed request linearly onto [minPwm, VEHICLE_MAX_SAFE_PWM] to skip motor stall deadband.
static inline int _calibrated_pwm(int32_t reqPct, int minPwm, int trimPct) {
    if (reqPct == 0) return 0;
    int sign = (reqPct > 0) ? 1 : -1;
    int mag  = constrain(abs((int)reqPct), 1, 100);
    int pwm  = minPwm + (mag * max(0, VEHICLE_MAX_SAFE_PWM - minPwm)) / 100;
    return sign * constrain((pwm * trimPct) / 100, 0, VEHICLE_MAX_SAFE_PWM);
}

// Drive one TC78H611 H-bridge channel (coast on 0%) and record signed encoder direction.
static inline void _drive_motor_pair(int pinForward, int pinReverse, int pct, volatile int8_t& dirFlag) {
    uint32_t duty = (uint32_t)((abs(pct) * VEHICLE_PWM_MAX_DUTY) / 100);
    if (pct > 0)      { dirFlag = 1;  ledcWrite(pinForward, duty); ledcWrite(pinReverse, 0); }
    else if (pct < 0) { dirFlag = -1; ledcWrite(pinForward, 0);    ledcWrite(pinReverse, duty); }
    else              { ledcWrite(pinForward, 0); ledcWrite(pinReverse, 0); }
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

// When MATLAB sets resetFlag == 1, clear encoders, odometry, and fault latches once.
static inline void _reset_pose_and_faults() {
    if (VEHICLE_MAILBOX->resetFlag != 1) return;
    portENTER_CRITICAL(&_vehicleMux);
    _encoderLeft = 0;
    _encoderRight = 0;
    portEXIT_CRITICAL(&_vehicleMux);
    _prevEncoderLeft = 0;
    _prevEncoderRight = 0;
    _posX = 0.0f;
    _posY = 0.0f;
    _headingRad = 0.0f;
    for (int i = 0; i < 5; i++) _distWindow[i] = 0.0f;
    _watchdogLatched = false;
    _obstacleLatched = false;
    VEHICLE_MAILBOX->resetFlag = 0;
}

// Latch obstacle (<500 mm with 30 mm hysteresis) and link watchdog fault while armed.
static inline void _update_safety_latches(uint16_t usMm, bool linkSeen, uint32_t linkAgeMs, int32_t mode, int32_t btn1) {
    if (usMm >= 40 && usMm < VEHICLE_AUTO_BRAKE_MM) _obstacleLatched = true;
    else if (usMm >= (VEHICLE_AUTO_BRAKE_MM + 30))  _obstacleLatched = false;

    bool linkExpired = linkSeen && (linkAgeMs > VEHICLE_WATCHDOG_MS);
    bool wasArmed    = (mode == STATE_MANUAL_DRIVE || mode == STATE_SCAN);
    if (linkExpired && wasArmed) {
        _watchdogLatched = true;
    } else if (!linkExpired && _watchdogLatched && (mode == STATE_IDLE_SAFE || mode == STATE_INITIALIZING || btn1 == HIGH)) {
        _watchdogLatched = false;
    }
}

// Arbitrate FSM state priority (Watchdog > E-Stop/Idle > Obstacle Stop > Drive/Scan) and compute PWM targets.
static inline uint8_t _evaluate_fsm(bool linkSeen, int32_t mode, int32_t btn2, int32_t reqL, int32_t reqR, int& tgtL, int& tgtR) {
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
        int32_t scanL = (reqL != 0 || reqR != 0) ? reqL : -VEHICLE_SCAN_TURN_PERCENT;
        int32_t scanR = (reqL != 0 || reqR != 0) ? reqR :  VEHICLE_SCAN_TURN_PERCENT;
        tgtL = _calibrated_pwm(scanL, VEHICLE_MIN_PWM_LEFT, VEHICLE_TRIM_LEFT_PERCENT);
        tgtR = _calibrated_pwm(scanR, VEHICLE_MIN_PWM_RIGHT, VEHICLE_TRIM_RIGHT_PERCENT);
        return STATE_SCAN;
    }

    return STATE_IDLE_SAFE;
}

// Cut motors immediately in stop/fault states; otherwise slew-ramp to avoid chassis brownouts.
static inline void _apply_motor_slew(uint8_t state, int tgtL, int tgtR) {
    if (state == STATE_IDLE_SAFE || state == STATE_OBSTACLE_STOP || state == STATE_WATCHDOG_FAULT) {
        _curPwmLeft = 0;
        _curPwmRight = 0;
    } else {
        _curPwmLeft  = (int16_t)constrain(tgtL, _curPwmLeft - VEHICLE_SLEW_PERCENT_PER_TICK, _curPwmLeft + VEHICLE_SLEW_PERCENT_PER_TICK);
        _curPwmRight = (int16_t)constrain(tgtR, _curPwmRight - VEHICLE_SLEW_PERCENT_PER_TICK, _curPwmRight + VEHICLE_SLEW_PERCENT_PER_TICK);
    }
    _drive_motor_pair(VEHICLE_PIN_MOTOR_LEFT_FORWARD, VEHICLE_PIN_MOTOR_LEFT_REVERSE, _curPwmLeft, _directionLeft);
    _drive_motor_pair(VEHICLE_PIN_MOTOR_RIGHT_FORWARD, VEHICLE_PIN_MOTOR_RIGHT_REVERSE, _curPwmRight, _directionRight);
}

// Differential-drive midpoint integration + 5-tick (100 ms) rolling average speed in mm/s.
static inline void _update_odometry(int32_t& encLOut, int32_t& encROut) {
    int32_t encL, encR;
    portENTER_CRITICAL(&_vehicleMux);
    encL = _encoderLeft;
    encR = _encoderRight;
    portEXIT_CRITICAL(&_vehicleMux);

    float mPerEdge = (3.1415926f * (VEHICLE_WHEEL_DIAMETER_MM / 1000.0f)) / (float)VEHICLE_EDGES_PER_REV;
    float dL = (float)(encL - _prevEncoderLeft) * mPerEdge;
    float dR = (float)(encR - _prevEncoderRight) * mPerEdge;
    _prevEncoderLeft = encL;
    _prevEncoderRight = encR;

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

// Store each telemetry value directly in its own named mailbox field (no bit-shifting).
static inline void _publish_telemetry(int32_t encL, int32_t encR, uint16_t usMm,
                                      int32_t btn1, int32_t btn2, uint8_t state) {
    VEHICLE_MAILBOX->encoderLeft  = encL;
    VEHICLE_MAILBOX->encoderRight = encR;
    VEHICLE_MAILBOX->ultrasonicMm = (int32_t)usMm;
    VEHICLE_MAILBOX->fsmState     = (int32_t)state;
    VEHICLE_MAILBOX->posXMm       = (int32_t)(_posX * 1000.0f);
    VEHICLE_MAILBOX->posYMm       = (int32_t)(_posY * 1000.0f);
    VEHICLE_MAILBOX->thetaMrad    = (int32_t)(_headingRad * 1000.0f);
    VEHICLE_MAILBOX->velocityMms  = (int32_t)_velMillimetersPerSec;
    VEHICLE_MAILBOX->buttonOne    = btn1;
    VEHICLE_MAILBOX->buttonTwo    = btn2;
}

static inline void vehicle_hardware_init() {
    // 1. Seed safe RTC mailbox defaults before interrupts or MATLAB host attach.
    vehicle_mailbox_init_defaults();

    // 2. Configure HC-SR04 pins, push-buttons, and wheel encoders.
    pinMode(VEHICLE_PIN_ULTRASONIC_TRIGGER, OUTPUT);
    digitalWrite(VEHICLE_PIN_ULTRASONIC_TRIGGER, LOW);
    pinMode(VEHICLE_PIN_ULTRASONIC_ECHO, INPUT_PULLDOWN);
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

// Returns true when the 20 ms control tick ran; sets activeStateOut.
static inline bool vehicle_hardware_step(uint32_t nowMs, bool linkSeen, uint32_t linkAgeMs, uint8_t& activeStateOut) {
    _poll_ultrasonic(nowMs);

    if (nowMs - _lastCtrlMs < 20) return false;
    _lastCtrlMs = nowMs;

    // Read command values directly from the mailbox struct.
    int32_t mode = VEHICLE_MAILBOX->commandMode;
    int32_t reqL = VEHICLE_MAILBOX->commandLeftPct;
    int32_t reqR = VEHICLE_MAILBOX->commandRightPct;

    _reset_pose_and_faults();

    int32_t btn1 = digitalRead(VEHICLE_PIN_BUTTON_ONE);
    int32_t btn2 = digitalRead(VEHICLE_PIN_BUTTON_TWO);

    uint16_t usMm = _median3(_ultrasonicHist[0], _ultrasonicHist[1], _ultrasonicHist[2]);
    _update_safety_latches(usMm, linkSeen, linkAgeMs, mode, btn1);

    int tgtL = 0, tgtR = 0;
    uint8_t st = _evaluate_fsm(linkSeen, mode, btn2, reqL, reqR, tgtL, tgtR);
    _apply_motor_slew(st, tgtL, tgtR);

    int32_t encL = 0, encR = 0;
    _update_odometry(encL, encR);
    _publish_telemetry(encL, encR, usMm, btn1, btn2, st);
    activeStateOut = st;
    return true;
}
