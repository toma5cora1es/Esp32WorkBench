#pragma once
#include <Arduino.h>
#include <math.h>
#include "agv_pins.h"
#include "driver/gpio.h"
#include "esp_timer.h"

enum AgvFsmState : uint8_t {
    FSM_INIT           = 0,
    FSM_IDLE_SAFE      = 1,
    FSM_MANUAL_DRIVE   = 2,
    FSM_SCAN           = 3,
    FSM_OBSTACLE_STOP  = 4,
    FSM_WATCHDOG_FAULT = 5
};

static volatile uint32_t* const AGV_REG_CMD   = (volatile uint32_t*)0x50001800;
static volatile uint32_t* const AGV_REG_TELEM = (volatile uint32_t*)0x50001804;
static volatile uint32_t* const AGV_REG_RTT   = (volatile uint32_t*)0x50001814;
static volatile uint32_t* const AGV_REG_AGE   = (volatile uint32_t*)0x50001818;
static volatile uint32_t* const AGV_REG_STATS = (volatile uint32_t*)0x5000181C;

static portMUX_TYPE _agvMux = portMUX_INITIALIZER_UNLOCKED;
static volatile int32_t  _encL = 0, _encR = 0;
static volatile int8_t   _dirL = 1, _dirR = 1;
static volatile int64_t  _echoRiseUs = 0;
static volatile uint32_t _echoDurUs = 0;

static void IRAM_ATTR _isr_enc_l() {
    portENTER_CRITICAL_ISR(&_agvMux);
    _encL += _dirL;
    portEXIT_CRITICAL_ISR(&_agvMux);
}

static void IRAM_ATTR _isr_enc_r() {
    portENTER_CRITICAL_ISR(&_agvMux);
    _encR += _dirR;
    portEXIT_CRITICAL_ISR(&_agvMux);
}

static void IRAM_ATTR _isr_echo() {
    int lvl = gpio_get_level((gpio_num_t)AGV_PIN_US_ECHO);
    int64_t now = esp_timer_get_time();
    if (lvl == 1) {
        _echoRiseUs = now;
    } else if (_echoRiseUs > 0) {
        uint32_t dur = (uint32_t)(now - _echoRiseUs);
        _echoRiseUs = 0;
        portENTER_CRITICAL_ISR(&_agvMux);
        _echoDurUs = dur;
        portEXIT_CRITICAL_ISR(&_agvMux);
    }
}

static uint16_t _usHist[3] = {3000, 3000, 3000};
static uint8_t  _usIdx = 0, _winIdx = 0;
static float    _posX = 0.0f, _posY = 0.0f, _theta = 0.0f, _distWin[5] = {0};
static int32_t  _prevEncL = 0, _prevEncR = 0;
static int16_t  _curPwmL = 0, _curPwmR = 0, _velMms = 0;
static uint32_t _lastCtrlMs = 0, _lastTrigMs = 0, _faultEnterMs = 0;
static bool     _wdLatched = false, _obstLatched = false;

static inline uint16_t _median3(uint16_t a, uint16_t b, uint16_t c) {
    if (a > b) { uint16_t t = a; a = b; b = t; }
    if (b > c) { uint16_t t = b; b = c; c = t; }
    if (a > b) { uint16_t t = a; a = b; b = t; }
    return b;
}

static inline int _cal_pwm(int8_t reqPct, int minPwm, int trimPct) {
    if (reqPct == 0) return 0;
    int sign = (reqPct > 0) ? 1 : -1;
    int mag  = constrain(abs((int)reqPct), 1, 100);
    int pwm  = minPwm + (mag * max(0, AGV_MAX_SAFE_PWM - minPwm)) / 100;
    return sign * constrain((pwm * trimPct) / 100, 0, AGV_MAX_SAFE_PWM);
}

static inline void _drive_pin_pair(int pinA, int pinB, int pct, volatile int8_t& dirFlag) {
    uint32_t maxDuty = (1UL << AGV_PWM_RES_BITS) - 1;
    uint32_t duty = (uint32_t)((abs(pct) * (int32_t)maxDuty) / 100);
    if (pct > 0)      { dirFlag = 1;  ledcWrite(pinA, duty); ledcWrite(pinB, 0); }
    else if (pct < 0) { dirFlag = -1; ledcWrite(pinA, 0);    ledcWrite(pinB, duty); }
    else              { ledcWrite(pinA, 0); ledcWrite(pinB, 0); }
}

static inline void _set_buzzer(bool on) {
#if defined(AGV_BUZZER_EN) && (AGV_BUZZER_EN == 1)
    uint32_t maxDuty = (1UL << AGV_PWM_RES_BITS) - 1;
    ledcWrite(AGV_PIN_BUZZER, on ? ((maxDuty * 40UL) / 100UL) : 0UL);
#else
    (void)on;
#endif
}

static inline void agv_hw_init() {
    *AGV_REG_CMD = 0x11000000UL;
    for (int i = 0; i < 4; i++) AGV_REG_TELEM[i] = 0;
    AGV_REG_TELEM[1] = (3000UL << 16) | (uint32_t)FSM_IDLE_SAFE;
    *AGV_REG_RTT = 0; *AGV_REG_AGE = 9999; *AGV_REG_STATS = 0;

    pinMode(AGV_PIN_LED_FL, OUTPUT); pinMode(AGV_PIN_LED_FR, OUTPUT);
    pinMode(AGV_PIN_LED_RR, OUTPUT); pinMode(AGV_PIN_LED_RL, OUTPUT);
    pinMode(AGV_PIN_US_TRIG, OUTPUT); digitalWrite(AGV_PIN_US_TRIG, LOW);
    pinMode(AGV_PIN_US_ECHO, INPUT_PULLDOWN);
    pinMode(AGV_PIN_LINE_L, INPUT); pinMode(AGV_PIN_LINE_R, INPUT);
#if defined(AGV_BUZZER_EN) && (AGV_BUZZER_EN == 1)
    ledcAttach(AGV_PIN_BUZZER, AGV_PWM_FREQ_HZ, AGV_PWM_RES_BITS);
    ledcWrite(AGV_PIN_BUZZER, 0);
#else
    pinMode(AGV_PIN_LINE_M, INPUT);
#endif
    pinMode(AGV_PIN_BTN_T1, INPUT_PULLDOWN); pinMode(AGV_PIN_BTN_T2, INPUT_PULLDOWN);
    pinMode(AGV_PIN_ENC_L, INPUT_PULLDOWN);  pinMode(AGV_PIN_ENC_R, INPUT_PULLDOWN);

    ledcAttach(AGV_PIN_MOT_L_A, AGV_PWM_FREQ_HZ, AGV_PWM_RES_BITS);
    ledcAttach(AGV_PIN_MOT_L_B, AGV_PWM_FREQ_HZ, AGV_PWM_RES_BITS);
    ledcAttach(AGV_PIN_MOT_R_A, AGV_PWM_FREQ_HZ, AGV_PWM_RES_BITS);
    ledcAttach(AGV_PIN_MOT_R_B, AGV_PWM_FREQ_HZ, AGV_PWM_RES_BITS);
    _drive_pin_pair(AGV_PIN_MOT_L_A, AGV_PIN_MOT_L_B, 0, _dirL);
    _drive_pin_pair(AGV_PIN_MOT_R_A, AGV_PIN_MOT_R_B, 0, _dirR);

    attachInterrupt(AGV_PIN_ENC_L, _isr_enc_l, CHANGE);
    attachInterrupt(AGV_PIN_ENC_R, _isr_enc_r, CHANGE);
    attachInterrupt(AGV_PIN_US_ECHO, _isr_echo, CHANGE);
}

// Returns true when 20ms control tick ran; sets activeFsmOut.
static inline bool agv_hw_step(uint32_t nowMs, bool linkSeen, uint32_t linkAgeMs, uint8_t& activeFsmOut) {
    if (nowMs - _lastTrigMs >= AGV_US_POLL_MS) {
        _lastTrigMs = nowMs;
        uint32_t durUs;
        portENTER_CRITICAL(&_agvMux);
        durUs = _echoDurUs;
        _echoDurUs = 0; // clear so missing echoes become 3000 mm instead of freezing
        portEXIT_CRITICAL(&_agvMux);

        uint16_t rawMm = (uint16_t)((durUs * 343UL) / 2000UL);
        if (rawMm < 20 || rawMm > 3000) rawMm = 3000;
        _usHist[_usIdx] = rawMm;
        _usIdx = (_usIdx + 1) % 3;

        digitalWrite(AGV_PIN_US_TRIG, LOW);
        delayMicroseconds(2);
        digitalWrite(AGV_PIN_US_TRIG, HIGH);
        delayMicroseconds(12);
        digitalWrite(AGV_PIN_US_TRIG, LOW);
    }

    if (nowMs - _lastCtrlMs < 20) return false;
    _lastCtrlMs = nowMs;

    uint32_t cmd = *AGV_REG_CMD;
    uint8_t magic = (cmd >> 28) & 0x0F;
    uint8_t mode  = (cmd >> 24) & 0x0F;
    uint8_t aux   = (cmd >> 16) & 0xFF;
    int8_t  reqL  = (int8_t)((cmd >> 8) & 0xFF);
    int8_t  reqR  = (int8_t)(cmd & 0xFF);

    if (magic == 0x0F) {
        portENTER_CRITICAL(&_agvMux);
        _encL = 0; _encR = 0;
        portEXIT_CRITICAL(&_agvMux);
        _prevEncL = 0; _prevEncR = 0;
        _posX = 0.0f; _posY = 0.0f; _theta = 0.0f;
        for (int i = 0; i < 5; i++) _distWin[i] = 0.0f;
        _wdLatched = false; _obstLatched = false;
        *AGV_REG_CMD = (cmd & 0x0FFFFFFFUL) | 0x10000000UL;
    }

    uint8_t lL = digitalRead(AGV_PIN_LINE_L);
#if defined(AGV_BUZZER_EN) && (AGV_BUZZER_EN == 1)
    uint8_t lM = 0;
#else
    uint8_t lM = digitalRead(AGV_PIN_LINE_M);
#endif
    uint8_t lR = digitalRead(AGV_PIN_LINE_R);
    uint8_t t1 = digitalRead(AGV_PIN_BTN_T1);
    uint8_t t2 = digitalRead(AGV_PIN_BTN_T2);

    uint16_t usMm = _median3(_usHist[0], _usHist[1], _usHist[2]);
    if (usMm >= 40 && usMm < AGV_AUTO_BRAKE_MM) _obstLatched = true;
    else if (usMm >= (AGV_AUTO_BRAKE_MM + 30))  _obstLatched = false;

    bool linkExpired = linkSeen && (linkAgeMs > AGV_WATCHDOG_MS);
    bool wasArmed    = (mode == FSM_MANUAL_DRIVE || mode == FSM_SCAN);
    if (linkExpired && wasArmed) {
        if (!_wdLatched) _faultEnterMs = nowMs;
        _wdLatched = true;
    } else if (!linkExpired && _wdLatched && (mode == FSM_IDLE_SAFE || mode == FSM_INIT || t1 == HIGH)) {
        _wdLatched = false;
    }

    int tgtL = 0, tgtR = 0;
    uint8_t fsm = FSM_IDLE_SAFE;
    if (_wdLatched) {
        fsm = FSM_WATCHDOG_FAULT;
    } else if (!linkSeen || t2 == HIGH || mode == FSM_INIT || mode == FSM_IDLE_SAFE) {
        fsm = FSM_IDLE_SAFE;
    } else if (mode == FSM_MANUAL_DRIVE) {
        if (_obstLatched && (reqL + reqR) > 0) {
            fsm = FSM_OBSTACLE_STOP;
        } else {
            fsm  = FSM_MANUAL_DRIVE;
            tgtL = _cal_pwm(reqL, AGV_MIN_PWM_L, AGV_TRIM_L_PCT);
            tgtR = _cal_pwm(reqR, AGV_MIN_PWM_R, AGV_TRIM_R_PCT);
        }
    } else if (mode == FSM_SCAN) {
        fsm = FSM_SCAN;
        int8_t sL = (reqL != 0 || reqR != 0) ? reqL : (int8_t)(-AGV_SCAN_TURN_PCT);
        int8_t sR = (reqL != 0 || reqR != 0) ? reqR : (int8_t)(AGV_SCAN_TURN_PCT);
        tgtL = _cal_pwm(sL, AGV_MIN_PWM_L, AGV_TRIM_L_PCT);
        tgtR = _cal_pwm(sR, AGV_MIN_PWM_R, AGV_TRIM_R_PCT);
    }

    if (fsm == FSM_IDLE_SAFE || fsm == FSM_OBSTACLE_STOP || fsm == FSM_WATCHDOG_FAULT) {
        _curPwmL = 0; _curPwmR = 0;
    } else {
        _curPwmL = (int16_t)constrain(tgtL, _curPwmL - AGV_SLEW_PCT_TICK, _curPwmL + AGV_SLEW_PCT_TICK);
        _curPwmR = (int16_t)constrain(tgtR, _curPwmR - AGV_SLEW_PCT_TICK, _curPwmR + AGV_SLEW_PCT_TICK);
    }
    _drive_pin_pair(AGV_PIN_MOT_L_A, AGV_PIN_MOT_L_B, _curPwmL, _dirL);
    _drive_pin_pair(AGV_PIN_MOT_R_A, AGV_PIN_MOT_R_B, _curPwmR, _dirR);

    bool bSlow = ((nowMs / 250UL) % 2UL) == 0;
    bool bFast = ((nowMs / 125UL) % 2UL) == 0;
    bool fLed = (aux & 0x01) != 0, rLed = (aux & 0x02) != 0, buz = (aux & 0x04) != 0;
    if (fsm == FSM_MANUAL_DRIVE)        { fLed = true; if (_curPwmL < 0 && _curPwmR < 0) rLed = true; }
    else if (fsm == FSM_SCAN)           { fLed = _obstLatched ? bFast : bSlow; if (_obstLatched) buz = bFast; }
    else if (fsm == FSM_OBSTACLE_STOP)  { rLed = true; buz = bSlow; }
    else if (fsm == FSM_WATCHDOG_FAULT) { fLed = false; rLed = bFast; if ((nowMs - _faultEnterMs) < 450UL) buz = bFast; }

    digitalWrite(AGV_PIN_LED_FL, fLed ? HIGH : LOW);
    digitalWrite(AGV_PIN_LED_FR, fLed ? HIGH : LOW);
    digitalWrite(AGV_PIN_LED_RR, rLed ? HIGH : LOW);
    digitalWrite(AGV_PIN_LED_RL, rLed ? HIGH : LOW);
    _set_buzzer(buz);

    int32_t eL, eR;
    portENTER_CRITICAL(&_agvMux);
    eL = _encL; eR = _encR;
    portEXIT_CRITICAL(&_agvMux);

    float mPerEdge = (3.1415926f * (AGV_WHEEL_DIAM_MM / 1000.0f)) / (float)AGV_EDGES_PER_REV;
    float dL = (float)(eL - _prevEncL) * mPerEdge;
    float dR = (float)(eR - _prevEncR) * mPerEdge;
    _prevEncL = eL; _prevEncR = eR;

    float dC  = 0.5f * (dL + dR);
    float dTh = (dR - dL) / (AGV_WHEEL_BASE_MM / 1000.0f);
    float mid = _theta + 0.5f * dTh;
    _posX += dC * cosf(mid);
    _posY += dC * sinf(mid);
    _theta = atan2f(sinf(_theta + dTh), cosf(_theta + dTh));

    _distWin[_winIdx] = dC;
    _winIdx = (_winIdx + 1) % 5;
    _velMms = (int16_t)(((_distWin[0] + _distWin[1] + _distWin[2] + _distWin[3] + _distWin[4]) / 0.100f) * 1000.0f);

    uint8_t mask = (lL << 2) | (lM << 1) | lR | (t1 << 3) | (t2 << 4) | (buz ? 0x20 : 0x00);
    AGV_REG_TELEM[0] = ((uint32_t)(uint16_t)(int16_t)eL << 16) | (uint16_t)(int16_t)eR;
    AGV_REG_TELEM[1] = ((uint32_t)usMm << 16) | ((uint32_t)mask << 8) | fsm;
    AGV_REG_TELEM[2] = ((uint32_t)(uint16_t)(int16_t)(_posX * 1000.0f) << 16) | (uint16_t)(int16_t)(_posY * 1000.0f);
    AGV_REG_TELEM[3] = ((uint32_t)(uint16_t)(int16_t)(_theta * 1000.0f) << 16) | (uint16_t)_velMms;
    activeFsmOut = fsm;
    return true;
}
