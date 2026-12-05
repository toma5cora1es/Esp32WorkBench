// Board A (Device under test) for the HIL Digital Twin: drives H-bridge PWM, counts encoder/echo ISRs,
// and publishes differential odometry + sensors to MATLAB via the RTC mailbox.
#include <math.h>
#include <serial_register.h>
#include "twin_pins.h"
#include "driver/gpio.h"
#include "esp_timer.h"

static volatile uint32_t* const COMMAND_WORD = mailbox_pointer(0);
static volatile uint32_t* const TELEMETRY    = mailbox_pointer(1);

// Spinlock protecting ISR-updated encoder counts and ultrasonic pulse timestamps.
static portMUX_TYPE gMux = portMUX_INITIALIZER_UNLOCKED;
static volatile int32_t  gEncoderLeft = 0, gEncoderRight = 0;
// Single-channel encoders lack a B phase, so direction comes from the active PWM sign.
static volatile int8_t   gDirLeft = 1, gDirRight = 1;
static volatile int64_t  gEchoRiseUs = 0;
static volatile uint32_t gEchoDurUs = 0;

// IRAM_ATTR keeps ISRs in SRAM so edges are never missed during flash cache activity.
void IRAM_ATTR isr_encoder_left() {
    portENTER_CRITICAL_ISR(&gMux);
    gEncoderLeft += gDirLeft;
    portEXIT_CRITICAL_ISR(&gMux);
}

void IRAM_ATTR isr_encoder_right() {
    portENTER_CRITICAL_ISR(&gMux);
    gEncoderRight += gDirRight;
    portEXIT_CRITICAL_ISR(&gMux);
}

void IRAM_ATTR isr_echo() {
    int level = gpio_get_level((gpio_num_t)TWIN_PIN_ULTRASONIC_ECHO);
    int64_t nowUs = esp_timer_get_time();
    portENTER_CRITICAL_ISR(&gMux);
    if (level == 1) {
        gEchoRiseUs = nowUs;
    } else if (gEchoRiseUs > 0) {
        gEchoDurUs = (uint32_t)(nowUs - gEchoRiseUs);
        gEchoRiseUs = 0;
    }
    portEXIT_CRITICAL_ISR(&gMux);
}

static void drive_motor(int pinFwd, int pinRev, int8_t pct, volatile int8_t& dirFlag) {
    int clamped = constrain((int)pct, -100, 100);
    uint32_t maxDuty = (1UL << TWIN_PWM_RESOLUTION_BITS) - 1;
    uint32_t duty = (uint32_t)((abs(clamped) * (int32_t)maxDuty) / 100);

    if (clamped > 0) {
        dirFlag = 1;
        ledcWrite(pinFwd, duty);
        ledcWrite(pinRev, 0);
    } else if (clamped < 0) {
        dirFlag = -1;
        ledcWrite(pinFwd, 0);
        ledcWrite(pinRev, duty);
    } else {
        ledcWrite(pinFwd, 0);
        ledcWrite(pinRev, 0);
    }
}

static float gPosX = 0.0f, gPosY = 0.0f, gTheta = 0.0f;
static int32_t gPrevEncoderLeft = 0, gPrevEncoderRight = 0;
static int16_t gVelMms = 0;
static uint32_t gLastCtrlMs = 0, gLastTrigMs = 0;

// Emit a 10 us HC-SR04 trigger pulse every 60 ms so echoes settle cleanly between pings.
static void trigger_ultrasonic_if_due(uint32_t nowMs) {
    if (nowMs - gLastTrigMs < 60) return;
    gLastTrigMs = nowMs;
    digitalWrite(TWIN_PIN_ULTRASONIC_TRIGGER, HIGH);
    delayMicroseconds(10);
    digitalWrite(TWIN_PIN_ULTRASONIC_TRIGGER, LOW);
}

// Magic nibble 0xF clears pose and encoders once, then flips magic to 0x1.
static void reset_pose(uint32_t cmd) {
    if (((cmd >> 28) & 0x0F) != 0x0F) return;
    portENTER_CRITICAL(&gMux);
    gEncoderLeft = 0; gEncoderRight = 0;
    portEXIT_CRITICAL(&gMux);
    gPrevEncoderLeft = 0; gPrevEncoderRight = 0;
    gPosX = 0.0f; gPosY = 0.0f; gTheta = 0.0f;
    *COMMAND_WORD = (cmd & 0x0FFFFFFFUL) | 0x10000000UL;
}

// mode 1 = manual MATLAB drive; mode 2 = onboard obstacle-avoid + line follower.
static void compute_drive_outputs(uint8_t mode, int8_t cmdL, int8_t cmdR, uint16_t usMm,
                                  uint8_t lL, uint8_t lM, uint8_t lR, int8_t& outL, int8_t& outR) {
    outL = 0; outR = 0;
    if (mode == 1) {
        outL = cmdL;
        outR = cmdR;
    } else if (mode == 2) {
        if (usMm > 20 && usMm < 150) {
            outL = 0; outR = 0;
        } else if (lM && !lL && !lR) {
            outL = 55; outR = 55;
        } else if (lL && !lR) {
            outL = 20; outR = 60;
        } else if (lR && !lL) {
            outL = 60; outR = 20;
        } else if (lL && lM && lR) {
            outL = 50; outR = 50;
        }
    }
}

static void update_odometry_and_telemetry(float dt, int32_t eL, int32_t eR, uint16_t usMm,
                                          uint8_t lL, uint8_t lM, uint8_t lR, uint8_t b1, uint8_t b2, uint8_t mode) {
    float mPerTick = (3.1415926f * (TWIN_WHEEL_DIAMETER_MM / 1000.0f)) / (float)TWIN_TICKS_PER_REV;
    float dL = (float)(eL - gPrevEncoderLeft) * mPerTick;
    float dR = (float)(eR - gPrevEncoderRight) * mPerTick;
    gPrevEncoderLeft = eL;
    gPrevEncoderRight = eR;

    float dC = 0.5f * (dL + dR);
    float dTh = (dR - dL) / (TWIN_WHEEL_BASE_MM / 1000.0f);
    float thMid = gTheta + 0.5f * dTh;
    gPosX += dC * cosf(thMid);
    gPosY += dC * sinf(thMid);
    gTheta = atan2f(sinf(gTheta + dTh), cosf(gTheta + dTh));
    gVelMms = (dt > 0.001f) ? (int16_t)((dC / dt) * 1000.0f) : 0;

    uint8_t mask = (lL << 2) | (lM << 1) | lR | (b1 << 3) | (b2 << 4);
    int16_t xMm = (int16_t)(gPosX * 1000.0f);
    int16_t yMm = (int16_t)(gPosY * 1000.0f);
    int16_t thMrad = (int16_t)(gTheta * 1000.0f);

    TELEMETRY[0] = ((uint32_t)(uint16_t)(int16_t)eL << 16) | (uint16_t)(int16_t)eR;
    TELEMETRY[1] = ((uint32_t)usMm << 16) | ((uint32_t)mask << 8) | mode;
    TELEMETRY[2] = ((uint32_t)(uint16_t)xMm << 16) | (uint16_t)yMm;
    TELEMETRY[3] = ((uint32_t)(uint16_t)thMrad << 16) | (uint16_t)gVelMms;
}

void setup() {
    *COMMAND_WORD = 0x10000000UL;
    for (int i = 0; i < 4; i++) TELEMETRY[i] = 0;

    pinMode(TWIN_PIN_LED_FRONT_LEFT, OUTPUT);
    pinMode(TWIN_PIN_LED_FRONT_RIGHT, OUTPUT);
    pinMode(TWIN_PIN_LED_REAR_RIGHT, OUTPUT);
    pinMode(TWIN_PIN_LED_REAR_LEFT, OUTPUT);

    pinMode(TWIN_PIN_ULTRASONIC_TRIGGER, OUTPUT);
    digitalWrite(TWIN_PIN_ULTRASONIC_TRIGGER, LOW);
    pinMode(TWIN_PIN_ULTRASONIC_ECHO, INPUT_PULLDOWN);

    pinMode(TWIN_PIN_LINE_LEFT, INPUT);
    pinMode(TWIN_PIN_LINE_MIDDLE, INPUT);
    pinMode(TWIN_PIN_LINE_RIGHT, INPUT);
    pinMode(TWIN_PIN_BUTTON_ONE, INPUT_PULLDOWN);
    pinMode(TWIN_PIN_BUTTON_TWO, INPUT_PULLDOWN);
    pinMode(TWIN_PIN_ENCODER_LEFT, INPUT_PULLDOWN);
    pinMode(TWIN_PIN_ENCODER_RIGHT, INPUT_PULLDOWN);

    ledcAttach(TWIN_PIN_MOTOR_LEFT_FORWARD, TWIN_PWM_FREQUENCY_HZ, TWIN_PWM_RESOLUTION_BITS);
    ledcAttach(TWIN_PIN_MOTOR_LEFT_REVERSE, TWIN_PWM_FREQUENCY_HZ, TWIN_PWM_RESOLUTION_BITS);
    ledcAttach(TWIN_PIN_MOTOR_RIGHT_FORWARD, TWIN_PWM_FREQUENCY_HZ, TWIN_PWM_RESOLUTION_BITS);
    ledcAttach(TWIN_PIN_MOTOR_RIGHT_REVERSE, TWIN_PWM_FREQUENCY_HZ, TWIN_PWM_RESOLUTION_BITS);

    attachInterrupt(TWIN_PIN_ENCODER_LEFT, isr_encoder_left, CHANGE);
    attachInterrupt(TWIN_PIN_ENCODER_RIGHT, isr_encoder_right, CHANGE);
    attachInterrupt(TWIN_PIN_ULTRASONIC_ECHO, isr_echo, CHANGE);

    serial_register_begin("TWIN_DEVICE", 115200);
}

void loop() {
    serial_register_poll();

    uint32_t nowMs = millis();
    trigger_ultrasonic_if_due(nowMs);

    if (nowMs - gLastCtrlMs >= 20) {
        float dt = (nowMs - gLastCtrlMs) / 1000.0f;
        gLastCtrlMs = nowMs;

        uint32_t cmd  = *COMMAND_WORD;
        uint8_t  mode = (cmd >> 24) & 0x0F;
        uint8_t  aux  = (cmd >> 16) & 0xFF;
        int8_t   cmdL = (int8_t)((cmd >> 8) & 0xFF);
        int8_t   cmdR = (int8_t)(cmd & 0xFF);

        reset_pose(cmd);

        uint8_t lL = digitalRead(TWIN_PIN_LINE_LEFT);
        uint8_t lM = digitalRead(TWIN_PIN_LINE_MIDDLE);
        uint8_t lR = digitalRead(TWIN_PIN_LINE_RIGHT);
        uint8_t b1 = digitalRead(TWIN_PIN_BUTTON_ONE);
        uint8_t b2 = digitalRead(TWIN_PIN_BUTTON_TWO);

        int32_t eL, eR;
        uint32_t echoDur;
        portENTER_CRITICAL(&gMux);
        eL = gEncoderLeft; eR = gEncoderRight; echoDur = gEchoDurUs;
        portEXIT_CRITICAL(&gMux);

        // Distance mm = (echo_us * 343 m/s) / 2000 (round-trip time).
        uint16_t usMm = (uint16_t)((echoDur * 343UL) / 2000UL);
        if (usMm == 0 || usMm > 3000) usMm = 3000;

        digitalWrite(TWIN_PIN_LED_FRONT_LEFT, (aux & 0x01) ? HIGH : LOW);
        digitalWrite(TWIN_PIN_LED_FRONT_RIGHT, (aux & 0x01) ? HIGH : LOW);
        digitalWrite(TWIN_PIN_LED_REAR_RIGHT, (aux & 0x02) ? HIGH : LOW);
        digitalWrite(TWIN_PIN_LED_REAR_LEFT, (aux & 0x02) ? HIGH : LOW);

        int8_t outL = 0, outR = 0;
        compute_drive_outputs(mode, cmdL, cmdR, usMm, lL, lM, lR, outL, outR);
        drive_motor(TWIN_PIN_MOTOR_LEFT_FORWARD, TWIN_PIN_MOTOR_LEFT_REVERSE, outL, gDirLeft);
        drive_motor(TWIN_PIN_MOTOR_RIGHT_FORWARD, TWIN_PIN_MOTOR_RIGHT_REVERSE, outR, gDirRight);

        update_odometry_and_telemetry(dt, eL, eR, usMm, lL, lM, lR, b1, b2, mode);
    }
}
