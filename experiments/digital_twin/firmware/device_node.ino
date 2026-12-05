#include <math.h>
#include <serial_register.h>
#include "twin_pins.h"

#if defined(__AVR__)
#include <avr/interrupt.h>
#elif defined(ARDUINO_ARCH_STM32)
static inline uint32_t _stm32_critical_enter() {
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}
static inline void _stm32_critical_exit(uint32_t primask) {
    if (!primask) __enable_irq();
}
#else
#include "driver/gpio.h"
#include "esp_timer.h"
#endif

static volatile uint32_t* const COMMAND_WORD = mailbox_pointer(0);
static volatile uint32_t* const TELEMETRY    = mailbox_pointer(1);

#if defined(ARDUINO_ARCH_ESP32)
static portMUX_TYPE gMux = portMUX_INITIALIZER_UNLOCKED;
#endif

static volatile int32_t gEncoderLeft = 0, gEncoderRight = 0;
static volatile int8_t  gDirLeft = 1, gDirRight = 1;
#if defined(ARDUINO_ARCH_ESP32)
static volatile int64_t gEchoRiseUs = 0;
#else
static volatile uint32_t gEchoRiseUs = 0;
static volatile bool     gEchoRising = false;
static volatile uint8_t  gLastEchoLvl = 0;
#endif
static volatile uint32_t gEchoDurUs = 0;

#if defined(__AVR__)
void isr_encoder_left()  { gEncoderLeft  += gDirLeft; }
void isr_encoder_right() { gEncoderRight += gDirRight; }

ISR(PCINT2_vect) {
    uint8_t lvl = (PIND & (1 << PD4)) ? 1 : 0;
    if (lvl == gLastEchoLvl) return;
    gLastEchoLvl = lvl;
    uint32_t now = micros();
    if (lvl) {
        gEchoRiseUs = now;
        gEchoRising = true;
    } else if (gEchoRising) {
        gEchoDurUs = (uint32_t)(now - gEchoRiseUs);
        gEchoRising = false;
    }
}
#elif defined(ARDUINO_ARCH_STM32)
void isr_encoder_left()  { gEncoderLeft  += gDirLeft; }
void isr_encoder_right() { gEncoderRight += gDirRight; }

void isr_echo() {
    uint8_t lvl = (uint8_t)digitalRead(TWIN_PIN_ULTRASONIC_ECHO);
    if (lvl == gLastEchoLvl) return;
    gLastEchoLvl = lvl;
    uint32_t now = micros();
    if (lvl) {
        gEchoRiseUs = now;
        gEchoRising = true;
    } else if (gEchoRising) {
        gEchoDurUs = (uint32_t)(now - gEchoRiseUs);
        gEchoRising = false;
    }
}
#else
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
#endif

static void drive_motor(uint8_t pinFwd, uint8_t pinRev, int8_t pct, volatile int8_t& dirFlag) {
    int clamped = constrain((int)pct, -100, 100);
    uint32_t maxDuty = (1UL << TWIN_PWM_RESOLUTION_BITS) - 1UL;
    uint32_t duty = ((uint32_t)abs(clamped) * maxDuty) / 100UL;

    if (clamped > 0) {
        dirFlag = 1;
#if defined(ARDUINO_ARCH_ESP32)
        ledcWrite(pinFwd, duty); ledcWrite(pinRev, 0);
#else
        analogWrite(pinFwd, (int)duty); analogWrite(pinRev, 0);
#endif
    } else if (clamped < 0) {
        dirFlag = -1;
#if defined(ARDUINO_ARCH_ESP32)
        ledcWrite(pinFwd, 0); ledcWrite(pinRev, duty);
#else
        analogWrite(pinFwd, 0); analogWrite(pinRev, (int)duty);
#endif
    } else {
#if defined(ARDUINO_ARCH_ESP32)
        ledcWrite(pinFwd, 0); ledcWrite(pinRev, 0);
#else
        analogWrite(pinFwd, 0); analogWrite(pinRev, 0);
#endif
    }
}

static float gPosX = 0.0f, gPosY = 0.0f, gTheta = 0.0f;
static int32_t gPrevEncoderLeft = 0, gPrevEncoderRight = 0;
static int16_t gVelMms = 0;
static uint32_t gLastCtrlMs = 0, gLastTrigMs = 0;

void setup() {
    *COMMAND_WORD = 0x10000000UL;
    for (int i = 0; i < 4; i++) TELEMETRY[i] = 0;

    pinMode(TWIN_PIN_LED_FRONT_LEFT, OUTPUT);
    pinMode(TWIN_PIN_LED_FRONT_RIGHT, OUTPUT);
    pinMode(TWIN_PIN_LED_REAR_RIGHT, OUTPUT);
    pinMode(TWIN_PIN_LED_REAR_LEFT, OUTPUT);

    pinMode(TWIN_PIN_ULTRASONIC_TRIGGER, OUTPUT);
    digitalWrite(TWIN_PIN_ULTRASONIC_TRIGGER, LOW);

    pinMode(TWIN_PIN_LINE_LEFT, INPUT);
    pinMode(TWIN_PIN_LINE_MIDDLE, INPUT);
    pinMode(TWIN_PIN_LINE_RIGHT, INPUT);

#if defined(__AVR__)
    pinMode(TWIN_PIN_ULTRASONIC_ECHO, INPUT);
    pinMode(TWIN_PIN_BUTTON_ONE, INPUT);
    pinMode(TWIN_PIN_BUTTON_TWO, INPUT);
    pinMode(TWIN_PIN_ENCODER_LEFT, INPUT);
    pinMode(TWIN_PIN_ENCODER_RIGHT, INPUT);

    pinMode(TWIN_PIN_MOTOR_LEFT_FORWARD, OUTPUT);
    pinMode(TWIN_PIN_MOTOR_LEFT_REVERSE, OUTPUT);
    pinMode(TWIN_PIN_MOTOR_RIGHT_FORWARD, OUTPUT);
    pinMode(TWIN_PIN_MOTOR_RIGHT_REVERSE, OUTPUT);
    analogWrite(TWIN_PIN_MOTOR_LEFT_FORWARD, 0);
    analogWrite(TWIN_PIN_MOTOR_LEFT_REVERSE, 0);
    analogWrite(TWIN_PIN_MOTOR_RIGHT_FORWARD, 0);
    analogWrite(TWIN_PIN_MOTOR_RIGHT_REVERSE, 0);

    attachInterrupt(digitalPinToInterrupt(TWIN_PIN_ENCODER_LEFT), isr_encoder_left, CHANGE);
    attachInterrupt(digitalPinToInterrupt(TWIN_PIN_ENCODER_RIGHT), isr_encoder_right, CHANGE);

    gLastEchoLvl = (PIND & (1 << PD4)) ? 1 : 0;
    PCICR  |= (1 << PCIE2);
    PCMSK2 |= (1 << PCINT20);
#elif defined(ARDUINO_ARCH_STM32)
    pinMode(TWIN_PIN_ULTRASONIC_ECHO, INPUT_PULLDOWN);
    pinMode(TWIN_PIN_BUTTON_ONE, INPUT_PULLDOWN);
    pinMode(TWIN_PIN_BUTTON_TWO, INPUT_PULLDOWN);
    pinMode(TWIN_PIN_ENCODER_LEFT, INPUT_PULLDOWN);
    pinMode(TWIN_PIN_ENCODER_RIGHT, INPUT_PULLDOWN);

    analogWriteFrequency(TWIN_PWM_FREQUENCY_HZ);
    analogWriteResolution(TWIN_PWM_RESOLUTION_BITS);
    pinMode(TWIN_PIN_MOTOR_LEFT_FORWARD, OUTPUT);
    pinMode(TWIN_PIN_MOTOR_LEFT_REVERSE, OUTPUT);
    pinMode(TWIN_PIN_MOTOR_RIGHT_FORWARD, OUTPUT);
    pinMode(TWIN_PIN_MOTOR_RIGHT_REVERSE, OUTPUT);
    analogWrite(TWIN_PIN_MOTOR_LEFT_FORWARD, 0);
    analogWrite(TWIN_PIN_MOTOR_LEFT_REVERSE, 0);
    analogWrite(TWIN_PIN_MOTOR_RIGHT_FORWARD, 0);
    analogWrite(TWIN_PIN_MOTOR_RIGHT_REVERSE, 0);

    gLastEchoLvl = (uint8_t)digitalRead(TWIN_PIN_ULTRASONIC_ECHO);
    attachInterrupt(digitalPinToInterrupt(TWIN_PIN_ENCODER_LEFT), isr_encoder_left, CHANGE);
    attachInterrupt(digitalPinToInterrupt(TWIN_PIN_ENCODER_RIGHT), isr_encoder_right, CHANGE);
    attachInterrupt(digitalPinToInterrupt(TWIN_PIN_ULTRASONIC_ECHO), isr_echo, CHANGE);
#else
    pinMode(TWIN_PIN_ULTRASONIC_ECHO, INPUT_PULLDOWN);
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
#endif

    serial_register_begin("TWIN_DEVICE", 115200);
}

void loop() {
    serial_register_poll();

    uint32_t nowMs = millis();
    if (nowMs - gLastTrigMs >= 60) {
        gLastTrigMs = nowMs;
        digitalWrite(TWIN_PIN_ULTRASONIC_TRIGGER, HIGH);
        delayMicroseconds(10);
        digitalWrite(TWIN_PIN_ULTRASONIC_TRIGGER, LOW);
    }

    if (nowMs - gLastCtrlMs >= 20) {
        float dt = (nowMs - gLastCtrlMs) / 1000.0f;
        gLastCtrlMs = nowMs;

        uint32_t cmd = *COMMAND_WORD;
        uint8_t magic = (cmd >> 28) & 0x0F;
        uint8_t mode  = (cmd >> 24) & 0x0F;
        uint8_t aux   = (cmd >> 16) & 0xFF;
        int8_t  cmdL  = (int8_t)((cmd >> 8) & 0xFF);
        int8_t  cmdR  = (int8_t)(cmd & 0xFF);

        if (magic == 0x0F) {
#if defined(__AVR__)
            noInterrupts(); gEncoderLeft = 0; gEncoderRight = 0; interrupts();
#elif defined(ARDUINO_ARCH_STM32)
            uint32_t pm = _stm32_critical_enter(); gEncoderLeft = 0; gEncoderRight = 0; _stm32_critical_exit(pm);
#else
            portENTER_CRITICAL(&gMux); gEncoderLeft = 0; gEncoderRight = 0; portEXIT_CRITICAL(&gMux);
#endif
            gPrevEncoderLeft = 0; gPrevEncoderRight = 0;
            gPosX = 0.0f; gPosY = 0.0f; gTheta = 0.0f;
            *COMMAND_WORD = (cmd & 0x0FFFFFFFUL) | 0x10000000UL;
        }

        uint8_t lL = digitalRead(TWIN_PIN_LINE_LEFT);
        uint8_t lM = digitalRead(TWIN_PIN_LINE_MIDDLE);
        uint8_t lR = digitalRead(TWIN_PIN_LINE_RIGHT);
        uint8_t b1 = digitalRead(TWIN_PIN_BUTTON_ONE);
        uint8_t b2 = digitalRead(TWIN_PIN_BUTTON_TWO);

        int32_t eL, eR;
        uint32_t echoDur;
#if defined(__AVR__)
        noInterrupts(); eL = gEncoderLeft; eR = gEncoderRight; echoDur = gEchoDurUs; interrupts();
#elif defined(ARDUINO_ARCH_STM32)
        uint32_t pm = _stm32_critical_enter(); eL = gEncoderLeft; eR = gEncoderRight; echoDur = gEchoDurUs; _stm32_critical_exit(pm);
#else
        portENTER_CRITICAL(&gMux); eL = gEncoderLeft; eR = gEncoderRight; echoDur = gEchoDurUs; portEXIT_CRITICAL(&gMux);
#endif

        uint16_t usMm = (uint16_t)((echoDur * 343UL) / 2000UL);
        if (usMm == 0 || usMm > 3000) usMm = 3000;

        digitalWrite(TWIN_PIN_LED_FRONT_LEFT, (aux & 0x01) ? HIGH : LOW);
        digitalWrite(TWIN_PIN_LED_FRONT_RIGHT, (aux & 0x01) ? HIGH : LOW);
        digitalWrite(TWIN_PIN_LED_REAR_RIGHT, (aux & 0x02) ? HIGH : LOW);
        digitalWrite(TWIN_PIN_LED_REAR_LEFT, (aux & 0x02) ? HIGH : LOW);

        int8_t outL = 0, outR = 0;
        if (mode == 1) {
            outL = cmdL; outR = cmdR;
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

        drive_motor(TWIN_PIN_MOTOR_LEFT_FORWARD, TWIN_PIN_MOTOR_LEFT_REVERSE, outL, gDirLeft);
        drive_motor(TWIN_PIN_MOTOR_RIGHT_FORWARD, TWIN_PIN_MOTOR_RIGHT_REVERSE, outR, gDirRight);

        float mPerTick = (3.1415926f * (TWIN_WHEEL_DIAMETER_MM / 1000.0f)) / (float)TWIN_TICKS_PER_REV;
        float dL = (float)(eL - gPrevEncoderLeft) * mPerTick;
        float dR = (float)(eR - gPrevEncoderRight) * mPerTick;
        gPrevEncoderLeft = eL; gPrevEncoderRight = eR;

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
}
