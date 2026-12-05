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

struct PwmCapture {
    uint8_t pin;
#if defined(ARDUINO_ARCH_ESP32)
    volatile int64_t  riseUs;
    volatile int64_t  lastEdgeUs;
#else
    volatile uint32_t riseUs;
    volatile uint32_t lastEdgeUs;
    volatile uint8_t  hasRise;
    volatile uint8_t  hasEdge;
#endif
    volatile uint32_t highUs;
    volatile uint32_t periodUs;
};

#if defined(__AVR__)
static PwmCapture gCapture[4] = {
    {SIMULATOR_PIN_MOTOR_LEFT_FWD_IN,  0, 0, 0, 0, 0, 0},
    {SIMULATOR_PIN_MOTOR_LEFT_REV_IN,  0, 0, 0, 0, 0, 0},
    {SIMULATOR_PIN_MOTOR_RIGHT_FWD_IN, 0, 0, 0, 0, 0, 0},
    {SIMULATOR_PIN_MOTOR_RIGHT_REV_IN, 0, 0, 0, 0, 0, 0}
};
static volatile uint8_t  gLastPortD = 0, gLastPortB = 0;
static volatile bool     gTrigSeen = false;
static volatile uint16_t gTrigCount = 0;
static bool     gEchoActive = false;
static uint32_t gEchoEndUs = 0;

static inline void cap_edge_avr(uint8_t idx, uint8_t lvl, uint32_t now) {
    PwmCapture& c = gCapture[idx];
    if (lvl) {
        if (c.hasRise) c.periodUs = (uint32_t)(now - c.riseUs);
        c.riseUs = now;
        c.hasRise = 1;
    } else if (c.hasRise) {
        c.highUs = (uint32_t)(now - c.riseUs);
    }
    c.lastEdgeUs = now;
    c.hasEdge = 1;
}

ISR(PCINT2_vect) {
    uint8_t cur = PIND; uint8_t chg = cur ^ gLastPortD; gLastPortD = cur; uint32_t now = micros();
    if (chg & (1 << PD5)) cap_edge_avr(0, (cur & (1 << PD5)) ? 1 : 0, now);
    if (chg & (1 << PD6)) cap_edge_avr(1, (cur & (1 << PD6)) ? 1 : 0, now);
    if ((chg & (1 << PD7)) && !(cur & (1 << PD7))) { gTrigSeen = true; gTrigCount++; }
}

ISR(PCINT0_vect) {
    uint8_t cur = PINB; uint8_t chg = cur ^ gLastPortB; gLastPortB = cur; uint32_t now = micros();
    if (chg & (1 << PB1)) cap_edge_avr(2, (cur & (1 << PB1)) ? 1 : 0, now);
    if (chg & (1 << PB2)) cap_edge_avr(3, (cur & (1 << PB2)) ? 1 : 0, now);
}

#elif defined(ARDUINO_ARCH_STM32)
static PwmCapture gCapture[4] = {
    {SIMULATOR_PIN_MOTOR_LEFT_FWD_IN,  0, 0, 0, 0, 0, 0},
    {SIMULATOR_PIN_MOTOR_LEFT_REV_IN,  0, 0, 0, 0, 0, 0},
    {SIMULATOR_PIN_MOTOR_RIGHT_FWD_IN, 0, 0, 0, 0, 0, 0},
    {SIMULATOR_PIN_MOTOR_RIGHT_REV_IN, 0, 0, 0, 0, 0, 0}
};
static volatile bool     gTrigSeen = false;
static volatile uint16_t gTrigCount = 0;
static bool     gEchoActive = false;
static uint32_t gEchoEndUs = 0;

static void cap_edge_stm32(int idx) {
    PwmCapture& c = gCapture[idx];
    int lvl = digitalRead(c.pin);
    uint32_t now = micros();
    if (lvl) {
        if (c.hasRise) c.periodUs = (uint32_t)(now - c.riseUs);
        c.riseUs = now;
        c.hasRise = 1;
    } else if (c.hasRise) {
        c.highUs = (uint32_t)(now - c.riseUs);
    }
    c.lastEdgeUs = now;
    c.hasEdge = 1;
}

void isr_left_fwd()  { cap_edge_stm32(0); }
void isr_left_rev()  { cap_edge_stm32(1); }
void isr_right_fwd() { cap_edge_stm32(2); }
void isr_right_rev() { cap_edge_stm32(3); }
void isr_ultrasonic_trig() { gTrigSeen = true; gTrigCount++; }

#else
static portMUX_TYPE gMux = portMUX_INITIALIZER_UNLOCKED;
static PwmCapture gCapture[4] = {
    {SIMULATOR_PIN_MOTOR_LEFT_FWD_IN,  0, 0, 0, 0},
    {SIMULATOR_PIN_MOTOR_LEFT_REV_IN,  0, 0, 0, 0},
    {SIMULATOR_PIN_MOTOR_RIGHT_FWD_IN, 0, 0, 0, 0},
    {SIMULATOR_PIN_MOTOR_RIGHT_REV_IN, 0, 0, 0, 0}
};

static void IRAM_ATTR capture_edge_esp32(int idx) {
    PwmCapture& c = gCapture[idx];
    int lvl = gpio_get_level((gpio_num_t)c.pin);
    int64_t now = esp_timer_get_time();
    portENTER_CRITICAL_ISR(&gMux);
    if (lvl == 1) {
        if (c.riseUs > 0 && now > c.riseUs) c.periodUs = (uint32_t)(now - c.riseUs);
        c.riseUs = now;
    } else {
        if (c.riseUs > 0 && now > c.riseUs) c.highUs = (uint32_t)(now - c.riseUs);
    }
    c.lastEdgeUs = now;
    portEXIT_CRITICAL_ISR(&gMux);
}

void IRAM_ATTR isr_left_fwd()  { capture_edge_esp32(0); }
void IRAM_ATTR isr_left_rev()  { capture_edge_esp32(1); }
void IRAM_ATTR isr_right_fwd() { capture_edge_esp32(2); }
void IRAM_ATTR isr_right_rev() { capture_edge_esp32(3); }

static volatile bool gTrigSeen = false;
static volatile uint16_t gTrigCount = 0;
static esp_timer_handle_t gEchoOffTimer = nullptr;

static void echo_off_cb(void* arg) {
    (void)arg;
    gpio_set_level((gpio_num_t)SIMULATOR_PIN_ULTRASONIC_ECHO_OUT, 0);
}

void IRAM_ATTR isr_ultrasonic_trig() { gTrigSeen = true; gTrigCount++; }
#endif

static void read_pwm(int idx, uint8_t& dutyPct, uint16_t& freqHz) {
#if defined(ARDUINO_ARCH_ESP32)
    int64_t now = esp_timer_get_time();
    portENTER_CRITICAL(&gMux);
    int64_t lastEdge = gCapture[idx].lastEdgeUs; uint32_t highUs = gCapture[idx].highUs; uint32_t periodUs = gCapture[idx].periodUs;
    portEXIT_CRITICAL(&gMux);
    if (lastEdge == 0 || (now - lastEdge) > 20000) {
        dutyPct = gpio_get_level((gpio_num_t)gCapture[idx].pin) ? 100 : 0; freqHz = 0; return;
    }
#else
    uint32_t now = micros();
#if defined(__AVR__)
    noInterrupts(); uint8_t hasEdge = gCapture[idx].hasEdge; uint32_t lastEdge = gCapture[idx].lastEdgeUs; uint32_t highUs = gCapture[idx].highUs; uint32_t periodUs = gCapture[idx].periodUs; interrupts();
#else
    uint32_t pm = _stm32_critical_enter(); uint8_t hasEdge = gCapture[idx].hasEdge; uint32_t lastEdge = gCapture[idx].lastEdgeUs; uint32_t highUs = gCapture[idx].highUs; uint32_t periodUs = gCapture[idx].periodUs; _stm32_critical_exit(pm);
#endif
    if (!hasEdge || (uint32_t)(now - lastEdge) > 20000UL) {
        dutyPct = digitalRead(gCapture[idx].pin) ? 100 : 0; freqHz = 0; return;
    }
#endif
    if (periodUs > 0) {
        uint32_t d = (highUs * 100UL) / periodUs;
        dutyPct = (uint8_t)min((uint32_t)100, d);
        freqHz = (uint16_t)(1000000UL / periodUs);
    } else {
        dutyPct = 0; freqHz = 0;
    }
}

#if defined(ARDUINO_ARCH_ESP32)
static int64_t  gLastEncLUs = 0, gLastEncRUs = 0;
#else
static uint32_t gLastEncLUs = 0, gLastEncRUs = 0;
#endif
static uint8_t  gEncStateL = 0, gEncStateR = 0;
static int16_t  gEncOutL = 0, gEncOutR = 0;
static uint32_t gLastTelemMs = 0;

void setup() {
    *COMMAND_WORD = 0x0000015EUL;
    for (int i = 0; i < 4; i++) TELEMETRY[i] = 0;

    pinMode(SIMULATOR_PIN_LINE_LEFT_OUT, OUTPUT);
    pinMode(SIMULATOR_PIN_LINE_MIDDLE_OUT, OUTPUT);
    pinMode(SIMULATOR_PIN_LINE_RIGHT_OUT, OUTPUT);
    pinMode(SIMULATOR_PIN_BUTTON_ONE_OUT, OUTPUT);
    pinMode(SIMULATOR_PIN_BUTTON_TWO_OUT, OUTPUT);
    pinMode(SIMULATOR_PIN_ENCODER_LEFT_OUT, OUTPUT);
    pinMode(SIMULATOR_PIN_ENCODER_RIGHT_OUT, OUTPUT);
    pinMode(SIMULATOR_PIN_ULTRASONIC_ECHO_OUT, OUTPUT);
    digitalWrite(SIMULATOR_PIN_ULTRASONIC_ECHO_OUT, LOW);

#if defined(__AVR__)
    pinMode(SIMULATOR_PIN_ULTRASONIC_TRIG_IN, INPUT);
    pinMode(SIMULATOR_PIN_MOTOR_LEFT_FWD_IN, INPUT);
    pinMode(SIMULATOR_PIN_MOTOR_LEFT_REV_IN, INPUT);
    pinMode(SIMULATOR_PIN_MOTOR_RIGHT_FWD_IN, INPUT);
    pinMode(SIMULATOR_PIN_MOTOR_RIGHT_REV_IN, INPUT);
    pinMode(SIMULATOR_PIN_LED_FRONT_LEFT_IN, INPUT);
    pinMode(SIMULATOR_PIN_LED_FRONT_RIGHT_IN, INPUT);
    pinMode(SIMULATOR_PIN_LED_REAR_RIGHT_IN, INPUT);
    pinMode(SIMULATOR_PIN_LED_REAR_LEFT_IN, INPUT);

    gLastPortD = PIND; gLastPortB = PINB;
    PCICR  |= (1 << PCIE2) | (1 << PCIE0);
    PCMSK2 |= (1 << PCINT21) | (1 << PCINT22) | (1 << PCINT23);
    PCMSK0 |= (1 << PCINT1)  | (1 << PCINT2);
#elif defined(ARDUINO_ARCH_STM32)
    pinMode(SIMULATOR_PIN_ULTRASONIC_TRIG_IN, INPUT_PULLDOWN);
    pinMode(SIMULATOR_PIN_MOTOR_LEFT_FWD_IN, INPUT_PULLDOWN);
    pinMode(SIMULATOR_PIN_MOTOR_LEFT_REV_IN, INPUT_PULLDOWN);
    pinMode(SIMULATOR_PIN_MOTOR_RIGHT_FWD_IN, INPUT_PULLDOWN);
    pinMode(SIMULATOR_PIN_MOTOR_RIGHT_REV_IN, INPUT_PULLDOWN);
    pinMode(SIMULATOR_PIN_LED_FRONT_LEFT_IN, INPUT_PULLDOWN);
    pinMode(SIMULATOR_PIN_LED_FRONT_RIGHT_IN, INPUT_PULLDOWN);
    pinMode(SIMULATOR_PIN_LED_REAR_RIGHT_IN, INPUT_PULLDOWN);
    pinMode(SIMULATOR_PIN_LED_REAR_LEFT_IN, INPUT_PULLDOWN);

    attachInterrupt(digitalPinToInterrupt(SIMULATOR_PIN_MOTOR_LEFT_FWD_IN), isr_left_fwd, CHANGE);
    attachInterrupt(digitalPinToInterrupt(SIMULATOR_PIN_MOTOR_LEFT_REV_IN), isr_left_rev, CHANGE);
    attachInterrupt(digitalPinToInterrupt(SIMULATOR_PIN_MOTOR_RIGHT_FWD_IN), isr_right_fwd, CHANGE);
    attachInterrupt(digitalPinToInterrupt(SIMULATOR_PIN_MOTOR_RIGHT_REV_IN), isr_right_rev, CHANGE);
    attachInterrupt(digitalPinToInterrupt(SIMULATOR_PIN_ULTRASONIC_TRIG_IN), isr_ultrasonic_trig, FALLING);
#else
    pinMode(SIMULATOR_PIN_ULTRASONIC_TRIG_IN, INPUT_PULLDOWN);
    pinMode(SIMULATOR_PIN_MOTOR_LEFT_FWD_IN, INPUT_PULLDOWN);
    pinMode(SIMULATOR_PIN_MOTOR_LEFT_REV_IN, INPUT_PULLDOWN);
    pinMode(SIMULATOR_PIN_MOTOR_RIGHT_FWD_IN, INPUT_PULLDOWN);
    pinMode(SIMULATOR_PIN_MOTOR_RIGHT_REV_IN, INPUT_PULLDOWN);
    pinMode(SIMULATOR_PIN_LED_FRONT_LEFT_IN, INPUT_PULLDOWN);
    pinMode(SIMULATOR_PIN_LED_FRONT_RIGHT_IN, INPUT_PULLDOWN);
    pinMode(SIMULATOR_PIN_LED_REAR_RIGHT_IN, INPUT_PULLDOWN);
    pinMode(SIMULATOR_PIN_LED_REAR_LEFT_IN, INPUT_PULLDOWN);

    esp_timer_create_args_t tArgs = {};
    tArgs.callback = &echo_off_cb; tArgs.name = "us_echo_off";
    esp_timer_create(&tArgs, &gEchoOffTimer);

    attachInterrupt(SIMULATOR_PIN_MOTOR_LEFT_FWD_IN, isr_left_fwd, CHANGE);
    attachInterrupt(SIMULATOR_PIN_MOTOR_LEFT_REV_IN, isr_left_rev, CHANGE);
    attachInterrupt(SIMULATOR_PIN_MOTOR_RIGHT_FWD_IN, isr_right_fwd, CHANGE);
    attachInterrupt(SIMULATOR_PIN_MOTOR_RIGHT_REV_IN, isr_right_rev, CHANGE);
    attachInterrupt(SIMULATOR_PIN_ULTRASONIC_TRIG_IN, isr_ultrasonic_trig, FALLING);
#endif

    serial_register_begin("TWIN_SIMULATOR", 115200);
}

void loop() {
    serial_register_poll();

    uint32_t cmd = *COMMAND_WORD;
    uint8_t  btns = (cmd >> 20) & 0x0F;
    uint8_t  lineMask = (cmd >> 16) & 0x0F;
    uint16_t distMm = cmd & 0xFFFF;
    if (distMm < 40) distMm = 40;
    if (distMm > 3000) distMm = 3000;

    digitalWrite(SIMULATOR_PIN_LINE_LEFT_OUT, (lineMask & 0x04) ? HIGH : LOW);
    digitalWrite(SIMULATOR_PIN_LINE_MIDDLE_OUT, (lineMask & 0x02) ? HIGH : LOW);
    digitalWrite(SIMULATOR_PIN_LINE_RIGHT_OUT, (lineMask & 0x01) ? HIGH : LOW);
    digitalWrite(SIMULATOR_PIN_BUTTON_ONE_OUT, (btns & 0x01) ? HIGH : LOW);
    digitalWrite(SIMULATOR_PIN_BUTTON_TWO_OUT, (btns & 0x02) ? HIGH : LOW);

#if defined(ARDUINO_ARCH_ESP32)
    if (gTrigSeen) {
        gTrigSeen = false;
        uint64_t echoUs = (uint64_t)(((uint32_t)distMm * 2000UL) / 343UL);
        esp_timer_stop(gEchoOffTimer);
        gpio_set_level((gpio_num_t)SIMULATOR_PIN_ULTRASONIC_ECHO_OUT, 1);
        esp_timer_start_once(gEchoOffTimer, echoUs);
    }
#else
    bool trigNow = false;
#if defined(__AVR__)
    noInterrupts(); if (gTrigSeen) { gTrigSeen = false; trigNow = true; } interrupts();
#else
    uint32_t pmTrig = _stm32_critical_enter(); if (gTrigSeen) { gTrigSeen = false; trigNow = true; } _stm32_critical_exit(pmTrig);
#endif
    if (trigNow) {
        uint32_t echoUs = ((uint32_t)distMm * 2000UL) / 343UL;
        digitalWrite(SIMULATOR_PIN_ULTRASONIC_ECHO_OUT, HIGH);
        gEchoEndUs = micros() + echoUs;
        gEchoActive = true;
    }
    if (gEchoActive && (int32_t)(micros() - gEchoEndUs) >= 0) {
        digitalWrite(SIMULATOR_PIN_ULTRASONIC_ECHO_OUT, LOW);
        gEchoActive = false;
    }
#endif

    uint32_t nowMs = millis();
    static int16_t pwmL = 0, pwmR = 0;

    if (nowMs - gLastTelemMs >= 20) {
        gLastTelemMs = nowMs;

        uint8_t dLA, dLB, dRA, dRB; uint16_t fLA, fLB, fRA, fRB;
        read_pwm(0, dLA, fLA); read_pwm(1, dLB, fLB); read_pwm(2, dRA, fRA); read_pwm(3, dRB, fRB);
        pwmL = (int16_t)dLA - (int16_t)dLB; pwmR = (int16_t)dRA - (int16_t)dRB;
        uint16_t freqL = (dLA >= dLB) ? fLA : fLB; uint16_t freqR = (dRA >= dRB) ? fRA : fRB;

#if defined(ARDUINO_ARCH_ESP32)
        uint8_t ledMask =
            ((uint8_t)gpio_get_level((gpio_num_t)SIMULATOR_PIN_LED_FRONT_LEFT_IN) << 0) |
            ((uint8_t)gpio_get_level((gpio_num_t)SIMULATOR_PIN_LED_FRONT_RIGHT_IN) << 1) |
            ((uint8_t)gpio_get_level((gpio_num_t)SIMULATOR_PIN_LED_REAR_RIGHT_IN) << 2) |
            ((uint8_t)gpio_get_level((gpio_num_t)SIMULATOR_PIN_LED_REAR_LEFT_IN) << 3);
        uint16_t trigCnt = gTrigCount;
#else
        uint8_t ledMask =
            ((uint8_t)digitalRead(SIMULATOR_PIN_LED_FRONT_LEFT_IN) << 0) |
            ((uint8_t)digitalRead(SIMULATOR_PIN_LED_FRONT_RIGHT_IN) << 1) |
            ((uint8_t)digitalRead(SIMULATOR_PIN_LED_REAR_RIGHT_IN) << 2) |
            ((uint8_t)digitalRead(SIMULATOR_PIN_LED_REAR_LEFT_IN) << 3);
#if defined(__AVR__)
        noInterrupts(); uint16_t trigCnt = gTrigCount; interrupts();
#else
        uint32_t pmCnt = _stm32_critical_enter(); uint16_t trigCnt = gTrigCount; _stm32_critical_exit(pmCnt);
#endif
#endif

        TELEMETRY[0] = ((uint32_t)(uint16_t)pwmL << 16) | (uint16_t)pwmR;
        TELEMETRY[1] = ((uint32_t)freqL << 16) | (uint16_t)freqR;
        TELEMETRY[2] = ((uint32_t)(ledMask & 0x0F) << 16) | trigCnt;
        TELEMETRY[3] = ((uint32_t)(uint16_t)gEncOutL << 16) | (uint16_t)gEncOutR;
    }

#if defined(ARDUINO_ARCH_ESP32)
    int64_t nowUs = esp_timer_get_time();
    if (abs(pwmL) >= 10) {
        int64_t halfUs = 500000LL / max(10, (abs(pwmL) * 120) / 100);
        if (nowUs - gLastEncLUs >= halfUs) {
            gLastEncLUs = nowUs; gEncStateL = !gEncStateL;
            digitalWrite(SIMULATOR_PIN_ENCODER_LEFT_OUT, gEncStateL);
            gEncOutL += (pwmL > 0) ? 1 : -1;
        }
    }
    if (abs(pwmR) >= 10) {
        int64_t halfUs = 500000LL / max(10, (abs(pwmR) * 120) / 100);
        if (nowUs - gLastEncRUs >= halfUs) {
            gLastEncRUs = nowUs; gEncStateR = !gEncStateR;
            digitalWrite(SIMULATOR_PIN_ENCODER_RIGHT_OUT, gEncStateR);
            gEncOutR += (pwmR > 0) ? 1 : -1;
        }
    }
#else
    uint32_t nowUs = micros();
    if (abs(pwmL) >= 10) {
        uint32_t halfUs = 500000UL / (uint32_t)max(10, (abs(pwmL) * 120) / 100);
        if ((uint32_t)(nowUs - gLastEncLUs) >= halfUs) {
            gLastEncLUs = nowUs; gEncStateL = !gEncStateL;
            digitalWrite(SIMULATOR_PIN_ENCODER_LEFT_OUT, gEncStateL);
            gEncOutL += (pwmL > 0) ? 1 : -1;
        }
    }
    if (abs(pwmR) >= 10) {
        uint32_t halfUs = 500000UL / (uint32_t)max(10, (abs(pwmR) * 120) / 100);
        if ((uint32_t)(nowUs - gLastEncRUs) >= halfUs) {
            gLastEncRUs = nowUs; gEncStateR = !gEncStateR;
            digitalWrite(SIMULATOR_PIN_ENCODER_RIGHT_OUT, gEncStateR);
            gEncOutR += (pwmR > 0) ? 1 : -1;
        }
    }
#endif
}
