#include <serial_register.h>
#include "twin_pins.h"
#include "driver/gpio.h"
#include "esp_timer.h"

static volatile uint32_t* const COMMAND_WORD = mailbox_pointer(0);
static volatile uint32_t* const TELEMETRY    = mailbox_pointer(1);

struct PwmCapture {
    uint8_t pin;
    volatile int64_t  riseUs;
    volatile int64_t  lastEdgeUs;
    volatile uint32_t highUs;
    volatile uint32_t periodUs;
};

static portMUX_TYPE gMux = portMUX_INITIALIZER_UNLOCKED;
static PwmCapture gCapture[4] = {
    {SIMULATOR_PIN_MOTOR_LEFT_FWD_IN,  0, 0, 0, 0},
    {SIMULATOR_PIN_MOTOR_LEFT_REV_IN,  0, 0, 0, 0},
    {SIMULATOR_PIN_MOTOR_RIGHT_FWD_IN, 0, 0, 0, 0},
    {SIMULATOR_PIN_MOTOR_RIGHT_REV_IN, 0, 0, 0, 0}
};

static void IRAM_ATTR capture_edge(int idx) {
    PwmCapture& c = gCapture[idx];
    int lvl = gpio_get_level((gpio_num_t)c.pin);
    int64_t now = esp_timer_get_time();
    portENTER_CRITICAL_ISR(&gMux);
    if (lvl == 1) {
        if (c.riseUs > 0 && now > c.riseUs) {
            c.periodUs = (uint32_t)(now - c.riseUs);
        }
        c.riseUs = now;
    } else {
        if (c.riseUs > 0 && now > c.riseUs) {
            c.highUs = (uint32_t)(now - c.riseUs);
        }
    }
    c.lastEdgeUs = now;
    portEXIT_CRITICAL_ISR(&gMux);
}

void IRAM_ATTR isr_left_fwd()  { capture_edge(0); }
void IRAM_ATTR isr_left_rev()  { capture_edge(1); }
void IRAM_ATTR isr_right_fwd() { capture_edge(2); }
void IRAM_ATTR isr_right_rev() { capture_edge(3); }

static volatile bool gTrigSeen = false;
static volatile uint16_t gTrigCount = 0;
static esp_timer_handle_t gEchoOffTimer = nullptr;

static void echo_off_cb(void* arg) {
    (void)arg;
    gpio_set_level((gpio_num_t)SIMULATOR_PIN_ULTRASONIC_ECHO_OUT, 0);
}

void IRAM_ATTR isr_ultrasonic_trig() {
    gTrigSeen = true;
    gTrigCount++;
}

static void read_pwm(int idx, uint8_t& dutyPct, uint16_t& freqHz) {
    int64_t now = esp_timer_get_time();
    portENTER_CRITICAL(&gMux);
    int64_t  lastEdge = gCapture[idx].lastEdgeUs;
    uint32_t highUs   = gCapture[idx].highUs;
    uint32_t periodUs = gCapture[idx].periodUs;
    portEXIT_CRITICAL(&gMux);

    if (lastEdge == 0 || (now - lastEdge) > 20000) {
        dutyPct = gpio_get_level((gpio_num_t)gCapture[idx].pin) ? 100 : 0;
        freqHz = 0;
        return;
    }

    if (periodUs > 0) {
        uint32_t d = (highUs * 100UL) / periodUs;
        dutyPct = (uint8_t)min((uint32_t)100, d);
        freqHz = (uint16_t)(1000000UL / periodUs);
    } else {
        dutyPct = 0;
        freqHz = 0;
    }
}

static int64_t  gLastEncLUs = 0, gLastEncRUs = 0;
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
    tArgs.callback = &echo_off_cb;
    tArgs.name = "us_echo_off";
    esp_timer_create(&tArgs, &gEchoOffTimer);

    attachInterrupt(SIMULATOR_PIN_MOTOR_LEFT_FWD_IN, isr_left_fwd, CHANGE);
    attachInterrupt(SIMULATOR_PIN_MOTOR_LEFT_REV_IN, isr_left_rev, CHANGE);
    attachInterrupt(SIMULATOR_PIN_MOTOR_RIGHT_FWD_IN, isr_right_fwd, CHANGE);
    attachInterrupt(SIMULATOR_PIN_MOTOR_RIGHT_REV_IN, isr_right_rev, CHANGE);
    attachInterrupt(SIMULATOR_PIN_ULTRASONIC_TRIG_IN, isr_ultrasonic_trig, FALLING);

    serial_register_begin("TWIN_SIMULATOR", 115200);
}

void loop() {
    serial_register_poll();

    uint32_t cmd = *COMMAND_WORD;
    uint8_t  btns     = (cmd >> 20) & 0x0F;
    uint8_t  lineMask = (cmd >> 16) & 0x0F;
    uint16_t distMm   = cmd & 0xFFFF;
    if (distMm < 40) distMm = 40;
    if (distMm > 3000) distMm = 3000;

    digitalWrite(SIMULATOR_PIN_LINE_LEFT_OUT, (lineMask & 0x04) ? HIGH : LOW);
    digitalWrite(SIMULATOR_PIN_LINE_MIDDLE_OUT, (lineMask & 0x02) ? HIGH : LOW);
    digitalWrite(SIMULATOR_PIN_LINE_RIGHT_OUT, (lineMask & 0x01) ? HIGH : LOW);
    digitalWrite(SIMULATOR_PIN_BUTTON_ONE_OUT, (btns & 0x01) ? HIGH : LOW);
    digitalWrite(SIMULATOR_PIN_BUTTON_TWO_OUT, (btns & 0x02) ? HIGH : LOW);

    if (gTrigSeen) {
        gTrigSeen = false;
        uint64_t echoUs = (uint64_t)((distMm * 2000UL) / 343UL);
        esp_timer_stop(gEchoOffTimer);
        gpio_set_level((gpio_num_t)SIMULATOR_PIN_ULTRASONIC_ECHO_OUT, 1);
        esp_timer_start_once(gEchoOffTimer, echoUs);
    }

    uint32_t nowMs = millis();
    static int16_t pwmL = 0, pwmR = 0;

    if (nowMs - gLastTelemMs >= 20) {
        gLastTelemMs = nowMs;

        uint8_t dLA, dLB, dRA, dRB;
        uint16_t fLA, fLB, fRA, fRB;
        read_pwm(0, dLA, fLA);
        read_pwm(1, dLB, fLB);
        read_pwm(2, dRA, fRA);
        read_pwm(3, dRB, fRB);

        pwmL = (int16_t)dLA - (int16_t)dLB;
        pwmR = (int16_t)dRA - (int16_t)dRB;
        uint16_t freqL = (dLA >= dLB) ? fLA : fLB;
        uint16_t freqR = (dRA >= dRB) ? fRA : fRB;

        uint8_t ledMask =
            ((uint8_t)gpio_get_level((gpio_num_t)SIMULATOR_PIN_LED_FRONT_LEFT_IN) << 0) |
            ((uint8_t)gpio_get_level((gpio_num_t)SIMULATOR_PIN_LED_FRONT_RIGHT_IN) << 1) |
            ((uint8_t)gpio_get_level((gpio_num_t)SIMULATOR_PIN_LED_REAR_RIGHT_IN) << 2) |
            ((uint8_t)gpio_get_level((gpio_num_t)SIMULATOR_PIN_LED_REAR_LEFT_IN) << 3);

        TELEMETRY[0] = ((uint32_t)(uint16_t)pwmL << 16) | (uint16_t)pwmR;
        TELEMETRY[1] = ((uint32_t)freqL << 16) | (uint16_t)freqR;
        TELEMETRY[2] = ((uint32_t)(ledMask & 0x0F) << 16) | (uint16_t)gTrigCount;
        TELEMETRY[3] = ((uint32_t)(uint16_t)gEncOutL << 16) | (uint16_t)gEncOutR;
    }

    int64_t nowUs = esp_timer_get_time();
    if (abs(pwmL) >= 10) {
        int64_t halfUs = 500000LL / max(10, (abs(pwmL) * 120) / 100);
        if (nowUs - gLastEncLUs >= halfUs) {
            gLastEncLUs = nowUs;
            gEncStateL = !gEncStateL;
            digitalWrite(SIMULATOR_PIN_ENCODER_LEFT_OUT, gEncStateL);
            gEncOutL += (pwmL > 0) ? 1 : -1;
        }
    }
    if (abs(pwmR) >= 10) {
        int64_t halfUs = 500000LL / max(10, (abs(pwmR) * 120) / 100);
        if (nowUs - gLastEncRUs >= halfUs) {
            gLastEncRUs = nowUs;
            gEncStateR = !gEncStateR;
            digitalWrite(SIMULATOR_PIN_ENCODER_RIGHT_OUT, gEncStateR);
            gEncOutR += (pwmR > 0) ? 1 : -1;
        }
    }
}
