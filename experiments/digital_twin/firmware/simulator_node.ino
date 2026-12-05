// Board B (Simulator) for the HIL Digital Twin: captures Device PWM duty/frequency and
// synthesizes virtual encoder pulses, HC-SR04 echo timing, and line/button states over wires.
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

// Measure PWM high time and full period between consecutive rising edges in ISR.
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

// Hardware timer callback drops ECHO LOW after exact microsecond delay without blocking loop().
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

    // No edge for >20 ms means DC 0% or 100%, so fall back to reading the static pin level.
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

// Unpack MATLAB virtual environment word [btns|lineMask|dist_mm] and drive simulated sensor GPIOs.
static void apply_virtual_sensors(uint32_t cmd, uint16_t& distMmOut) {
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
    distMmOut = distMm;
}

// Convert target distance (mm) to echo pulse width us = (distMm * 2000) / 343 and schedule non-blocking drop.
static void trigger_virtual_echo_if_pending(uint16_t distMm) {
    if (!gTrigSeen) return;
    gTrigSeen = false;
    uint64_t echoUs = (uint64_t)((distMm * 2000UL) / 343UL);
    esp_timer_stop(gEchoOffTimer);
    gpio_set_level((gpio_num_t)SIMULATOR_PIN_ULTRASONIC_ECHO_OUT, 1);
    esp_timer_start_once(gEchoOffTimer, echoUs);
}

// Sample captured motor PWM + Device LED inputs at 50 Hz and pack TELEMETRY[0..3].
static void publish_pwm_telemetry(int16_t& pwmLOut, int16_t& pwmROut) {
    uint8_t dLA, dLB, dRA, dRB;
    uint16_t fLA, fLB, fRA, fRB;
    read_pwm(0, dLA, fLA);
    read_pwm(1, dLB, fLB);
    read_pwm(2, dRA, fRA);
    read_pwm(3, dRB, fRB);

    pwmLOut = (int16_t)dLA - (int16_t)dLB;
    pwmROut = (int16_t)dRA - (int16_t)dRB;
    uint16_t freqL = (dLA >= dLB) ? fLA : fLB;
    uint16_t freqR = (dRA >= dRB) ? fRA : fRB;

    uint8_t ledMask =
        ((uint8_t)gpio_get_level((gpio_num_t)SIMULATOR_PIN_LED_FRONT_LEFT_IN) << 0) |
        ((uint8_t)gpio_get_level((gpio_num_t)SIMULATOR_PIN_LED_FRONT_RIGHT_IN) << 1) |
        ((uint8_t)gpio_get_level((gpio_num_t)SIMULATOR_PIN_LED_REAR_RIGHT_IN) << 2) |
        ((uint8_t)gpio_get_level((gpio_num_t)SIMULATOR_PIN_LED_REAR_LEFT_IN) << 3);

    TELEMETRY[0] = ((uint32_t)(uint16_t)pwmLOut << 16) | (uint16_t)pwmROut;
    TELEMETRY[1] = ((uint32_t)freqL << 16) | (uint16_t)freqR;
    TELEMETRY[2] = ((uint32_t)(ledMask & 0x0F) << 16) | (uint16_t)gTrigCount;
    TELEMETRY[3] = ((uint32_t)(uint16_t)gEncOutL << 16) | (uint16_t)gEncOutR;
}

// Toggle synthetic optical-encoder square wave proportional to captured motor PWM (>= 10% deadband).
static void step_encoder_channel(int64_t nowUs, int16_t pwmPct, int pin,
                                 int64_t& lastUs, uint8_t& pinState, int16_t& tickCount) {
    if (abs(pwmPct) < 10) return;
    int64_t halfUs = 500000LL / max(10, (abs(pwmPct) * 120) / 100);
    if (nowUs - lastUs >= halfUs) {
        lastUs = nowUs;
        pinState = !pinState;
        digitalWrite(pin, pinState);
        tickCount += (pwmPct > 0) ? 1 : -1;
    }
}

void setup() {
    *COMMAND_WORD = 0x0000015EUL; // default 350 mm virtual obstacle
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

    uint16_t distMm = 350;
    apply_virtual_sensors(*COMMAND_WORD, distMm);
    trigger_virtual_echo_if_pending(distMm);

    uint32_t nowMs = millis();
    static int16_t pwmL = 0, pwmR = 0;
    if (nowMs - gLastTelemMs >= 20) {
        gLastTelemMs = nowMs;
        publish_pwm_telemetry(pwmL, pwmR);
    }

    int64_t nowUs = esp_timer_get_time();
    step_encoder_channel(nowUs, pwmL, SIMULATOR_PIN_ENCODER_LEFT_OUT,  gLastEncLUs, gEncStateL, gEncOutL);
    step_encoder_channel(nowUs, pwmR, SIMULATOR_PIN_ENCODER_RIGHT_OUT, gLastEncRUs, gEncStateR, gEncOutR);
}
