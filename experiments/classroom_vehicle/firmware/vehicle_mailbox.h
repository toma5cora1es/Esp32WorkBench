#pragma once
// Shared RTC Slow Memory mailbox at 0x50001800: one plain 32-bit variable per signal (no bit-packing).
#include <stdint.h>
#include <serial_register.h>

struct VehicleMailbox {
    // Commands written by MATLAB -> ESP32 (0x50001800 .. 0x5000180C)
    int32_t  resetFlag;         // 1 = clear encoders, pose, and fault latches (auto-cleared to 0)
    int32_t  commandMode;       // 0=INIT, 1=IDLE_SAFE, 2=MANUAL_DRIVE, 3=SCAN
    int32_t  commandLeftPct;    // Left wheel request (-100..100)
    int32_t  commandRightPct;   // Right wheel request (-100..100)

    // Telemetry written by ESP32 robot -> MATLAB (0x50001810 .. 0x50001834)
    int32_t  encoderLeft;       // Left wheel encoder edges
    int32_t  encoderRight;      // Right wheel encoder edges
    int32_t  ultrasonicMm;      // Filtered HC-SR04 distance in mm
    int32_t  fsmState;          // Active safety state (0..5)
    int32_t  posXMm;            // Odometry X position in mm
    int32_t  posYMm;            // Odometry Y position in mm
    int32_t  thetaMrad;         // Odometry heading in milliradians
    int32_t  velocityMms;       // Rolling linear speed in mm/s
    int32_t  buttonOne;         // Push-button T1 (0 or 1)
    int32_t  buttonTwo;         // Push-button T2 (0 or 1)

    // Link diagnostics written by bridge / master (0x50001838 .. 0x50001844)
    uint32_t rttUs;             // ESP-NOW round-trip time in microseconds
    uint32_t linkAgeMs;         // Milliseconds since last fresh command/reply
    uint32_t txSuccessCount;    // ESP-NOW packets acknowledged
    uint32_t txFailureCount;    // ESP-NOW packets failed
};

static volatile VehicleMailbox* const VEHICLE_MAILBOX =
    (volatile VehicleMailbox*)(uintptr_t)MAILBOX_BASE_ADDRESS;

static inline void vehicle_mailbox_init_defaults() {
    VEHICLE_MAILBOX->resetFlag       = 0;
    VEHICLE_MAILBOX->commandMode     = 1;     // STATE_IDLE_SAFE
    VEHICLE_MAILBOX->commandLeftPct  = 0;
    VEHICLE_MAILBOX->commandRightPct = 0;

    VEHICLE_MAILBOX->encoderLeft     = 0;
    VEHICLE_MAILBOX->encoderRight    = 0;
    VEHICLE_MAILBOX->ultrasonicMm    = 3000;
    VEHICLE_MAILBOX->fsmState        = 1;     // STATE_IDLE_SAFE
    VEHICLE_MAILBOX->posXMm          = 0;
    VEHICLE_MAILBOX->posYMm          = 0;
    VEHICLE_MAILBOX->thetaMrad       = 0;
    VEHICLE_MAILBOX->velocityMms     = 0;
    VEHICLE_MAILBOX->buttonOne       = 0;
    VEHICLE_MAILBOX->buttonTwo       = 0;

    VEHICLE_MAILBOX->rttUs           = 0;
    VEHICLE_MAILBOX->linkAgeMs       = 9999;  // sentinel until first host/robot packet arrives
    VEHICLE_MAILBOX->txSuccessCount  = 0;
    VEHICLE_MAILBOX->txFailureCount  = 0;
}
