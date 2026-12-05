#pragma once
#include <Arduino.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#if defined(ARDUINO_ARCH_ESP32)
#include "esp_log.h"
#endif

// Shared 8-word (32-byte) command & telemetry mailbox at 0x50001800..0x5000181F.
// On ESP32, this maps directly to RTC slow memory; on AVR and STM32, it maps to SRAM
// because 0x50000000 on STM32F446RE is the unclocked USB OTG FS peripheral (BusFault).
static const uint32_t MAILBOX_BASE_ADDRESS = 0x50001800UL;
static const uint32_t MAILBOX_WORD_COUNT   = 8UL;

#if !defined(ARDUINO_ARCH_ESP32)
static volatile uint32_t _serial_mailbox[8] = {0};
#endif

#if defined(__AVR__)
static char _serial_rx_buffer[64];
#else
static char _serial_rx_buffer[128];
#endif

static size_t _serial_rx_length = 0;
static const char* _serial_node_tag = "SERIAL_REGISTER";
static volatile uint32_t _serial_last_write_ms = 0;

inline volatile uint32_t* mailbox_pointer(uint8_t wordIndex = 0) {
#if defined(ARDUINO_ARCH_ESP32)
    return (volatile uint32_t*)(uintptr_t)(MAILBOX_BASE_ADDRESS + ((uint32_t)(wordIndex & 0x07u) * 4UL));
#else
    return &_serial_mailbox[wordIndex & 0x07u];
#endif
}

inline bool _is_mailbox_address(uint32_t address) {
    return (address >= MAILBOX_BASE_ADDRESS) &&
           (address < (MAILBOX_BASE_ADDRESS + MAILBOX_WORD_COUNT * 4UL));
}

inline uint32_t serial_register_last_write_ms() {
    return _serial_last_write_ms;
}

inline void _serial_print_hex32(uint32_t value) {
    static const char hexDigits[] = "0123456789ABCDEF";
    char buffer[9];
    for (int i = 7; i >= 0; i--) {
        buffer[i] = hexDigits[value & 0x0Fu];
        value >>= 4;
    }
    buffer[8] = '\0';
    Serial.print(buffer);
}

inline void _serial_print_ready() {
    Serial.print("WORKBENCH_READY ");
    Serial.print(_serial_node_tag);
#if defined(ARDUINO_ARCH_ESP32)
    Serial.print(" ARCH=ESP32\n");
#elif defined(__AVR__)
    Serial.print(" ARCH=AVR\n");
#elif defined(ARDUINO_ARCH_STM32)
    Serial.print(" ARCH=STM32\n");
#else
    Serial.print(" ARCH=UNKNOWN\n");
#endif
}

inline uint32_t _register_read(uint32_t address) {
#if defined(ARDUINO_ARCH_ESP32)
    return *(volatile uint32_t*)(uintptr_t)address;
#elif defined(__AVR__)
    if (_is_mailbox_address(address)) {
        return _serial_mailbox[(address - MAILBOX_BASE_ADDRESS) >> 2];
    }
    return (uint32_t)(*(volatile uint8_t*)(uintptr_t)address);
#else
    if (_is_mailbox_address(address)) {
        return _serial_mailbox[(address - MAILBOX_BASE_ADDRESS) >> 2];
    }
    return *(volatile uint32_t*)(uintptr_t)address;
#endif
}

inline uint32_t _register_write(uint32_t address, uint32_t value) {
#if defined(ARDUINO_ARCH_ESP32)
    *(volatile uint32_t*)(uintptr_t)address = value;
    _serial_last_write_ms = millis();
    return *(volatile uint32_t*)(uintptr_t)address;
#elif defined(__AVR__)
    if (_is_mailbox_address(address)) {
        uint8_t idx = (uint8_t)((address - MAILBOX_BASE_ADDRESS) >> 2);
        _serial_mailbox[idx] = value;
        _serial_last_write_ms = millis();
        return _serial_mailbox[idx];
    }
    *(volatile uint8_t*)(uintptr_t)address = (uint8_t)(value & 0xFFu);
    _serial_last_write_ms = millis();
    return (uint32_t)(*(volatile uint8_t*)(uintptr_t)address);
#else
    if (_is_mailbox_address(address)) {
        uint8_t idx = (uint8_t)((address - MAILBOX_BASE_ADDRESS) >> 2);
        _serial_mailbox[idx] = value;
        _serial_last_write_ms = millis();
        return _serial_mailbox[idx];
    }
    *(volatile uint32_t*)(uintptr_t)address = value;
    _serial_last_write_ms = millis();
    return *(volatile uint32_t*)(uintptr_t)address;
#endif
}

inline uint32_t _register_stride(uint32_t address) {
#if defined(__AVR__)
    return _is_mailbox_address(address) ? 4u : 1u;
#else
    (void)address;
    return 4u;
#endif
}

inline bool _is_aligned_for_target(uint32_t address) {
#if defined(ARDUINO_ARCH_STM32)
    return (address & 0x03UL) == 0UL;
#else
    (void)address;
    return true;
#endif
}

inline void serial_register_begin(const char* nodeTag = "SERIAL_REGISTER", uint32_t baud = 115200) {
    _serial_node_tag = nodeTag;
    _serial_last_write_ms = 0;
#if defined(ARDUINO_ARCH_ESP32)
    esp_log_level_set("*", ESP_LOG_NONE);
#endif
    if (baud > 0) {
        Serial.begin(baud);
    }
    while (Serial.available()) {
        Serial.read();
    }
    _serial_print_ready();
}

inline void _serial_execute_command(char* line) {
    while (*line == ' ' || *line == '\t') {
        line++;
    }
    if (*line == '\0') {
        return;
    }

    if (strcmp(line, "STATUS") == 0) {
        _serial_print_ready();
        return;
    }

    if ((line[0] == 'R' || line[0] == 'r') && line[1] == ' ') {
        uint32_t address = (uint32_t)strtoul(line + 2, nullptr, 16);
        if (!_is_aligned_for_target(address)) {
            Serial.print("ERR_UNALIGNED_ADDRESS\n");
            return;
        }
        uint32_t value = _register_read(address);
        _serial_print_hex32(value);
        Serial.print('\n');
        return;
    }

    if ((line[0] == 'W' || line[0] == 'w') && line[1] == ' ') {
        char* endPointer = nullptr;
        uint32_t address = (uint32_t)strtoul(line + 2, &endPointer, 16);
        if (!_is_aligned_for_target(address)) {
            Serial.print("ERR_UNALIGNED_ADDRESS\n");
            return;
        }
        uint32_t value = (uint32_t)strtoul(endPointer, nullptr, 16);
        uint32_t readBack = _register_write(address, value);
        _serial_print_hex32(readBack);
        Serial.print('\n');
        return;
    }

    if ((line[0] == 'D' || line[0] == 'd') && line[1] == ' ') {
        char* endPointer = nullptr;
        uint32_t address = (uint32_t)strtoul(line + 2, &endPointer, 16);
        if (!_is_aligned_for_target(address)) {
            Serial.print("ERR_UNALIGNED_ADDRESS\n");
            return;
        }
        int count = (int)strtol(endPointer, nullptr, 10);
        if (count < 1) count = 1;
        if (count > 64) count = 64;
        uint32_t stride = _register_stride(address);
        for (int i = 0; i < count; i++) {
            uint32_t value = _register_read(address + (uint32_t)i * stride);
            if (i > 0) Serial.print(' ');
            _serial_print_hex32(value);
        }
        Serial.print('\n');
        return;
    }

    Serial.print("ERR_UNKNOWN_CMD ");
    Serial.print(line);
    Serial.print('\n');
}

inline void serial_register_poll() {
    while (Serial.available() > 0) {
        char ch = (char)Serial.read();
        if (ch == '\r') {
            continue;
        }
        if (ch == '\n') {
            _serial_rx_buffer[_serial_rx_length] = '\0';
            _serial_execute_command(_serial_rx_buffer);
            _serial_rx_length = 0;
        } else if (_serial_rx_length < sizeof(_serial_rx_buffer) - 1) {
            _serial_rx_buffer[_serial_rx_length++] = ch;
        }
    }
}
