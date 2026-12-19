#pragma once
// 32-bit ASCII UART register server (STATUS, R <HEX>, W <HEX> <HEX>..., D <HEX> <N>)
// plus shared 32-word RTC slow-memory mailbox at 0x50001800..0x5000187C.
#include <Arduino.h>
#include <stdint.h>
#include "esp_log.h"

static const uint32_t MAILBOX_BASE_ADDRESS = 0x50001800UL;
static const uint32_t MAILBOX_WORD_COUNT   = 32UL;

static char _serial_rx_buffer[128];
static size_t _serial_rx_length = 0;
static const char* _serial_node_tag = "SERIAL_REGISTER";
static volatile uint32_t _serial_last_write_ms = 0;

// volatile prevents the compiler from caching memory-mapped peripheral or mailbox reads.
static inline uint32_t _serial_reg_read32(uint32_t address) {
    return *(volatile uint32_t*)(uintptr_t)address;
}

static inline void _serial_reg_write32(uint32_t address, uint32_t value) {
    *(volatile uint32_t*)(uintptr_t)address = value;
}

// Keep out-of-range indices inside the RTC mailbox window.
inline volatile uint32_t* mailbox_pointer(uint8_t wordIndex = 0) {
    if (wordIndex >= MAILBOX_WORD_COUNT) {
        wordIndex = 0;
    }
    return (volatile uint32_t*)(uintptr_t)(MAILBOX_BASE_ADDRESS + ((uint32_t)wordIndex * 4UL));
}

// Timestamp of the last 'W' command; watchdogs use this to detect stale host links.
inline uint32_t serial_register_last_write_ms() {
    return _serial_last_write_ms;
}

inline void serial_register_begin(const char* nodeTag = "SERIAL_REGISTER", uint32_t baud = 115200) {
    _serial_node_tag = nodeTag;
    _serial_last_write_ms = 0;
    // Silence ESP-IDF log banners so asynchronous text never corrupts the UART protocol.
    esp_log_level_set("*", ESP_LOG_NONE);
    if (baud > 0) {
        Serial.begin(baud);
    }
    while (Serial.available()) {
        Serial.read();
    }
    Serial.printf("ESP32_READY %s\n", _serial_node_tag);
}

inline void _serial_execute_command(char* line) {
    while (*line == ' ' || *line == '\t') {
        line++;
    }
    if (*line == '\0') {
        return;
    }

    if (strcmp(line, "STATUS") == 0) {
        Serial.printf("ESP32_READY %s\n", _serial_node_tag);
        return;
    }

    if ((line[0] == 'R' || line[0] == 'r') && line[1] == ' ') {
        uint32_t address = (uint32_t)strtoul(line + 2, nullptr, 16);
        Serial.printf("%08X\n", (unsigned int)_serial_reg_read32(address));
        return;
    }

    if ((line[0] == 'W' || line[0] == 'w') && line[1] == ' ') {
        char* cursor = nullptr;
        uint32_t address = (uint32_t)strtoul(line + 2, &cursor, 16);
        int written = 0;
        // Write 1..16 consecutive 32-bit words atomically in a single line command.
        while (cursor != nullptr && written < 16) {
            while (*cursor == ' ' || *cursor == '\t') {
                cursor++;
            }
            if (*cursor == '\0') {
                break;
            }
            char* nextCursor = nullptr;
            uint32_t value = (uint32_t)strtoul(cursor, &nextCursor, 16);
            if (nextCursor == cursor) {
                break;
            }
            _serial_reg_write32(address + (uint32_t)(written * 4), value);
            cursor = nextCursor;
            written++;
        }
        _serial_last_write_ms = millis();
        // Read back the written registers so MATLAB sees the actual stored values.
        for (int i = 0; i < written; i++) {
            if (i > 0) Serial.print(' ');
            Serial.printf("%08X", (unsigned int)_serial_reg_read32(address + (uint32_t)(i * 4)));
        }
        Serial.print('\n');
        return;
    }

    if ((line[0] == 'D' || line[0] == 'd') && line[1] == ' ') {
        char* endPointer = nullptr;
        uint32_t address = (uint32_t)strtoul(line + 2, &endPointer, 16);
        // Clamp burst length to 1..64 words so one reply fits a single line buffer.
        int count = (int)strtol(endPointer, nullptr, 10);
        if (count < 1) count = 1;
        if (count > 64) count = 64;
        for (int i = 0; i < count; i++) {
            uint32_t value = _serial_reg_read32(address + (uint32_t)(i * 4));
            if (i > 0) Serial.print(' ');
            Serial.printf("%08X", (unsigned int)value);
        }
        Serial.print('\n');
        return;
    }

    Serial.printf("ERR_UNKNOWN_CMD %s\n", line);
}

// Non-blocking '\n'-framed line reader; safe to call every iteration of loop().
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
