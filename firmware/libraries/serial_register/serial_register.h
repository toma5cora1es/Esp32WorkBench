#pragma once
#include <Arduino.h>
#include <stdint.h>
#include "esp_log.h"

static const uint32_t MAILBOX_BASE_ADDRESS = 0x50001800UL;
static const uint32_t MAILBOX_WORD_COUNT   = 8UL;

static char _serial_rx_buffer[128];
static size_t _serial_rx_length = 0;
static const char* _serial_node_tag = "SERIAL_REGISTER";
static volatile uint32_t _serial_last_write_ms = 0;

inline volatile uint32_t* mailbox_pointer(uint8_t wordIndex = 0) {
    return (volatile uint32_t*)(uintptr_t)(MAILBOX_BASE_ADDRESS + ((uint32_t)(wordIndex & 0x07u) * 4UL));
}

inline uint32_t serial_register_last_write_ms() {
    return _serial_last_write_ms;
}

inline void serial_register_begin(const char* nodeTag = "SERIAL_REGISTER", uint32_t baud = 115200) {
    _serial_node_tag = nodeTag;
    _serial_last_write_ms = 0;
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
        uint32_t value = *(volatile uint32_t*)(uintptr_t)address;
        Serial.printf("%08X\n", (unsigned int)value);
        return;
    }

    if ((line[0] == 'W' || line[0] == 'w') && line[1] == ' ') {
        char* endPointer = nullptr;
        uint32_t address = (uint32_t)strtoul(line + 2, &endPointer, 16);
        uint32_t value = (uint32_t)strtoul(endPointer, nullptr, 16);
        *(volatile uint32_t*)(uintptr_t)address = value;
        _serial_last_write_ms = millis();
        uint32_t readBack = *(volatile uint32_t*)(uintptr_t)address;
        Serial.printf("%08X\n", (unsigned int)readBack);
        return;
    }

    if ((line[0] == 'D' || line[0] == 'd') && line[1] == ' ') {
        char* endPointer = nullptr;
        uint32_t address = (uint32_t)strtoul(line + 2, &endPointer, 16);
        int count = (int)strtol(endPointer, nullptr, 10);
        if (count < 1) count = 1;
        if (count > 64) count = 64;
        for (int i = 0; i < count; i++) {
            uint32_t value = *(volatile uint32_t*)(uintptr_t)(address + (uint32_t)(i * 4));
            if (i > 0) Serial.print(' ');
            Serial.printf("%08X", (unsigned int)value);
        }
        Serial.print('\n');
        return;
    }

    Serial.printf("ERR_UNKNOWN_CMD %s\n", line);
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
