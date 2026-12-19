#pragma once
// SoftAP TCP register server (mirrors serial_register.h over Wi-Fi on port 3333).
#include <Arduino.h>
#include <WiFi.h>
#include <stdint.h>
#include <stdio.h>
#include "esp_log.h"

static WiFiServer* _wifi_server = nullptr;
static WiFiClient  _wifi_client;
static char _wifi_rx_buffer[128];
static size_t _wifi_rx_length = 0;
static const char* _wifi_node_tag = "WIFI_REGISTER";
static volatile uint32_t _wifi_last_write_ms = 0;

// volatile prevents the compiler from caching memory-mapped I/O or mailbox reads.
static inline uint32_t _wifi_reg_read32(uint32_t address) {
    return *(volatile uint32_t*)(uintptr_t)address;
}

static inline void _wifi_reg_write32(uint32_t address, uint32_t value) {
    *(volatile uint32_t*)(uintptr_t)address = value;
}

// Timestamp of the last TCP 'W' command; used by robot watchdogs.
inline uint32_t wifi_register_last_write_ms() {
    return _wifi_last_write_ms;
}

inline bool wifi_register_is_connected() {
    return _wifi_client && _wifi_client.connected();
}

inline void wifi_register_begin(const char* nodeTag, const char* ssid, const char* password, uint8_t channel = 6, uint16_t port = 3333) {
    _wifi_node_tag = nodeTag;
    _wifi_last_write_ms = 0;
    esp_log_level_set("*", ESP_LOG_NONE);

    WiFi.mode(WIFI_AP);
    WiFi.softAP(ssid, password, channel);
    // Keep Wi-Fi modem awake so control-loop TCP replies never stall in DTIM sleep.
    WiFi.setSleep(false);

    if (_wifi_server != nullptr) {
        delete _wifi_server;
    }
    _wifi_server = new WiFiServer(port);
    _wifi_server->begin();
    // Disable Nagle's algorithm so short ASCII replies flush immediately.
    _wifi_server->setNoDelay(true);
}

inline void _wifi_execute_command(WiFiClient& client, char* line) {
    while (*line == ' ' || *line == '\t') {
        line++;
    }
    if (*line == '\0') {
        return;
    }

    // Format into one buffer so each reply leaves as a single TCP packet (64 * 9 B < 640 B).
    char outBuf[640];
    int outLen = 0;

    if (strcmp(line, "STATUS") == 0) {
        outLen = snprintf(outBuf, sizeof(outBuf), "ESP32_READY %s IP=%s\n",
            _wifi_node_tag, WiFi.softAPIP().toString().c_str());
        client.write((const uint8_t*)outBuf, outLen);
        return;
    }

    if ((line[0] == 'R' || line[0] == 'r') && line[1] == ' ') {
        uint32_t address = (uint32_t)strtoul(line + 2, nullptr, 16);
        outLen = snprintf(outBuf, sizeof(outBuf), "%08X\n", (unsigned int)_wifi_reg_read32(address));
        client.write((const uint8_t*)outBuf, outLen);
        return;
    }

    if ((line[0] == 'W' || line[0] == 'w') && line[1] == ' ') {
        char* cursor = nullptr;
        uint32_t address = (uint32_t)strtoul(line + 2, &cursor, 16);
        int written = 0;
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
            _wifi_reg_write32(address + (uint32_t)(written * 4), value);
            cursor = nextCursor;
            written++;
        }
        _wifi_last_write_ms = millis();
        for (int i = 0; i < written && outLen < (int)sizeof(outBuf) - 12; i++) {
            uint32_t value = _wifi_reg_read32(address + (uint32_t)(i * 4));
            outLen += snprintf(outBuf + outLen, sizeof(outBuf) - outLen,
                (i > 0) ? " %08X" : "%08X", (unsigned int)value);
        }
        outBuf[outLen++] = '\n';
        client.write((const uint8_t*)outBuf, outLen);
        return;
    }

    if ((line[0] == 'D' || line[0] == 'd') && line[1] == ' ') {
        char* endPointer = nullptr;
        uint32_t address = (uint32_t)strtoul(line + 2, &endPointer, 16);
        int count = (int)strtol(endPointer, nullptr, 10);
        if (count < 1) count = 1;
        if (count > 64) count = 64;
        for (int i = 0; i < count && outLen < (int)sizeof(outBuf) - 12; i++) {
            uint32_t value = _wifi_reg_read32(address + (uint32_t)(i * 4));
            outLen += snprintf(outBuf + outLen, sizeof(outBuf) - outLen,
                (i > 0) ? " %08X" : "%08X", (unsigned int)value);
        }
        outBuf[outLen++] = '\n';
        client.write((const uint8_t*)outBuf, outLen);
        return;
    }

    outLen = snprintf(outBuf, sizeof(outBuf), "ERR_UNKNOWN_CMD %s\n", line);
    client.write((const uint8_t*)outBuf, outLen);
}

// Replace any previous client on reconnect so MATLAB never hangs behind a stale socket.
inline void _wifi_accept_client() {
    WiFiClient incoming = _wifi_server->accept();
    if (!incoming) {
        return;
    }
    if (_wifi_client && _wifi_client.connected()) {
        _wifi_client.stop();
    }
    _wifi_client = incoming;
    _wifi_client.setNoDelay(true);
    _wifi_rx_length = 0;
}

inline void wifi_register_poll() {
    if (_wifi_server == nullptr) {
        return;
    }
    _wifi_accept_client();

    while (_wifi_client && _wifi_client.connected() && _wifi_client.available() > 0) {
        char ch = (char)_wifi_client.read();
        if (ch == '\r') {
            continue;
        }
        if (ch == '\n') {
            _wifi_rx_buffer[_wifi_rx_length] = '\0';
            _wifi_execute_command(_wifi_client, _wifi_rx_buffer);
            _wifi_rx_length = 0;
        } else if (_wifi_rx_length < sizeof(_wifi_rx_buffer) - 1) {
            _wifi_rx_buffer[_wifi_rx_length++] = ch;
        }
    }
}
