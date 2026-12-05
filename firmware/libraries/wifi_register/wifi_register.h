#pragma once
#if !defined(ARDUINO_ARCH_ESP32)
#error "wifi_register.h requires an ESP32 target."
#endif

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
    WiFi.setSleep(false);

    if (_wifi_server != nullptr) {
        delete _wifi_server;
    }
    _wifi_server = new WiFiServer(port);
    _wifi_server->begin();
    _wifi_server->setNoDelay(true);
}

inline void _wifi_execute_command(WiFiClient& client, char* line) {
    while (*line == ' ' || *line == '\t') {
        line++;
    }
    if (*line == '\0') {
        return;
    }

    char outBuf[640];
    int outLen = 0;

    if (strcmp(line, "STATUS") == 0) {
        outLen = snprintf(outBuf, sizeof(outBuf), "WORKBENCH_READY %s ARCH=ESP32 IP=%s\n",
            _wifi_node_tag, WiFi.softAPIP().toString().c_str());
        client.write((const uint8_t*)outBuf, outLen);
        return;
    }

    if ((line[0] == 'R' || line[0] == 'r') && line[1] == ' ') {
        uint32_t address = (uint32_t)strtoul(line + 2, nullptr, 16);
        uint32_t value = *(volatile uint32_t*)(uintptr_t)address;
        outLen = snprintf(outBuf, sizeof(outBuf), "%08X\n", (unsigned int)value);
        client.write((const uint8_t*)outBuf, outLen);
        return;
    }

    if ((line[0] == 'W' || line[0] == 'w') && line[1] == ' ') {
        char* endPointer = nullptr;
        uint32_t address = (uint32_t)strtoul(line + 2, &endPointer, 16);
        uint32_t value = (uint32_t)strtoul(endPointer, nullptr, 16);
        *(volatile uint32_t*)(uintptr_t)address = value;
        _wifi_last_write_ms = millis();
        uint32_t readBack = *(volatile uint32_t*)(uintptr_t)address;
        outLen = snprintf(outBuf, sizeof(outBuf), "%08X\n", (unsigned int)readBack);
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
            uint32_t value = *(volatile uint32_t*)(uintptr_t)(address + (uint32_t)(i * 4));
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

inline void wifi_register_poll() {
    if (_wifi_server == nullptr) {
        return;
    }

    WiFiClient incoming = _wifi_server->accept();
    if (incoming) {
        if (_wifi_client && _wifi_client.connected()) {
            _wifi_client.stop();
        }
        _wifi_client = incoming;
        _wifi_client.setNoDelay(true);
        _wifi_rx_length = 0;
    }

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
