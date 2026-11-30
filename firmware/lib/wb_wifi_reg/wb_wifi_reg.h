#pragma once
#include <Arduino.h>
#include <WiFi.h>
#include <stdint.h>
#include <stdio.h>
#include "esp_log.h"

static WiFiServer* _wb_wifi_srv = nullptr;
static WiFiClient  _wb_wifi_cli;
static char _wb_wifi_rx[128];
static size_t _wb_wifi_rx_len = 0;
static const char* _wb_wifi_tag = "WB_WIFI_REG";
static volatile uint32_t _wb_wifi_last_write_ms = 0;

inline uint32_t wb_wifi_reg_last_write_ms() {
    return _wb_wifi_last_write_ms;
}

inline bool wb_wifi_reg_connected() {
    return _wb_wifi_cli && _wb_wifi_cli.connected();
}

inline void wb_wifi_reg_begin(const char* nodeTag, const char* ssid, const char* pass, uint8_t channel = 6, uint16_t port = 3333) {
    _wb_wifi_tag = nodeTag;
    _wb_wifi_last_write_ms = 0;
    esp_log_level_set("*", ESP_LOG_NONE);

    WiFi.mode(WIFI_AP);
    WiFi.softAP(ssid, pass, channel);
    WiFi.setSleep(false);

    if (_wb_wifi_srv != nullptr) {
        delete _wb_wifi_srv;
    }
    _wb_wifi_srv = new WiFiServer(port);
    _wb_wifi_srv->begin();
    _wb_wifi_srv->setNoDelay(true);
}

inline void _wb_wifi_exec(WiFiClient& cli, char* line) {
    while (*line == ' ' || *line == '\t') {
        line++;
    }
    if (*line == '\0') {
        return;
    }

    char outBuf[640];
    int outLen = 0;

    if (strcmp(line, "STATUS") == 0) {
        outLen = snprintf(outBuf, sizeof(outBuf), "ESP32_READY %s IP=%s\n",
            _wb_wifi_tag, WiFi.softAPIP().toString().c_str());
        cli.write((const uint8_t*)outBuf, outLen);
        return;
    }

    if ((line[0] == 'R' || line[0] == 'r') && line[1] == ' ') {
        uint32_t addr = (uint32_t)strtoul(line + 2, nullptr, 16);
        uint32_t val = *(volatile uint32_t*)addr;
        outLen = snprintf(outBuf, sizeof(outBuf), "%08X\n", (unsigned int)val);
        cli.write((const uint8_t*)outBuf, outLen);
        return;
    }

    if ((line[0] == 'W' || line[0] == 'w') && line[1] == ' ') {
        char* endPtr = nullptr;
        uint32_t addr = (uint32_t)strtoul(line + 2, &endPtr, 16);
        uint32_t val = (uint32_t)strtoul(endPtr, nullptr, 16);
        *(volatile uint32_t*)addr = val;
        _wb_wifi_last_write_ms = millis();
        uint32_t rb = *(volatile uint32_t*)addr;
        outLen = snprintf(outBuf, sizeof(outBuf), "%08X\n", (unsigned int)rb);
        cli.write((const uint8_t*)outBuf, outLen);
        return;
    }

    if ((line[0] == 'D' || line[0] == 'd') && line[1] == ' ') {
        char* endPtr = nullptr;
        uint32_t addr = (uint32_t)strtoul(line + 2, &endPtr, 16);
        int count = (int)strtol(endPtr, nullptr, 10);
        if (count < 1) count = 1;
        if (count > 64) count = 64;
        for (int i = 0; i < count && outLen < (int)sizeof(outBuf) - 12; i++) {
            uint32_t val = *(volatile uint32_t*)(addr + (uint32_t)(i * 4));
            outLen += snprintf(outBuf + outLen, sizeof(outBuf) - outLen,
                (i > 0) ? " %08X" : "%08X", (unsigned int)val);
        }
        outBuf[outLen++] = '\n';
        cli.write((const uint8_t*)outBuf, outLen);
        return;
    }

    outLen = snprintf(outBuf, sizeof(outBuf), "ERR_UNKNOWN_CMD %s\n", line);
    cli.write((const uint8_t*)outBuf, outLen);
}

inline void wb_wifi_reg_poll() {
    if (_wb_wifi_srv == nullptr) {
        return;
    }

    WiFiClient incoming = _wb_wifi_srv->accept();
    if (incoming) {
        if (_wb_wifi_cli && _wb_wifi_cli.connected()) {
            _wb_wifi_cli.stop();
        }
        _wb_wifi_cli = incoming;
        _wb_wifi_cli.setNoDelay(true);
        _wb_wifi_rx_len = 0;
    }

    while (_wb_wifi_cli && _wb_wifi_cli.connected() && _wb_wifi_cli.available() > 0) {
        char c = (char)_wb_wifi_cli.read();
        if (c == '\r') {
            continue;
        }
        if (c == '\n') {
            _wb_wifi_rx[_wb_wifi_rx_len] = '\0';
            _wb_wifi_exec(_wb_wifi_cli, _wb_wifi_rx);
            _wb_wifi_rx_len = 0;
        } else if (_wb_wifi_rx_len < sizeof(_wb_wifi_rx) - 1) {
            _wb_wifi_rx[_wb_wifi_rx_len++] = c;
        }
    }
}