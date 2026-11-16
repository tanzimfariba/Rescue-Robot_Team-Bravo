#pragma once
#include <Arduino.h>
#include <WiFi.h>
#include "test_config.h"

inline bool wifiConnect(uint32_t timeoutMs = 20000) {
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);  // WiFi power save adds latency: keep it off for streaming
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED) {
    if (millis() - t0 > timeoutMs) { Serial.println("\nWiFi connect FAILED"); return false; }
    delay(250);
    Serial.print('.');
  }
  Serial.printf("\nWiFi OK, IP %s, RSSI %d dBm\n", WiFi.localIP().toString().c_str(), WiFi.RSSI());
  return true;
}
