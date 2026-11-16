#pragma once
// Shared settings for every rover test sketch. Edit here only.

// ---------- WiFi (2.4 GHz) ----------
#define WIFI_SSID "UIU-STUDENT"
#define WIFI_PASS "12345678"

// ---------- Ports (same as main firmware) ----------
#define HTTP_PORT 80
#define WS_PORT   82

// ---------- Camera pins ----------
// Freenove ESP32-S3-WROOM CAM map, written from memory.
// VERIFY against your board's documentation before trusting it.
#define CAM_PIN_PWDN  -1
#define CAM_PIN_RESET -1
#define CAM_PIN_XCLK  15
#define CAM_PIN_SIOD   4
#define CAM_PIN_SIOC   5
#define CAM_PIN_D0    11
#define CAM_PIN_D1     9
#define CAM_PIN_D2     8
#define CAM_PIN_D3    10
#define CAM_PIN_D4    12
#define CAM_PIN_D5    18
#define CAM_PIN_D6    17
#define CAM_PIN_D7    16
#define CAM_PIN_VSYNC  6
#define CAM_PIN_HREF   7
#define CAM_PIN_PCLK  13

// ---------- UART link to the DevKit (used by later tests) ----------
#define LINK_BAUD 115200
#define LINK_TX   21
#define LINK_RX   14

// ---------- ESP32 DevKit audio pins (DevKit tests) ----------
// Pin plan for the wire-free stripboard layout (DOIT 30-pin DevKit V1, VERIFY against your board).
// Mic L/R pin is tied to 3V3 on the board, so the mic data arrives in the RIGHT I2S slot.
// GPIO16/17 are free on WROOM-32 DevKits, but are used by PSRAM on WROVER modules.
#define DK_MIC_SCK   32   // INMP441 SCK 16
#define DK_MIC_WS    33   // INMP441 WS 17
#define DK_MIC_SD    35   // INMP441 SD (data from mic) 4
#define DK_MIC_SLOT  I2S_STD_SLOT_RIGHT   // use I2S_STD_SLOT_LEFT if you tie L/R to GND instead
#define DK_AMP_BCLK  26   // MAX98357A BCLK 27
#define DK_AMP_LRC   25   // MAX98357A LRC 26
#define DK_AMP_DIN   27   // MAX98357A DIN (GPIO14 pulses briefly at boot: a tiny click is possible)

// ---------- DevKit audio bridge ----------
#define AUDIO_WS_PORT 81   // WebSocket for two-way audio (S3 uses 82)
