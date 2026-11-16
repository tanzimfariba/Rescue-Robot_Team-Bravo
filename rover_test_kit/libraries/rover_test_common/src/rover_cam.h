#pragma once
#include <Arduino.h>
#include <WiFi.h>
#include <strings.h>
#include "esp_camera.h"
#include "test_config.h"
#include "rover_wifi.h"

// Frame size names usable from serial / web UI.
struct CamSizeName { const char* name; framesize_t size; };
static const CamSizeName CAM_SIZES[] = {
  {"QQVGA", FRAMESIZE_QQVGA}, {"QVGA", FRAMESIZE_QVGA}, {"CIF", FRAMESIZE_CIF},
  {"VGA", FRAMESIZE_VGA},     {"SVGA", FRAMESIZE_SVGA}, {"XGA", FRAMESIZE_XGA},
  {"SXGA", FRAMESIZE_SXGA},   {"UXGA", FRAMESIZE_UXGA}
};

// Same settings as the main firmware: JPEG, 2 buffers in PSRAM, grab LATEST.
// bufSize sets how big the frame buffers are. Frame size can only be raised
// live up to bufSize, so pass a larger bufSize if you want to switch sizes.
inline bool camInit(framesize_t startSize = FRAMESIZE_QVGA,
                    framesize_t bufSize = FRAMESIZE_QVGA, int quality = 12) {
  camera_config_t c = {};
  c.ledc_channel = LEDC_CHANNEL_0;
  c.ledc_timer = LEDC_TIMER_0;
  c.pin_d0 = CAM_PIN_D0; c.pin_d1 = CAM_PIN_D1; c.pin_d2 = CAM_PIN_D2; c.pin_d3 = CAM_PIN_D3;
  c.pin_d4 = CAM_PIN_D4; c.pin_d5 = CAM_PIN_D5; c.pin_d6 = CAM_PIN_D6; c.pin_d7 = CAM_PIN_D7;
  c.pin_xclk = CAM_PIN_XCLK;
  c.pin_pclk = CAM_PIN_PCLK;
  c.pin_vsync = CAM_PIN_VSYNC;
  c.pin_href = CAM_PIN_HREF;
  c.pin_sccb_sda = CAM_PIN_SIOD;
  c.pin_sccb_scl = CAM_PIN_SIOC;
  c.pin_pwdn = CAM_PIN_PWDN;
  c.pin_reset = CAM_PIN_RESET;
  c.xclk_freq_hz = 20000000;
  c.pixel_format = PIXFORMAT_JPEG;
  c.frame_size = bufSize;
  c.jpeg_quality = quality;
  c.fb_count = 2;
  c.fb_location = CAMERA_FB_IN_PSRAM;
  c.grab_mode = CAMERA_GRAB_LATEST;

  esp_err_t err = esp_camera_init(&c);
  if (err != ESP_OK) {
    Serial.printf("Camera init FAILED, error 0x%x\n", err);
    return false;
  }
  sensor_t* s = esp_camera_sensor_get();
  s->set_framesize(s, startSize);
  Serial.printf("Camera OK, sensor PID 0x%02x (0x26 = OV2640)\n", s->id.PID);
  return true;
}

inline bool camSetSize(const char* name) {
  sensor_t* s = esp_camera_sensor_get();
  for (const auto& e : CAM_SIZES)
    if (strcasecmp(name, e.name) == 0) return s->set_framesize(s, e.size) == 0;
  return false;
}

inline const char* camSizeName() {
  sensor_t* s = esp_camera_sensor_get();
  for (const auto& e : CAM_SIZES)
    if (e.size == s->status.framesize) return e.name;
  return "?";
}
