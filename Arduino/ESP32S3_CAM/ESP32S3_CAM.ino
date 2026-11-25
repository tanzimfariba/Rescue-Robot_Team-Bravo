
#include <Arduino.h>
#include <WiFi.h>
#include <ESP32Ping.h>
#include <ESPmDNS.h>
#include <Wire.h>
#include "esp_camera.h"
#include "esp_http_server.h"
#include <WebSocketsServer.h>
#include "driver/i2s_std.h"
#include "driver/gpio.h"
#include "freertos/queue.h"
#include "esp_system.h"

#if !defined(ESP_ARDUINO_VERSION_MAJOR) || ESP_ARDUINO_VERSION_MAJOR < 3
  #error "Two-way audio needs the ESP32 Arduino core 3.x (Tools > Board > Boards Manager > esp32 by Espressif)"
#endif

// Wi-Fi
const char *WIFI_SSID = "TEAM BRAVO";
const char *WIFI_PASS = "12345678";

// Fallback AP
const char *AP_SSID = "esp32s3-cam";
const char *AP_PASS = "12345678";

// The rover's own access point (AP_SSID / AP_PASS in ESP32_Rover_Drive.ino), tried if the router is missing
const char *ROVER_AP_SSID = "rover-drive";
const char *ROVER_AP_PASS = "12345678";
const char *MDNS_NAME = "rovercam";       // -> rovercam.local

// Camera settings
#define FRAME_SIZE FRAMESIZE_VGA
#define JPEG_QUALITY 12

// Camera pins
#define PWDN_GPIO_NUM   -1
#define RESET_GPIO_NUM  -1
#define XCLK_GPIO_NUM   15
#define SIOD_GPIO_NUM    4
#define SIOC_GPIO_NUM    5
#define Y9_GPIO_NUM     16
#define Y8_GPIO_NUM     17
#define Y7_GPIO_NUM     18
#define Y6_GPIO_NUM     12
#define Y5_GPIO_NUM     10
#define Y4_GPIO_NUM      8
#define Y3_GPIO_NUM      9
#define Y2_GPIO_NUM     11
#define VSYNC_GPIO_NUM   6
#define HREF_GPIO_NUM    7
#define PCLK_GPIO_NUM   13

static httpd_handle_t controlServer = NULL;

static const char *bootReason = "unknown";
static const char *resetReasonText(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_POWERON:  return "power on";
    case ESP_RST_SW:       return "software restart";
    case ESP_RST_PANIC:    return "crash (panic)";
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT:      return "watchdog";
    case ESP_RST_BROWNOUT: return "BROWNOUT (5 V dipped)";
    case ESP_RST_EXT:      return "reset pin";
    default:               return "other";
  }
}
static httpd_handle_t streamServer = NULL;

static volatile uint32_t cameraFps = 0;
static uint32_t fpsWindowStart = 0;
static uint32_t fpsWindowFrames = 0;

// --------------------------------------------------
// QMC5883P magnetometer (GY-273 board) - magnetic proximity
// --------------------------------------------------
// I2C address 0x2C. NOT an HMC5883L (0x1E) and NOT a QMC5883L (0x0D).
// Orientation-independent detection: the 3-axis magnitude sqrt(X^2+Y^2+Z^2) stays almost constant
// when the rover turns in Earth's field, so a magnet shows up as |Mag - Baseline| (the Delta).
//
// WIRING: GY-273 VCC -> 3V3, GND -> GND, SDA -> MAG_I2C_SDA, SCL -> MAG_I2C_SCL.
// WARNING: the sensor datasheet test used GPIO8 / GPIO9, but on this GOOUUU ESP32-S3-CAM those two pins are
// the OV2640 data lines D2 / D1 (Y4 / Y3 above). Using them for I2C stops the camera. GPIO1 / GPIO2 are free,
// so they stay the default. Change the two numbers only if you are on a board where 8 / 9 are really free.
#define MAG_I2C_SDA        1
#define MAG_I2C_SCL        2
#define QMC5883P_ADDR      0x2C
#define QMC_REG_CHIP_ID    0x00
#define QMC_REG_DATA_X_LSB 0x01   // X_LSB, X_MSB, Y_LSB, Y_MSB, Z_LSB, Z_MSB
#define QMC_REG_STATUS     0x09   // bit 0 = DRDY
#define QMC_REG_CTRL1      0x0A   // mode / ODR / OSR / DSR
#define QMC_REG_CTRL2      0x0B   // soft reset / range / set-reset
#define QMC_REG_BRIDGE     0x29   // hidden register: wakes the internal bridge

// Delta = abs(current magnitude - baseline magnitude), in raw counts (+-30 G range, about 1000 counts per Gauss).
// Alert when Delta > MAG_THRESHOLD, release below MAG_RELEASE (hysteresis so it does not chatter).
// Tune both for your magnet and for interference from the motors.
#define MAG_THRESHOLD      3000.0f
#define MAG_RELEASE        2000.0f
#define MAG_FULL_COUNTS   10000.0f   // Delta that shows as 100 % on the dashboard
#define MAG_CAL_SAMPLES      20

static bool magAvailable = false;
static float magBaseline = 0.0f;           // ambient magnitude measured at startup
static volatile bool magDetected = false;
static volatile int magPct = 0;
static volatile int magDelta = 0;          // streamed to the dashboard
static volatile int magMagnitude = 0;
static uint32_t magLastRead = 0;

static bool qmcWriteReg(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(QMC5883P_ADDR);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

static bool qmcReadReg(uint8_t reg, uint8_t &value) {
  Wire.beginTransmission(QMC5883P_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)QMC5883P_ADDR, (uint8_t)1) != 1) return false;
  value = Wire.read();
  return true;
}

// Waits for DRDY (status bit 0), then reads 6 bytes from 0x01 as three signed 16-bit values (LSB first).
static bool qmcReadXYZ(int16_t &x, int16_t &y, int16_t &z) {
  uint8_t status = 0;
  uint32_t t0 = millis();
  do {
    if (!qmcReadReg(QMC_REG_STATUS, status)) return false;
    if (status & 0x01) break;
    if (millis() - t0 > 20) return false;     // no new sample in time
    delayMicroseconds(500);
  } while (true);

  Wire.beginTransmission(QMC5883P_ADDR);
  Wire.write(QMC_REG_DATA_X_LSB);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)QMC5883P_ADDR, (uint8_t)6) != 6) {
    while (Wire.available()) Wire.read();
    return false;
  }
  uint8_t b[6];
  for (int i = 0; i < 6; ++i) b[i] = Wire.read();
  x = (int16_t)((b[1] << 8) | b[0]);
  y = (int16_t)((b[3] << 8) | b[2]);
  z = (int16_t)((b[5] << 8) | b[4]);
  return true;
}

static bool qmcMagnitude(float &mag) {
  int16_t x, y, z;
  if (!qmcReadXYZ(x, y, z)) return false;
  float fx = x, fy = y, fz = z;
  mag = sqrtf(fx * fx + fy * fy + fz * fz);
  return true;
}

static void magInit() {
  magAvailable = false;
  magDetected = false;
  magPct = 0;
  magDelta = 0;

  // Dedicated I2C pins; do not use the camera's GPIO4/GPIO5 SCCB bus.
  Wire.begin(MAG_I2C_SDA, MAG_I2C_SCL, 100000);
  Wire.setTimeOut(20);
  delay(20);

  // Is anything answering at 0x2C?
  Wire.beginTransmission(QMC5883P_ADDR);
  if (Wire.endTransmission() != 0) {
    Serial.printf("QMC5883P not found at I2C address 0x2C. Check SDA=GPIO%d, SCL=GPIO%d, 3V3 and GND.\n",
                  MAG_I2C_SDA, MAG_I2C_SCL);
    return;
  }
  uint8_t chipId = 0;
  if (qmcReadReg(QMC_REG_CHIP_ID, chipId)) Serial.printf("QMC5883P chip ID register: 0x%02X\n", chipId);

  // Required initialisation sequence (raw registers):
  if (!qmcWriteReg(QMC_REG_CTRL2, 0x80)) {      // 1. soft reset
    Serial.println("QMC5883P soft reset failed.");
    return;
  }
  delay(50);
  bool ok = qmcWriteReg(QMC_REG_BRIDGE, 0x06);  // 2. wake the internal bridge (critical)
  ok = qmcWriteReg(QMC_REG_CTRL2, 0x00) && ok;  // 3. +-30 G range, set/reset on (no saturation near a magnet)
  ok = qmcWriteReg(QMC_REG_CTRL1, 0xCF) && ok;  // 4. continuous mode, 200 Hz ODR, OSR 8, DSR 8
  if (!ok) {
    Serial.println("QMC5883P configuration failed.");
    return;
  }
  delay(20);

  // Ambient baseline: average the magnitude of MAG_CAL_SAMPLES readings. Keep magnets away now.
  float sum = 0.0f;
  int valid = 0;
  for (int tries = 0; tries < MAG_CAL_SAMPLES * 4 && valid < MAG_CAL_SAMPLES; ++tries) {
    float m;
    if (qmcMagnitude(m)) { sum += m; ++valid; }
    delay(8);
  }
  if (valid < MAG_CAL_SAMPLES) {
    Serial.println("QMC5883P found but no readings (DRDY never set). Check power and the 0x29 / 0x0A writes.");
    return;
  }

  magBaseline = sum / valid;
  magMagnitude = (int)magBaseline;
  magAvailable = true;
  magLastRead = millis();
  Serial.printf("QMC5883P ready. Baseline magnitude: %d counts, alert at Delta > %d.\n",
                (int)magBaseline, (int)MAG_THRESHOLD);
  Serial.println("Keep magnets away from the sensor during startup calibration.");
}

static void magService() {
  if (!magAvailable) return;
  uint32_t now = millis();
  if (now - magLastRead < 20) return;              // 50 readings per second
  magLastRead = now;

  float mag;
  if (!qmcMagnitude(mag)) return;

  float delta = fabsf(mag - magBaseline);

  if (!magDetected && delta > MAG_THRESHOLD) {
    magDetected = true;
  } else if (magDetected && delta < MAG_RELEASE) {
    magDetected = false;
  }

  float pct = (delta * 100.0f) / MAG_FULL_COUNTS;
  magPct = pct > 100.0f ? 100 : (int)pct;
  magDelta = (int)delta;
  magMagnitude = (int)mag;
}

// --------------------------------------------------
// Root endpoint
// --------------------------------------------------

static esp_err_t rootHandler(httpd_req_t *req) {
  const char *message =
    "ESP32-S3-CAM\n"
    "Stream: http://CAMERA_IP:81/api/camera/stream\n"
    "Ping: POST /api/ping\n";

  httpd_resp_set_type(req, "text/plain");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");

  return httpd_resp_send(
    req, message, HTTPD_RESP_USE_STRLEN
  );
}

// --------------------------------------------------
// Camera status endpoint
// --------------------------------------------------

static esp_err_t cameraLockHandler(httpd_req_t *req) {
  char q[32] = "", v[8] = "";
  bool on = false;
  if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK &&
      httpd_query_key_value(q, "on", v, sizeof(v)) == ESP_OK) on = (v[0] == '1');
  sensor_t *s = esp_camera_sensor_get();
  if (s) {  // locked = hold the current exposure, gain and white balance
    // FIX (green picture after driving): the dashboard locks the camera every time the rover stops
    // (motion tracking). set_awb_gain(0) switched the white-balance GAINS off on the OV2640, so the
    // colours fell back to raw sensor values = green tint. Now only the AWB *search* is frozen
    // (set_whitebal); the gains it already found stay applied, so the colours stay correct.
    s->set_awb_gain(s, 1);
    s->set_whitebal(s, on ? 0 : 1);
    s->set_gain_ctrl(s, on ? 0 : 1);
    s->set_exposure_ctrl(s, on ? 0 : 1);
  }
  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  return httpd_resp_send(req, on ? "{\"locked\":true}" : "{\"locked\":false}", HTTPD_RESP_USE_STRLEN);
}

static esp_err_t cameraStatusHandler(httpd_req_t *req) {
  char json[520];
  char value[40];
  char detail[120];

  bool detected = magAvailable && magDetected;
  int percent = magAvailable ? magPct : 0;
  int delta = magAvailable ? (int)magDelta : 0;

  if (!magAvailable) {
    snprintf(value, sizeof(value), "QMC5883P unavailable");
    snprintf(detail, sizeof(detail), "Check I2C wiring: SDA GPIO%d, SCL GPIO%d, address 0x2C", MAG_I2C_SDA, MAG_I2C_SCL);
  } else {
    snprintf(value, sizeof(value), detected ? "Magnet detected, Delta %d" : "No magnet, Delta %d", delta);
    snprintf(detail, sizeof(detail), "Delta %d counts (alert above %d); magnitude %d, baseline %d",
             delta, (int)MAG_THRESHOLD, (int)magMagnitude, (int)magBaseline);
  }

  snprintf(
    json,
    sizeof(json),
    "{\"fps\":%lu,\"reset\":\"%s\",\"uptime_ms\":%lu,\"proximity\":{\"detected\":%s,\"delta\":%d,\"threshold\":%d,\"strength\":%d,"
    "\"value\":\"%s\",\"detail\":\"%s\",\"sensor\":\"QMC5883P\",\"available\":%s}}",
    (unsigned long)cameraFps,
    bootReason,
    (unsigned long)millis(),
    detected ? "true" : "false",
    delta,
    (int)MAG_THRESHOLD,
    percent,
    value,
    detail,
    magAvailable ? "true" : "false"
  );

  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");

  return httpd_resp_send(
    req, json, HTTPD_RESP_USE_STRLEN
  );
}

// --------------------------------------------------
// QR referee ping endpoint
// --------------------------------------------------

static esp_err_t pingHandler(httpd_req_t *req) {

  char body[32] = {0};

  if (req->content_len <= 0 ||
      req->content_len >= sizeof(body)) {

    httpd_resp_send_err(
      req,
      HTTPD_400_BAD_REQUEST,
      "Invalid IP length"
    );

    return ESP_FAIL;
  }

  int received = 0;
  while (received < req->content_len) {
    int chunk = httpd_req_recv(req, body + received, (sizeof(body) - 1) - received);
    if (chunk <= 0) break;
    received += chunk;
  }

  if (received <= 0 || received != req->content_len) {

    httpd_resp_send_err(
      req,
      HTTPD_400_BAD_REQUEST,
      "Incomplete IP received"
    );

    return ESP_FAIL;
  }

  body[received] = '\0';

  String ipText(body);
  ipText.trim();

  IPAddress target;

  if (WiFi.status() != WL_CONNECTED) {
    httpd_resp_set_status(req, "503 Service Unavailable");
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    return httpd_resp_send(req, "{\"error\":\"Camera ESP32 is not connected to the Wi-Fi router\"}", HTTPD_RESP_USE_STRLEN);
  }

  if (!target.fromString(ipText)) {

    httpd_resp_send_err(
      req,
      HTTPD_400_BAD_REQUEST,
      "Invalid IPv4 address"
    );

    return ESP_FAIL;
  }

  Serial.print("Pinging referee server: ");
  Serial.println(target);

  // One ICMP echo request
  Serial.print("ESP32 IP: ");
Serial.println(WiFi.localIP());

Serial.print("Gateway: ");
Serial.println(WiFi.gatewayIP());

Serial.print("Target: ");
Serial.println(target);
  bool success = Ping.ping(target, 4);
  Serial.print("Ping average time: ");
  Serial.println(Ping.averageTime());

  float pingTime = success
    ? Ping.averageTime()
    : -1.0;

  Serial.println(
    success ? "PING SUCCESS" : "PING FAILED"
  );

  char response[160];

  snprintf(
    response,
    sizeof(response),
    "{\"ip\":\"%s\",\"success\":%s,\"time_ms\":%.2f}",
    target.toString().c_str(),
    success ? "true" : "false",
    pingTime
  );

  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");

  return httpd_resp_send(
    req,
    response,
    HTTPD_RESP_USE_STRLEN
  );
}

// --------------------------------------------------
// MJPEG camera stream
// --------------------------------------------------

static esp_err_t streamHandler(httpd_req_t *req) {

  httpd_resp_set_type(
    req,
    "multipart/x-mixed-replace;boundary=frame"
  );

  httpd_resp_set_hdr(
    req,
    "Access-Control-Allow-Origin",
    "*"
  );

  httpd_resp_set_hdr(
    req,
    "Cache-Control",
    "no-store, no-cache, must-revalidate"
  );

  esp_err_t result = ESP_OK;

  while (result == ESP_OK) {

    camera_fb_t *frame = esp_camera_fb_get();

    if (!frame) {
      Serial.println("Camera frame capture failed");
      result = ESP_FAIL;
      break;
    }

    fpsWindowFrames++;

    uint32_t now = millis();

    if (now - fpsWindowStart >= 1000) {

      cameraFps =
        (fpsWindowFrames * 1000UL) /
        (now - fpsWindowStart);

      fpsWindowFrames = 0;
      fpsWindowStart = now;
    }

    char header[96];

    int headerLength = snprintf(
      header,
      sizeof(header),
      "\r\n--frame\r\n"
      "Content-Type: image/jpeg\r\n"
      "Content-Length: %u\r\n\r\n",
      (unsigned int)frame->len
    );

    result = httpd_resp_send_chunk(
      req,
      header,
      headerLength
    );

    if (result == ESP_OK) {

      result = httpd_resp_send_chunk(
        req,
        (const char *)frame->buf,
        frame->len
      );
    }

    esp_camera_fb_return(frame);

    if (result == ESP_OK) {
      result = httpd_resp_send_chunk(req, "\r\n", 2);
    }

    vTaskDelay(1);
  }

  return result;
}

// --------------------------------------------------
// Camera initialization
// --------------------------------------------------

static bool startCamera() {

  camera_config_t config = {};

  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;

  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;

  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;

  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;

  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;

  config.xclk_freq_hz = 20000000;

  // Hardware JPEG encoding
  config.pixel_format = PIXFORMAT_JPEG;

  config.frame_size = FRAME_SIZE;
  config.jpeg_quality = JPEG_QUALITY;

  config.fb_count = 2;
  config.fb_location = CAMERA_FB_IN_PSRAM;
  config.grab_mode = CAMERA_GRAB_LATEST;

  esp_err_t error = esp_camera_init(&config);

  if (error != ESP_OK) {

    Serial.printf(
      "Camera init failed: 0x%x\n",
      error
    );

    return false;
  }

  return true;
}

// --------------------------------------------------
// Wi-Fi initialization
// --------------------------------------------------

static void startNetwork() {

  WiFi.mode(WIFI_AP_STA);
  WiFi.setSleep(false);

  WiFi.begin(WIFI_SSID, WIFI_PASS);

  Serial.print("Connecting to Wi-Fi");

  unsigned long started = millis();

  while (
    WiFi.status() != WL_CONNECTED &&
    millis() - started < 12000
  ) {
    delay(300);
    Serial.print(".");
  }

  Serial.println();

  if (WiFi.status() != WL_CONNECTED) {      // no router: try the rover's own access point
    Serial.printf("Router not found. Trying the rover AP '%s'", ROVER_AP_SSID);
    WiFi.disconnect();
    delay(200);
    WiFi.begin(ROVER_AP_SSID, ROVER_AP_PASS);
    started = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - started < 10000) {
      delay(300);
      Serial.print(".");
    }
    Serial.println();
  }

  // Fallback AP
  WiFi.softAP(AP_SSID, AP_PASS);

  if (MDNS.begin(MDNS_NAME)) {
    MDNS.addService("http", "tcp", 80);
    Serial.println("mDNS: http://rovercam.local");
  }

  if (WiFi.status() == WL_CONNECTED) {

    Serial.print("Router camera IP: ");
    Serial.println(WiFi.localIP());

  } else {

    Serial.println("Router connection failed.");
    Serial.println("Use fallback AP if necessary.");
  }

  Serial.print("Fallback AP IP: ");
  Serial.println(WiFi.softAPIP());
}

// --------------------------------------------------
// HTTP server initialization
// --------------------------------------------------

static void startServers() {

  // Control server - port 80
  httpd_config_t controlConfig =
    HTTPD_DEFAULT_CONFIG();

  controlConfig.server_port = 80;
  controlConfig.ctrl_port = 32768;
  controlConfig.lru_purge_enable = true;

  httpd_uri_t rootUri = {};

  rootUri.uri = "/";
  rootUri.method = HTTP_GET;
  rootUri.handler = rootHandler;

  httpd_uri_t statusUri = {};

  statusUri.uri = "/api/camera/status";
  statusUri.method = HTTP_GET;
  statusUri.handler = cameraStatusHandler;

  httpd_uri_t lockUri = {};

  lockUri.uri = "/api/camera/lock";
  lockUri.method = HTTP_GET;
  lockUri.handler = cameraLockHandler;

  httpd_uri_t pingUri = {};

  pingUri.uri = "/api/ping";
  pingUri.method = HTTP_POST;
  pingUri.handler = pingHandler;

  if (httpd_start(
        &controlServer,
        &controlConfig
      ) == ESP_OK) {

    httpd_register_uri_handler(
      controlServer,
      &rootUri
    );

    httpd_register_uri_handler(
      controlServer,
      &statusUri
    );

    httpd_register_uri_handler(
      controlServer,
      &lockUri
    );

    httpd_register_uri_handler(
      controlServer,
      &pingUri
    );

    Serial.println("Control server started on port 80");

  } else {

    Serial.println("Control server failed!");
  }

  // Camera stream server - port 81
  httpd_config_t streamConfig =
    HTTPD_DEFAULT_CONFIG();

  streamConfig.server_port = 81;
  streamConfig.ctrl_port = 32769;
  streamConfig.stack_size = 8192;
  streamConfig.max_open_sockets = 2;
  streamConfig.lru_purge_enable = true;

  httpd_uri_t streamUri = {};

  streamUri.uri = "/api/camera/stream";
  streamUri.method = HTTP_GET;
  streamUri.handler = streamHandler;

  if (httpd_start(
        &streamServer,
        &streamConfig
      ) == ESP_OK) {

    httpd_register_uri_handler(
      streamServer,
      &streamUri
    );

    Serial.println("Stream server started on port 81");

  } else {

    Serial.println("Stream server failed!");
  }
}

// --------------------------------------------------
// Two-way audio: INMP441 mic + MAX98357A amp on one shared I2S clock
//   Talk   : dashboard sends 16 kHz 16-bit mono PCM -> speaker (mic is not sent meanwhile)
//   Listen : mic -> dashboard, 20 ms frames
// Two tasks so Wi-Fi can never hold up the I2S clock:
//   audioI2sTask (high priority) : mic in, speaker out, exactly every 20 ms
//   audioNetTask                 : WebSocket. Reads EVERY waiting message each pass (not one per 20 ms),
//                                  so a backlog can never build up in the network buffers.
// Speaker ring: written only by the net task, read only by the I2S task. Mic frames: FreeRTOS queue.
// --------------------------------------------------

#define AUDIO_WS_PORT      83
#define I2S_WS_PIN         14     // INMP441 WS + MAX98357A LRC
#define I2S_BCLK_PIN       41     // INMP441 SCK + MAX98357A BCLK
#define I2S_MIC_PIN        42     // INMP441 SD  (data in)
#define I2S_SPK_PIN        47     // MAX98357A DIN (data out)
#define AUDIO_RATE         16000
#define AUDIO_FRAME        320                    // samples per 20 ms frame
#define MIC_SHIFT          14                     // INMP441: 24 bit in a 32 bit slot. >>16 = 16 bit, >>14 = +12 dB
#define PREBUFFER_SAMPLES  640                    // 40 ms before playback starts (= ROVER_PREBUFFER_MS in script.js)
#define MAX_BUFFER_SAMPLES 1920                   // 120 ms: never play further behind than this
#define RING_SAMPLES       6400
#define MIC_QUEUE_FRAMES   3                      // at most 60 ms of mic audio waiting for Wi-Fi

static WebSocketsServer audioWs(AUDIO_WS_PORT);
static i2s_chan_handle_t i2sTx = NULL, i2sRx = NULL;
static QueueHandle_t micQueue = NULL;

static int16_t  ring[RING_SAMPLES];
static volatile uint32_t ringHead = 0, ringTail = 0;   // running counters, index = counter % RING_SAMPLES
static volatile int      audioClient = -1;
static volatile bool     audioListening = false, audioTalking = false, audioFlush = false;
static volatile uint32_t audioUnder = 0, audioOver = 0, audioTrim = 0, audioTxDrop = 0;
static volatile int      micLevel = 0;
static volatile int      micSlot = -1;                 // 0 = left, 1 = right, -1 = no signal on either
static volatile uint32_t audioEvents = 0;

static void audioSendText(const char *s) {
  if (audioClient >= 0) audioWs.sendTXT((uint8_t)audioClient, s);
}

static void audioReset() {
  audioListening = audioTalking = false;
  audioFlush = true;
  audioUnder = audioOver = audioTrim = audioTxDrop = 0;
  if (micQueue) xQueueReset(micQueue);
}

static void audioEvent(uint8_t num, WStype_t type, uint8_t *payload, size_t length) {
  audioEvents++;
  if (type == WStype_CONNECTED) {
    if (audioClient >= 0 && audioClient != num) audioWs.disconnect((uint8_t)audioClient);   // one operator at a time
    audioClient = num;
    audioReset();
  } else if (type == WStype_DISCONNECTED) {
    if (num == audioClient) { audioClient = -1; audioReset(); }
  } else if (type == WStype_TEXT) {
    char msg[96];
    size_t n = length < sizeof(msg) - 1 ? length : sizeof(msg) - 1;
    memcpy(msg, payload, n);
    msg[n] = 0;

    if (strstr(msg, "\"type\":\"ping\"")) {                       // echo the timestamp back for the round-trip time
      const char *p = strstr(msg, "\"t\":");
      if (p) {
        p += 4;
        char tv[32];
        size_t i = 0;
        while (*p && *p != ',' && *p != '}' && i < sizeof(tv) - 1) tv[i++] = *p++;
        tv[i] = 0;
        char out[64];
        snprintf(out, sizeof(out), "{\"type\":\"pong\",\"t\":%s}", tv);
        audioSendText(out);
      }
    } else if (strstr(msg, "\"ptt\":\"talk\"")) {
      audioTalking = strstr(msg, "\"on\":true") != NULL;
      audioFlush = true;
    } else if (strstr(msg, "\"ptt\":\"listen\"")) {
      audioListening = strstr(msg, "\"on\":true") != NULL;
      if (!audioListening) xQueueReset(micQueue);
    }
  } else if (type == WStype_BIN) {
    size_t n = length / 2;
    if (!audioTalking || n == 0) return;
    uint32_t head = ringHead;
    if (n > RING_SAMPLES - (head - ringTail)) { audioOver++; return; }
    for (size_t i = 0; i < n; i++) {
      int16_t v;
      memcpy(&v, payload + 2 * i, 2);
      ring[(head + i) % RING_SAMPLES] = v;
    }
    __atomic_store_n(&ringHead, head + n, __ATOMIC_RELEASE);     // publish after the samples are written
  }
}

static bool audioI2sInit() {
  i2s_chan_config_t cc = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
  cc.dma_desc_num = 8;
  cc.dma_frame_num = 48;                                          // 8 x 3 ms of DMA: room for one 20 ms frame
  cc.auto_clear = true;                                           // silence (not repeated audio) if we ever starve

  // One call creates both directions on the same port, so they share BCLK and WS: the wiring in the pin list.
  if (i2s_new_channel(&cc, &i2sTx, &i2sRx) != ESP_OK) return false;

  i2s_std_config_t sc = {};
  sc.clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(AUDIO_RATE);
  sc.slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_STEREO);
  sc.gpio_cfg.mclk = I2S_GPIO_UNUSED;
  sc.gpio_cfg.bclk = (gpio_num_t)I2S_BCLK_PIN;
  sc.gpio_cfg.ws   = (gpio_num_t)I2S_WS_PIN;
  sc.gpio_cfg.dout = (gpio_num_t)I2S_SPK_PIN;
  sc.gpio_cfg.din  = (gpio_num_t)I2S_MIC_PIN;

  if (i2s_channel_init_std_mode(i2sTx, &sc) != ESP_OK) return false;
  if (i2s_channel_init_std_mode(i2sRx, &sc) != ESP_OK) return false;

  // The INMP441 lets SD float during the slot it does not use. Without a pull-down that slot reads
  // random bits, the "real" slot cannot be told apart, and the mic looks dead. (Datasheet: 100k to GND.)
  gpio_pullup_dis((gpio_num_t)I2S_MIC_PIN);
  gpio_pulldown_en((gpio_num_t)I2S_MIC_PIN);

  if (i2s_channel_enable(i2sTx) != ESP_OK) return false;
  if (i2s_channel_enable(i2sRx) != ESP_OK) return false;
  return true;
}

// AC energy (variance) of one slot of a stereo frame, after the MIC_SHIFT scaling.
static float slotEnergy(const int32_t *rx, int slot) {
  int64_t sum = 0, sq = 0;
  for (int i = 0; i < AUDIO_FRAME; i++) {
    int64_t v = rx[2 * i + slot] >> MIC_SHIFT;
    sum += v; sq += v * v;
  }
  float mean = (float)sum / AUDIO_FRAME;
  float var = (float)sq / AUDIO_FRAME - mean * mean;
  return var > 0 ? var : 0;
}

static void audioI2sTask(void *) {
  static int32_t rx[AUDIO_FRAME * 2];                             // stereo frames, 32 bit
  static int32_t tx[AUDIO_FRAME * 2];
  static int16_t pcm[AUDIO_FRAME];
  static int16_t dropped[AUDIO_FRAME];
  float eL = 0, eR = 0;                                           // smoothed energy per slot
  bool playing = false;

  for (;;) {
    // ---- mic: one 20 ms frame (this call also paces the loop)
    size_t got = 0;
    i2s_channel_read(i2sRx, rx, sizeof(rx), &got, 50);
    if (got == sizeof(rx)) {
      // Use whichever slot the mic is really on: L/R = GND should be left, but the slot order and
      // the L/R strap are easy to get wrong, and a wrong guess looks exactly like a dead mic.
      eL += (slotEnergy(rx, 0) - eL) * 0.1f;
      eR += (slotEnergy(rx, 1) - eR) * 0.1f;
      int slot = micSlot;
      if (eL < 1.0f && eR < 1.0f) slot = -1;                      // nothing on either slot
      else if (slot < 0) slot = eR > eL ? 1 : 0;
      else if (slot == 0 && eR > 4.0f * eL) slot = 1;             // hysteresis: only switch on a clear winner
      else if (slot == 1 && eL > 4.0f * eR) slot = 0;
      if (slot != micSlot) {
        micSlot = slot;
        Serial.println(slot < 0 ? "Audio: no signal from the INMP441 (check SD GPIO42, SCK GPIO41, WS GPIO14, 3V3)"
                                : (slot == 0 ? "Audio: mic found on the LEFT slot" : "Audio: mic found on the RIGHT slot (L/R pin is high?)"));
      }

      int64_t sum = 0;
      int s = slot < 0 ? 0 : slot;
      for (int i = 0; i < AUDIO_FRAME; i++) {
        int32_t v = rx[2 * i + s] >> MIC_SHIFT;
        if (v > 32767) v = 32767;
        if (v < -32768) v = -32768;
        pcm[i] = (int16_t)v;
        sum += (int64_t)v * v;
      }
      float rms = sqrtf((float)sum / AUDIO_FRAME);
      int lvl = (int)lroundf(100.0f * sqrtf(rms / 6000.0f));
      if (lvl > 100) lvl = 100;
      if (slot < 0) lvl = 0;                                      // exactly 0 is reserved for "mic not wired"
      else if (lvl == 0) lvl = 1;
      micLevel = lvl;

      // Half duplex: never send the mic while the operator is talking (no echo loop).
      // Queue full = Wi-Fi is slow: drop the OLDEST frame so what you hear stays live.
      if (audioListening && !audioTalking && audioClient >= 0) {
        if (xQueueSend(micQueue, pcm, 0) != pdTRUE) {
          xQueueReceive(micQueue, dropped, 0);
          xQueueSend(micQueue, pcm, 0);
          audioTxDrop++;
        }
      }
    }

    // ---- speaker: play what the dashboard sent, silence otherwise
    uint32_t head = __atomic_load_n(&ringHead, __ATOMIC_ACQUIRE);
    uint32_t tail = ringTail;
    if (audioFlush) { tail = head; playing = false; audioFlush = false; }
    uint32_t avail = head - tail;
    if (!playing && avail >= PREBUFFER_SAMPLES) playing = true;
    if (playing && avail > MAX_BUFFER_SAMPLES) {                  // Wi-Fi burst: skip ahead instead of lagging
      uint32_t skip = avail - PREBUFFER_SAMPLES;
      tail += skip; avail -= skip; audioTrim++;
    }
    bool have = playing && avail >= AUDIO_FRAME;
    if (playing && !have) { if (audioTalking) audioUnder++; playing = false; }
    for (int i = 0; i < AUDIO_FRAME; i++) {
      int32_t v = have ? ((int32_t)ring[(tail + i) % RING_SAMPLES] << 16) : 0;
      tx[2 * i] = v;                                              // same sample in both slots: the amp mixes L+R
      tx[2 * i + 1] = v;
    }
    if (have) tail += AUDIO_FRAME;
    __atomic_store_n(&ringTail, tail, __ATOMIC_RELEASE);
    size_t wrote = 0;
    i2s_channel_write(i2sTx, tx, sizeof(tx), &wrote, 50);
  }
}

static void audioNetTask(void *) {
  static int16_t frame[AUDIO_FRAME];
  uint32_t statAt = millis();

  for (;;) {
    // Drain the socket: keep calling loop() while it still delivers messages (one message per call).
    for (int k = 0; k < 32; k++) {
      uint32_t before = audioEvents;
      audioWs.loop();
      if (audioEvents == before) break;
    }

    // Send every mic frame that is waiting.
    while (xQueueReceive(micQueue, frame, 0) == pdTRUE) {
      if (audioClient >= 0 && audioListening && !audioTalking) {
        if (!audioWs.sendBIN((uint8_t)audioClient, (uint8_t *)frame, sizeof(frame))) audioTxDrop++;
      }
    }

    if (audioClient >= 0 && millis() - statAt >= 500) {
      statAt = millis();
      char out[128];
      snprintf(out, sizeof(out),
        "{\"type\":\"audio\",\"mic\":%d,\"spk_ms\":%u,\"under\":%u,\"over\":%u,\"trim\":%u,\"txdrop\":%u}",
        (int)micLevel, (unsigned)((ringHead - ringTail) * 1000UL / AUDIO_RATE),
        (unsigned)audioUnder, (unsigned)audioOver, (unsigned)audioTrim, (unsigned)audioTxDrop);
      audioSendText(out);
    }

    vTaskDelay(1);                                                // 1 ms: messages are handled almost at once
  }
}

static void startAudio() {
  micQueue = xQueueCreate(MIC_QUEUE_FRAMES, sizeof(int16_t) * AUDIO_FRAME);
  if (!micQueue || !audioI2sInit()) {
    Serial.println("Audio: I2S start failed, audio disabled (camera keeps working)");
    return;
  }
  audioWs.begin();
  audioWs.onEvent(audioEvent);
  // I2S above the camera web server (priority 5) so the stream can never make the speaker or mic skip.
  xTaskCreatePinnedToCore(audioI2sTask, "audio_i2s", 6144, NULL, 10, NULL, 1);
  xTaskCreatePinnedToCore(audioNetTask, "audio_net", 8192, NULL, 4, NULL, 0);
  Serial.println("Audio: ws://<camera ip>:83/audio");
}

// --------------------------------------------------
// Setup
// --------------------------------------------------

void setup() {

  Serial.begin(115200);
  delay(500);

  // Why did the board (re)start? "BROWNOUT" here after driving = the 5 V rail dipped when the motors
  // pulled current (power wiring problem, not code). The same text is in /api/camera/status "reset".
  bootReason = resetReasonText(esp_reset_reason());
  Serial.printf("Camera board start, reset reason: %s\n", bootReason);

  if (!psramFound()) {

    Serial.println(
      "PSRAM not found. Set Tools > PSRAM > OPI PSRAM."
    );

    while (true) {
      delay(1000);
    }
  }

  if (!startCamera()) {
    delay(2000);
    ESP.restart();
  }

  magInit();

  startNetwork();

  startServers();

  startAudio();

  fpsWindowStart = millis();

  Serial.println();
  Serial.println("ESP32-S3-CAM READY");

  if (WiFi.status() == WL_CONNECTED) {

    Serial.print("Camera stream: http://");
    Serial.print(WiFi.localIP());
    Serial.println(":81/api/camera/stream");

    Serial.print("Ping endpoint: http://");
    Serial.print(WiFi.localIP());
    Serial.println("/api/ping");
  }
}

// --------------------------------------------------
// Main loop
// --------------------------------------------------

void loop() {
  magService();
  delay(2);
}
