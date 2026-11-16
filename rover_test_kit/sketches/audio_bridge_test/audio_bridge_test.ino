// DEVKIT TEST: audio_bridge_test
// Two-way audio over WebSocket (port 81, path /audio).
//   rover mic (INMP441)  -> browser : binary frames, int16 LE, 16 kHz mono, 20 ms each
//   browser              -> speaker : binary frames, int16 LE, 16 kHz mono (MAX98357A)
// Text commands (from the page or the serial monitor):
//   mic 1|0        start / stop sending mic audio
//   micgain <0.5-32>
//   spkvol <0-60>  speaker volume percent (capped for a 2 W speaker)
// Libraries: WebSockets (Markus Sattler). Board: ESP32 Dev Module, core 3.x.
#include <WiFi.h>
#include <WebSocketsServer.h>
#include <ESP_I2S.h>
#include <freertos/FreeRTOS.h>
#include <freertos/stream_buffer.h>
#include <test_config.h>
#include <rover_wifi.h>

#define VOL_MAX 60
const uint32_t RATE = 16000;
const size_t CHUNK_BYTES = 640;        // 20 ms of mic audio per WebSocket frame
const size_t PREBUFFER_BYTES = 3200;   // 100 ms collected before the speaker starts

I2SClass mic, spk;
WebSocketsServer ws(AUDIO_WS_PORT);
StreamBufferHandle_t micBuf, spkBuf;

volatile bool micOn = false;
volatile float micGain = 4.0f;
volatile int spkVol = 20;
volatile uint32_t micDrops = 0, spkUnder = 0;
String rx;

// Reads the mic on its own task so WebSocket work never starves the I2S DMA.
void micTask(void*) {
  int32_t raw[160];
  int16_t out[160];
  float dc = 0;
  for (;;) {
    size_t n = mic.readBytes((char*)raw, sizeof raw) / 4;
    if (!n) { vTaskDelay(1); continue; }
    for (size_t i = 0; i < n; i++) {
      float s = (float)(raw[i] >> 8);                 // 24-bit sample
      dc += (s - dc) * 0.001f;                        // remove the INMP441 DC offset
      float v = (s - dc) / 256.0f * micGain;          // to int16 range, then gain
      out[i] = (int16_t)fminf(fmaxf(v, -32768.0f), 32767.0f);
    }
    if (micOn) {
      if (xStreamBufferSpacesAvailable(micBuf) >= n * 2) xStreamBufferSend(micBuf, out, n * 2, 0);
      else micDrops++;
    }
  }
}

// Plays whatever the browser sent. Waits for a 100 ms cushion first, writes silence on underrun.
void spkTask(void*) {
  int16_t in[160];
  int16_t out[320];
  bool primed = false;
  for (;;) {
    size_t n = 0;
    if (!primed && xStreamBufferBytesAvailable(spkBuf) >= PREBUFFER_BYTES) primed = true;
    if (primed) {
      n = xStreamBufferReceive(spkBuf, in, sizeof in, 0) / 2;
      if (n == 0) { primed = false; spkUnder++; }
    }
    float g = spkVol / 100.0f;
    for (size_t i = 0; i < 160; i++) {
      int16_t s = i < n ? (int16_t)(in[i] * g) : 0;
      out[2 * i] = out[2 * i + 1] = s;                // same sample left and right
    }
    spk.write((uint8_t*)out, sizeof out);             // blocks on DMA: paces this task
  }
}

void handleText(String s) {
  s.trim();
  if (!s.length()) return;
  int sp = s.indexOf(' ');
  String c = sp < 0 ? s : s.substring(0, sp);
  float v = sp < 0 ? 0 : s.substring(sp + 1).toFloat();
  if (c == "mic") micOn = v != 0;
  else if (c == "micgain") micGain = constrain(v, 0.5f, 32.0f);
  else if (c == "spkvol") spkVol = constrain((int)v, 0, VOL_MAX);
  else { Serial.println("commands: mic 1|0 | micgain <n> | spkvol <0-60>"); return; }
  Serial.printf("mic %d  gain %.1f  vol %d\n", micOn ? 1 : 0, (float)micGain, (int)spkVol);
}

void onWs(uint8_t num, WStype_t type, uint8_t* p, size_t len) {
  switch (type) {
    case WStype_CONNECTED:
      Serial.printf("audio client %u connected\n", num);
      break;
    case WStype_DISCONNECTED:
      micOn = false;
      Serial.println("audio client left");
      break;
    case WStype_BIN:
      len &= ~(size_t)1;                              // whole samples only
      if (len && xStreamBufferSpacesAvailable(spkBuf) >= len) xStreamBufferSend(spkBuf, p, len, 0);
      break;
    case WStype_TEXT: {
      String s;
      for (size_t i = 0; i < len; i++) s += (char)p[i];
      handleText(s);
      break;
    }
    default: break;
  }
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\n== audio_bridge_test ==");

  mic.setPins(DK_MIC_SCK, DK_MIC_WS, -1, DK_MIC_SD);
  if (!mic.begin(I2S_MODE_STD, RATE, I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_MONO, DK_MIC_SLOT)) {
    Serial.println("mic I2S begin FAILED"); while (true) delay(1000);
  }
  spk.setPins(DK_AMP_BCLK, DK_AMP_LRC, DK_AMP_DIN);
  if (!spk.begin(I2S_MODE_STD, RATE, I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO)) {
    Serial.println("speaker I2S begin FAILED"); while (true) delay(1000);
  }

  micBuf = xStreamBufferCreate(8192, 1);
  spkBuf = xStreamBufferCreate(16000, 1);
  xTaskCreatePinnedToCore(micTask, "mic", 4096, NULL, 3, NULL, 1);
  xTaskCreatePinnedToCore(spkTask, "spk", 4096, NULL, 3, NULL, 1);

  if (!wifiConnect()) { while (true) delay(1000); }
  ws.begin();
  ws.onEvent(onWs);
  Serial.printf("Audio socket: ws://%s:%d/audio\n", WiFi.localIP().toString().c_str(), AUDIO_WS_PORT);
}

void loop() {
  ws.loop();

  // All WebSocket sends happen here, never from the tasks (the library is not thread-safe).
  static uint8_t chunk[CHUNK_BYTES];
  while (xStreamBufferBytesAvailable(micBuf) >= CHUNK_BYTES) {
    xStreamBufferReceive(micBuf, chunk, CHUNK_BYTES, 0);
    if (micOn) ws.broadcastBIN(chunk, CHUNK_BYTES);
  }
  if (!micOn && xStreamBufferBytesAvailable(micBuf)) xStreamBufferReceive(micBuf, chunk, CHUNK_BYTES, 0);

  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') { handleText(rx); rx = ""; }
    else rx += ch;
  }

  static uint32_t last = 0;
  if (millis() - last >= 1000) {
    last = millis();
    char buf[120];
    snprintf(buf, sizeof buf, "{\"micDrops\":%u,\"spkUnder\":%u,\"spkBuf\":%u,\"rssi\":%d}",
             (unsigned)micDrops, (unsigned)spkUnder,
             (unsigned)xStreamBufferBytesAvailable(spkBuf), WiFi.RSSI());
    ws.broadcastTXT(buf);
  }
  delay(1);
}
