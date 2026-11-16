// DEVKIT TEST: mic_level_test (INMP441)
// Prints the mic level 10 times a second as dBFS (0 = loudest possible) with a bar.
// Board: ESP32 Dev Module, Arduino-ESP32 core 3.x. No extra libraries (ESP_I2S is in the core).
#include <ESP_I2S.h>
#include <test_config.h>

I2SClass i2s;
const uint32_t RATE = 16000;
int32_t buf[256];

float dc = 0;                 // running DC offset estimate
double sum2 = 0;
float peak = 0;
uint32_t cnt = 0, nonzero = 0, lastPrint = 0;

void resetWindow() { sum2 = 0; peak = 0; cnt = 0; nonzero = 0; lastPrint = millis(); }

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\n== mic_level_test (INMP441) ==");
  i2s.setPins(DK_MIC_SCK, DK_MIC_WS, -1, DK_MIC_SD);   // bclk, ws, dout, din
  // 32-bit slots, mono. DK_MIC_SLOT must match where the mic's L/R pin is tied (see test_config.h).
  if (!i2s.begin(I2S_MODE_STD, RATE, I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_MONO, DK_MIC_SLOT)) {
    Serial.println("I2S begin FAILED");
    while (true) delay(1000);
  }
  Serial.println("Talk or clap near the mic. Level is in dBFS.");
  resetWindow();
}

void loop() {
  size_t n = i2s.readBytes((char*)buf, sizeof buf) / 4;
  for (size_t i = 0; i < n; i++) {
    int32_t s = buf[i] >> 8;            // 24-bit sample sits in the top of the 32-bit word
    if (s != 0) nonzero++;
    dc += (s - dc) * 0.001f;            // INMP441 has a DC offset: track and remove it
    float x = s - dc;
    sum2 += (double)x * x;
    if (fabsf(x) > peak) peak = fabsf(x);
    cnt++;
  }

  if (millis() - lastPrint < 100) return;
  if (cnt == 0 || nonzero == 0) {
    Serial.println("NO DATA: check SD, SCK, WS wires, 3.3V power and the L/R pin");
    resetWindow();
    return;
  }
  static uint32_t warmup = millis();
  if (millis() - warmup < 500) { resetWindow(); return; }   // let the DC estimate settle

  float rms = sqrtf(sum2 / cnt);
  float db = 20.0f * log10f((rms + 1.0f) / 8388608.0f);     // 2^23 = full scale
  float pk = 20.0f * log10f((peak + 1.0f) / 8388608.0f);
  int len = constrain((int)((db + 90.0f) / 90.0f * 40.0f), 0, 40);
  char bar[41];
  for (int i = 0; i < 40; i++) bar[i] = i < len ? '#' : ' ';
  bar[40] = 0;
  Serial.printf("%6.1f dBFS  peak %6.1f  |%s|\n", db, pk, bar);
  resetWindow();
}
