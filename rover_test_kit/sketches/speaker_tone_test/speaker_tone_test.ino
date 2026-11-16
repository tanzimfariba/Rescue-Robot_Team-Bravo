// DEVKIT TEST: speaker_tone_test (MAX98357A + 2 W speaker)
// Serial commands (115200, Newline):
//   t <hz>     continuous tone, 50-8000 Hz
//   beep       1 kHz for 0.5 s
//   sweep      200 -> 4000 Hz over 3 s
//   v <0-60>   volume percent (capped to protect a 2 W speaker)
//   off | help
// Board: ESP32 Dev Module, Arduino-ESP32 core 3.x. No extra libraries.
#include <ESP_I2S.h>
#include <test_config.h>

#define VOL_MAX 60            // cap: full scale can exceed a 2 W speaker. Raise only after testing.
const uint32_t RATE = 16000;

I2SClass i2s;
float freq = 1000, phase = 0, amp = 0;
int vol = 20;                 // percent
bool playing = false, sweeping = false;
uint32_t stopAt = 0, sweepStart = 0;
String rx;

void startTone(float hz, uint32_t ms) {          // ms = 0 means "until told to stop"
  freq = constrain(hz, 50.0f, 8000.0f);
  playing = true;
  sweeping = false;
  stopAt = ms ? millis() + ms : 0;
}

void handleCmd(String line) {
  line.trim();
  if (!line.length()) return;
  int sp = line.indexOf(' ');
  String c = sp < 0 ? line : line.substring(0, sp);
  String a = sp < 0 ? "" : line.substring(sp + 1);
  c.toLowerCase();
  if (c == "t") { startTone(a.toFloat(), 0); Serial.printf("tone %.0f Hz\n", freq); }
  else if (c == "beep") { startTone(1000, 500); Serial.println("beep"); }
  else if (c == "sweep") { sweeping = true; playing = true; sweepStart = millis(); stopAt = 0; Serial.println("sweep"); }
  else if (c == "v") { vol = constrain(a.toInt(), 0, VOL_MAX); Serial.printf("volume %d%% (max %d)\n", vol, VOL_MAX); }
  else if (c == "off") { playing = false; sweeping = false; Serial.println("off"); }
  else Serial.println("commands: t <hz> | beep | sweep | v <0-60> | off");
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\n== speaker_tone_test (MAX98357A) ==");
  i2s.setPins(DK_AMP_BCLK, DK_AMP_LRC, DK_AMP_DIN);     // bclk, ws, dout
  // Stereo with identical left/right samples, so it works whatever the amp's SD pin selects.
  if (!i2s.begin(I2S_MODE_STD, RATE, I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO)) {
    Serial.println("I2S begin FAILED");
    while (true) delay(1000);
  }
  Serial.println("commands: t <hz> | beep | sweep | v <0-60> | off");
  startTone(1000, 500);                                  // boot beep
}

void loop() {
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') { handleCmd(rx); rx = ""; }
    else rx += ch;
  }
  if (stopAt && millis() > stopAt) { playing = false; stopAt = 0; }
  if (sweeping) {
    float t = (millis() - sweepStart) / 3000.0f;
    if (t >= 1) { sweeping = false; playing = false; }
    else freq = 200 + 3800 * t;
  }

  const int N = 128;
  int16_t buf[N * 2];
  float target = playing ? vol / 100.0f * 0.9f : 0.0f;
  for (int i = 0; i < N; i++) {
    amp += (target - amp) * 0.002f;                      // ramp amplitude: no clicks on start/stop
    int16_t s = (int16_t)(sinf(phase) * amp * 32767.0f);
    phase += 2.0f * PI * freq / RATE;
    if (phase > 2.0f * PI) phase -= 2.0f * PI;
    buf[2 * i] = buf[2 * i + 1] = s;
  }
  i2s.write((uint8_t*)buf, sizeof buf);                  // blocks until DMA has room: paces the loop
}
