#include <Arduino.h>
#include <WiFi.h>
#include <ESPmDNS.h>
#include <WebServer.h>
#include <WebSocketsServer.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "hal/gpio_ll.h"                         // IRAM-safe pin read for the echo interrupts

// =================================================================== SETTINGS
const char *WIFI_SSID   = "TEAM BRAVO";        // same network as the ESP32-S3-CAM and the laptop
const char *WIFI_PASS   = "12345678";
const char *AP_SSID     = "rover-drive";      // fallback access point if Wi-Fi fails (IP 192.168.4.1)
const char *AP_PASS     = "12345678";
const char *HOSTNAME    = "rover";            // -> rover.local
const char *CAMERA_HOST = "rovercam.local";   // for the /api/camera/stream redirect (or the camera IP)

#define REMOTE_TEAM_KEY   0x5EC0BEEFUL        // must match ESP32_Handheld_Controller.ino

#define CAMERA_STREAM_PORT 81                 // ESP32-S3-CAM stream port + path
#define CAMERA_STREAM_PATH "/stream"

#define HTTP_PORT         80
#define CONTROL_WS_PORT   82                  // = CONTROL_WS_PORT in script.js

// ---- Drive (BTS7960)
#define LEFT_RPWM         18
#define LEFT_LPWM         19
#define LEFT_EN_PIN       32
#define RIGHT_RPWM        16
#define RIGHT_LPWM        17
#define RIGHT_EN_PIN      33
#define LEFT_INVERT       0                   // 1 if the left track runs backwards on "Forward"
#define RIGHT_INVERT      0
#define PWM_FREQ          1000                // Hz. 20000 = silent motors
#define PWM_BITS          8                   // duty 0..255
#define DEAD_TIME_MS      10                  // pause when a track reverses direction
#define RAMP_PER_MS       1                   // soft start: 255 duty in ~255 ms (gears + less battery dip)
#define DRIVE_TIMEOUT_MS  400                 // dead-man: no drive command for this long -> stop

// ---- Relay + E-stop button
#define RELAY_PIN         23
#define RELAY_ACTIVE_LOW  1                   // 1 = relay is ON when IN is LOW (most modules)
#define ESTOP_PIN         26                  // push button to GND, 10k pull-up to 3V3
#define ESTOP_BUTTON      1                   // 0 only for a bench test without the button wired
#define ESTOP_DEBOUNCE_MS 20

// ---- Ultrasonic (HC-SR04)
#define TRIG_FRONT        14
#define ECHO_FRONT        36
#define TRIG_LEFT         25                  // front-left sensor
#define ECHO_LEFT         39
#define TRIG_RIGHT        27                  // front-right sensor
#define ECHO_RIGHT        34
#define SONAR_MIN_MM      20
#define SONAR_MAX_MM      4000                // also sent when nothing is in range ("clear")
#define SONAR_WAIT_MS     30                  // longest echo we measure (4 m = 23.3 ms + margin)
#define SONAR_BUSY_MS     70                  // a no-echo HC-SR04 can hold ECHO high ~38 ms (clones longer)
#define SONAR_GAP_MS      40                  // quiet time before the next sensor fires (lets old echoes die)
#define SONAR_MIN_US      100                 // shorter pulses are glitches, not echoes
#define SONAR_MAX_FAILS   5                   // this many dead pings in a row -> report 0 (sensor fault)
#define SOUND_MPS         346                 // speed of sound: 343 at 20 C, 346 at ~26 C, 348 at ~32 C

// ---- OLED (I2C)
#define I2C_SDA           21
#define I2C_SCL           22
#define OLED_ENABLED      1
#define OLED_ADDR         0x3C                // try 0x3D if the screen stays black

// ---- Battery (3S on 4 x 10k / 10k. A real 33k on top: BATT_R1 33000)
#define BATT_ENABLED      1
#define BATT_PIN          35
#define BATT_R1           40000.0f
#define BATT_R2           10000.0f
#define BATT_CELLS        3
#define BATT_CELL_EMPTY_V 3.0f
#define BATT_CELL_FULL_V  4.2f
#define BATT_CAL          1.00f               // multimeter reading / dashboard reading

// ---- Autonomous obstacle avoidance (mobility only; no autonomous dexterity tasks)
// Conservative mobility-only policy; autonomous dexterity tasks are intentionally excluded.
#define AUTO_SPEED_PCT    35                  // low forward speed for untested autonomy
#define AUTO_TURN_PCT     38                  // low pivot speed
#define AUTO_STOP_MM      350                 // front obstacle threshold
#define AUTO_SIDE_MM      240                 // side warning threshold
#define AUTO_CLEAR_MM     550                 // front clear threshold before ending turn
#define AUTO_TURN_CLEAR_SIDE_MM 350            // chosen turn side needs clearance
#define AUTO_TURN_MAX_MS  1800                // bounded turn; timeout stops safely
#define AUTO_STALE_MS     700                 // freshness watchdog

// =================================================================== PWM (core 2.x and 3.x)
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  #define CORE3 1
  #define PWM_ATTACH(pin, ch, f, b)  ledcAttach((pin), (f), (b))
  #define PWM_WRITE(pin, ch, duty)   ledcWrite((pin), (duty))
#else
  #define CORE3 0
  #define PWM_ATTACH(pin, ch, f, b)  do { ledcSetup((ch), (f), (b)); ledcAttachPin((pin), (ch)); } while (0)
  #define PWM_WRITE(pin, ch, duty)   ledcWrite((ch), (duty))
#endif

// =================================================================== TYPES / STATE
struct Track {
  uint8_t rpwm, lpwm, chR, chL; bool invert;
  volatile int target;                        // -255..255
  int out;                                    // ramped value on the pins
  uint32_t deadUntil;
};
struct Sonar {
  uint8_t trig, echo;
  volatile uint16_t mm; volatile uint32_t at;          // last GOOD (filtered) result + when (millis)
  volatile bool armed, done;                           // set / read by the echo interrupt
  volatile uint32_t riseUs, widthUs;
  uint16_t hist[3]; uint8_t hn, hi, fails;             // median filter (sonar task only)
};

enum { MODE_TELEOP = 0, MODE_AUTO = 1 };
enum { SRC_NONE = 0, SRC_BUTTON, SRC_DASH, SRC_HANDHELD, SRC_SERIAL };
static const char *SRC_NAME[] = { "none", "hardware", "dashboard", "handheld", "serial" };
enum { HH_NONE = 0, HH_IDLE, HH_DRIVING, HH_LOCKED };
static const char *HH_NAME[] = { "none", "idle", "driving", "locked" };

static Track leftTrack  = { LEFT_RPWM,  LEFT_LPWM,  0, 1, LEFT_INVERT,  0, 0, 0 };
static Track rightTrack = { RIGHT_RPWM, RIGHT_LPWM, 2, 3, RIGHT_INVERT, 0, 0, 0 };
static Sonar sonarFront = { TRIG_FRONT, ECHO_FRONT, 0, 0, false, false, 0, 0, {0, 0, 0}, 0, 0, 0 };
static Sonar sonarLeft  = { TRIG_LEFT,  ECHO_LEFT,  0, 0, false, false, 0, 0, {0, 0, 0}, 0, 0, 0 };
static Sonar sonarRight = { TRIG_RIGHT, ECHO_RIGHT, 0, 0, false, false, 0, 0, {0, 0, 0}, 0, 0, 0 };

static volatile uint8_t  roverMode = MODE_TELEOP;
static volatile uint32_t modeChangedMs = 0;
static const char *autoState = "TELEOP";
static volatile int      speedPct = 60;              // 20..100 %
static volatile uint32_t lastDriveMs = 0;
static volatile bool     serialLatched = false;      // serial test drive ignores the dead-man
static volatile bool     statusDirty = true;
static volatile bool     estopEvent = false;

static volatile bool     estop = false;
static volatile uint8_t  estopSource = SRC_NONE;
static volatile bool     buttonHeld = false;         // E-stop button pressed right now
static volatile bool     relayWanted = true;         // operator's choice (dashboard button)
static bool              relayIsOn = false;          // what the pin is doing now
static bool              driversOn = false;

static float battVolts = 0;
static int   battPct = -1;                           // -1 = no reading yet
static volatile uint32_t battAt = 0;                 // millis() of the last battery sample
static volatile uint8_t handheldState = HH_NONE;

// =================================================================== RELAY
// Active-low module on 5 V: a 3.3 V "HIGH" may not switch it fully off,
// so OFF = pin released (input) and the module's own pull-up keeps the relay off.
static void relayApply(bool on) {
  if (on == relayIsOn) return;
  relayIsOn = on;
#if RELAY_ACTIVE_LOW
  if (on) { digitalWrite(RELAY_PIN, LOW); pinMode(RELAY_PIN, OUTPUT); }
  else    { pinMode(RELAY_PIN, INPUT); }
#else
  pinMode(RELAY_PIN, OUTPUT);
  digitalWrite(RELAY_PIN, on ? HIGH : LOW);
#endif
  statusDirty = true;
}

// =================================================================== E-STOP
static void engageEstop(uint8_t src) {
  if (!estop || src == SRC_BUTTON) estopSource = src;
  estop = true;
  leftTrack.target = 0;
  rightTrack.target = 0;
  estopEvent = true;
  statusDirty = true;
}

static bool releaseEstop() {                           // false while the button is held down
  if (buttonHeld) return false;
  estop = false;
  estopSource = SRC_NONE;
  leftTrack.target = 0;
  rightTrack.target = 0;
  lastDriveMs = millis();
  estopEvent = true;
  statusDirty = true;
  return true;
}

// Push button: one press latches the E-stop. It stays engaged after you let go.
static void estopButtonService() {
#if ESTOP_BUTTON
  static uint32_t lowSince = 0, highSince = 0;
  uint32_t now = millis();
  bool low = digitalRead(ESTOP_PIN) == LOW;
  if (low) { highSince = 0; if (!lowSince) lowSince = now; }
  else     { lowSince = 0;  if (!highSince) highSince = now; }

  if (low && !buttonHeld && now - lowSince >= ESTOP_DEBOUNCE_MS) {
    buttonHeld = true;
    engageEstop(SRC_BUTTON);
    Serial.println("E-STOP BUTTON PRESSED");
  } else if (!low && buttonHeld && now - highSince >= 100) {
    buttonHeld = false;
    statusDirty = true;
  }
#endif
}

// =================================================================== MOTORS
static void trackWrite(Track &t, int v) {
  if (t.invert) v = -v;

  // FIX: Reverse the direction mapping
  if (v > 0) {
    PWM_WRITE(t.rpwm, t.chR, 0);
    PWM_WRITE(t.lpwm, t.chL, v);
  }
  else if (v < 0) {
    PWM_WRITE(t.lpwm, t.chL, 0);
    PWM_WRITE(t.rpwm, t.chR, -v);
  }
  else {
    PWM_WRITE(t.rpwm, t.chR, 0);
    PWM_WRITE(t.lpwm, t.chL, 0);
  }
}

// Only motorService() (loop task) writes the pins. Everything else sets targets.
static void trackUpdate(Track &t, uint32_t now, uint32_t dt) {
  if (estop) {                                         // E-stop: straight to zero, no ramp
    if (t.out) { t.out = 0; trackWrite(t, 0); statusDirty = true; }
    return;
  }
  int d = t.target;
  if (now < t.deadUntil) d = 0;
  else if (t.out != 0 && d != 0 && ((d > 0) != (t.out > 0))) d = 0;   // reverse: stop first

  int step = (int)(dt * RAMP_PER_MS); if (step < 1) step = 1;
  int next = t.out;
  if (d > next) next = min(d, next + step);
  else if (d < next) next = max(d, next - step);
  if (d == 0 && abs(next) < 40) next = 0;              // stopping: do not crawl

  if (next != t.out) {
    if (t.out != 0 && next == 0) t.deadUntil = now + DEAD_TIME_MS;
    t.out = next;
    trackWrite(t, next);
    statusDirty = true;
  }
}

static void motorService() {
  static uint32_t last = 0;
  uint32_t now = millis();
  uint32_t dt = last ? now - last : 1;
  last = now;

  relayApply(relayWanted && !estop);

  if (!estop && !driversOn) {
    digitalWrite(LEFT_EN_PIN, HIGH);
    digitalWrite(RIGHT_EN_PIN, HIGH);
    driversOn = true;
  }

  // Dead-man (not for the serial test drive)
  if (!serialLatched && (leftTrack.target || rightTrack.target) &&
      now - lastDriveMs > DRIVE_TIMEOUT_MS) {
    leftTrack.target = 0;
    rightTrack.target = 0;
    statusDirty = true;
  }

  trackUpdate(leftTrack, now, dt);
  trackUpdate(rightTrack, now, dt);

  if (estop) {
    if (driversOn) {                                   // PWM is 0, now cut the enables
      digitalWrite(LEFT_EN_PIN, LOW);
      digitalWrite(RIGHT_EN_PIN, LOW);
      driversOn = false;
    }
  }
}

static int clampDuty(float v) {
  if (v > 1.0f) v = 1.0f;
  if (v < -1.0f) v = -1.0f;
  return (int)lroundf(v * 255.0f);
}

static void setTracks(float l, float r, bool fromSerial) {
  leftTrack.target = clampDuty(l);
  rightTrack.target = clampDuty(r);
  serialLatched = fromSerial;
  lastDriveMs = millis();
  statusDirty = true;
}

static void stopTracks() { setTracks(0, 0, false); }
static int pctOf(int duty) { return (int)lroundf(duty * 100.0f / 255.0f); }

static const char *actionName(int l, int r) {
  int sl = (l > 0) - (l < 0), sr = (r > 0) - (r < 0);
  if (!sl && !sr) return "Stopped";
  if (sl > 0 && sr > 0) return "Forward";
  if (sl < 0 && sr < 0) return "Reverse";
  if (sl < 0 && sr > 0) return "Rotate left";
  if (sl > 0 && sr < 0) return "Rotate right";
  if (!sl && sr > 0) return "Turn left";
  if (sl > 0 && !sr) return "Turn right";
  return "Reverse turn";
}

static void setMode(uint8_t m) {
  if (m != roverMode) {
    roverMode = m;
    modeChangedMs = millis();
  }
  stopTracks();
  statusDirty = true;
}

static void setSpeed(int pct) {
  if (pct < 20) pct = 20;
  if (pct > 100) pct = 100;
  if (pct != speedPct) { speedPct = pct; statusDirty = true; }
}

// =================================================================== SENSORS
// HC-SR04 echo timed by a pin-change interrupt: microsecond-accurate even while Wi-Fi is busy,
// and the task returns as soon as the echo ends (a near object takes a few ms, not the full timeout).
//
// What was wrong before (why the dashboard showed bad distances):
//   1. "Nothing in range" and "sensor did not answer" were both sent as 0 -> the dashboard
//      showed 0 cm (= obstacle touching the rover) whenever the way was actually CLEAR.
//   2. A no-echo HC-SR04 keeps ECHO high ~38 ms (clones up to ~200 ms). The old 28 ms wait gave up
//      too early, so the NEXT ping was skipped as well -> more zeros.
//   3. Only 12 ms between sensors: echoes from the previous sensor were still bouncing around the
//      room and were caught by the next one -> random short "ghost" readings.
//   4. GPIO36 / GPIO39 get ~80 ns false LOW pulses whenever the ADC runs (ESP32 hardware erratum).
//      The battery ADC was read from loop() at any time, also in the middle of an echo.
//   5. No filtering: every single bad ping went straight to the dashboard.
static void IRAM_ATTR echoIsr(void *arg) {
  Sonar *s = (Sonar *)arg;
  if (!s->armed) return;
  uint32_t t = micros();
  bool high = gpio_ll_get_level(&GPIO, (gpio_num_t)s->echo);
  if (high) {
    if (!s->riseUs) s->riseUs = t;                     // first rising edge only
  } else if (s->riseUs && !s->done) {
    // read again: a GPIO36/39 glitch is over by now and the pin is back HIGH -> ignore it
    if (gpio_ll_get_level(&GPIO, (gpio_num_t)s->echo)) return;
    uint32_t w = t - s->riseUs;
    if (w < SONAR_MIN_US) return;                      // too short to be a real echo
    s->widthUs = w;
    s->done = true;
  }
}

#define PING_NONE  0                                   // sensor did not answer at all
#define PING_CLEAR 0xFFFF                              // answered, but nothing within 4 m

static uint16_t pingSonar(Sonar &s) {
  // A module still holding ECHO high from the last ping ignores a new trigger: let it finish first.
  uint32_t t0 = millis();
  while (digitalRead(s.echo) == HIGH) {
    if (millis() - t0 > SONAR_BUSY_MS) return PING_NONE;
    vTaskDelay(1);
  }
  s.riseUs = 0; s.widthUs = 0; s.done = false; s.armed = true;
  digitalWrite(s.trig, LOW);  delayMicroseconds(4);
  digitalWrite(s.trig, HIGH); delayMicroseconds(12);
  digitalWrite(s.trig, LOW);
  t0 = millis();
  while (!s.done && millis() - t0 < SONAR_WAIT_MS) vTaskDelay(1);
  s.armed = false;
  if (!s.done) {
    // No echo pulse during the measurement window means the path is beyond range/clear.
    // If an echo began but never ended, treat it as a fault (not as clear space).
    return s.riseUs ? PING_NONE : PING_CLEAR;
  }
  uint32_t mm = (s.widthUs * (uint32_t)SOUND_MPS + 1000UL) / 2000UL;   // there and back
  if (mm > SONAR_MAX_MM) return PING_CLEAR;
  if (mm < SONAR_MIN_MM) return PING_NONE;             // too close / junk
  return (uint16_t)mm;
}

static uint16_t median3(uint16_t a, uint16_t b, uint16_t c) {
  if (a > b) { uint16_t t = a; a = b; b = t; }
  if (b > c) { uint16_t t = b; b = c; c = t; }
  if (a > b) { uint16_t t = a; a = b; b = t; }
  return b;
}

// Keeps the last 3 answers and publishes their median: one bad ping can no longer reach the dashboard.
static void sonarStore(Sonar &s, uint16_t r) {
  if (r == PING_NONE) {                                // keep the last good value, its age keeps growing
    if (s.fails < 255) s.fails++;
    if (s.fails >= SONAR_MAX_FAILS) { s.mm = 0; s.hn = 0; }   // unplugged / broken sensor
    return;
  }
  s.fails = 0;
  uint16_t v = (r == PING_CLEAR) ? SONAR_MAX_MM : r;
  s.hist[s.hi] = v; s.hi = (s.hi + 1) % 3;
  if (s.hn < 3) s.hn++;
  uint16_t out;
  if (s.hn == 1)      out = v;
  else if (s.hn == 2) out = min(s.hist[0], s.hist[1]);        // safe side until 3 samples exist
  else                out = median3(s.hist[0], s.hist[1], s.hist[2]);
  s.mm = out;
  s.at = millis();
}

// Battery ADC: sampled here, between pings, so it never disturbs an echo on GPIO36/39.
static void battSample() {
#if BATT_ENABLED
  static uint32_t last = 0;
  uint32_t now = millis();
  if (last && now - last < 200) return;
  last = now;
  uint32_t sum = 0;
  for (int i = 0; i < 16; i++) sum += analogReadMilliVolts(BATT_PIN);
  float v = (sum / 16.0f) / 1000.0f * ((BATT_R1 + BATT_R2) / BATT_R2) * BATT_CAL;
  battVolts = battPct < 0 ? v : battVolts + (v - battVolts) * 0.1f;   // smooth motor sag
  float lo = BATT_CELLS * BATT_CELL_EMPTY_V, hi = BATT_CELLS * BATT_CELL_FULL_V;
  float p = (battVolts - lo) * 100.0f / (hi - lo);
  battPct = p < 0 ? 0 : (p > 100 ? 100 : (int)lroundf(p));
  battAt = now;
  statusDirty = true;
#endif
}

// One sensor at a time so one echo never triggers another sensor.
static void sonarTask(void *) {
  Sonar *list[3] = { &sonarFront, &sonarLeft, &sonarRight };
  for (;;) {
    for (int i = 0; i < 3; i++) {
      sonarStore(*list[i], pingSonar(*list[i]));
      vTaskDelay(pdMS_TO_TICKS(SONAR_GAP_MS / 2));
      if (i == 2) battSample();                        // ADC only while no sensor is listening
      vTaskDelay(pdMS_TO_TICKS(SONAR_GAP_MS - SONAR_GAP_MS / 2));
    }
  }
}

// loop() still calls this; the real battery work now runs in sonarTask (see battSample).
static void battService() {}

// =================================================================== HANDHELD REMOTE (ESP-NOW)
#define REMOTE_MAGIC  0x52565231UL                     // "RVR1"
#define BTN_FWD   0x01
#define BTN_REV   0x02
#define BTN_LEFT  0x04
#define BTN_RIGHT 0x08
#define BTN_DIRS  0x0F

typedef struct __attribute__((packed)) {
  uint32_t magic, team;
  uint16_t seq;
  uint8_t  buttons;
  uint8_t  speedUp, speedDown;                         // counters: +1 per press / repeat
} RemotePacket;

typedef struct __attribute__((packed)) {
  uint32_t magic, team;
  uint8_t  state, speed, flags;                        // flags: bit0 e-stop, bit1 autonomous
} RoverReply;

static portMUX_TYPE rxMux = portMUX_INITIALIZER_UNLOCKED;
static RemotePacket rxPkt;
static uint8_t  rxMac[6];
static volatile bool rxNew = false;
static volatile uint32_t rxAt = 0;
static bool espNowReady = false;

static void storePacket(const uint8_t *mac, const uint8_t *data, int len) {
  if (len != (int)sizeof(RemotePacket)) return;
  RemotePacket p;
  memcpy(&p, data, sizeof(p));
  if (p.magic != REMOTE_MAGIC || p.team != REMOTE_TEAM_KEY) return;   // another team's remote
  portENTER_CRITICAL(&rxMux);
  rxPkt = p; memcpy(rxMac, mac, 6); rxNew = true; rxAt = millis();
  portEXIT_CRITICAL(&rxMux);
}

#if CORE3
static void onEspNowRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) { storePacket(info->src_addr, data, len); }
#else
static void onEspNowRecv(const uint8_t *mac, const uint8_t *data, int len) { storePacket(mac, data, len); }
#endif

static void startEspNow() {
  if (esp_now_init() != ESP_OK) { Serial.println("ESP-NOW init failed: handheld disabled"); return; }
  esp_now_register_recv_cb(onEspNowRecv);
  espNowReady = true;
}

static void remoteReply(const uint8_t *mac) {
  if (!esp_now_is_peer_exist(mac)) {
    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, mac, 6);
    peer.channel = 0;
    peer.ifidx = (WiFi.getMode() == WIFI_AP) ? WIFI_IF_AP : WIFI_IF_STA;
    peer.encrypt = false;
    if (esp_now_add_peer(&peer) != ESP_OK) return;
  }
  RoverReply r;
  r.magic = REMOTE_MAGIC;
  r.team  = REMOTE_TEAM_KEY;
  r.state = handheldState;
  r.speed = (uint8_t)speedPct;
  r.flags = (estop ? 0x01 : 0) | (roverMode == MODE_AUTO ? 0x02 : 0);
  esp_now_send(mac, (const uint8_t *)&r, sizeof(r));
}

#define HANDHELD_ESTOP_MS 300                          // hold all four direction buttons this long = E-stop
#define HANDHELD_LOST_MS 1000                          // no packet this long -> "none" on the dashboard

static void setHandheldState(uint8_t st) {
  if (handheldState != st) { handheldState = st; statusDirty = true; }
}

static void handheldService() {
  if (!espNowReady) return;
  static bool seen = false, hhDriving = false;
  static uint8_t lastUp = 0, lastDown = 0;

  RemotePacket p; uint8_t mac[6]; bool fresh = false; uint32_t at;
  portENTER_CRITICAL(&rxMux);
  if (rxNew) { p = rxPkt; memcpy(mac, rxMac, 6); rxNew = false; fresh = true; }
  at = rxAt;
  portEXIT_CRITICAL(&rxMux);

  uint32_t now = millis();
  if (!fresh) {
    if (seen && (int32_t)(now - at) > HANDHELD_LOST_MS) {
      setHandheldState(HH_NONE);
      hhDriving = false;                               // the dead-man has already stopped the tracks
    }
    return;
  }
  if (!seen) { lastUp = p.speedUp; lastDown = p.speedDown; seen = true; }
  uint8_t ups = (uint8_t)(p.speedUp - lastUp), downs = (uint8_t)(p.speedDown - lastDown);
  lastUp = p.speedUp; lastDown = p.speedDown;

  static uint32_t allFourSince = 0;
  if ((p.buttons & BTN_DIRS) == BTN_DIRS) {
    if (!allFourSince) allFourSince = now ? now : 1;
    if (!estop && now - allFourSince >= HANDHELD_ESTOP_MS) {
      engageEstop(SRC_HANDHELD);
      Serial.println("E-STOP from handheld");
    }
  } else allFourSince = 0;

  if (roverMode == MODE_AUTO || estop) {               // rulebook 1.2: handheld refused in Autonomous
    if (hhDriving) { stopTracks(); hhDriving = false; }
    setHandheldState(HH_LOCKED);
    remoteReply(mac);
    return;
  }

  if (ups || downs) setSpeed(speedPct + 10 * (int)ups - 10 * (int)downs);

  uint8_t b = p.buttons & BTN_DIRS;
  if (b) {
    float s = speedPct / 100.0f, l = 0, r = 0;
    bool f = b & BTN_FWD, bk = b & BTN_REV, lt = b & BTN_LEFT, rt = b & BTN_RIGHT;
    if (f && bk) { l = 0; r = 0; }                     // both = nonsense -> stop
    else if (f && lt)  { l = 0.3f * s; r = s; }
    else if (f && rt)  { l = s; r = 0.3f * s; }
    else if (bk && lt) { l = -0.3f * s; r = -s; }
    else if (bk && rt) { l = -s; r = -0.3f * s; }
    else if (f)  { l = s;  r = s; }
    else if (bk) { l = -s; r = -s; }
    else if (lt) { l = -s; r = s; }                    // rotate left in place
    else if (rt) { l = s;  r = -s; }                   // rotate right in place
    setTracks(l, r, false);
    hhDriving = true;
    setHandheldState(HH_DRIVING);
  } else {
    if (hhDriving) { stopTracks(); hhDriving = false; }
    setHandheldState(HH_IDLE);
  }
  remoteReply(mac);
}

// =================================================================== AUTONOMOUS MODE
static int32_t ageOf(uint32_t at, uint32_t now) {
  if (!at) return 0x7FFFFFFF;
  int32_t a = (int32_t)(now - at);
  return a < 0 ? 0 : a;
}

static void setAutoState(const char *next) {
  if (strcmp(autoState, next) != 0) {
    autoState = next;
    statusDirty = true;                            // push autonomy state promptly to dashboard
  }
}

static void autonomyService() {
  static uint32_t last = 0, turnSince = 0;
  static int8_t turnDir = 0;                   // +1 rotate left, -1 rotate right
  static bool turnActive = false, blocked = false;

  if (roverMode != MODE_AUTO || estop) {
    turnDir = 0; turnActive = false; blocked = false;
    setAutoState(estop ? "E_STOP" : "TELEOP");
    return;
  }

  uint32_t now = millis();
  if (now - last < 50) return;
  last = now;

  // Snapshot the sensor values/timestamps. Clear (>4 m) is represented by 4000 mm;
  // zero means no valid sensor result and is never treated as free space.
  uint32_t f = sonarFront.mm, l = sonarLeft.mm, r = sonarRight.mm;
  bool stale = !f || !l || !r ||
               ageOf(sonarFront.at, now) > AUTO_STALE_MS ||
               ageOf(sonarLeft.at, now)  > AUTO_STALE_MS ||
               ageOf(sonarRight.at, now) > AUTO_STALE_MS;
  if (stale) {
    setTracks(0, 0, false);
    turnDir = 0; turnActive = false; blocked = false;
    setAutoState("SENSOR_FAULT_STOP");
    return;
  }

  const float forward = AUTO_SPEED_PCT / 100.0f;
  const float turn = AUTO_TURN_PCT / 100.0f;

  // A timeout does not trigger blind repeated turning: stop and wait for new
  // clear readings or an operator to leave Autonomous mode.
  if (blocked) {
    if (f > AUTO_CLEAR_MM && l > AUTO_SIDE_MM && r > AUTO_SIDE_MM) {
      blocked = false; turnActive = false; turnDir = 0;
    } else {
      setTracks(0, 0, false);
      setAutoState("BLOCKED_STOP");
      return;
    }
  }

  if (turnActive) {
    bool chosenSideClear = turnDir > 0 ? l > AUTO_TURN_CLEAR_SIDE_MM : r > AUTO_TURN_CLEAR_SIDE_MM;
    if (f > AUTO_CLEAR_MM && chosenSideClear) {
      turnActive = false; turnDir = 0;
    } else if (now - turnSince >= AUTO_TURN_MAX_MS) {
      turnActive = false; turnDir = 0; blocked = true;
      setTracks(0, 0, false);
      setAutoState("BLOCKED_STOP");
      return;
    } else {
      setTracks(-turnDir * turn, turnDir * turn, false);
      setAutoState(turnDir > 0 ? "TURN_LEFT" : "TURN_RIGHT");
      return;
    }
  }

  // Front obstacle or a side sensor warning: choose the side with more measured clearance.
  if (f < AUTO_STOP_MM || l < AUTO_SIDE_MM || r < AUTO_SIDE_MM) {
    turnDir = (l >= r) ? 1 : -1;               // +1 is left; -1 is right
    turnSince = now; turnActive = true;
    setTracks(0, 0, false);                    // stop before pivoting
    setAutoState("OBSTACLE_STOP");
    return;
  }

  // Soft centering correction only when one side is materially closer.
  if (l + 180 < r) {
    setTracks(forward, 0.75f * forward, false); // steer right
    setAutoState("DRIVE_CORRECT_RIGHT");
  } else if (r + 180 < l) {
    setTracks(0.75f * forward, forward, false); // steer left
    setAutoState("DRIVE_CORRECT_LEFT");
  } else {
    setTracks(forward, forward, false);
    setAutoState("DRIVE_FORWARD");
  }
}

// =================================================================== JSON
static const char *modeName() { return roverMode == MODE_AUTO ? "auto" : "teleop"; }

// Status object, in the exact shape script.js applyStatus() reads:
//   mode, mode_age_ms, estop, estop_hw, estop_source, battery charge (%), drive {left,right,action} (%),
//   relay, handheld, speed, auto_state.
static int statusFields(char *b, size_t n) {
  uint32_t now = millis();
  char batt[24];
  if (battPct < 0) strcpy(batt, "\"battery\":null");
  else snprintf(batt, sizeof batt, "\"battery\":%d", battPct);
  return snprintf(b, n,
    "\"connected\":true,\"uptime_ms\":%lu,"
    "\"mode\":\"%s\",\"mode_age_ms\":%lu,\"auto_state\":\"%s\","
    "\"estop\":%s,\"estop_hw\":%s,\"estop_source\":\"%s\","
    "%s,"
    "\"drive\":{\"left\":%d,\"right\":%d,\"action\":\"%s\"},"
    "\"relay\":%s,\"handheld\":\"%s\",\"speed\":%d",
    (unsigned long)now,
    modeName(), (unsigned long)(now - modeChangedMs), autoState,
    estop ? "true" : "false", buttonHeld ? "true" : "false", SRC_NAME[estopSource],
    batt,
    pctOf(leftTrack.out), pctOf(rightTrack.out), actionName(leftTrack.out, rightTrack.out),
    (relayWanted && !estop) ? "true" : "false", HH_NAME[handheldState],
    (int)speedPct);
}

static void buildStatusHttp(char *b, size_t n) {          // GET /api/status and command replies: flat object
  b[0] = '{';
  int k = 1 + statusFields(b + 1, n - 2);
  snprintf(b + k, n - k, "}");
}

static void buildStatusWs(char *b, size_t n) {            // WebSocket: {"type":"status","data":{...}}
  int k = snprintf(b, n, "{\"type\":\"status\",\"data\":{");
  k += statusFields(b + k, n - k);
  snprintf(b + k, n - k, "}}");
}

// One sonar, in the shape script.js applySensors() reads: {value, unit, age_ms, detail}
//   value = number in mm (the dashboard adds " mm" and colours it), or a short text.
static int sonarJson(char *b, size_t n, const char *key, const char *label, Sonar &s, uint32_t now) {
  uint16_t mm = s.mm; uint32_t at = s.at; uint8_t fails = s.fails;
  char age[16];
  if (at) snprintf(age, sizeof age, "%ld", (long)ageOf(at, now)); else strcpy(age, "null");
  if (!at && !mm)
    return snprintf(b, n, "\"%s\":{\"value\":\"Waiting\",\"unit\":\"mm\",\"age_ms\":null,"
                          "\"detail\":\"%s: no reading yet\"}", key, label);
  if (!mm)
    return snprintf(b, n, "\"%s\":{\"value\":\"No echo\",\"unit\":\"mm\",\"age_ms\":%s,"
                          "\"detail\":\"%s: sensor not answering (%u failed pings). Check 5 V, TRIG, ECHO divider.\"}",
                    key, age, label, (unsigned)fails);
  if (mm >= SONAR_MAX_MM)
    return snprintf(b, n, "\"%s\":{\"value\":\"Clear (> 4 m)\",\"unit\":\"mm\",\"age_ms\":%s,"
                          "\"detail\":\"%s: nothing within 4 m\"}", key, age, label);
  return snprintf(b, n, "\"%s\":{\"value\":%u,\"unit\":\"mm\",\"age_ms\":%s,"
                        "\"detail\":\"%s: %.1f cm (median of 3 pings)\"}", key, (unsigned)mm, age, label, mm / 10.0f);
}

static int sensorFields(char *b, size_t n) {
  uint32_t now = millis();
  int k = snprintf(b, n, "\"uptime_ms\":%lu,", (unsigned long)now);
  k += sonarJson(b + k, n - k, "sonarFront", "Front", sonarFront, now);       b[k++] = ',';
  k += sonarJson(b + k, n - k, "sonarLeft", "Front-left", sonarLeft, now);    b[k++] = ',';
  k += sonarJson(b + k, n - k, "sonarRight", "Front-right", sonarRight, now);
  return k;
}

static void buildSensorsHttp(char *b, size_t n) {         // GET /api/sensors: flat object
  b[0] = '{';
  int k = 1 + sensorFields(b + 1, n - 2);
  snprintf(b + k, n - k, "}");
}

static void buildSensorsWs(char *b, size_t n) {           // WebSocket: {"type":"sensors","data":{...}}
  int k = snprintf(b, n, "{\"type\":\"sensors\",\"data\":{");
  k += sensorFields(b + k, n - k);
  snprintf(b + k, n - k, "}}");
}

static void buildEstopWs(char *b, size_t n) {             // WebSocket: {"type":"estop","data":{engaged,hw,source}}
  snprintf(b, n, "{\"type\":\"estop\",\"data\":{\"engaged\":%s,\"hw\":%s,\"source\":\"%s\"}}",
           estop ? "true" : "false", buttonHeld ? "true" : "false", SRC_NAME[estopSource]);
}

// Tiny JSON readers (no extra library): find "key": and read a number / bool / string.
static int jsonValueAt(const String &b, const char *key) {
  String k = String("\"") + key + "\"";
  int i = b.indexOf(k);
  if (i < 0) return -1;
  i = b.indexOf(':', i + k.length());
  if (i < 0) return -1;
  i++;
  while (i < (int)b.length() && (b[i] == ' ' || b[i] == '\t' || b[i] == '\n' || b[i] == '\r')) i++;
  return i;
}

static bool jsonNum(const String &b, const char *key, float &out) {
  int i = jsonValueAt(b, key);
  if (i < 0) return false;
  if (b.startsWith("true", i))  { out = 1; return true; }
  if (b.startsWith("false", i)) { out = 0; return true; }
  const char *p = b.c_str() + i; char *e;
  float v = strtof(p, &e);
  if (e == p) return false;
  out = v;
  return true;
}

static bool jsonStr(const String &b, const char *key, String &out) {
  int i = jsonValueAt(b, key);
  if (i < 0 || b[i] != '"') return false;
  int j = b.indexOf('"', i + 1);
  if (j < 0) return false;
  out = b.substring(i + 1, j);
  return true;
}

// =================================================================== COMMANDS (HTTP + WebSocket)
// Each returns an HTTP code; *err gets a message when it is not 200.
static int cmdMode(const String &b, const char **err) {
  String m;
  if (!jsonStr(b, "mode", m)) { *err = "missing \"mode\""; return 400; }
  m.toLowerCase();
  if (m == "auto" || m == "autonomous") setMode(MODE_AUTO);
  else if (m == "teleop" || m == "teleoperation" || m == "manual") setMode(MODE_TELEOP);
  else { *err = "mode must be teleop or auto"; return 400; }
  return 200;
}

static int cmdDrive(const String &b, const char **err) {
  if (roverMode == MODE_AUTO) { *err = "refused: Autonomous mode"; return 409; }
  if (estop) { *err = "refused: E-stop active"; return 423; }
  float l, r, sp;
  if (!jsonNum(b, "left", l) || !jsonNum(b, "right", r)) { *err = "need \"left\" and \"right\""; return 400; }
  if (jsonNum(b, "speed", sp)) setSpeed((int)lroundf(sp));
  setTracks(l, r, false);                              // script.js sends left/right already scaled by speed
  return 200;
}

static int cmdEstop(const String &, const char **) {
  engageEstop(SRC_DASH);
  Serial.println("E-STOP from dashboard");
  return 200;
}

static int cmdReset(const String &, const char **err) {
  if (!releaseEstop()) { *err = "E-stop button is still pressed"; return 409; }
  Serial.println("E-stop released");
  return 200;
}

static int cmdSpeed(const String &b, const char **err) {
  if (roverMode == MODE_AUTO) { *err = "refused: Autonomous mode"; return 409; }
  float sp;
  if (!jsonNum(b, "speed", sp)) { *err = "missing \"speed\""; return 400; }
  setSpeed((int)lroundf(sp));
  return 200;
}

static int cmdRelay(const String &b, const char **err) {
  float on;
  if (!jsonNum(b, "on", on)) { *err = "missing \"on\""; return 400; }
  if (on != 0 && roverMode == MODE_AUTO) { *err = "refused: Autonomous mode"; return 409; }
  relayWanted = (on != 0);
  statusDirty = true;
  return 200;
}

// =================================================================== HTTP API
static WebServer server(HTTP_PORT);
static WebSocketsServer ws(CONTROL_WS_PORT);

static void sendCors() {
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.sendHeader("Access-Control-Allow-Methods", "GET, POST, OPTIONS");
  server.sendHeader("Access-Control-Allow-Headers", "Content-Type");
  server.sendHeader("Cache-Control", "no-store");
}

static void sendJson(int code, const char *json) {
  sendCors();
  server.send(code, "application/json", json);
}

static void runHttp(int (*fn)(const String &, const char **)) {
  const char *err = "";
  int code = fn(server.arg("plain"), &err);
  if (code == 200) {
    static char b[900];
    buildStatusHttp(b, sizeof b);
    sendJson(200, b);
  } else {
    char b[160];
    snprintf(b, sizeof b, "{\"ok\":false,\"error\":\"%s\"}", err);
    sendJson(code, b);
  }
}

static void handleStatus() {
  static char b[900];
  buildStatusHttp(b, sizeof b);
  sendJson(200, b);
}

static void handleSensors() {
  static char b[900];
  buildSensorsHttp(b, sizeof b);
  sendJson(200, b);
}

static void handleCamera() {
  String url = String("http://") + CAMERA_HOST + ":" + CAMERA_STREAM_PORT + CAMERA_STREAM_PATH;
  sendCors();
  server.sendHeader("Location", url);
  server.send(302, "text/plain", url);
}

static void handleNotFound() {
  if (server.method() == HTTP_OPTIONS) { sendCors(); server.send(204); return; }   // CORS preflight
  sendJson(404, "{\"ok\":false,\"error\":\"not found\"}");
}

static void startHttp() {
  server.on("/api/status",        HTTP_GET,  handleStatus);
  server.on("/api/sensors",       HTTP_GET,  handleSensors);
  server.on("/api/mode",          HTTP_POST, [] { runHttp(cmdMode); });
  server.on("/api/drive",         HTTP_POST, [] { runHttp(cmdDrive); });
  server.on("/api/estop",         HTTP_POST, [] { runHttp(cmdEstop); });
  server.on("/api/estop/reset",   HTTP_POST, [] { runHttp(cmdReset); });
  server.on("/api/speed",         HTTP_POST, [] { runHttp(cmdSpeed); });
  server.on("/api/relay",         HTTP_POST, [] { runHttp(cmdRelay); });
  server.on("/api/camera/stream", HTTP_GET,  handleCamera);
  server.on("/", HTTP_GET, [] {
    sendCors();
    server.send(200, "text/plain", "URRT rover drive board. API under /api/ , live data on ws://rover.local:82/ws");
  });
  server.onNotFound(handleNotFound);
  server.begin();
}

// =================================================================== WEBSOCKET
// Accepts the same commands as JSON text: {"cmd":"drive","left":1,"right":1,"speed":60}
// ("type" works instead of "cmd"). Replies {"type":"ack","cmd":..,"ok":..,"code":..}.
static void wsEvent(uint8_t num, WStype_t type, uint8_t *payload, size_t len) {
  if (type == WStype_CONNECTED) {
    static char b[900];
    buildStatusWs(b, sizeof b);
    ws.sendTXT(num, b);
    buildSensorsWs(b, sizeof b);
    ws.sendTXT(num, b);
    return;
  }
  if (type != WStype_TEXT) return;

  char buf[256];
  size_t n = len < sizeof(buf) - 1 ? len : sizeof(buf) - 1;
  memcpy(buf, payload, n); buf[n] = 0;
  String msg(buf), cmd;
  if (!jsonStr(msg, "cmd", cmd) && !jsonStr(msg, "type", cmd)) return;
  cmd.toLowerCase();

  int (*fn)(const String &, const char **) = nullptr;
  if      (cmd == "drive")       fn = cmdDrive;
  else if (cmd == "mode")        fn = cmdMode;
  else if (cmd == "estop")       fn = cmdEstop;
  else if (cmd == "estop_reset" || cmd == "reset") fn = cmdReset;
  else if (cmd == "speed")       fn = cmdSpeed;
  else if (cmd == "relay")       fn = cmdRelay;
  else if (cmd == "ping") { ws.sendTXT(num, "{\"type\":\"pong\"}"); return; }
  else return;

  const char *err = "";
  int code = fn(msg, &err);
  if (cmd == "drive" && code == 200) return;           // drive is sent many times per second: no ack spam
  char b[200];
  snprintf(b, sizeof b, "{\"type\":\"ack\",\"cmd\":\"%s\",\"ok\":%s,\"code\":%d,\"error\":\"%s\"}",
           cmd.c_str(), code == 200 ? "true" : "false", code, err);
  ws.sendTXT(num, b);
}

static void pushService() {
  static uint32_t lastSensors = 0, lastStatus = 0;
  static char b[900];
  uint32_t now = millis();
  if (ws.connectedClients() == 0) { estopEvent = false; return; }

  if (estopEvent) {
    estopEvent = false;
    buildEstopWs(b, sizeof b);
    ws.broadcastTXT(b);
    statusDirty = true;
    lastStatus = 0;
  }
  if ((statusDirty && now - lastStatus >= 100) || now - lastStatus >= 1000) {
    statusDirty = false;
    lastStatus = now;
    buildStatusWs(b, sizeof b);
    ws.broadcastTXT(b);
  }
  if (now - lastSensors >= 50) {
    lastSensors = now;
    buildSensorsWs(b, sizeof b);
    ws.broadcastTXT(b);
  }
}

// =================================================================== OLED
#if OLED_ENABLED
static Adafruit_SSD1306 oled(128, 64, &Wire, -1);
static bool oledOk = false;

static void cmText(char *out, size_t n, Sonar &s) {
  uint16_t mm = s.mm;
  if (!mm) snprintf(out, n, "--");
  else if (mm >= SONAR_MAX_MM) snprintf(out, n, ">400");
  else snprintf(out, n, "%u", (unsigned)((mm + 5) / 10));
}
#endif

static void oledService() {
#if OLED_ENABLED
  static uint32_t last = 0;
  if (!oledOk) return;
  uint32_t now = millis();
  if (now - last < 300) return;
  last = now;

  char f[8], l[8], r[8];
  cmText(f, sizeof f, sonarFront); cmText(l, sizeof l, sonarLeft); cmText(r, sizeof r, sonarRight);
  oled.clearDisplay();
  oled.setTextColor(SSD1306_WHITE);
  oled.setTextSize(2);
  oled.setCursor(0, 0);
  if (estop) oled.print("E-STOP");
  else       oled.print(roverMode == MODE_AUTO ? "AUTO" : "TELEOP");
  oled.setTextSize(1);
  oled.setCursor(0, 20);
  if (battPct < 0) oled.print("Bat --");
  else oled.printf("Bat %.1fV %d%%", battVolts, battPct);
  oled.setCursor(0, 30);
  oled.printf("Front %s cm", f);
  oled.setCursor(0, 40);
  oled.printf("L %s  R %s cm", l, r);
  oled.setCursor(0, 50);
  oled.printf("%s %d%%", actionName(leftTrack.out, rightTrack.out), (int)speedPct);
  oled.display();
#endif
}

// =================================================================== SERIAL (test console, 115200, "Newline")
//   f b l r = drive (stays on, no dead-man)   s = stop   e = E-stop   reset
//   auto / teleop   speed 60   status   help
static void serialCommand(char *line) {
  for (char *p = line; *p; p++) *p = tolower(*p);
  while (*line == ' ') line++;
  if (!*line) return;
  float s = speedPct / 100.0f;

  if (!strcmp(line, "e") || !strcmp(line, "estop")) { engageEstop(SRC_SERIAL); Serial.println("E-STOP (serial)"); return; }
  if (!strcmp(line, "reset")) { Serial.println(releaseEstop() ? "E-stop released" : "Refused: button still pressed"); return; }
  if (!strcmp(line, "teleop")) { setMode(MODE_TELEOP); Serial.println("Mode: teleop"); return; }
  if (!strcmp(line, "auto"))   { setMode(MODE_AUTO);   Serial.println("Mode: auto"); return; }
  if (!strcmp(line, "status")) { static char b[900]; buildStatusHttp(b, sizeof b); Serial.println(b); buildSensorsHttp(b, sizeof b); Serial.println(b); return; }
  if (!strcmp(line, "help")) { Serial.println("f b l r s | e reset | auto teleop | speed N | status"); return; }

  if (roverMode == MODE_AUTO) { Serial.println("Refused: Autonomous mode (only e / teleop)"); return; }
  if (!strcmp(line, "s") || !strcmp(line, "stop")) { stopTracks(); Serial.println("Stop"); return; }
  if (!strncmp(line, "speed", 5)) { setSpeed(atoi(line + 5)); Serial.printf("Speed %d%%\n", (int)speedPct); return; }
  if (estop) { Serial.println("Refused: E-stop active (type reset)"); return; }
  if (!strcmp(line, "f")) { setTracks(s, s, true);   Serial.println("Forward"); return; }
  if (!strcmp(line, "b")) { setTracks(-s, -s, true); Serial.println("Reverse"); return; }
  if (!strcmp(line, "l")) { setTracks(-s, s, true);  Serial.println("Rotate left"); return; }
  if (!strcmp(line, "r")) { setTracks(s, -s, true);  Serial.println("Rotate right"); return; }
  Serial.println("Unknown command, type help");
}

static void serialService() {
  static char line[40];
  static uint8_t n = 0;
  static uint32_t lastChar = 0;
  while (Serial.available()) {
    char c = Serial.read();
    lastChar = millis();
    if (c == '\r') continue;
    if (c == '\n') { line[n] = 0; serialCommand(line); n = 0; }
    else if (n < sizeof(line) - 1) line[n++] = c;
  }
  if (n && millis() - lastChar > 150) { line[n] = 0; serialCommand(line); n = 0; }   // "No line ending"
}

// =================================================================== WIFI
static void startWifi() {
  WiFi.persistent(false);
  WiFi.setHostname(HOSTNAME);
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);                                // low latency + reliable ESP-NOW
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.printf("Wi-Fi: connecting to %s", WIFI_SSID);
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 12000) {
    estopButtonService();                              // the E-stop works while we wait
    delay(100);
    if ((millis() - t0) % 1000 < 100) Serial.print('.');
  }
  Serial.println();
  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("Wi-Fi OK  IP %s  RSSI %d  channel %d\n",
                  WiFi.localIP().toString().c_str(), (int)WiFi.RSSI(), (int)WiFi.channel());
  } else {
    WiFi.disconnect(true);
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, AP_PASS);
    WiFi.setSleep(false);
    Serial.printf("Wi-Fi failed -> access point \"%s\"  IP %s\n", AP_SSID, WiFi.softAPIP().toString().c_str());
  }
  if (MDNS.begin(HOSTNAME)) {
    MDNS.addService("http", "tcp", HTTP_PORT);
    Serial.printf("http://%s.local\n", HOSTNAME);
  }
}

// =================================================================== SETUP / LOOP
void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("\nURRT rover drive board");

  // Motor drivers off until everything is ready
  pinMode(LEFT_EN_PIN, OUTPUT);  digitalWrite(LEFT_EN_PIN, LOW);
  pinMode(RIGHT_EN_PIN, OUTPUT); digitalWrite(RIGHT_EN_PIN, LOW);
  PWM_ATTACH(LEFT_RPWM,  leftTrack.chR,  PWM_FREQ, PWM_BITS);
  PWM_ATTACH(LEFT_LPWM,  leftTrack.chL,  PWM_FREQ, PWM_BITS);
  PWM_ATTACH(RIGHT_RPWM, rightTrack.chR, PWM_FREQ, PWM_BITS);
  PWM_ATTACH(RIGHT_LPWM, rightTrack.chL, PWM_FREQ, PWM_BITS);
  trackWrite(leftTrack, 0);
  trackWrite(rightTrack, 0);

  // Relay starts OFF (pin released), motorService switches it on when allowed
  pinMode(RELAY_PIN, INPUT);
  relayIsOn = false;

  // E-stop button (external 10k pull-up; internal one as backup)
  pinMode(ESTOP_PIN, INPUT_PULLUP);
#if ESTOP_BUTTON
  if (digitalRead(ESTOP_PIN) == LOW) { buttonHeld = true; engageEstop(SRC_BUTTON); Serial.println("E-stop button held at boot"); }
#endif

  // Servo (OLED display mount)

  // Ultrasonic sensors
  Sonar *list[3] = { &sonarFront, &sonarLeft, &sonarRight };
  for (int i = 0; i < 3; i++) {
    pinMode(list[i]->trig, OUTPUT);
    digitalWrite(list[i]->trig, LOW);
    pinMode(list[i]->echo, INPUT);                     // GPIO34/36/39: input only, divider pulls down
    attachInterruptArg(digitalPinToInterrupt(list[i]->echo), echoIsr, list[i], CHANGE);
  }

  // Battery ADC
#if BATT_ENABLED
  pinMode(BATT_PIN, INPUT);
  analogReadResolution(12);
#endif

  // OLED
#if OLED_ENABLED
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(400000);
  oledOk = oled.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR);
  if (oledOk) {
    oled.clearDisplay();
    oled.setTextColor(SSD1306_WHITE);
    oled.setTextSize(2); oled.setCursor(0, 0);  oled.print("URRT");
    oled.setTextSize(1); oled.setCursor(0, 24); oled.print("Wi-Fi...");
    oled.display();
  } else Serial.println("OLED not found (try OLED_ADDR 0x3D)");
#endif

  // Sensor task: higher priority than loop() so the pings keep exact timing, mostly asleep
  xTaskCreatePinnedToCore(sonarTask, "sonar", 4096, nullptr, 2, nullptr, 1);

  startWifi();
  startEspNow();
  startHttp();
  ws.begin();
  ws.onEvent(wsEvent);

  lastDriveMs = millis();
  statusDirty = true;
  Serial.println("Ready. Type help for serial commands.");
}

void loop() {
  estopButtonService();                                // safety first, every pass
  handheldService();
  serialService();
  server.handleClient();
  ws.loop();
  autonomyService();
  motorService();                                      // the only place that writes the motor pins
  battService();
  pushService();
  oledService();
  delay(1);                                            // let Wi-Fi / idle tasks run
}
