// TEST 2: color_shape_test (ESP32-S3-CAM)
// Same pipeline as the main firmware: QVGA JPEG -> fmt2rgb888 -> 80x60 sample -> colour + shape.
// Results go to serial and to the dashboard over WebSocket (port 82). The bounding box, centroid
// and optional pixel mask are drawn by the dashboard, so the S3 does no extra drawing work.
//
// Serial commands (115200, Newline), also sent by the dashboard sliders:
//   sat <0-100>   val <0-255>   minpix <1-4800>
//   rect <0-1>    circ <0-1>    sqtol <0-0.5>
//   bgr 0|1       mask 0|1      hue <red|green|blue|yellow> <lo> <hi>
//   params | help
#include <WiFi.h>
#include <WebServer.h>
#include <WebSocketsServer.h>
#include "img_converters.h"
#include <test_config.h>
#include <rover_cam.h>
#include <rover_vision.h>

WebServer server(HTTP_PORT);
WebSocketsServer ws(WS_PORT);

ColorCfg col;
ShapeCfg shp;
int minPix = 60;
bool sendMask = false;

uint8_t* rgb = nullptr;               // 320x240x3 decode buffer, in PSRAM
VisionResult vr;
struct Last {
  int color = 0; const char* shape = "none"; int n = 0;
  float fill = 0, aspect = 0, cx = 0, cy = 0; int bx = 0, by = 0, bw = 0, bh = 0;
} L;
uint32_t frames = 0, lastFpsMs = 0, lastPrintMs = 0;
float fps = 0, decMs = 0, clsMs = 0;
String rx;

void printParams() {
  Serial.printf("sat %d  val %d  minpix %d  rect %.2f  circ %.2f  sqtol %.2f  bgr %d  mask %d\n",
                col.sat, col.val, minPix, shp.rectFill, shp.circFill, shp.sqTol, col.bgr, sendMask);
  for (int k = 1; k <= 4; k++) Serial.printf("  hue %-6s %d..%d\n", COLOR_NAMES[k], col.hueLo[k], col.hueHi[k]);
}

void sendParams(int num) {                        // num < 0 means broadcast to all clients
  char buf[220];
  snprintf(buf, sizeof buf,
           "{\"t\":\"params\",\"sat\":%d,\"val\":%d,\"minpix\":%d,\"rect\":%.2f,\"circ\":%.2f,"
           "\"sqtol\":%.2f,\"bgr\":%d,\"mask\":%d}",
           col.sat, col.val, minPix, shp.rectFill, shp.circFill, shp.sqTol, col.bgr, sendMask);
  if (num < 0) ws.broadcastTXT(buf); else ws.sendTXT((uint8_t)num, buf);
}

void sendResult() {
  char buf[420];
  snprintf(buf, sizeof buf,
           "{\"t\":\"cs\",\"colour\":\"%s\",\"shape\":\"%s\",\"pixels\":%d,\"fill\":%.2f,\"aspect\":%.2f,"
           "\"box\":[%d,%d,%d,%d],\"centroid\":[%.1f,%.1f],\"decMs\":%.1f,\"clsMs\":%.1f,\"fps\":%.1f,"
           "\"centre\":[%u,%u,%u],\"counts\":[%u,%u,%u,%u]}",
           COLOR_NAMES[L.color], L.shape, L.n, L.fill, L.aspect, L.bx, L.by, L.bw, L.bh, L.cx, L.cy,
           decMs, clsMs, fps, vr.centre[0], vr.centre[1], vr.centre[2],
           vr.blob[1].n, vr.blob[2].n, vr.blob[3].n, vr.blob[4].n);
  ws.broadcastTXT(buf);
}

void handleCmd(String line) {
  line.trim();
  if (!line.length()) return;
  int sp = line.indexOf(' ');
  String c = sp < 0 ? line : line.substring(0, sp);
  String a = sp < 0 ? "" : line.substring(sp + 1);
  a.trim();
  c.toLowerCase();
  bool ok = true;
  if (c == "sat") col.sat = constrain(a.toInt(), 0, 100);
  else if (c == "val") col.val = constrain(a.toInt(), 0, 255);
  else if (c == "minpix") minPix = constrain(a.toInt(), 1, 4800);
  else if (c == "rect") shp.rectFill = constrain(a.toFloat(), 0.0f, 1.0f);
  else if (c == "circ") shp.circFill = constrain(a.toFloat(), 0.0f, 1.0f);
  else if (c == "sqtol") shp.sqTol = constrain(a.toFloat(), 0.0f, 0.5f);
  else if (c == "bgr") col.bgr = a.toInt() != 0;
  else if (c == "mask") sendMask = a.toInt() != 0;
  else if (c == "hue") {
    char name[12]; int lo, hi;
    int k = 0;
    if (sscanf(a.c_str(), "%11s %d %d", name, &lo, &hi) == 3) {
      for (int i = 1; i <= 4; i++) if (!strcasecmp(name, COLOR_NAMES[i])) k = i;
      if (k) { col.hueLo[k] = constrain(lo, 0, 359); col.hueHi[k] = constrain(hi, 0, 359); }
    }
    ok = k != 0;
  } else if (c != "params") ok = false;
  if (!ok) { Serial.println("unknown or bad command. try: sat val minpix rect circ sqtol bgr mask hue params"); return; }
  printParams();
  sendParams(-1);
}

void onWs(uint8_t num, WStype_t type, uint8_t* p, size_t len) {
  if (type == WStype_CONNECTED) { sendParams(num); return; }
  if (type != WStype_TEXT) return;
  String s;
  for (size_t i = 0; i < len; i++) s += (char)p[i];
  handleCmd(s);
}

void processFrame(camera_fb_t* fb) {
  if (fb->width != 320 || fb->height != 240) {
    static bool warned = false;
    if (!warned) { Serial.println("vision needs QVGA 320x240 frames"); warned = true; }
    return;
  }
  uint32_t t0 = micros();
  if (!fmt2rgb888(fb->buf, fb->len, PIXFORMAT_JPEG, rgb)) { Serial.println("fmt2rgb888 failed"); return; }
  uint32_t t1 = micros();

  sampleFrame(rgb, col, vr);
  L = Last();
  L.color = dominantColor(vr, minPix);
  if (L.color) {
    const Blob& b = vr.blob[L.color];
    L.n = b.n;
    L.bx = b.minx; L.by = b.miny; L.bw = b.maxx - b.minx + 1; L.bh = b.maxy - b.miny + 1;
    L.fill = (float)b.n / (L.bw * L.bh);
    L.aspect = (float)L.bw / L.bh;
    L.cx = (float)b.sx / b.n; L.cy = (float)b.sy / b.n;
    L.shape = classifyShape(shp, L.fill, L.aspect);
  }
  uint32_t t2 = micros();
  decMs = (t1 - t0) / 1000.0f;
  clsMs = (t2 - t1) / 1000.0f;
  frames++;

  if (ws.connectedClients() > 0) {
    sendResult();
    if (sendMask) ws.broadcastBIN(vr.mask, sizeof vr.mask);
  }
}

void service() {
  ws.loop();
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') { handleCmd(rx); rx = ""; }
    else rx += ch;
  }
  uint32_t now = millis();
  if (now - lastFpsMs >= 1000) { fps = frames * 1000.0f / (now - lastFpsMs); frames = 0; lastFpsMs = now; }
  if (now - lastPrintMs >= 500) {
    lastPrintMs = now;
    Serial.printf("%-6s %-9s n=%-4d fill=%.2f asp=%.2f  dec %.1f ms  cls %.1f ms  fps %.1f\n",
                  COLOR_NAMES[L.color], L.shape, L.n, L.fill, L.aspect, decMs, clsMs, fps);
  }
}

void handleStream() {
  WiFiClient c = server.client();
  c.setNoDelay(true);
  c.print("HTTP/1.1 200 OK\r\nContent-Type: multipart/x-mixed-replace; boundary=frame\r\n"
          "Cache-Control: no-cache\r\nAccess-Control-Allow-Origin: *\r\n\r\n");
  while (c.connected()) {
    camera_fb_t* fb = esp_camera_fb_get();
    if (!fb) { delay(10); continue; }
    c.printf("--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n", (unsigned)fb->len);
    bool ok = c.write(fb->buf, fb->len) == fb->len;
    c.print("\r\n");
    processFrame(fb);                 // vision runs after the frame is sent, so the stream stays timely
    esp_camera_fb_return(fb);
    service();
    if (!ok) break;
  }
}

void setup() {
  Serial.begin(115200);
  delay(1500);
  Serial.println("\n== color_shape_test ==");
  if (!psramFound()) Serial.println("WARNING: no PSRAM. Set Tools > PSRAM = OPI PSRAM.");
  rgb = (uint8_t*)ps_malloc(320 * 240 * 3);
  if (!rgb) { Serial.println("RGB buffer alloc failed"); while (true) delay(1000); }
  if (!camInit(FRAMESIZE_QVGA, FRAMESIZE_QVGA, 12)) { while (true) delay(1000); }
  if (!wifiConnect()) { while (true) delay(1000); }

  server.on("/", HTTP_GET, []() { server.send(200, "text/plain", "color_shape_test: open vision_dashboard.html"); });
  server.on("/stream", HTTP_GET, handleStream);
  server.on("/api/camera/stream", HTTP_GET, handleStream);   // name the rulebook's interface contract uses
  server.begin();
  ws.begin();
  ws.onEvent(onWs);

  String ip = WiFi.localIP().toString();
  Serial.printf("Stream: http://%s/stream   WebSocket: ws://%s:%d/\n", ip.c_str(), ip.c_str(), WS_PORT);
  printParams();
}

void loop() {
  server.handleClient();
  service();
  // No stream client: still run vision so serial output and the dashboard results keep updating.
  camera_fb_t* fb = esp_camera_fb_get();
  if (fb) { processFrame(fb); esp_camera_fb_return(fb); }
}
