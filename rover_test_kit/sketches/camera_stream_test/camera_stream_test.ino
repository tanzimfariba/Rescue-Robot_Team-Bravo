// TEST 1: camera_stream_test
// MJPEG stream + FPS / JPEG size / heap / PSRAM readout (serial + web page).
// Serial commands (115200, Newline):  size <QQVGA|QVGA|CIF|VGA|SVGA|XGA|SXGA|UXGA>
//                                     q <4-63>   (lower = better quality, bigger file)
//                                     stats | help
#include <WiFi.h>
#include <WebServer.h>
#include <WebSocketsServer.h>
#include <test_config.h>
#include <rover_cam.h>

WebServer server(HTTP_PORT);
WebSocketsServer ws(WS_PORT);

uint32_t frames = 0, bytesAcc = 0, lastStatMs = 0;
int quality = 12;
String rx;

static const char PAGE[] PROGMEM = R"rawliteral(
<!doctype html><meta name=viewport content="width=device-width,initial-scale=1">
<title>camera_stream_test</title>
<body style="font-family:monospace;background:#111;color:#ddd;margin:8px">
<img src="/stream" style="width:100%;max-width:640px;display:block">
<pre id=st>connecting...</pre>
Size <select id=sz></select>
Quality (low = better) <input id=q type=range min=4 max=63 value=12> <span id=qv>12</span>
<script>
const $=i=>document.getElementById(i);
['QQVGA','QVGA','CIF','VGA','SVGA','XGA','SXGA','UXGA'].forEach(n=>$('sz').add(new Option(n,n)));
let w;
function send(t){if(w&&w.readyState==1)w.send(t)}
$('sz').onchange=e=>send('size '+e.target.value);
$('q').oninput=e=>{$('qv').textContent=e.target.value;send('q '+e.target.value)};
function conn(){
  w=new WebSocket('ws://'+location.hostname+':82/');
  w.onmessage=e=>{
    const d=JSON.parse(e.data);
    $('st').textContent='FPS    '+d.fps.toFixed(1)+'\nJPEG   '+d.jpeg+' B (avg)\nHeap   '+d.heap+' B free\nPSRAM  '+d.psram+' B free\nRSSI   '+d.rssi+' dBm\nSize   '+d.size+'   Q '+d.q;
    if(document.activeElement!==$('sz'))$('sz').value=d.size;
    if(document.activeElement!==$('q')){$('q').value=d.q;$('qv').textContent=d.q}
  };
  w.onclose=()=>setTimeout(conn,1000);
}
conn();
</script>
)rawliteral";

void printHelp() {
  Serial.println("commands: size <name> | q <4-63> | stats | help");
}

void handleCmd(String line) {
  line.trim();
  if (!line.length()) return;
  int sp = line.indexOf(' ');
  String c = sp < 0 ? line : line.substring(0, sp);
  String a = sp < 0 ? "" : line.substring(sp + 1);
  a.trim();
  c.toLowerCase();
  if (c == "size") {
    if (camSetSize(a.c_str())) Serial.printf("size -> %s\n", camSizeName());
    else Serial.println("unknown size (QQVGA QVGA CIF VGA SVGA XGA SXGA UXGA)");
  } else if (c == "q") {
    quality = constrain(a.toInt(), 4, 63);
    sensor_t* s = esp_camera_sensor_get();
    s->set_quality(s, quality);
    Serial.printf("quality -> %d\n", quality);
  } else if (c == "stats") {
    Serial.printf("size %s  q %d  heap %u  psram %u\n", camSizeName(), quality,
                  ESP.getFreeHeap(), ESP.getFreePsram());
  } else {
    printHelp();
  }
}

void onWs(uint8_t num, WStype_t type, uint8_t* payload, size_t len) {
  if (type != WStype_TEXT) return;
  String s;
  for (size_t i = 0; i < len; i++) s += (char)payload[i];
  handleCmd(s);
}

void noteFrame(size_t len) { frames++; bytesAcc += len; }

// Called from loop() and from inside the stream loop so nothing starves.
void service() {
  ws.loop();
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') { handleCmd(rx); rx = ""; }
    else rx += ch;
  }
  uint32_t now = millis();
  if (now - lastStatMs >= 1000) {
    float fps = frames * 1000.0f / (now - lastStatMs);
    uint32_t avg = frames ? bytesAcc / frames : 0;
    frames = 0; bytesAcc = 0; lastStatMs = now;
    char buf[200];
    snprintf(buf, sizeof buf,
             "{\"fps\":%.1f,\"jpeg\":%u,\"heap\":%u,\"psram\":%u,\"rssi\":%d,\"size\":\"%s\",\"q\":%d}",
             fps, (unsigned)avg, (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getFreePsram(),
             WiFi.RSSI(), camSizeName(), quality);
    ws.broadcastTXT(buf);
    Serial.printf("fps %.1f  jpeg %u B  heap %u  psram %u  %s q%d\n", fps, (unsigned)avg,
                  (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getFreePsram(), camSizeName(), quality);
  }
}

void handleStream() {
  WiFiClient c = server.client();
  c.setNoDelay(true);
  c.print("HTTP/1.1 200 OK\r\nContent-Type: multipart/x-mixed-replace; boundary=frame\r\n"
          "Cache-Control: no-cache\r\n\r\n");
  while (c.connected()) {
    camera_fb_t* fb = esp_camera_fb_get();
    if (!fb) { delay(10); continue; }
    c.printf("--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n", (unsigned)fb->len);
    bool ok = c.write(fb->buf, fb->len) == fb->len;
    c.print("\r\n");
    noteFrame(fb->len);
    esp_camera_fb_return(fb);
    service();
    if (!ok) break;
  }
}

void setup() {
  Serial.begin(115200);
  delay(1500);
  Serial.println("\n== camera_stream_test ==");
  Serial.printf("PSRAM size: %u bytes\n", (unsigned)ESP.getPsramSize());
  if (!psramFound()) Serial.println("WARNING: no PSRAM. Set Tools > PSRAM = OPI PSRAM.");

  // Buffers sized for UXGA so size can be raised live; start at QVGA like the main firmware.
  if (!camInit(FRAMESIZE_QVGA, FRAMESIZE_UXGA, quality)) { while (true) delay(1000); }
  if (!wifiConnect()) { while (true) delay(1000); }

  server.on("/", HTTP_GET, []() { server.send_P(200, "text/html", PAGE); });
  server.on("/stream", HTTP_GET, handleStream);
  server.begin();
  ws.begin();
  ws.onEvent(onWs);

  String ip = WiFi.localIP().toString();
  Serial.printf("Page:   http://%s/\nStream: http://%s/stream\n", ip.c_str(), ip.c_str());
  printHelp();
}

void loop() {
  server.handleClient();
  service();
  // No browser connected: still grab frames so FPS and size are measurable.
  camera_fb_t* fb = esp_camera_fb_get();
  if (fb) { noteFrame(fb->len); esp_camera_fb_return(fb); }
}
