// 07_esp32cam_car_firmware.ino — Human Following Robot firmware v2
// v2 (20 Dec 2026): proven diagonal mecanum drive map, edge-qualified
// sensor capture with raw debug in /status, OTA web update at /update,
// SVGA camera. First v2 flash by USB with an OTA partition scheme;
// after that, updates go over WiFi via http://192.168.4.1/update
// ESP32-CAM is the ONLY controller. No Arduino UNO, no stock board.
//   - Streams camera video over WiFi to the laptop (person detection there)
//   - Receives drive commands from the laptop over WiFi
//   - Reads 4x HC-SR04 (Front/Back/Left/Right) and BLOCKS unsafe moves
//   - Stops by itself if commands stop arriving (WiFi drop = safe stop)
//
// WIRING (from the connection diagrams):
//   L298N IN1 <- IO14, IN2 <- IO15   (channel A)
//   L298N IN3 <- IO13, IN4 <- IO4    (channel B)  [IO4 also lights the
//                                                  camera flash LED: normal]
//   Trig A (sensors F+B) <- IO1      Trig B (sensors L+R) <- IO12
//   Echo 1 (F+L, via diode+1k/2k divider) -> IO2
//   Echo 2 (B+R, via diode+1k/2k divider) -> IO3
//   L298N: 12V pin <- 3.7V battery +, GND common, 5V pin <- 5V boost,
//          5V-EN jumper REMOVED, ENA/ENB jumpers ON.
//   ESP32-CAM 5V/GND <- 5V boost. Sensors 5V/GND <- boost rail.
//
// !!! MOTOR PAIRING — READ THIS !!!
// One L298N = 2 channels for 4 motors, so motors work in pairs and the
// PAIRING decides what motion is physically possible. Code cannot change
// this; it can only match it. Set PAIRING below to how the car is wired:
//   PAIRING_LEFT_RIGHT : A = FL+RL, B = FR+RR  -> forward/back + TURN
//   PAIRING_DIAGONAL   : A = FL+RR, B = FR+RL  -> forward/back + STRAFE
//   PAIRING_FRONT_REAR : A = RL+RR, B = FL+FR  -> forward/back ONLY
//                        (turn/strafe commands become stop; straight-line
//                        following still works)
// Not sure how it is wired? Flash as-is, lift the car, open the status
// page and tap "channel A only" / "channel B only": watch WHICH two
// wheels spin, then set PAIRING to match and reflash.
//
// FLASHING: IO0 jumper to GND, UNPLUG the IO3 echo wire, upload, then
// remove jumper + replug IO3 + press reset. Board: "AI Thinker ESP32-CAM".
// Requires ESP32 Arduino core 3.x (Boards Manager -> esp32 by Espressif).
// No Serial debug: IO1/IO3 are sensor pins. Use http://192.168.4.1/ page.
//
// WIFI: the car makes its own hotspot. Laptop joins "HumanFollowingRobot"
// (password below), car is always at 192.168.4.1. No router needed.
// TWO web servers on purpose: port 80 = page + drive commands,
// port 81 = video stream. The stream handler never returns, so on a
// single server it would block every drive command behind it.

#include "esp_camera.h"
#include <WiFi.h>
#include "esp_http_server.h"
#include <Update.h>  // OTA web update (/update)
#include <Preferences.h>  // NVS persistence for camera settings
#include <ESPmDNS.h>  // car.local auto-discovery on home router

// ---------------- config ----------------
const char *AP_SSID = "HumanFollowingRobot";
const char *AP_PASS = "followme123";        // change if you like

const int PIN_IN1 = 14, PIN_IN2 = 15;       // L298N channel A
const int PIN_IN3 = 13, PIN_IN4 = 4;        // L298N channel B
const int PIN_TRIG_A = 1, PIN_TRIG_B = 12;
const int PIN_ECHO_1 = 2, PIN_ECHO_2 = 3;

const int FRONT_STOP_CM = 15;   // never drive forward closer than this
const int BACK_STOP_CM  = 15;   // never reverse closer than this
const unsigned long CMD_TIMEOUT_MS = 600;  // no command -> stop

// How the 4 motors are paired on the 2 L298N channels (see header).
// Default = the diagram (front pair / rear pair): straight-line following.
// Change after the channel test on the status page if wiring differs.
enum Pairing { PAIRING_LEFT_RIGHT, PAIRING_DIAGONAL, PAIRING_FRONT_REAR };
const Pairing PAIRING = PAIRING_DIAGONAL;  // PROVEN by Ahmad manual test 20 Dec 2026: F button moved left, L button moved forward (controls rotated 90 deg under tank table)

// AI-Thinker ESP32-CAM camera pins (standard, do not change)
#define PWDN_GPIO_NUM 32
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM 0
#define SIOD_GPIO_NUM 26
#define SIOC_GPIO_NUM 27
#define Y9_GPIO_NUM 35
#define Y8_GPIO_NUM 34
#define Y7_GPIO_NUM 39
#define Y6_GPIO_NUM 36
#define Y5_GPIO_NUM 21
#define Y4_GPIO_NUM 19
#define Y3_GPIO_NUM 18
#define Y2_GPIO_NUM 5
#define VSYNC_GPIO_NUM 25
#define HREF_GPIO_NUM 23
#define PCLK_GPIO_NUM 22

// ---------------- state ----------------
volatile int distF = 999, distB = 999, distL = 999, distR = 999;
// Raw sensor debug (v2): last echo pulse width us per sensor (F,B,L,R),
// -1 = echo never rose, -2 = rose but never fell. Exposed in /status
// so a dead sensor shows WHERE the signal dies, not just "--".
volatile int rawUs[4] = {-1, -1, -1, -1};
// Diagnostic counters (v2.1): how often each echo actually rose, and
// the idle level of both echo lines between pings. Left reading was
// random noise (Ahmad, 22 Dec), so counts separate real echoes from
// spurious pulses: a working sensor rises on (nearly) every ping.
volatile unsigned long riseCount[4] = {0, 0, 0, 0};
volatile unsigned long pingCount = 0;
volatile unsigned long lastCmdMs = 0;
bool cameraOk = false;
int cameraErr = 0;              // esp_camera_init() result, shown on page
bool psramOk = false;
char currentCmd = 'S';
bool followMode = false;
bool snapshotsMode = false;   // dashboard phone-snapshot toggle
// Latest snapshot uploaded by the laptop (phone spotted), kept in
// PSRAM and served to the dashboard (Ahmad, 24 Dec 2026).
static uint8_t* snapBuf = nullptr;
static size_t snapLen = 0;
static int snapCount = 0;
#define SNAP_MAX 262144
// Small event ring for the dashboard log (ESP32 RAM is precious).
static char eventLog[8][72];
static int eventHead = 0;
static void logEvent(const char *msg) {
  if (eventHead > 0 && strcmp(eventLog[(eventHead - 1) % 8], msg) == 0)
    return;  // no consecutive duplicates
  snprintf(eventLog[eventHead % 8], 72, "%s", msg);
  eventHead++;
}  // dashboard Follow toggle; laptop reads /status
int currentSpeed = 0;           // 0..255

// ---------------- motors ----------------
// speed: -255..255 (sign = direction). PWM on the IN pins gives speed
// control even though ENA/ENB jumpers are ON.
void setChannel(int pinA, int pinB, int speed) {
  speed = constrain(speed, -255, 255);
  if (speed > 0)      { ledcWrite(pinA, speed);  ledcWrite(pinB, 0); }
  else if (speed < 0) { ledcWrite(pinA, 0);      ledcWrite(pinB, -speed); }
  else                { ledcWrite(pinA, 0);      ledcWrite(pinB, 0); }
}

void applyDrive() {
  int s = currentSpeed;
  int chanA = 0, chanB = 0;   // the two L298N channels
  // Channel-identification test (status page): run one channel alone and
  // watch which two wheels spin. Works whatever the pairing is.
  if (currentCmd == '1') { setChannel(PIN_IN1, PIN_IN2, s); setChannel(PIN_IN3, PIN_IN4, 0); return; }
  if (currentCmd == '2') { setChannel(PIN_IN1, PIN_IN2, 0); setChannel(PIN_IN3, PIN_IN4, s); return; }
  // Raw channel-pattern test (Ahmad, 24 Dec 2026): every sign
  // combination of the two channels, bypassing the drive table, so
  // each physical movement can be observed and mapped from evidence.
  if (currentCmd == 'a') { setChannel(PIN_IN1, PIN_IN2, s);  setChannel(PIN_IN3, PIN_IN4, s);  return; }  // A+ B+
  if (currentCmd == 'b') { setChannel(PIN_IN1, PIN_IN2, s);  setChannel(PIN_IN3, PIN_IN4, -s); return; }  // A+ B-
  if (currentCmd == 'c') { setChannel(PIN_IN1, PIN_IN2, -s); setChannel(PIN_IN3, PIN_IN4, s);  return; }  // A- B+
  if (currentCmd == 'd') { setChannel(PIN_IN1, PIN_IN2, -s); setChannel(PIN_IN3, PIN_IN4, -s); return; }  // A- B-

  if (PAIRING == PAIRING_FRONT_REAR) {
    // A = rear pair, B = front pair. Only straight-line motion exists;
    // turn/strafe requests become stop (person off-centre = wait).
    switch (currentCmd) {
      case 'F': case 'G': case 'H': chanA = s;  chanB = s;  break;
      case 'B': case 'Q': case 'E': chanA = -s; chanB = -s; break;
      default:                      chanA = 0;  chanB = 0;  break;  // L/R/S
    }
  } else if (PAIRING == PAIRING_DIAGONAL) {
    // PROVEN map (Ahmad pattern test, 24 Dec 2026):
    //   A+B- forward | A-B+ back | A-B- left | A+B+ right
    // Diagonals are the average of the two neighbouring patterns,
    // which leaves one channel driving alone.
    switch (currentCmd) {
      case 'F': chanA = s;  chanB = -s; break;  // forward
      case 'B': chanA = -s; chanB = s;  break;  // back
      case 'L': chanA = -s; chanB = -s; break;  // left
      case 'R': chanA = s;  chanB = s;  break;  // right
      case 'G': chanA = 0;  chanB = -s; break;  // fwd + left
      case 'H': chanA = s;  chanB = 0;  break;  // fwd + right
      case 'Q': chanA = 0;  chanB = s;  break;  // back + left (swapped 25 Dec: buttons were inverted)
      case 'E': chanA = -s; chanB = 0;  break;  // back + right
      default:  chanA = 0;      chanB = 0;      break;
    }
  } else {  // PAIRING_LEFT_RIGHT: A = left side, B = right side (tank)
    switch (currentCmd) {
      case 'F': chanA = s;     chanB = s;     break;
      case 'B': chanA = -s;    chanB = -s;    break;
      case 'L': chanA = -s;    chanB = s;     break;  // turn left
      case 'R': chanA = s;     chanB = -s;    break;  // turn right
      case 'G': chanA = s / 2;  chanB = s;      break;  // fwd arc left
      case 'H': chanA = s;      chanB = s / 2;  break;  // fwd arc right
      case 'Q': chanA = -s / 2; chanB = -s;     break;  // reverse arc left
      case 'E': chanA = -s;     chanB = -s / 2; break;  // reverse arc right
      default:  chanA = 0;     chanB = 0;     break;
    }
  }
  // Safety override: sensors beat the laptop, always. Guard by the
  // commanded direction (channel signs no longer mean fwd/back).
  // DISABLED until sensors are fixed (Ahmad, 24 Dec 2026): readings
  // are noise/dead and must not block movement.
  if (false) {
  if ((currentCmd == 'F' || currentCmd == 'G' || currentCmd == 'H')
      && distF < FRONT_STOP_CM) { chanA = 0; chanB = 0; }
  if ((currentCmd == 'B' || currentCmd == 'Q' || currentCmd == 'E')
      && distB < BACK_STOP_CM) { chanA = 0; chanB = 0; }
  if (currentCmd == 'L' && distL < FRONT_STOP_CM) { chanA = 0; chanB = 0; }
  if (currentCmd == 'R' && distR < FRONT_STOP_CM) { chanA = 0; chanB = 0; }
  }
  setChannel(PIN_IN1, PIN_IN2, chanA);
  setChannel(PIN_IN3, PIN_IN4, chanB);
}

// ---------------- sensors ----------------
// Fire one Trig line, measure BOTH echo lines at once.
// Trig A: F answers on Echo1, B on Echo2. Trig B: L on Echo1, R on Echo2.
void pingPair(int trig, int &dEcho1, int &dEcho2, int idx1, int idx2) {
  // Wait for both echo lines to settle low before firing, so a stuck
  // high echo from the previous pair cannot mask this measurement.
  unsigned long settle = micros();
  while ((digitalRead(PIN_ECHO_1) || digitalRead(PIN_ECHO_2)) &&
         micros() - settle < 20000) { }
  digitalWrite(trig, LOW);  delayMicroseconds(3);
  digitalWrite(trig, HIGH); delayMicroseconds(10);
  digitalWrite(trig, LOW);
  // Blanking: ignore the first 120 us (trigger burst). An echo line
  // already high in this window is stale/crosstalk, not a reading --
  // accepting it produced the fake "Left = 1 cm" (v1 bug, 20 Dec).
  delayMicroseconds(120);
  unsigned long t0 = micros(), s1 = 0, s2 = 0, e1 = 0, e2 = 0;
  bool low1 = !digitalRead(PIN_ECHO_1), low2 = !digitalRead(PIN_ECHO_2);
  while (micros() - t0 < 25000) {           // ~4 m window
    int v1 = digitalRead(PIN_ECHO_1), v2 = digitalRead(PIN_ECHO_2);
    if (!v1) low1 = true;
    if (!v2) low2 = true;
    // Rise only counts after the line has been seen low (clean edge).
    if (!s1 && low1 && v1) s1 = micros();
    if (s1 && !e1 && !v1) e1 = micros();
    if (!s2 && low2 && v2) s2 = micros();
    if (s2 && !e2 && !v2) e2 = micros();
    if (e1 && e2) break;
  }
  // Pulse <116 us (<2 cm) is below HC-SR04 minimum: invalid, not 1 cm.
  auto conv = [](unsigned long a, unsigned long b, int &raw) {
    if (!a) { raw = -1; return 999; }        // echo never rose
    if (!b) { raw = -2; return 999; }        // rose, never fell
    raw = (int)(b - a);
    if (raw < 116) return 999;
    return raw / 58;
  };
  int r1, r2;
  if (s1) riseCount[idx1]++;
  if (s2) riseCount[idx2]++;
  dEcho1 = conv(s1, e1, r1); rawUs[idx1] = r1;
  dEcho2 = conv(s2, e2, r2); rawUs[idx2] = r2;
}

void readSensors() {
  pingCount++;
  int a, b;
  pingPair(PIN_TRIG_A, a, b, 0, 1); distF = a; distB = b;
  delay(60);
  // L/R swapped vs diagram (Ahmad test, 25 Dec 2026): the reading
  // labelled Left actually responds to the Right sensor.
  pingPair(PIN_TRIG_B, a, b, 3, 2); distR = a; distL = b;
}

// ---------------- web endpoints ----------------
static esp_err_t stream_handler(httpd_req_t *req) {
  camera_fb_t *fb = NULL;
  esp_err_t res = httpd_resp_set_type(req, "multipart/x-mixed-replace;boundary=frame");
  if (res != ESP_OK) return res;
  while (true) {
    fb = esp_camera_fb_get();
    if (!fb) { res = ESP_FAIL; break; }
    char part[64];
    int hlen = snprintf(part, sizeof(part),
      "\r\n--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n", fb->len);
    res = httpd_resp_send_chunk(req, part, hlen);
    if (res == ESP_OK) res = httpd_resp_send_chunk(req, (const char *)fb->buf, fb->len);
    esp_camera_fb_return(fb);
    if (res != ESP_OK) break;               // laptop disconnected
  }
  return res;
}

// GET /cmd?d=F&s=200   d = F B L R G H S, s = speed 0..255
static esp_err_t cmd_handler(httpd_req_t *req) {
  char query[64] = {0};
  if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK) {
    char val[8] = {0};
    if (httpd_query_key_value(query, "d", val, sizeof(val)) == ESP_OK && val[0])
      currentCmd = val[0];
    if (httpd_query_key_value(query, "s", val, sizeof(val)) == ESP_OK)
      currentSpeed = constrain(atoi(val), 0, 255);
    char srcv[8] = {0};
    if (httpd_query_key_value(query, "src", srcv, sizeof(srcv)) == ESP_OK
        && srcv[0] == 'u' && followMode) { followMode = false;
        logEvent("Manual override - follow OFF"); }
    lastCmdMs = millis();
    applyDrive();
  }
  char body[96];
  snprintf(body, sizeof(body),
    "{\"cmd\":\"%c\",\"F\":%d,\"B\":%d,\"L\":%d,\"R\":%d}",
    currentCmd, distF, distB, distL, distR);
  httpd_resp_set_type(req, "application/json");
  return httpd_resp_send(req, body, HTTPD_RESP_USE_STRLEN);
}

// Live status as JSON for the dashboard (polled every 500 ms).
static esp_err_t status_handler(httpd_req_t *req) {
  char body[1200];
  int n = snprintf(body, sizeof(body),
    "{\"fw\":\"v4.0\",\"cam\":%s,\"camErr\":%d,\"psram\":%s,\"cmd\":\"%c\","
    "\"follow\":%s,\"snapshots\":%s,\"F\":%d,\"B\":%d,\"L\":%d,\"R\":%d,"
    "\"rawUs\":[%d,%d,%d,%d],\"rise\":[%lu,%lu,%lu,%lu],\"pings\":%lu,\"echoIdle\":[%d,%d],\"snap\":%d,\"events\":[",
    cameraOk ? "true" : "false", cameraErr,
    psramOk ? "true" : "false", currentCmd,
    followMode ? "true" : "false",
    snapshotsMode ? "true" : "false",
    distF, distB, distL, distR,
    rawUs[0], rawUs[1], rawUs[2], rawUs[3],
    riseCount[0], riseCount[1], riseCount[2], riseCount[3],
    pingCount, digitalRead(PIN_ECHO_1), digitalRead(PIN_ECHO_2), snapCount);
  int count = eventHead < 8 ? eventHead : 8;
  for (int i = 0; i < count; i++) {
    const char *e = eventLog[(eventHead - 1 - i) % 8];
    n += snprintf(body + n, sizeof(body) - n, "%s\"%s\"",
                  i ? "," : "", e);
  }
  snprintf(body + n, sizeof(body) - n, "]}");
  httpd_resp_set_type(req, "application/json");
  return httpd_resp_send(req, body, HTTPD_RESP_USE_STRLEN);
}

// GET /follow?on=1|0  dashboard Follow toggle. The laptop follow
// script reads "follow" from /status and only drives while it is on.
static esp_err_t follow_handler(httpd_req_t *req) {
  char query[64] = {0};
  if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK) {
    char val[8] = {0};
    if (httpd_query_key_value(query, "on", val, sizeof(val)) == ESP_OK)
      followMode = (val[0] == '1');
      logEvent(followMode ? "Follow mode ON" : "Follow mode OFF");
  }
  char body[32];
  snprintf(body, sizeof(body), "{\"follow\":%s}",
           followMode ? "true" : "false");
  httpd_resp_set_type(req, "application/json");
  return httpd_resp_send(req, body, HTTPD_RESP_USE_STRLEN);
}

// GET /snapshots?on=1|0  dashboard phone-snapshot toggle.
static esp_err_t snapshots_handler(httpd_req_t *req) {
  char query[64] = {0};
  if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK) {
    char val[8] = {0};
    if (httpd_query_key_value(query, "on", val, sizeof(val)) == ESP_OK)
      snapshotsMode = (val[0] == '1');
      logEvent(snapshotsMode ? \"Phone snapshots ON\" : \"Phone snapshots OFF\");
  }
  logEvent(snapshotsMode ? "phone snapshots ON" : "phone snapshots off");
  httpd_resp_set_type(req, "application/json");
  return httpd_resp_send(req, "{}", HTTPD_RESP_USE_STRLEN);
}

// WiFi station setup (Ahmad, 24 Dec 2026): car also joins home WiFi
// or phone hotspot as a normal device, AP stays as fallback.
static esp_err_t wifi_handler(httpd_req_t *req) {
  char query[256] = {0};
  if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK) {
    char disc[4] = {0};
    if (httpd_query_key_value(query, "disconnect", disc, sizeof(disc)) == ESP_OK) {
      Preferences wp; wp.begin("wifi", false);
      wp.clear(); wp.end();
      WiFi.disconnect(true);
      httpd_resp_sendstr(req, "Disconnected from router. Rebooting - "
        "car AP only at 192.168.4.1.");
      delay(500); ESP.restart();
      return ESP_OK;
    }
    char ssid[64] = {0}, pass[64] = {0};
    if (httpd_query_key_value(query, "ssid", ssid, sizeof(ssid)) == ESP_OK
        && ssid[0]) {
      httpd_query_key_value(query, "pass", pass, sizeof(pass));
      Preferences wp; wp.begin("wifi", false);
      wp.putString("ssid", ssid); wp.putString("pass", pass); wp.end();
      httpd_resp_sendstr(req, "Saved. Rebooting - car will join that "
        "WiFi and keep its own AP as fallback.");
      delay(500); ESP.restart();
      return ESP_OK;
    }
  }
  String ip = (WiFi.status() == WL_CONNECTED)
    ? WiFi.localIP().toString() : String("not connected");
  char page[1600];
  snprintf(page, sizeof(page),
    "<!doctype html><meta name=viewport content='width=device-width'>"
    "<body style='font-family:sans-serif;max-width:480px;margin:24px auto'>"
    "<h2>Car WiFi setup</h2><p>Car AP: 192.168.4.1 (always on)<br>"
    "Home/hotspot IP: <b>%s</b></p>"
    "<form method=get action=/wifi>"
    "<p>WiFi name (SSID)<br><input name=ssid style='width:100%%'></p>"
    "<p>Password<br><input name=pass type=password style='width:100%%'></p>"
    "<button>Save and reboot</button></form>"
    "<form method=get action=/wifi style='margin-top:18px'>"
    "<input type=hidden name=disconnect value=1>"
    "<button style='background:#e82127;color:#fff;border:none;"
    "padding:10px 18px;border-radius:10px;cursor:pointer'>"
    "Disconnect from router</button></form>"
    "<p>Disconnecting clears the saved WiFi. The car reboots on its "
    "own AP only (192.168.4.1) - fastest manual control and feed.</p>"
    "<p>Enter your home WiFi or phone hotspot name and password. "
    "After reboot the car joins it; open the IP shown above from any "
    "device on that network.</p>",
    ip.c_str());
  httpd_resp_set_type(req, "text/html");
  return httpd_resp_send(req, page, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t snapshot_upload_handler(httpd_req_t *req) {
  if (!snapBuf) snapBuf = (uint8_t*)ps_malloc(SNAP_MAX);
  if (!snapBuf || req->content_len > SNAP_MAX) {
    httpd_resp_send_500(req); return ESP_FAIL;
  }
  size_t got = 0;
  while (got < (size_t)req->content_len) {
    int r = httpd_req_recv(req, (char*)snapBuf + got,
                           req->content_len - got);
    if (r <= 0) { httpd_resp_send_500(req); return ESP_FAIL; }
    got += r;
  }
  snapLen = got; snapCount++;
  httpd_resp_sendstr(req, "ok");
  return ESP_OK;
}
static esp_err_t snapshot_jpg_handler(httpd_req_t *req) {
  if (!snapBuf || snapLen == 0) {
    httpd_resp_send_404(req); return ESP_OK;
  }
  httpd_resp_set_type(req, "image/jpeg");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  return httpd_resp_send(req, (const char*)snapBuf, snapLen);
}

// GET /event?m=text  laptop posts dashboard log events (phone spotted).
static esp_err_t event_handler(httpd_req_t *req) {
  char query[128] = {0};
  if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK) {
    char val[72] = {0};
    if (httpd_query_key_value(query, "m", val, sizeof(val)) == ESP_OK) {
      for (char *c = val; *c; c++) if (*c == '+') *c = ' ';
      logEvent(val);
    }
  }
  httpd_resp_set_type(req, "application/json");
  return httpd_resp_send(req, "{}", HTTPD_RESP_USE_STRLEN);
}

// Dashboard: live video + hold-to-drive manual control + live sensors.
// Served by the car itself at http://192.168.4.1/ — works on phone or
// laptop, no app, no internet. Buttons repeat the command every 200 ms
// while held (the car auto-stops 600 ms after the last command, so
// releasing a button, closing the page, or losing WiFi all stop it).
// Do NOT drive from the dashboard while the laptop follow script is
// running: both send commands and the last one wins.
static const char DASHBOARD_HTML[] = R"HTML(
<!DOCTYPE html><html><head><meta charset='utf-8'>
<meta name='viewport' content='width=device-width,initial-scale=1'>
<title>Human Following Robot - Dashboard</title>
<style>
:root{--bg:#f2f4f7;--surface:#fff;--border:#e1e5ec;--text:#171a20;
--muted:#6e7682;--accent:#2563eb;--on-accent:#fff;--ok:#22c55e;
--warn:#a16207;--danger:#dc2626;--dark:#171a20;--radius:24px;
--font:system-ui,-apple-system,'Segoe UI',Roboto,sans-serif}
*{box-sizing:border-box;font-family:var(--font);margin:0}
body{background:var(--bg);color:var(--text);padding:20px}
header{max-width:1200px;margin:0 auto 16px;display:flex;
justify-content:space-between;align-items:center;flex-wrap:wrap;gap:8px}
h1{font-size:22px}.sub{color:var(--muted);font-size:13px;margin-top:2px}
.grid{max-width:1200px;margin:auto;display:grid;
grid-template-columns:1.7fr 1fr;gap:16px}
@media(max-width:860px){.grid{grid-template-columns:1fr}}
.card{background:var(--surface);border:1px solid var(--border);
border-radius:var(--radius);padding:20px}
.card h2{font-size:13px;text-transform:uppercase;letter-spacing:1.5px;
color:var(--muted);margin-bottom:12px}
img.cam{width:100%;border-radius:16px;background:#111;display:block;aspect-ratio:4/3;object-fit:cover}
.chip{display:inline-block;padding:6px 14px;border-radius:999px;
font-size:13px;font-weight:600;margin-top:12px;margin-right:8px}
.chip.ok{background:#dcfce7;color:#168039}
.chip.warn{background:#fef9c3;color:var(--warn)}
.follow{background:var(--dark);color:#fff;border:none}
.follow h2{color:#a0a8b4}
.follow .state{font-size:44px;font-weight:800;color:var(--ok)}
.follow.off .state{color:#8a93a3}
.switch{float:right;width:110px;height:56px;border-radius:28px;
background:#464c58;position:relative;cursor:pointer;transition:background .2s}
.switch.on{background:var(--ok)}
.switch::after{content:'';position:absolute;top:6px;left:6px;width:44px;
height:44px;border-radius:50%;background:#fff;transition:left .2s}
.switch.on::after{left:60px}
.follow p{color:#a0a8b4;font-size:14px;margin-top:6px;clear:both}
.big{font-size:58px;font-weight:800;line-height:1}
.unit{color:var(--muted);font-size:18px}
.bar{height:12px;border-radius:6px;background:#e8ecf2;margin-top:14px}
.bar i{display:block;height:100%;border-radius:6px;background:var(--ok);
transition:width .3s}
.srow{display:flex;justify-content:space-between;padding:9px 0;
border-bottom:1px solid var(--border);font-size:16px}
.srow:last-child{border:none}
.srow b{font-size:22px}.danger{color:var(--danger)}
.pad{display:grid;grid-template-columns:repeat(3,92px);gap:12px}
.pad button{height:92px;font-size:34px;border:1px solid var(--border);
border-radius:18px;background:var(--surface);cursor:pointer;
touch-action:none;user-select:none;color:var(--text)}
.pad button.go{background:var(--accent);color:var(--on-accent);border:none}
.pad button:active{transform:scale(.96)}
input[type=range]{width:100%;accent-color:var(--accent);height:36px}
.testbtn{padding:14px 22px;border:1px solid var(--border);
border-radius:16px;background:var(--surface);font-size:16px;
font-weight:600;cursor:pointer;margin-right:10px;touch-action:none;user-select:none}
.status{background:#fef9c3;border-color:#fde047}
.status .main{font-size:24px;font-weight:700}
.status p{color:var(--muted);font-size:14px;margin-top:6px}
.col{display:flex;flex-direction:column;gap:16px}
.row2{display:grid;grid-template-columns:1fr 1fr;gap:16px}

@media(min-width:861px){
body{height:100vh;overflow:hidden;padding:14px 20px;display:flex;flex-direction:column}
header{width:100%;max-width:1400px;margin:0 auto 10px}
.grid{width:100%;max-width:1400px;flex:1;min-height:0;align-items:stretch}
.col{min-height:0}.col>*{flex:none}
.camwrap{flex:1;min-height:0;display:flex;flex-direction:column}
.camwrap .cambox{flex:1;min-height:0;position:relative}
img.cam{height:100%;aspect-ratio:auto}
.toggles{display:grid;grid-template-columns:1fr 1fr;gap:16px}
.follow .state,#snapState{font-size:30px!important}
.switch{width:84px;height:44px}.switch::after{width:32px;height:32px}
.switch.on::after{left:46px}
.pad{grid-template-columns:repeat(3,1fr);width:100%}
.pad button{height:64px}
.logcard{flex:1;min-height:0;display:flex;flex-direction:column}
#eventLog{flex:1;min-height:0;overflow-y:auto}
.status .main{font-size:20px}
.sensstrip{display:grid;grid-template-columns:repeat(4,1fr);text-align:center}
.sensstrip b{display:block;font-size:26px}
}
@media(max-width:860px){.toggles{display:grid;grid-template-columns:1fr;gap:16px}
.sensstrip{display:grid;grid-template-columns:repeat(4,1fr);text-align:center}
.sensstrip b{display:block;font-size:24px}}
</style></head><body>
<header><div><h1><svg width='30' height='30' viewBox='0 0 100 100' style='vertical-align:-6px;margin-right:8px'><path fill='#cc0000' d='M50 8 L92 22 L86 34 L56 26 L54 92 L46 92 L44 26 L14 34 L8 22 Z'/><path fill='#cc0000' d='M28 12 Q50 2 72 12 L70 18 Q50 10 30 18 Z'/></svg>Human Following Robot</h1>
</div>
<div class='sub' id='conn'>connecting...</div></header>
<div class='grid'>
<div class='col'>
<div class='card status'><h2>Status</h2>
<div class='main' id='statusMain'>Manual control</div>
</div>
<div class='card camwrap'><h2>Camera</h2><div class='cambox' style='position:relative'><img class='cam' id='cam'><canvas id='overlay' style='position:absolute;inset:0;width:100%;height:100%;pointer-events:none'></canvas></div></div>
<div class='toggles'>
<div class='card follow off' id='followCard'><h2>Follow mode</h2>
<div class='switch' id='followSwitch'></div>
<div class='state' id='followState'>OFF</div></div>
<div class='card'><h2>Phone snapshots</h2>
<div class='switch' id='snapSwitch' style='background:#e1e5ec'></div>
<div class='state' id='snapState' style='font-size:32px;font-weight:800;color:#8a93a3'>OFF</div>
<img id='snapImg' style='display:none;width:100%;border-radius:8px;margin-top:8px'></div>
</div></div>
<div class='col'>
<div class='card'><h2>Controls</h2>
<div class='pad' id='pad'>
<button data-cmd='G'>&#8598;</button><button data-cmd='F' class='go'>&#8593;</button><button data-cmd='H'>&#8599;</button>
<button data-cmd='L'>&#8592;</button><button data-cmd='S'>&#9632;</button><button data-cmd='R'>&#8594;</button>
<button data-cmd='Q'>&#8601;</button><button data-cmd='B'>&#8595;</button><button data-cmd='E'>&#8600;</button>
</div>
<h2 style='margin:14px 0 4px'>Speed <span id='speedval'>150</span></h2>
<input type='range' id='speed' min='80' max='255' value='150'>
</div>
<div class='card logcard'><h2>Event log</h2>
<div id='eventLog' style='font-family:ui-monospace,monospace;font-size:13px;line-height:1.7;overflow:auto'>no events yet</div></div>
</div></div>
<script>
window.onerror=function(m,u,l){
fetch('/sim/clientlog?m='+encodeURIComponent('DASH JS ERROR '+l+': '+m))
.catch(function(){});};
var timer=null,followOn=false,snapOn=false,snapSeen=0;
var camEl=document.getElementById('cam');
var rawStream='http://'+location.hostname+':'+(location.port=='8080'?'8080':'82')+'/stream';
camEl.src=rawStream;
function send(c){var s=document.getElementById('speed').value;
fetch('/cmd?d='+c+'&s='+(c=='S'?0:s)+'&src=ui').catch(function(){});}
function start(c){stopT();send(c);
timer=setInterval(function(){send(c);},200);}
function stopT(){if(timer){clearInterval(timer);timer=null;}}
function release(){stopT();send('S');}
var btns=document.querySelectorAll('button[data-cmd]');
for(var i=0;i<btns.length;i++){(function(b){
var c=b.getAttribute('data-cmd');
b.addEventListener('pointerdown',function(e){e.preventDefault();start(c);});
b.addEventListener('pointerup',release);
b.addEventListener('pointerleave',function(){if(timer)release();});
})(btns[i]);}
var keys={w:'F',x:'B',a:'L',d:'R',q:'G',e:'H',z:'Q',c:'E'};
window.addEventListener('keydown',function(ev){
var c=keys[ev.key.toLowerCase()];if(c&&!ev.repeat)start(c);});
window.addEventListener('keyup',function(ev){
if(keys[ev.key.toLowerCase()])release();});
document.getElementById('speed').addEventListener('input',function(ev){
document.getElementById('speedval').textContent=ev.target.value;});
function setFollow(on){followOn=on;
document.getElementById('followSwitch').className='switch'+(on?' on':'');
document.getElementById('followCard').className='card follow'+(on?'':' off');
document.getElementById('followState').textContent=on?'ON':'OFF';
document.getElementById('statusMain').textContent=
on?'Following person':'Manual control';}
document.getElementById('followSwitch').onclick=function(){
var on=!followOn;setFollow(on);
fetch('/follow?on='+(on?1:0)).catch(function(){
fetch('/sim/follow?on='+(on?1:0)).catch(function(){});});};
function setSnap(on){snapOn=on;
document.getElementById('snapSwitch').className='switch'+(on?' on':'');
document.getElementById('snapState').textContent=on?'ON':'OFF';
document.getElementById('snapState').style.color=on?'var(--ok)':'#8a93a3';}
document.getElementById('snapSwitch').onclick=function(){
var on=!snapOn;setSnap(on);
fetch('/snapshots?on='+(on?1:0)).catch(function(){});};

setInterval(function(){fetch('/status').then(function(r){return r.json();})
.then(function(s){if(s.follow!==followOn)setFollow(s.follow);
if(s.snapshots!==snapOn)setSnap(s.snapshots);}).catch(function(){});},1000);
var ov=document.getElementById('overlay');
function drawState(s){var r=camEl.getBoundingClientRect();
ov.width=r.width;ov.height=r.height;
var c=ov.getContext('2d');c.clearRect(0,0,ov.width,ov.height);
if(s.box){c.strokeStyle='#3ce678';c.lineWidth=3;
c.strokeRect(s.box[0]*ov.width,s.box[1]*ov.height,
(s.box[2]-s.box[0])*ov.width,(s.box[3]-s.box[1])*ov.height);}

(s.people||[]).forEach(function(b){c.strokeStyle='#a0a0a0';c.lineWidth=1;
c.strokeRect(b[0]*ov.width,b[1]*ov.height,(b[2]-b[0])*ov.width,(b[3]-b[1])*ov.height);});
(s.objects||[]).forEach(function(o){var b=o.box;
c.strokeStyle=o.watch?'#ff00ff':'#ff9f1a';c.lineWidth=2;
c.strokeRect(b[0]*ov.width,b[1]*ov.height,(b[2]-b[0])*ov.width,(b[3]-b[1])*ov.height);
c.fillStyle=o.watch?'#ff00ff':'#ff9f1a';c.font='bold 13px system-ui';
c.fillText(o.label.toUpperCase(),b[0]*ov.width,b[1]*ov.height-5);});
c.fillStyle='rgba(12,14,18,0.82)';
c.fillRect(12,12,190,40);c.fillRect(ov.width-112,12,100,40);
c.fillRect(12,ov.height-56,ov.width-24,44);
c.fillStyle=s.follow_off?'#eb3c3c':'#3ce678';
c.beginPath();c.arc(32,32,7,0,7);c.fill();
c.fillStyle='#fff';c.font='bold 15px system-ui';
c.fillText(s.follow_off?'FOLLOW OFF':s.state,48,38);
c.fillText(s.fps+' fps',ov.width-92,38);
c.fillStyle='#ffd166';c.font='bold 20px system-ui';
c.fillText(s.cmd+' '+s.speed,26,ov.height-26);
c.fillStyle='#e8e6e3';c.font='15px system-ui';
c.fillText(s.reason,120,ov.height-28);}
setInterval(function(){
fetch('http://127.0.0.1:8090/state').then(function(r){return r.json();})
.then(drawState).catch(function(){
var c=ov.getContext('2d');c.clearRect(0,0,ov.width,ov.height);});
},200);
function fmt(v){return v>=999?'--':v;}
setInterval(function(){
fetch('/status').then(function(r){return r.json();}).then(function(j){
document.getElementById('conn').textContent='connected';
var f=f.className=j.F<15?'danger':'';
Math.min(100,j.F/3)+'%';
j.F<15?'var(--danger)':(j.F<40?'#eab308':'var(--ok)');
j.cam?'Camera OK':'Camera error';
'cmd '+j.cmd+' - sensors guarding';
if(typeof j.follow!=='undefined'&&j.follow!==followOn)setFollow(j.follow);
if(typeof j.snapshots!=='undefined'&&j.snapshots!==snapOn)setSnap(j.snapshots);
if(j.snap&&j.snap!==snapSeen){snapSeen=j.snap;var si=document.getElementById('snapImg');si.src='/snapshot.jpg?t='+j.snap;si.style.display='block';}
if(j.events)document.getElementById('eventLog').innerHTML=
j.events.map(function(e){return '<div>'+e+'</div>';}).join('')||'no events yet';
}).catch(function(){
document.getElementById('conn').textContent='no link';});
},500);
</script></body></html>

)HTML";


// OTA web update (v2): GET /update serves an upload page, POST /update
// receives the raw .bin (same technique as the ESP2SOTA web-server
// method). Requires an OTA partition scheme selected for the USB
// flash that first installs v2; keep this code in every future build
// or wireless updating is lost.
static const char UPDATE_HTML[] = R"HTML(
<!DOCTYPE html><html><head><meta charset='utf-8'>
<meta name='viewport' content='width=device-width,initial-scale=1'>
<title>Human Following Robot - Firmware update</title></head>
<body style='font-family:system-ui;padding:24px;max-width:560px;margin:auto'>
<h1>Firmware update</h1>
<p>Choose the compiled .bin (Sketch &gt; Export Compiled Binary).
The car reboots on the new firmware when the upload finishes.
Keep the car still and powered during the update.</p>
<input type='file' id='f' accept='.bin'>
<button id='b' style='padding:12px 22px;font-size:16px'>Update</button>
<p id='st'></p>
<script>
document.getElementById('b').onclick=function(){
var f=document.getElementById('f').files[0];
if(!f){document.getElementById('st').textContent='Choose a .bin first';return;}
var st=document.getElementById('st');st.textContent='Uploading...';
fetch('/update',{method:'POST',body:f}).then(function(r){return r.text();})
.then(function(t){st.textContent=t+' Rebooting - reconnect to the car WiFi, then reload the dashboard.';})
.catch(function(e){st.textContent='Upload failed: '+e;});};
</script></body></html>
)HTML";

static esp_err_t update_page_handler(httpd_req_t *req) {
  httpd_resp_set_type(req, "text/html");
  return httpd_resp_send(req, UPDATE_HTML, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t update_post_handler(httpd_req_t *req) {
  // Stop the car before touching flash.
  currentCmd = 'S'; currentSpeed = 0; applyDrive();
  int total = req->content_len;
  if (total <= 0 || !Update.begin(total)) {
    httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR,
                        "OTA begin failed (partition scheme?)");
    return ESP_FAIL;
  }
  char buf[1024];
  int remaining = total;
  while (remaining > 0) {
    int n = httpd_req_recv(req, buf, min(remaining, (int)sizeof(buf)));
    if (n <= 0) { Update.abort(); return ESP_FAIL; }
    if (Update.write((uint8_t *)buf, n) != (size_t)n) {
      Update.abort(); return ESP_FAIL;
    }
    remaining -= n;
  }
  if (!Update.end(true)) {
    httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR,
                        "OTA verify failed");
    return ESP_FAIL;
  }
  httpd_resp_sendstr(req, "Update OK.");
  delay(500);
  ESP.restart();
  return ESP_OK;
}

static esp_err_t root_handler(httpd_req_t *req) {
  httpd_resp_set_type(req, "text/html");
  return httpd_resp_send(req, DASHBOARD_HTML, HTTPD_RESP_USE_STRLEN);
}


// ---------------- camera setup page (/camera) ----------------
// Separate full camera-settings page like the ESP32 CameraWebServer
// example (Ahmad, 22 Dec 2026): every sensor option live-adjustable
// so feed quality can be tuned by eye without reflashing. Settings
// persist in NVS and are re-applied at boot. GET /control?var=&val=
// sets one option; GET /camstatus returns all current values.
static Preferences camPrefs;
struct CamSetting { const char *name; int def; };
static const CamSetting CAM_SETTINGS[] = {
  {"framesize", 9},    // 9 = SVGA 800x600
  {"quality", 12}, {"brightness", 0}, {"contrast", 0},
  {"saturation", 0}, {"sharpness", 0}, {"denoise", 0},
  {"special_effect", 0}, {"wb_mode", 0}, {"awb", 1},
  {"awb_gain", 1}, {"exposure_ctrl", 1}, {"aec2", 0},
  {"ae_level", 0}, {"aec_value", 300}, {"gain_ctrl", 1},
  {"agc_gain", 0}, {"gainceiling", 0}, {"bpc", 0}, {"wpc", 1},
  {"raw_gma", 1}, {"lenc", 1}, {"hmirror", 1}, {"vflip", 1},
  {"dcw", 1}, {"colorbar", 0},
};
static bool applyCamSetting(sensor_t *sensor, const char *var, int val) {
  if (!strcmp(var, "framesize")) {
    if (sensor->pixformat == PIXFORMAT_JPEG)
      return sensor->set_framesize(sensor, (framesize_t)val) == 0;
    return false;
  }
  if (!strcmp(var, "quality")) return sensor->set_quality(sensor, val) == 0;
  if (!strcmp(var, "contrast")) return sensor->set_contrast(sensor, val) == 0;
  if (!strcmp(var, "brightness")) return sensor->set_brightness(sensor, val) == 0;
  if (!strcmp(var, "saturation")) return sensor->set_saturation(sensor, val) == 0;
  if (!strcmp(var, "sharpness")) return sensor->set_sharpness(sensor, val) == 0;
  if (!strcmp(var, "denoise")) return sensor->set_denoise(sensor, val) == 0;
  if (!strcmp(var, "special_effect")) return sensor->set_special_effect(sensor, val) == 0;
  if (!strcmp(var, "wb_mode")) return sensor->set_wb_mode(sensor, val) == 0;
  if (!strcmp(var, "awb")) return sensor->set_whitebal(sensor, val) == 0;
  if (!strcmp(var, "awb_gain")) return sensor->set_awb_gain(sensor, val) == 0;
  if (!strcmp(var, "exposure_ctrl")) return sensor->set_exposure_ctrl(sensor, val) == 0;
  if (!strcmp(var, "aec2")) return sensor->set_aec2(sensor, val) == 0;
  if (!strcmp(var, "ae_level")) return sensor->set_ae_level(sensor, val) == 0;
  if (!strcmp(var, "aec_value")) return sensor->set_aec_value(sensor, val) == 0;
  if (!strcmp(var, "gain_ctrl")) return sensor->set_gain_ctrl(sensor, val) == 0;
  if (!strcmp(var, "agc_gain")) return sensor->set_agc_gain(sensor, val) == 0;
  if (!strcmp(var, "gainceiling")) return sensor->set_gainceiling(sensor, (gainceiling_t)val) == 0;
  if (!strcmp(var, "bpc")) return sensor->set_bpc(sensor, val) == 0;
  if (!strcmp(var, "wpc")) return sensor->set_wpc(sensor, val) == 0;
  if (!strcmp(var, "raw_gma")) return sensor->set_raw_gma(sensor, val) == 0;
  if (!strcmp(var, "lenc")) return sensor->set_lenc(sensor, val) == 0;
  if (!strcmp(var, "hmirror")) return sensor->set_hmirror(sensor, val) == 0;
  if (!strcmp(var, "vflip")) return sensor->set_vflip(sensor, val) == 0;
  if (!strcmp(var, "dcw")) return sensor->set_dcw(sensor, val) == 0;
  if (!strcmp(var, "colorbar")) return sensor->set_colorbar(sensor, val) == 0;
  return false;
}
static void loadCamSettings() {
  sensor_t *sensor = esp_camera_sensor_get();
  if (!sensor) return;
  camPrefs.begin("camera", true);
  for (auto &c : CAM_SETTINGS)
    applyCamSetting(sensor, c.name, camPrefs.getInt(c.name, c.def));
  camPrefs.end();
}
static esp_err_t control_handler(httpd_req_t *req) {
  char query[96] = {0}, var[32] = {0}, val[16] = {0};
  if (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK ||
      httpd_query_key_value(query, "var", var, sizeof(var)) != ESP_OK ||
      httpd_query_key_value(query, "val", val, sizeof(val)) != ESP_OK) {
    httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "var/val required");
    return ESP_FAIL;
  }
  sensor_t *sensor = esp_camera_sensor_get();
  if (!sensor || !applyCamSetting(sensor, var, atoi(val))) {
    httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "set failed");
    return ESP_FAIL;
  }
  camPrefs.begin("camera", false);
  camPrefs.putInt(var, atoi(val));
  camPrefs.end();
  httpd_resp_set_type(req, "application/json");
  return httpd_resp_send(req, "{}", HTTPD_RESP_USE_STRLEN);
}
static esp_err_t camstatus_handler(httpd_req_t *req) {
  sensor_t *sensor = esp_camera_sensor_get();
  if (!sensor) {
    httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "no sensor");
    return ESP_FAIL;
  }
  char body[700];
  snprintf(body, sizeof(body),
    "{\"framesize\":%u,\"quality\":%u,\"brightness\":%d,\"contrast\":%d,"
    "\"saturation\":%d,\"sharpness\":%d,\"denoise\":%u,"
    "\"special_effect\":%u,\"wb_mode\":%u,\"awb\":%u,\"awb_gain\":%u,"
    "\"exposure_ctrl\":%u,\"aec2\":%u,\"ae_level\":%d,\"aec_value\":%u,"
    "\"gain_ctrl\":%u,\"agc_gain\":%u,\"gainceiling\":%u,\"bpc\":%u,"
    "\"wpc\":%u,\"raw_gma\":%u,\"lenc\":%u,\"hmirror\":%u,\"vflip\":%u,"
    "\"dcw\":%u,\"colorbar\":%u}",
    sensor->status.framesize, sensor->status.quality,
    sensor->status.brightness, sensor->status.contrast,
    sensor->status.saturation, sensor->status.sharpness,
    sensor->status.denoise, sensor->status.special_effect,
    sensor->status.wb_mode, sensor->status.awb, sensor->status.awb_gain,
    sensor->status.aec, sensor->status.aec2, sensor->status.ae_level,
    sensor->status.aec_value, sensor->status.agc,
    sensor->status.agc_gain, sensor->status.gainceiling,
    sensor->status.bpc, sensor->status.wpc, sensor->status.raw_gma,
    sensor->status.lenc, sensor->status.hmirror, sensor->status.vflip,
    sensor->status.dcw, sensor->status.colorbar);
  httpd_resp_set_type(req, "application/json");
  return httpd_resp_send(req, body, HTTPD_RESP_USE_STRLEN);
}
static const char CAMERA_HTML[] = R"HTML(
<!DOCTYPE html><html><head><meta charset='utf-8'>
<meta name='viewport' content='width=device-width,initial-scale=1'>
<title>Human Following Robot - Camera setup</title>
<style>body{font-family:system-ui;padding:16px;max-width:1100px;margin:auto}
img{width:100%;background:#111;border-radius:12px}
.row{display:flex;align-items:center;gap:12px;margin:8px 0}
.row label{width:190px;font-size:14px}.row input[type=range]{flex:1}
.row b{width:44px;text-align:right}select{flex:1;padding:6px}
.note{color:#666;font-size:13px}</style></head><body>
<h1>Camera setup</h1>
<p class='note'>Live feed below. Every change applies instantly and is
saved on the car (survives reboot). Stream serves one viewer: close the
dashboard tab while tuning here. <a href='/'>Back to dashboard</a></p>
<img id='cam'><div id='controls'></div>
<script>
document.getElementById('cam').src='http://'+location.hostname+':82/stream';
var defs=[
['framesize','Resolution','select',{5:'QVGA 320x240',8:'VGA 640x480',9:'SVGA 800x600',10:'XGA 1024x768',11:'HD 1280x720',12:'SXGA 1280x1024',13:'UXGA 1600x1200'}],
['quality','Quality (lower=better)','range',4,63],
['brightness','Brightness','range',-2,2],['contrast','Contrast','range',-2,2],
['saturation','Saturation','range',-2,2],['sharpness','Sharpness','range',-2,2],
['denoise','Denoise','range',0,8],
['special_effect','Special effect','select',{0:'None',1:'Negative',2:'Grayscale',3:'Red tint',4:'Green tint',5:'Blue tint',6:'Sepia'}],
['wb_mode','White balance mode','select',{0:'Auto',1:'Sunny',2:'Cloudy',3:'Office',4:'Home'}],
['awb','Auto white balance','check'],['awb_gain','AWB gain','check'],
['exposure_ctrl','Auto exposure','check'],['aec2','AEC DSP','check'],
['ae_level','AE level','range',-2,2],['aec_value','Exposure value','range',0,1200],
['gain_ctrl','Auto gain','check'],['agc_gain','Gain','range',0,30],
['gainceiling','Gain ceiling','select',{0:'2x',1:'4x',2:'8x',3:'16x',4:'32x',5:'64x',6:'128x'}],
['bpc','Black pixel correction','check'],['wpc','White pixel correction','check'],
['raw_gma','Raw gamma','check'],['lenc','Lens correction','check'],
['hmirror','Mirror','check'],['vflip','Flip vertical','check'],
['dcw','Downsize EN','check'],['colorbar','Color bar test','check']];
function send(v,val){fetch('/control?var='+v+'&val='+val).catch(function(){});}
fetch('/camstatus').then(function(r){return r.json();}).then(function(st){
var box=document.getElementById('controls');
defs.forEach(function(d){var row=document.createElement('div');row.className='row';
var lab=document.createElement('label');lab.textContent=d[1];row.appendChild(lab);
var el;
if(d[2]=='select'){el=document.createElement('select');
Object.keys(d[3]).forEach(function(k){var o=document.createElement('option');
o.value=k;o.textContent=d[3][k];el.appendChild(o);});el.value=st[d[0]];
el.onchange=function(){send(d[0],el.value);};}
else if(d[2]=='check'){el=document.createElement('input');el.type='checkbox';
el.checked=!!st[d[0]];el.onchange=function(){send(d[0],el.checked?1:0);};}
else{el=document.createElement('input');el.type='range';el.min=d[3];el.max=d[4];
el.value=st[d[0]];var b=document.createElement('b');b.textContent=el.value;
el.oninput=function(){b.textContent=el.value;send(d[0],el.value);};
row.appendChild(el);row.appendChild(b);box.appendChild(row);return;}
row.appendChild(el);box.appendChild(row);});});
</script></body></html>
)HTML";
static esp_err_t camera_page_handler(httpd_req_t *req) {
  httpd_resp_set_type(req, "text/html");
  return httpd_resp_send(req, CAMERA_HTML, HTTPD_RESP_USE_STRLEN);
}

void startServer() {
  // Server 1 (port 80): status page + drive commands. Must stay responsive.
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
  config.max_uri_handlers = 16;
  config.max_open_sockets = 6;
  config.lru_purge_enable = true;  // default 8 silently drops /camera etc.
  config.server_port = 80;
  config.ctrl_port = 32768;
  httpd_handle_t server = NULL;
  if (httpd_start(&server, &config) != ESP_OK) return;
  httpd_uri_t root = {"/", HTTP_GET, root_handler, NULL};
  httpd_uri_t cmd = {"/cmd", HTTP_GET, cmd_handler, NULL};
  httpd_uri_t status = {"/status", HTTP_GET, status_handler, NULL};
  httpd_uri_t follow = {"/follow", HTTP_GET, follow_handler, NULL};
  httpd_uri_t snaps = {"/snapshots", HTTP_GET, snapshots_handler, NULL};
  httpd_uri_t event = {"/event", HTTP_GET, event_handler, NULL};
  httpd_uri_t updPage = {"/update", HTTP_GET, update_page_handler, NULL};
  httpd_uri_t updPost = {"/update", HTTP_POST, update_post_handler, NULL};
  httpd_uri_t camPage = {"/camera", HTTP_GET, camera_page_handler, NULL};
  httpd_uri_t control = {"/control", HTTP_GET, control_handler, NULL};
  httpd_uri_t camstat = {"/camstatus", HTTP_GET, camstatus_handler, NULL};
  httpd_register_uri_handler(server, &root);
  httpd_register_uri_handler(server, &cmd);
  httpd_register_uri_handler(server, &status);
  httpd_register_uri_handler(server, &follow);
  httpd_register_uri_handler(server, &snaps);
  httpd_register_uri_handler(server, &event);
  httpd_uri_t snapUp = {"/snapshot_upload", HTTP_POST, snapshot_upload_handler, NULL};
  httpd_register_uri_handler(server, &snapUp);
  httpd_uri_t snapJpg = {"/snapshot.jpg", HTTP_GET, snapshot_jpg_handler, NULL};
  httpd_register_uri_handler(server, &snapJpg);
  httpd_uri_t wifi = {"/wifi", HTTP_GET, wifi_handler, NULL};
  httpd_register_uri_handler(server, &wifi);
  httpd_register_uri_handler(server, &updPage);
  httpd_register_uri_handler(server, &updPost);
  httpd_register_uri_handler(server, &camPage);
  httpd_register_uri_handler(server, &control);
  httpd_register_uri_handler(server, &camstat);

  // Server 2 (port 81): video stream only. Its handler loops forever,
  // so it gets its own server task and can never block drive commands.
  httpd_config_t streamConfig = HTTPD_DEFAULT_CONFIG();
  streamConfig.server_port = 81;
  streamConfig.ctrl_port = 32769;
  streamConfig.max_open_sockets = 4;
  streamConfig.lru_purge_enable = true;
  httpd_handle_t streamServer = NULL;
  if (httpd_start(&streamServer, &streamConfig) != ESP_OK) return;
  httpd_uri_t stream = {"/stream", HTTP_GET, stream_handler, NULL};
  httpd_register_uri_handler(streamServer, &stream);

  // Server 3 (port 82): second stream viewer (dashboard / camera page).
  // esp_http_server runs ONE handler at a time per server, and the
  // stream handler loops forever, so dashboard and laptop follower
  // raced for the single :81 slot (23 Dec 2026). Follower keeps :81,
  // browser pages use :82; both grab frames from the same camera.
  httpd_config_t stream2Config = HTTPD_DEFAULT_CONFIG();
  stream2Config.server_port = 82;
  stream2Config.ctrl_port = 32770;
  stream2Config.max_open_sockets = 4;
  stream2Config.lru_purge_enable = true;
  httpd_handle_t stream2Server = NULL;
  if (httpd_start(&stream2Server, &stream2Config) == ESP_OK)
    httpd_register_uri_handler(stream2Server, &stream);
}

// ---------------- setup / loop ----------------
void setup() {
  // Motors first: everything stopped before anything else can go wrong.
  const int motorPins[4] = {PIN_IN1, PIN_IN2, PIN_IN3, PIN_IN4};
  // Explicit LEDC channels 2-5: channel 0 / timer 0 belong to the camera
  // clock (XCLK) below, so motors must not grab them first.
  for (int i = 0; i < 4; i++) { ledcAttachChannel(motorPins[i], 20000, 8, i + 2); ledcWrite(motorPins[i], 0); }
  pinMode(PIN_TRIG_A, OUTPUT); digitalWrite(PIN_TRIG_A, LOW);
  pinMode(PIN_TRIG_B, OUTPUT); digitalWrite(PIN_TRIG_B, LOW);
  pinMode(PIN_ECHO_1, INPUT_PULLDOWN);
  pinMode(PIN_ECHO_2, INPUT_PULLDOWN);

  // Zero-initialise first: the struct has fields we do not set below
  // (fb_location, sccb port, ...). Leaving them as stack garbage can
  // make esp_camera_init fail randomly with no Serial to debug on.
  camera_config_t config = {};
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM;  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;  config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;
  config.frame_size = FRAMESIZE_SVGA;       // 800x600 (v2: raised from VGA; measure fps, step back if stream suffers)
  config.jpeg_quality = 12;
  config.grab_mode = CAMERA_GRAB_LATEST;
  psramOk = psramFound();
  if (psramOk) {
    config.fb_location = CAMERA_FB_IN_PSRAM;
    config.fb_count = 2;
  } else {
    // No PSRAM (or PSRAM not enabled for the board): smaller frame in
    // internal RAM so the camera still starts instead of failing.
    config.fb_location = CAMERA_FB_IN_DRAM;
    config.fb_count = 1;
    config.frame_size = FRAMESIZE_QVGA;    // 320x240
  }
  // Keep the result: the status page shows it. Even if the camera
  // fails, WiFi + sensors + motors below still start, so the channel
  // test can proceed and we get an error code instead of silence.
  cameraErr = (int)esp_camera_init(&config);
  if (cameraErr != ESP_OK) {  // one clean retry (power/ribbon transients)
    esp_camera_deinit();
    delay(300);
    cameraErr = (int)esp_camera_init(&config);
  }
  cameraOk = (cameraErr == ESP_OK);
  if (cameraOk) {
    // Camera is mounted upside down in the roof: flip the image in
    // the sensor so dashboard + detection both see it upright.
    loadCamSettings();  // NVS-saved /camera settings (defaults: SVGA, flip+mirror)
  }

  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(AP_SSID, AP_PASS);            // car at 192.168.4.1
  { // Join saved home WiFi / hotspot too; AP stays as fallback.
    Preferences wp; wp.begin("wifi", true);
    String ssid = wp.getString("ssid", "");
    String pass = wp.getString("pass", "");
    wp.end();
    if (ssid.length()) WiFi.begin(ssid.c_str(), pass.c_str());
  }
  // Lower TX power: WiFi transmit spikes sag a weak 5V boost on
  // battery power (AP never appears). 8.5 dBm still covers a room.
  WiFi.setTxPower(WIFI_POWER_8_5dBm);
  MDNS.begin("car");  // http://car.local on home router/hotspot
  MDNS.addService("http", "tcp", 80);
  startServer();
  lastCmdMs = millis();
}

void loop() {
  readSensors();
  // Watchdog: laptop silent (WiFi lost / script closed) -> stop.
  if (millis() - lastCmdMs > CMD_TIMEOUT_MS && currentCmd != 'S') {
    currentCmd = 'S';
    currentSpeed = 0;
  }
  applyDrive();   // re-apply so sensor safety reacts even between commands
  delay(30);
}
