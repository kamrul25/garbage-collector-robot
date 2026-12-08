/*
  ESP32 DevKit - MAIN ROBOT CONTROLLER
  - Wi-Fi HTTP API (port 80) for the backend / web panel
  - UDP auto-discovery (port 4210): "DISCOVER_DEVICES" -> "ESP32_MAIN:<IP>"
  - UART2 TX -> Arduino Nano (chassis).  Nano's TX is NOT needed any more.
  - HC-SR04 ultrasonic (front): OPTIONAL. Set USE_ULTRASONIC = true only if the sensor is wired
    (see WIRING). With false (default) the robot uses camera-only distance from the backend.
  - WiFi: saved networks + setup portal + mDNS (http://gc-main.local) -> see wifi_manager.h
  - 4x MG90S servo, non-blocking state machine, angles calibrated LIVE (saved in flash)

  WIRING
    Nano  : ESP32 GPIO17 (TX2) -> Nano A0 (RX)         + common GND
    HC-SR04: VCC  -> 5V buck (same 5V rail as ESP32 VIN)     GND -> common GND
             TRIG -> GPIO25
             ECHO -> [1k] --+--[2k]-- GND ; the junction -> GPIO34     (ECHO is 5V! ESP32 pins are 3.3V only)
    Servos: LIFT_L=13  LIFT_R=14  GRIP_L=27  GRIP_R=26

  Endpoints:
    GET /status                                        ("sonar": true/false tells the backend if a sensor exists)
    GET /wifi?ssid=NAME&pass=PASSWORD                  (save a new WiFi network and reboot - no re-upload needed)
    GET /dist                                          (sensor debug: median / raw / age)
    GET /move?dir=F|B|L|R&speed=0..255&ms=50..3000[&stop=<cm>]
          F stops when the sensor reads <= stop cm (default guard SAFE_CM = 15 cm), or after ms.
          B/L/R are timed only (no rear/side sensor).
    GET /stop
    GET /arm?action=pick|home|down|up|open|close|stop
    GET /arm?action=set&lift=0..180&grip=0..180
    GET /calib   |   /calib?lift_up=0&lift_down=120&grip_open=30&grip_close=90&step=2&save=1

  SERVO LOGIC:
    A servo goes to an ANGLE (0..180) and holds it. Left/right servos of a pair are mirrored:
        right_angle = 180 - left_angle
    LIFT: LIFT_UP -> LIFT_DOWN = 120 deg travel (0 -> 120)     GRIP: OPEN 30 -> CLOSE 90 (catch)
*/

#include <WiFi.h>
#include <WiFiUdp.h>
#include <WebServer.h>
#include <ESP32Servo.h>
#include <Preferences.h>

#include "wifi_manager.h"

// Default network (used only if nothing better is saved). Others are added via the setup portal.
const GCWifiCfg WIFI_CFG = {"gc-main", "GC-MAIN-SETUP", "gc12345678", "oppoA6x", "oppoa6x4"};

const bool USE_ULTRASONIC = false;   // true only when HC-SR04 is wired to GPIO25/34
const bool NANO_ACK = true;          // true: Nano answers "DONE" (Nano TX -> divider -> GPIO16, as built).
                                     // false: ESP32 just uses its own timer.

// UDP auto-discovery
WiFiUDP udp;
const unsigned int UDP_PORT = 4210;
const char* DEVICE_ID = "ESP32_MAIN";
char udpBuffer[64];

// UART2 to Arduino Nano
#define NANO_RX_PIN 16     // Nano TX -> [1k] -> node -> GPIO16 ; node -> [2k] -> GND
#define NANO_TX_PIN 17     // -> Nano A0

// HC-SR04
const int PIN_TRIG = 25;
const int PIN_ECHO = 34;                    // input-only pin, behind the 1k/2k divider
const int SAFE_CM = 15;                     // default forward guard when no stop= is given
const int HARD_MIN_CM = 6;                  // a stop= value is never lower than this
const unsigned long PING_MS = 50;           // one measurement every 50 ms

// Servo pins
const int PIN_LIFT_L = 13;
const int PIN_LIFT_R = 14;
const int PIN_GRIP_L = 27;
const int PIN_GRIP_R = 26;

// ---------- Calibration (defaults, overwritten by saved values) ----------
int   LIFT_UP    = 0;     // arm raised
int   LIFT_DOWN  = 120;   // arm lowered (120 deg travel)
int   GRIP_OPEN  = 30;    // gripper open
int   GRIP_CLOSE = 90;    // gripper closed on the object (catch)
float STEP_DEG   = 2.0f;  // degrees per tick: smaller = slower & gentler
const unsigned long TICK_MS = 15;

Preferences prefs;

struct Step {
  int lift;            // -1 = keep current
  int grip;            // -1 = keep current
  unsigned int holdMs;
};

const int SEQ_PICK_LEN = 6;
Step SEQ_PICK[SEQ_PICK_LEN];
Step S_HOME, S_DOWN, S_UP, S_OPEN, S_CLOSE, S_SET;

void buildSteps() {
  SEQ_PICK[0] = {LIFT_UP,   GRIP_OPEN,  300};   // 1 arm up, gripper open
  SEQ_PICK[1] = {LIFT_DOWN, GRIP_OPEN,  300};   // 2 arm DOWN to the object
  SEQ_PICK[2] = {LIFT_DOWN, GRIP_CLOSE, 600};   // 3 gripper CLOSE = catch (90)
  SEQ_PICK[3] = {LIFT_UP,   GRIP_CLOSE, 400};   // 4 arm UP carrying object
  SEQ_PICK[4] = {LIFT_UP,   GRIP_OPEN,  700};   // 5 open -> drop in bin
  SEQ_PICK[5] = {LIFT_UP,   GRIP_CLOSE, 200};   // 6 back to home
  S_HOME  = {LIFT_UP,   GRIP_CLOSE, 0};
  S_DOWN  = {LIFT_DOWN, -1, 0};
  S_UP    = {LIFT_UP,   -1, 0};
  S_OPEN  = {-1, GRIP_OPEN,  0};
  S_CLOSE = {-1, GRIP_CLOSE, 0};
  S_SET   = {-1, -1, 0};
}

void loadCalib() {
  prefs.begin("calib", true);
  LIFT_UP    = constrain(prefs.getInt("lu", LIFT_UP),    0, 180);
  LIFT_DOWN  = constrain(prefs.getInt("ld", LIFT_DOWN),  0, 180);
  GRIP_OPEN  = constrain(prefs.getInt("go", GRIP_OPEN),  0, 180);
  GRIP_CLOSE = constrain(prefs.getInt("gc", GRIP_CLOSE), 0, 180);
  STEP_DEG   = constrain(prefs.getFloat("st", STEP_DEG), 0.5f, 6.0f);
  prefs.end();
}

void saveCalib() {
  prefs.begin("calib", false);
  prefs.putInt("lu", LIFT_UP);
  prefs.putInt("ld", LIFT_DOWN);
  prefs.putInt("go", GRIP_OPEN);
  prefs.putInt("gc", GRIP_CLOSE);
  prefs.putFloat("st", STEP_DEG);
  prefs.end();
}

Servo sLiftL, sLiftR, sGripL, sGripR;
WebServer server(80);

// ---------------- arm state ----------------
float curLift = 0, curGrip = 90;
int tgtLift = 0, tgtGrip = 90;
const Step* seq = nullptr;
int seqLen = 0, seqIdx = 0;
bool armBusy = false, armWaiting = false;
unsigned long waitUntil = 0, lastTick = 0;
unsigned int armDone = 0;

// ---------------- chassis state (ESP32 supervises every move) ----------------
bool chassisBusy = false;
char moveDir = 0;
int  limitCm = 0;                    // 0 = no distance check (B / L / R)
unsigned long chassisStart = 0, moveMs = 0;
unsigned int chassisDone = 0;
char lastStop = 0;                   // T = time elapsed, D = distance limit, S = stop command
int  lastStopCm = -1;
uint8_t closeCount = 0;
String nanoLine;
unsigned long sentStopAt = 0;        // ignore the "DONE" that the Nano answers to our own "S"

// ---------------- ultrasonic state ----------------
volatile uint32_t echoRiseUs = 0, echoWidthUs = 0;
volatile bool echoRising = false, echoDone = false;

int hist[3] = {999, 999, 999};
uint8_t histIdx = 0;
int distMedian = 999;                // 999 = no echo
int distRaw = 999;
bool distValid = false;              // at least one reading received
unsigned long distAt = 0;
bool pingPending = false;
unsigned long pingAt = 0, lastPingStart = 0;

void IRAM_ATTR onEcho() {
  if (digitalRead(PIN_ECHO)) {
    echoRiseUs = micros();
    echoRising = true;
  } else if (echoRising) {
    echoWidthUs = micros() - echoRiseUs;
    echoRising = false;
    echoDone = true;
  }
}

int median3(int a, int b, int c) {
  if (a > b) { int t = a; a = b; b = t; }
  if (b > c) { int t = b; b = c; c = t; }
  if (a > b) { int t = a; a = b; b = t; }
  return b;
}

void finishMove(char reason) {
  chassisBusy = false;
  chassisDone++;
  lastStop = reason;
  lastStopCm = distMedian;
  closeCount = 0;
}

void sendStop() {
  Serial2.print("S\n");
  sentStopAt = millis();
}

void readNano() {                                // Nano replies: READY / DONE / PONG
  while (Serial2.available()) {
    char c = (char)Serial2.read();
    if (c == '\n') {
      nanoLine.trim();
      if (nanoLine.startsWith("DONE") && NANO_ACK && chassisBusy && millis() - sentStopAt > 500UL) {
        finishMove('T');
      }
      nanoLine = "";
    } else if (c != '\r') {
      nanoLine += c;
      if (nanoLine.length() > 40) nanoLine = "";
    }
  }
}

void onReading(int cm) {
  distRaw = cm;
  hist[histIdx] = cm;
  histIdx = (histIdx + 1) % 3;
  distMedian = median3(hist[0], hist[1], hist[2]);
  distAt = millis();
  distValid = true;

  if (chassisBusy && moveDir == 'F' && limitCm > 0 && cm <= limitCm) {
    if (closeCount < 255) closeCount++;          // need 2 in a row (noise filter)
  } else {
    closeCount = 0;
  }
}

void sensorTick() {                              // non-blocking
  if (!USE_ULTRASONIC) return;
  unsigned long now = millis();
  if (pingPending) {
    int cm = -1;
    if (echoDone) {
      uint32_t w = echoWidthUs;
      echoDone = false;
      if (w > 23200UL) cm = 999;                 // > ~4 m
      else {
        cm = (int)(w / 58UL);
        if (cm < 2) cm = 2;
      }
    } else if (now - pingAt > 30) {
      cm = 999;                                  // no echo
    }
    if (cm >= 0) {
      pingPending = false;
      onReading(cm);
    }
  } else if (now - lastPingStart >= PING_MS) {
    lastPingStart = now;
    pingAt = now;
    echoDone = false;
    echoRising = false;
    pingPending = true;
    digitalWrite(PIN_TRIG, HIGH);
    delayMicroseconds(10);
    digitalWrite(PIN_TRIG, LOW);
  }
}

void chassisTick() {
  if (!chassisBusy) return;
  unsigned long now = millis();
  if (moveDir == 'F' && limitCm > 0 && closeCount >= 2) {
    sendStop();                                   // distance limit reached: stop NOW
    finishMove('D');
  } else if (now - chassisStart >= moveMs + (NANO_ACK ? 1500UL : 40UL)) {
    finishMove('T');                              // timer (or watchdog when the Nano did not answer)
  }
}

// ---------------- arm ----------------
void writeArm() {
  int l = constrain((int)roundf(curLift), 0, 180);
  int g = constrain((int)roundf(curGrip), 0, 180);
  sLiftL.write(l);
  sLiftR.write(180 - l);     // mirrored servo
  sGripL.write(g);
  sGripR.write(180 - g);     // mirrored servo
}

void loadStep() {
  const Step &s = seq[seqIdx];
  tgtLift = (s.lift < 0) ? (int)roundf(curLift) : s.lift;
  tgtGrip = (s.grip < 0) ? (int)roundf(curGrip) : s.grip;
}

void startSeq(const Step* s, int n) {
  seq = s;
  seqLen = n;
  seqIdx = 0;
  armBusy = true;
  armWaiting = false;
  loadStep();
}

bool stepToward(float &cur, int tgt) {
  if (fabsf((float)tgt - cur) <= STEP_DEG) {
    cur = (float)tgt;
    return true;
  }
  cur += (tgt > cur) ? STEP_DEG : -STEP_DEG;
  return false;
}

void armTick() {
  if (!armBusy) return;
  unsigned long now = millis();
  if (now - lastTick < TICK_MS) return;
  lastTick = now;

  if (armWaiting) {
    if ((long)(now - waitUntil) >= 0) {
      armWaiting = false;
      seqIdx++;
      if (seqIdx >= seqLen) {
        armBusy = false;
        armDone++;
      } else {
        loadStep();
      }
    }
    return;
  }

  bool liftReached = stepToward(curLift, tgtLift);
  bool gripReached = stepToward(curGrip, tgtGrip);
  writeArm();

  if (liftReached && gripReached) {
    armWaiting = true;
    waitUntil = now + seq[seqIdx].holdMs;
  }
}

// ---------------- network helpers ----------------
void handleDiscovery() {
  int packetSize = udp.parsePacket();
  if (packetSize) {
    int len = udp.read(udpBuffer, sizeof(udpBuffer) - 1);
    if (len > 0) udpBuffer[len] = '\0';

    if (String(udpBuffer) == "DISCOVER_DEVICES") {
      udp.beginPacket(udp.remoteIP(), udp.remotePort());
      udp.print(String(DEVICE_ID) + ":" + WiFi.localIP().toString());
      udp.endPacket();
    }
  }
}

void sendJson(int code, const String &body) {
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.send(code, "application/json", body);
}

String calibJson() {
  return String("{\"lift_up\":") + LIFT_UP +
         ",\"lift_down\":" + LIFT_DOWN +
         ",\"grip_open\":" + GRIP_OPEN +
         ",\"grip_close\":" + GRIP_CLOSE +
         ",\"step\":" + String(STEP_DEG, 1) + "}";
}

void handleStatus() {
  bool fresh = distValid && (millis() - distAt < 1000UL);
  String json = "{\"id\":\"" + String(DEVICE_ID) + "\"" +
                ",\"ip\":\"" + WiFi.localIP().toString() + "\"" +
                ",\"chassis_busy\":" + String(chassisBusy ? "true" : "false") +
                ",\"arm_busy\":" + String(armBusy ? "true" : "false") +
                ",\"chassis_done\":" + String(chassisDone) +
                ",\"arm_done\":" + String(armDone) +
                ",\"sonar\":" + String(USE_ULTRASONIC ? "true" : "false") +
                ",\"dist_cm\":" + String(fresh ? distMedian : -1) +
                ",\"dist_age_ms\":" + String(distValid ? (long)(millis() - distAt) : 99999L) +
                ",\"last_stop\":\"" + String(lastStop ? String(lastStop) : String("")) + "\"" +
                ",\"last_stop_cm\":" + String(lastStopCm) +
                ",\"lift\":" + String((int)roundf(curLift)) +
                ",\"grip\":" + String((int)roundf(curGrip)) +
                ",\"rssi\":" + String(WiFi.RSSI()) +
                ",\"uptime_s\":" + String(millis() / 1000) + "}";
  sendJson(200, json);
}

void handleDist() {                              // wiring / debug helper
  String json = String("{\"median_cm\":") + distMedian +
                ",\"raw_cm\":" + distRaw +
                ",\"age_ms\":" + String(distValid ? (long)(millis() - distAt) : 99999L) + "}";
  sendJson(200, json);
}

void handleMove() {
  if (!server.hasArg("dir")) {
    return sendJson(400, "{\"error\":\"dir required\"}");
  }
  char d = (char)toupper(server.arg("dir")[0]);
  if (!strchr("FBLR", d)) {
    return sendJson(400, "{\"error\":\"dir must be F, B, L, or R\"}");
  }
  if (armBusy) {
    return sendJson(409, "{\"error\":\"arm busy\"}");
  }

  int spd = server.hasArg("speed") ? constrain(server.arg("speed").toInt(), 0, 255) : 170;
  int ms  = server.hasArg("ms")    ? constrain(server.arg("ms").toInt(), 50, 3000)   : 300;
  int stopCm = server.hasArg("stop") ? constrain(server.arg("stop").toInt(), 0, 250) : 0;

  int lim = 0;
  if (d == 'F') {
    lim = (stopCm > 0) ? max(stopCm, HARD_MIN_CM) : SAFE_CM;
    bool fresh = distValid && (millis() - distAt < 400UL);
    if (fresh && distMedian <= lim) {            // already too close: do not move forward
      lastStop = 'D';
      lastStopCm = distMedian;
      chassisBusy = false;
      chassisDone++;
      return sendJson(200, "{\"ok\":true,\"blocked\":true}");
    }
  }

  Serial2.printf("M,%c,%d,%d\n", d, spd, ms);
  moveDir = d;
  limitCm = lim;
  moveMs = (unsigned long)ms;
  chassisStart = millis();
  chassisBusy = true;
  closeCount = 0;
  lastStop = 0;
  lastStopCm = -1;
  sendJson(200, "{\"ok\":true}");
}

void handleStop() {
  sendStop();
  if (chassisBusy) finishMove('S');
  armBusy = false;
  sendJson(200, "{\"ok\":true}");
}

void handleArm() {
  String a = server.arg("action");
  if (a == "stop") {
    armBusy = false;
    return sendJson(200, "{\"ok\":true}");
  }
  if (armBusy) {
    return sendJson(409, "{\"error\":\"arm busy\"}");
  }

  if (a == "pick")       startSeq(SEQ_PICK, SEQ_PICK_LEN);
  else if (a == "home")  startSeq(&S_HOME, 1);
  else if (a == "down")  startSeq(&S_DOWN, 1);
  else if (a == "up")    startSeq(&S_UP, 1);
  else if (a == "open")  startSeq(&S_OPEN, 1);
  else if (a == "close") startSeq(&S_CLOSE, 1);
  else if (a == "set") {
    S_SET.lift = server.hasArg("lift") ? constrain(server.arg("lift").toInt(), 0, 180) : -1;
    S_SET.grip = server.hasArg("grip") ? constrain(server.arg("grip").toInt(), 0, 180) : -1;
    S_SET.holdMs = 0;
    startSeq(&S_SET, 1);
  }
  else return sendJson(400, "{\"error\":\"unknown action\"}");

  sendJson(200, "{\"ok\":true}");
}

void handleWifi() {                              // GET /wifi?ssid=...&pass=...
  if (!server.hasArg("ssid") || server.arg("ssid").length() == 0) {
    return sendJson(400, "{\"error\":\"ssid required\"}");
  }
  gcSaveNetwork(server.arg("ssid"), server.arg("pass"));
  sendJson(200, "{\"ok\":true,\"info\":\"saved, rebooting\"}");
  delay(600);
  ESP.restart();
}

void handleCalib() {
  bool changing = server.hasArg("lift_up") || server.hasArg("lift_down") ||
                  server.hasArg("grip_open") || server.hasArg("grip_close") ||
                  server.hasArg("step") || server.hasArg("save");
  if (changing && armBusy) {
    return sendJson(409, "{\"error\":\"arm busy\"}");
  }
  if (server.hasArg("lift_up"))    LIFT_UP    = constrain(server.arg("lift_up").toInt(),    0, 180);
  if (server.hasArg("lift_down"))  LIFT_DOWN  = constrain(server.arg("lift_down").toInt(),  0, 180);
  if (server.hasArg("grip_open"))  GRIP_OPEN  = constrain(server.arg("grip_open").toInt(),  0, 180);
  if (server.hasArg("grip_close")) GRIP_CLOSE = constrain(server.arg("grip_close").toInt(), 0, 180);
  if (server.hasArg("step"))       STEP_DEG   = constrain(server.arg("step").toFloat(), 0.5f, 6.0f);
  buildSteps();
  if (server.hasArg("save") && server.arg("save") == "1") saveCalib();
  sendJson(200, calibJson());
}

void setup() {
  Serial.begin(115200);
  delay(200);
  Serial2.begin(9600, SERIAL_8N1, NANO_RX_PIN, NANO_TX_PIN);

  if (USE_ULTRASONIC) {
    pinMode(PIN_TRIG, OUTPUT);
    digitalWrite(PIN_TRIG, LOW);
    pinMode(PIN_ECHO, INPUT);
    attachInterrupt(digitalPinToInterrupt(PIN_ECHO), onEcho, CHANGE);
  }

  loadCalib();
  buildSteps();
  curLift = tgtLift = LIFT_UP;
  curGrip = tgtGrip = GRIP_CLOSE;

  gcWifiBegin(WIFI_CFG);                       // saved networks, setup portal, mDNS
  WiFi.setTxPower(WIFI_POWER_19_5dBm);
  Serial.print("ESP32 MAIN IP: ");
  Serial.println(WiFi.localIP());

  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  sLiftL.setPeriodHertz(50);
  sLiftR.setPeriodHertz(50);
  sGripL.setPeriodHertz(50);
  sGripR.setPeriodHertz(50);

  sLiftL.attach(PIN_LIFT_L, 500, 2400);
  sLiftR.attach(PIN_LIFT_R, 500, 2400);
  sGripL.attach(PIN_GRIP_L, 500, 2400);
  sGripR.attach(PIN_GRIP_R, 500, 2400);
  writeArm();

  udp.begin(UDP_PORT);

  server.on("/status", handleStatus);
  server.on("/dist", handleDist);
  server.on("/move", handleMove);
  server.on("/stop", handleStop);
  server.on("/arm", handleArm);
  server.on("/calib", handleCalib);
  server.on("/wifi", handleWifi);
  server.begin();
}

void loop() {
  server.handleClient();
  handleDiscovery();
  sensorTick();
  chassisTick();
  armTick();

  readNano();
  gcWifiLoop(WIFI_CFG);
}
