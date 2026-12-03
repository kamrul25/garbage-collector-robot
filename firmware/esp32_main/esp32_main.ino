/*
  ESP32 DevKit - MAIN ROBOT CONTROLLER
  Coordinates:
    - Backend AI / Web Dashboard over Wi-Fi HTTP (Port 80)
    - Arduino Nano chassis over UART2 (RX=16, TX=17)
    - 4x MG90S servos (2x arm lift, 2x gripper) via non-blocking state machine
    - Works alongside separate ESP32-CAM node (RHYX M21-45)

  Endpoints:
    GET /status
    GET /move?dir=F|B|L|R&speed=0..255&ms=50..3000
    GET /stop
    GET /arm?action=pick|home|down|up|open|close|stop
*/

#include <WiFi.h>
#include <WebServer.h>
#include <ESP32Servo.h>

// Use my (Kamrul) phone hotspot so that we can any where 
const char* WIFI_SSID = "oppoA6x";
const char* WIFI_PASS = "oppoa6x4";

// UART2 to Arduino Nano (use 1k/2k divider on Nano TX -> ESP32 RX16)
#define NANO_RX_PIN 16
#define NANO_TX_PIN 17

// Servo pins (verify against your physical wiring; avoid GPIO 12 if possible)
const int PIN_LIFT_L = 13;
const int PIN_LIFT_R = 14;
const int PIN_GRIP_L = 27;
const int PIN_GRIP_R = 26;

// Calibrate these angles to your mechanical arm & gripper
const int LIFT_UP    = 30;
const int LIFT_DOWN  = 120;
const int GRIP_OPEN  = 40;
const int GRIP_CLOSE = 110;

const float STEP_DEG        = 2.0f;
const unsigned long TICK_MS = 15;

struct Step {
  int lift;
  int grip;
  unsigned int holdMs;
};

const Step SEQ_PICK[] = {
  {LIFT_UP,   GRIP_OPEN,  300},
  {LIFT_DOWN, GRIP_OPEN,  300},
  {LIFT_DOWN, GRIP_CLOSE, 500},
  {LIFT_UP,   GRIP_CLOSE, 400},
  {LIFT_UP,   GRIP_OPEN,  700},
  {LIFT_UP,   GRIP_CLOSE, 200},
};

const Step S_HOME  = {LIFT_UP, GRIP_CLOSE, 0};
const Step S_DOWN  = {LIFT_DOWN, -1, 0};
const Step S_UP    = {LIFT_UP, -1, 0};
const Step S_OPEN  = {-1, GRIP_OPEN, 0};
const Step S_CLOSE = {-1, GRIP_CLOSE, 0};

Servo sLiftL, sLiftR, sGripL, sGripR;
WebServer server(80);

float curLift = LIFT_UP, curGrip = GRIP_CLOSE;
int tgtLift = LIFT_UP, tgtGrip = GRIP_CLOSE;
const Step* seq = nullptr;
int seqLen = 0, seqIdx = 0;

bool armBusy = false, armWaiting = false;
unsigned long waitUntil = 0, lastTick = 0;
unsigned int armDone = 0;

bool chassisBusy = false;
unsigned long chassisStart = 0, chassisMax = 0;
unsigned int chassisDone = 0;
String nanoLine;

void writeArm() {
  int l = constrain((int)round(curLift), 0, 180);
  int g = constrain((int)round(curGrip), 0, 180);
  sLiftL.write(l);
  sLiftR.write(180 - l);
  sGripL.write(g);
  sGripR.write(180 - g);
}

void loadStep() {
  const Step &s = seq[seqIdx];
  tgtLift = (s.lift < 0) ? (int)round(curLift) : s.lift;
  tgtGrip = (s.grip < 0) ? (int)round(curGrip) : s.grip;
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

void readNano() {
  while (Serial2.available()) {
    char c = (char)Serial2.read();
    if (c == '\n') {
      nanoLine.trim();
      if (nanoLine.startsWith("DONE")) {
        chassisBusy = false;
        chassisDone++;
      }
      nanoLine = "";
    } else if (c != '\r') {
      nanoLine += c;
    }
  }

  if (chassisBusy && (millis() - chassisStart > chassisMax)) {
    chassisBusy = false;
    Serial.println("WARN: Nano chassis timeout watchdog triggered");
  }
}

void sendJson(int code, const String &body) {
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.send(code, "application/json", body);
}

void handleStatus() {
  String json = "{\"ip\":\"" + WiFi.localIP().toString() + "\""
                ",\"chassis_busy\":" + String(chassisBusy ? "true" : "false") +
                ",\"arm_busy\":" + String(armBusy ? "true" : "false") +
                ",\"chassis_done\":" + String(chassisDone) +
                ",\"arm_done\":" + String(armDone) +
                ",\"rssi\":" + String(WiFi.RSSI()) +
                ",\"uptime_s\":" + String(millis() / 1000) + "}";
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

  Serial2.printf("M,%c,%d,%d\n", d, spd, ms);
  chassisBusy = true;
  chassisStart = millis();
  chassisMax = (unsigned long)ms + 1500;
  sendJson(200, "{\"ok\":true}");
}

void handleStop() {
  Serial2.print("S\n");
  chassisBusy = false;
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

  if (a == "pick")       startSeq(SEQ_PICK, sizeof(SEQ_PICK) / sizeof(Step));
  else if (a == "home")  startSeq(&S_HOME, 1);
  else if (a == "down")  startSeq(&S_DOWN, 1);
  else if (a == "up")    startSeq(&S_UP, 1);
  else if (a == "open")  startSeq(&S_OPEN, 1);
  else if (a == "close") startSeq(&S_CLOSE, 1);
  else return sendJson(400, "{\"error\":\"unknown action\"}");

  sendJson(200, "{\"ok\":true}");
}

void setup() {
  Serial.begin(115200);
  Serial2.begin(9600, SERIAL_8N1, NANO_RX_PIN, NANO_TX_PIN);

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

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  while (WiFi.status() != WL_CONNECTED) {
    delay(400);
    Serial.print(".");
  }

  Serial.print("\nESP32 MAIN IP: ");
  Serial.println(WiFi.localIP());

  server.on("/status", handleStatus);
  server.on("/move", handleMove);
  server.on("/stop", handleStop);
  server.on("/arm", handleArm);
  server.begin();
}

void loop() {
  server.handleClient();
  readNano();
  armTick();

  static unsigned long lastWifi = 0;
  if (WiFi.status() != WL_CONNECTED && millis() - lastWifi > 5000) {
    lastWifi = millis();
    WiFi.reconnect();
  }
}