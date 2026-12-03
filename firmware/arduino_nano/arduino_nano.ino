/*
  Arduino Nano - 4WD Motor Controller (L293D / AFMotor V1)
  ESP32 <-> Nano UART (SoftwareSerial, 9600 baud):
    ESP32 TX2 (GPIO17) -> Nano A0 (RX)
    Nano A1 (TX)       -> [1k]--+--[2k]-- GND ; tap -> ESP32 RX2 (GPIO16)
  Protocol ('\n' terminated):
    M,<F|B|L|R>,<0..255>,<ms> -> drive for <ms>, auto-stop, reply "DONE"
    S                         -> stop immediately, reply "DONE"
    P                         -> reply "PONG"
*/

#include <Arduino.h>
#include <ctype.h>
#include <AFMotor.h>
#include <SoftwareSerial.h>

const uint8_t PIN_ESP_RX = A0;
const uint8_t PIN_ESP_TX = A1;
SoftwareSerial esp(PIN_ESP_RX, PIN_ESP_TX);

// M1, M2 = Left side; M3, M4 = Right side
AF_DCMotor mLF(1);
AF_DCMotor mLB(2);
AF_DCMotor mRF(3);
AF_DCMotor mRB(4);

const bool LEFT_INVERT  = false;
const bool RIGHT_INVERT = false;
const int  MIN_SPEED    = 110;

bool moving = false;
unsigned long moveStart = 0;
unsigned long moveDuration = 0;

char line[48];
uint8_t li = 0;

uint8_t dirOf(bool fwd, bool invert) {
  if (invert) fwd = !fwd;
  return fwd ? FORWARD : BACKWARD;
}

void setSide(AF_DCMotor &a, AF_DCMotor &b, bool fwd, bool inv, int spd) {
  uint8_t d = dirOf(fwd, inv);
  a.setSpeed(spd);
  b.setSpeed(spd);
  a.run(d);
  b.run(d);
}

void stopAll() {
  mLF.run(RELEASE);
  mLB.run(RELEASE);
  mRF.run(RELEASE);
  mRB.run(RELEASE);
  moving = false;
  moveDuration = 0;
}

void drive(char d, int spd, unsigned long ms) {
  spd = constrain(spd, 0, 255);
  if (spd > 0 && spd < MIN_SPEED) spd = MIN_SPEED;
  if (ms < 50UL) ms = 50UL;
  if (ms > 3000UL) ms = 3000UL;

  switch (d) {
    case 'F':
      setSide(mLF, mLB, true,  LEFT_INVERT,  spd);
      setSide(mRF, mRB, true,  RIGHT_INVERT, spd);
      break;
    case 'B':
      setSide(mLF, mLB, false, LEFT_INVERT,  spd);
      setSide(mRF, mRB, false, RIGHT_INVERT, spd);
      break;
    case 'L':
      setSide(mLF, mLB, false, LEFT_INVERT,  spd);
      setSide(mRF, mRB, true,  RIGHT_INVERT, spd);
      break;
    case 'R':
      setSide(mLF, mLB, true,  RIGHT_INVERT, spd);
      setSide(mRF, mRB, false, RIGHT_INVERT, spd);
      break;
    default:
      stopAll();
      esp.println("DONE");
      return;
  }

  moving = true;
  moveStart = millis();
  moveDuration = ms;
}

void handleLine(char *s) {
  if (s[0] == 'M') {
    char d = 0;
    int sp = 0;
    long ms = 0;
    if (sscanf(s, "M,%c,%d,%ld", &d, &sp, &ms) == 3) {
      unsigned long safeMs = (ms > 0) ? (unsigned long)ms : 0UL;
      drive((char)toupper((unsigned char)d), sp, safeMs);
    }
  } else if (s[0] == 'S') {
    stopAll();
    esp.println("DONE");
  } else if (s[0] == 'P') {
    esp.println("PONG");
  }
}

void setup() {
  esp.begin(9600);
  stopAll();
  esp.println("READY");
}

void loop() {
  while (esp.available() > 0) {
    char c = (char)esp.read();
    if (c == '\n' || c == '\r') {
      if (li > 0) {
        line[li] = '\0';
        handleLine(line);
        li = 0;
      }
    } else {
      if (li < sizeof(line) - 1) {
        line[li++] = c;
      } else {
        li = 0;
      }
    }
  }

  if (moving && (millis() - moveStart >= moveDuration)) {
    stopAll();
    esp.println("DONE");
  }
}