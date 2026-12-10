/*
  5-DOF Robotic Arm firmware (ESP8266)
  ------------------------------------
  Non-blocking motion, strict parsing, coordinated poses, and an
  acknowledgement protocol so the host can wait for real completion
  instead of guessing with fixed delays.

  Commands (newline-terminated, case-insensitive command word):
    <name> <angle>                 e.g. "base 90"   name: base|shoulder|elbow|arm|hand
    pose <base> <sh> <el> <arm> [hand]   coordinated move; '-' or '*' keeps a joint
    home                           move the arm joints to HOME (gripper untouched)
    limit <name> <min> <max>       set a servo's allowed range at runtime (not saved)
    stop                           halt motion, hold current positions
    status                         report current angles
    debug on | debug off           toggle verbose RX logging

  Responses (one per line, easy to parse on the host):
    READY                          after boot
    OK <echo>                      command accepted
    ERR <reason>                   command rejected (nothing moves)
    DONE                           motion finished
    POS base=.. shoulder=.. elbow=.. arm=.. hand=..   (hand=- until first commanded)

  SAFETY NOTES
    - STOP freezes the commanded targets; servos keep holding torque. It is
      NOT a substitute for a physical power cutoff.
    - DONE means the commanded motion finished; it cannot confirm the servos
      physically reached the target (no feedback on these hobby servos).
    - Calibrate LIMIT_MIN/LIMIT_MAX and HOME for YOUR assembly before use.
    - The gripper is not driven at power-up (no jump to an angle that could
      over-close it); it is attached on its first commanded target.
    - Moving several joints at once raises current draw; use an adequate
      external servo supply sharing ground with the ESP8266.
*/

#include <Servo.h>
#include <string.h>
#include <ctype.h>

// ---- Pin map (ESP8266) ----
#define handPort     D4
#define armPort      D2
#define elbowPort    D1
#define shoulderPort D0
#define basePort     D5

enum { BASE = 0, SHOULDER, ELBOW, ARM, HAND, NUM };

const char*  NAMES[NUM] = { "base", "shoulder", "elbow", "arm", "hand" };
const uint8_t PINS[NUM] = { basePort, shoulderPort, elbowPort, armPort, handPort };

// Servo pulse calibration (microseconds) — matches DFRobot 9g 180° & 180° MG90S (500-2500us, 1500us = 90°)
const int PULSE_MIN = 500;
const int PULSE_MAX = 2500;

// Calibrated command limits (degrees, servo command space) — matches Python limits (elbow is 180 - slider)
int LIMIT_MIN[NUM] = { 0,   0,  10,   0,   0   };
int LIMIT_MAX[NUM] = { 175, 90, 180, 175, 180 };

// Home pose (degrees, command space)
const int HOME[NUM] = { 90, 90, 90, 90, 90 };

// Motion timing (non-blocking)
const unsigned long UPDATE_MS = 20;   // update period
const float STEP_DEG = 1.5;           // max degrees moved per update (~75 deg/s)

Servo servos[NUM];
bool  attached[NUM];
float current[NUM];
int   target[NUM];
bool  moving   = false;
bool  debugOn  = false;
unsigned long lastUpdate = 0;

// ---- Serial input buffer (fixed size, overflow-safe) ----
const int BUF = 48;
char buf[BUF];
int  blen = 0;

void printPos() {
  Serial.print("POS");
  for (int i = 0; i < NUM; i++) {
    Serial.print(' '); Serial.print(NAMES[i]);
    Serial.print('=');
    if (attached[i]) Serial.print((int)lround(current[i])); else Serial.print('-');
  }
  Serial.println();
}

// Strict integer parse: rejects "abc", "9a", "", "+-", etc.
bool parseIntStrict(const char* s, int &out) {
  if (!s || !*s) return false;
  int i = 0; bool neg = false;
  if (s[0] == '+' || s[0] == '-') { neg = (s[0] == '-'); i = 1; if (!s[i]) return false; }
  long v = 0;
  for (; s[i]; ++i) {
    if (s[i] < '0' || s[i] > '9') return false;
    v = v * 10 + (s[i] - '0');
    if (v > 100000) return false;
  }
  out = (int)(neg ? -v : v);
  return true;
}

int servoIndex(const char* name) {
  for (int i = 0; i < NUM; i++)
    if (strcmp(name, NAMES[i]) == 0) return i;
  return -1;
}

// Clamp to calibrated limits, set target, flag motion; returns clamped value.
int setTarget(int idx, int angle) {
  if (angle < LIMIT_MIN[idx]) angle = LIMIT_MIN[idx];
  if (angle > LIMIT_MAX[idx]) angle = LIMIT_MAX[idx];
  if (!attached[idx]) {
    // Position unknown before first attach, so go straight to the target
    servos[idx].attach(PINS[idx], PULSE_MIN, PULSE_MAX);
    attached[idx] = true;
    current[idx] = angle;
    servos[idx].write(angle);
  }
  target[idx] = angle;
  moving = true;
  return angle;
}

void setup() {
  Serial.begin(115200);
  delay(300);
  while (Serial.available()) Serial.read();

  for (int i = 0; i < NUM; i++) {
    current[i] = HOME[i];
    target[i]  = HOME[i];
    attached[i] = (i != HAND);
    if (attached[i]) {
      servos[i].attach(PINS[i], PULSE_MIN, PULSE_MAX);
      servos[i].write((int)current[i]);
    }
  }

  Serial.println();
  Serial.println("READY");
  printPos();
}

void updateMotion() {
  bool anyMoving = false;
  for (int i = 0; i < NUM; i++) {
    if (!attached[i]) continue;
    float diff = target[i] - current[i];
    if (fabs(diff) <= STEP_DEG) {
      current[i] = target[i];
    } else {
      current[i] += (diff > 0 ? STEP_DEG : -STEP_DEG);
      anyMoving = true;
    }
    servos[i].write((int)lround(current[i]));
  }
  if (!anyMoving && moving) {
    moving = false;
    Serial.println("DONE");
    printPos();
  }
}

void handleCommand(char* line) {
  const int MAXTOK = 8;
  char* tok[MAXTOK];
  int n = 0;
  char* p = strtok(line, " \t");
  while (p && n < MAXTOK) { tok[n++] = p; p = strtok(nullptr, " \t"); }
  if (n == 0) return;   // blank line: ignore silently

  for (char* c = tok[0]; *c; ++c) *c = tolower(*c);

  if (strcmp(tok[0], "stop") == 0) {
    for (int i = 0; i < NUM; i++) target[i] = (int)lround(current[i]);
    moving = false;
    Serial.println("OK stop");
    printPos();
    return;
  }

  if (strcmp(tok[0], "home") == 0) {
    for (int i = 0; i < NUM; i++) if (i != HAND) setTarget(i, HOME[i]);
    Serial.println("OK home");
    return;   // DONE follows when the move completes
  }

  if (strcmp(tok[0], "limit") == 0) {
    int idx = (n == 4) ? servoIndex(tok[1]) : -1;
    int lo = 0, hi = 0;
    if (idx < 0 || !parseIntStrict(tok[2], lo) || !parseIntStrict(tok[3], hi) ||
        lo < 0 || hi > 180 || lo > hi) {
      Serial.println("ERR limit expects <name> <min> <max> with 0 <= min <= max <= 180");
      return;
    }
    LIMIT_MIN[idx] = lo;
    LIMIT_MAX[idx] = hi;
    Serial.print("OK limit "); Serial.print(NAMES[idx]);
    Serial.print(' '); Serial.print(lo); Serial.print(' '); Serial.println(hi);
    // Pull an attached servo back inside the new range
    if (attached[idx] && (target[idx] < lo || target[idx] > hi)) setTarget(idx, target[idx]);
    return;
  }

  if (strcmp(tok[0], "status") == 0) {
    Serial.println("OK status");
    printPos();
    return;
  }

  if (strcmp(tok[0], "debug") == 0) {
    if (n == 2 && strcmp(tok[1], "on")  == 0) { debugOn = true;  Serial.println("OK debug on");  return; }
    if (n == 2 && strcmp(tok[1], "off") == 0) { debugOn = false; Serial.println("OK debug off"); return; }
    Serial.println("ERR debug expects on|off");
    return;
  }

  if (strcmp(tok[0], "pose") == 0) {
    if (n < 2) { Serial.println("ERR pose needs angles"); return; }
    int  vals[NUM];
    bool set[NUM];
    for (int i = 0; i < NUM; i++) set[i] = false;
    int count = (n - 1 > NUM) ? NUM : (n - 1);

    // Validate the WHOLE pose before moving anything
    for (int i = 0; i < count; i++) {
      const char* t = tok[i + 1];
      if (strcmp(t, "-") == 0 || strcmp(t, "*") == 0) continue;   // keep joint
      int v;
      if (!parseIntStrict(t, v)) { Serial.print("ERR bad number: "); Serial.println(t); return; }
      if (v < LIMIT_MIN[i] || v > LIMIT_MAX[i]) {
        Serial.print("ERR "); Serial.print(NAMES[i]);
        Serial.print(" out of range ["); Serial.print(LIMIT_MIN[i]);
        Serial.print(','); Serial.print(LIMIT_MAX[i]); Serial.print("]: ");
        Serial.println(v);
        return;
      }
      vals[i] = v; set[i] = true;
    }
    for (int i = 0; i < NUM; i++) if (set[i]) setTarget(i, vals[i]);

    Serial.print("OK pose");
    for (int i = 0; i < NUM; i++) {
      Serial.print(' ');
      if (set[i]) Serial.print(vals[i]); else Serial.print('-');
    }
    Serial.println();
    return;   // DONE follows when the move completes
  }

  // Single joint: "<name> <angle>"
  int idx = servoIndex(tok[0]);
  if (idx < 0) { Serial.print("ERR unknown servo: "); Serial.println(tok[0]); return; }
  if (n < 2)   { Serial.println("ERR missing angle"); return; }
  int angle;
  if (!parseIntStrict(tok[1], angle)) { Serial.print("ERR bad number: "); Serial.println(tok[1]); return; }
  if (angle < LIMIT_MIN[idx] || angle > LIMIT_MAX[idx]) {
    Serial.print("ERR "); Serial.print(NAMES[idx]);
    Serial.print(" out of range ["); Serial.print(LIMIT_MIN[idx]);
    Serial.print(','); Serial.print(LIMIT_MAX[idx]); Serial.print("]: ");
    Serial.println(angle);
    return;
  }
  setTarget(idx, angle);
  Serial.print("OK "); Serial.print(NAMES[idx]); Serial.print(' '); Serial.println(angle);
}

void loop() {
  // Read serial into a bounded buffer
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (blen > 0) {
        buf[blen] = '\0';
        if (debugOn) { Serial.print("RX: "); Serial.println(buf); }
        handleCommand(buf);
        blen = 0;
      }
    } else if (blen < BUF - 1) {
      buf[blen++] = c;
    } else {
      blen = 0;
      Serial.println("ERR line too long");
    }
  }

  // Non-blocking motion tick
  unsigned long now = millis();
  if (now - lastUpdate >= UPDATE_MS) {
    lastUpdate = now;
    updateMotion();
  }
}
