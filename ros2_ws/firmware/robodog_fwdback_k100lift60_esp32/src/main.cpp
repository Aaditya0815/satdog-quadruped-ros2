/*
  robodog_fwdback_k100lift60_esp32  -  FORWARD / BACKWARD test over USB serial, NEW HOME (knee 100 deg),
  foot lift selectable 20 / 40 / 60 mm. Copy of robodog_fwdback_k100lift_esp32 (unchanged) + lift 60.
  Same calibration (new home): thigh ~51 deg below horizontal; foot 10 mm in front of and 238 mm
  below the hip servo shaft (knee angle 100 deg).

  Commands (Serial Monitor 115200):
     stand | f | b | s | limp | show
     lift 20     normal (default)
     lift 40     knee bends ~10 deg more in the swing   - speed 1.5 or slower (enforced)
     lift 60     knee bends ~20 deg more in the swing   - speed 2.0 or slower (enforced)
                 CAUTION: front shins pass only ~8 mm from the chassis. Try slowly in the air first.
     Lift changes smoothly (one level per second), even while walking.
     speed X     cycle multiplier: 1.0 = 0.65 s ... 4.0 (minimum depends on lift, see above)
     calibration: sel N | on | off | +10 -10 +1 -1 | nudge | flip | save
  Safety: servos limp until a command; BOOT button = all limp; walking auto-stops after 60 s.
*/
#include <Arduino.h>
#include <Preferences.h>
#include "esp_arduino_version.h"
#include "gait_tables_k100_lift3.h"

// ---------------- hardware settings ----------------
// PWM wiring (from the robot's wiring table):
//   Front Left  : hip GPIO 25, knee GPIO 26      Front Right : hip GPIO 32, knee GPIO 33
//   Rear Left   : hip GPIO 16, knee GPIO 17      Rear Right  : hip GPIO 18, knee GPIO 19
// Index 0..7 (used by "sel N" and the saved calibration): FL hip, FL knee, FR hip, FR knee,
//                                                          RL hip, RL knee, RR hip, RR knee
const uint8_t PINS[8] = {25, 26, 32, 33, 16, 17, 18, 19};
const char*   NAMES[8] = {"FL hip", "FL knee", "FR hip", "FR knee", "RL hip", "RL knee", "RR hip", "RR knee"};
const float US_MIN = 500.0f, US_MAX = 2500.0f, RANGE_DEG = 180.0f;
bool LEFT_LEG[4] = {true, false, true, false};   // legs FL, FR, RL, RR  (diagonal pairs FL+RR and FR+RL)
const uint8_t ESTOP_PIN = 0;
const float WALK_MAX_S = 60.0f;          // auto-stop
const float BLEND_S = 1.0f, NUDGE_RAD = 0.10f, BASE_PERIOD_S = 0.65f, STEP_RATE_MM_S = 80.0f;

// ---------------- state ----------------
const float US_PER_RAD = (US_MAX - US_MIN) / (RANGE_DEG * PI / 180.0f);
const uint32_t PWM_FREQ = 50, PWM_BITS = 14;
Preferences prefs;
float standUs[8]; int8_t dir[8]; bool mirrorLR = false;
bool active[8] = {false};
float cmdDelta[8] = {0};
enum Mode { LIMP, HOLD, BLEND_IN, TROT, BLEND_OUT, NUDGE } mode = LIMP;
float speedScale = 1.5f;
float liftNow = 0.0f, liftTarget = 0.0f;          // 0 = 20 mm, 1 = 40 mm, 2 = 60 mm lift
const float LIFT_RATE = 1.0f;                    // one level per second
const float MIN_SPEED_FOR_LIFT[3] = {1.0f, 1.5f, 2.0f};   // servo speed limit
float minSpeed() { int lv = (int)ceilf(fmaxf(liftNow, liftTarget) - 1e-3f); return MIN_SPEED_FOR_LIFT[constrain(lv, 0, 2)]; }
float phase = 0, modeT = 0;
float blendFrom[8];
float stepNow[2] = {60, 60}, stepTarget[2] = {60, 60};   // [left, right] mm
int sel = 0;
String line;
float walkT = 0;

// ---------------- PWM ----------------
void pwmInit(int i) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(PINS[i], PWM_FREQ, PWM_BITS);
#else
  ledcSetup(i, PWM_FREQ, PWM_BITS); ledcAttachPin(PINS[i], i);
#endif
}
void pwmRaw(int i, uint32_t duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(PINS[i], duty);
#else
  ledcWrite(i, duty);
#endif
}
void writeUs(int i, float us) { us = constrain(us, US_MIN, US_MAX); pwmRaw(i, (uint32_t)(us * ((1 << PWM_BITS) - 1) / 20000.0f)); }
void setDelta(int i, float d) {
  d = constrain(d, DELTA_MIN[i], DELTA_MAX[i]);
  cmdDelta[i] = d; active[i] = true;
  writeUs(i, standUs[i] + dir[i] * US_PER_RAD * d);
}
void limp(int i) { active[i] = false; pwmRaw(i, 0); }
void limpAll() { for (int i = 0; i < 8; i++) limp(i); mode = LIMP; }

// ---------------- gait ----------------
float liftSet(int set, int s, int a, int b, float f, int i) {
  const float (*G)[GAIT_N][8] = set == 0 ? GAIT_L20 : (set == 1 ? GAIT_L40 : GAIT_L60);
  return G[s][a][i] * (1 - f) + G[s][b][i] * f;
}
float tableAt(int s, int i, float ph) {             // blends the two nearest lift sets
  float x = ph * GAIT_N; int a = (int)x % GAIT_N, b = (a + 1) % GAIT_N; float f = x - floorf(x);
  int lo = constrain((int)floorf(liftNow), 0, 1);
  float w = constrain(liftNow - lo, 0.0f, 1.0f);
  return liftSet(lo, s, a, b, f, i) * (1 - w) + liftSet(lo + 1, s, a, b, f, i) * w;
}
float gaitAt(int i, float ph, float stepMm) {
  stepMm = constrain(stepMm, STEP_MM[0], STEP_MM[N_STEPS - 1]);
  int s = 0;
  while (s < N_STEPS - 2 && stepMm > STEP_MM[s + 1]) s++;
  float a = (stepMm - STEP_MM[s]) / (STEP_MM[s + 1] - STEP_MM[s]);
  return tableAt(s, i, ph) * (1 - a) + tableAt(s + 1, i, ph) * a;
}
int sideOf(int servo) { bool left = LEFT_LEG[servo / 2]; if (mirrorLR) left = !left; return left ? 0 : 1; }
float smooth(float t) { t = constrain(t, 0.0f, 1.0f); return 0.5f - 0.5f * cosf(PI * t); }

bool allOn() { for (int i = 0; i < 8; i++) if (!active[i]) return false; return true; }
void standUp() { for (int i = 0; i < 8; i++) setDelta(i, 0); mode = HOLD; Serial.println("Standing pose."); }
void walk(float l, float r) {                 // request walking with these step lengths
  stepTarget[0] = l; stepTarget[1] = r;
  if (mode == HOLD || mode == BLEND_OUT) {
    if (!allOn()) return;
    stepNow[0] = l; stepNow[1] = r;
    for (int i = 0; i < 8; i++) blendFrom[i] = cmdDelta[i];
    mode = BLEND_IN; modeT = 0; phase = 0;
  }
}
void stopWalking() {
  if (mode == TROT || mode == BLEND_IN) { for (int i = 0; i < 8; i++) blendFrom[i] = cmdDelta[i]; mode = BLEND_OUT; modeT = 0; }
}

// ---------------- calibration storage (same keys as v1/v2) ----------------
void loadCal() {
  prefs.begin("robodog", true);
  for (int i = 0; i < 8; i++) {
    standUs[i] = prefs.getFloat(("s" + String(i)).c_str(), 1500.0f);
    dir[i] = prefs.getChar(("d" + String(i)).c_str(), 1);
  }
  mirrorLR = prefs.getBool("mirror", false);
  prefs.end();
}
void saveCal() {
  prefs.begin("robodog", false);
  for (int i = 0; i < 8; i++) { prefs.putFloat(("s" + String(i)).c_str(), standUs[i]); prefs.putChar(("d" + String(i)).c_str(), dir[i]); }
  prefs.putBool("mirror", mirrorLR);
  prefs.end();
  Serial.println("Calibration saved to flash.");
}

// ---------------- serial ----------------
void show() {
  Serial.printf("mode %d | cycle %.2f s | foot lift %.0f mm | steps L %.0f R %.0f mm (target %.0f)\n",
                mode, BASE_PERIOD_S * speedScale, 20.0f + 20.0f * liftNow, stepNow[0], stepNow[1], stepTarget[0]);
  for (int i = 0; i < 8; i++)
    Serial.printf("  %d %-8s pin %2d  stand %7.1f us  dir %+d  side %s  %s\n", i, NAMES[i], PINS[i], standUs[i], dir[i],
                  sideOf(i) == 0 ? "L" : "R", active[i] ? "ON" : "limp");
}
void help() {
  Serial.println(F(
    "\nstand | f (forward) | b (backward) | s (stop) | speed X | lift 20 | lift 40 | lift 60 | limp | show\n"
    "calibration: sel N | on | off | +10 -10 +1 -1 | nudge | flip | save\n"));
}
void command(String c) {
  c.trim();
  if (!c.length()) return;
  if (c == "help") help();
  else if (c == "show") show();
  else if (c.startsWith("sel ")) { int n = c.substring(4).toInt(); if (n >= 0 && n < 8) sel = n; Serial.printf("Selected %d %s\n", sel, NAMES[sel]); }
  else if (c == "on") { setDelta(sel, 0); if (mode == LIMP) mode = HOLD; Serial.printf("%s ON at %.1f us\n", NAMES[sel], standUs[sel]); }
  else if (c == "off") { limp(sel); Serial.printf("%s limp\n", NAMES[sel]); }
  else if (c[0] == '+' || c[0] == '-') {
    standUs[sel] = constrain(standUs[sel] + c.toInt(), US_MIN, US_MAX);
    if (active[sel]) setDelta(sel, 0);
    Serial.printf("%s stand pulse %.1f us\n", NAMES[sel], standUs[sel]);
  }
  else if (c == "flip") { dir[sel] = -dir[sel]; Serial.printf("%s dir %+d\n", NAMES[sel], dir[sel]); }
  else if (c == "nudge") {
    if (!active[sel]) { Serial.println("Turn the servo on first (on)."); return; }
    mode = NUDGE; modeT = 0;
    Serial.println(sel % 2 == 0 ? "Expected (knee limp): knee joint ~11 mm BACKWARD, ~10 mm UP. Opposite? flip" : "Expected: foot ~9 mm BACKWARD, ~7 mm DOWN. Opposite? flip");
  }
  else if (c == "save") saveCal();
  else if (c == "mirror") { mirrorLR = !mirrorLR; Serial.printf("mirror %d (save to keep)\n", mirrorLR); }
  else if (c == "stand") standUp();
  else if (c == "limp") { limpAll(); Serial.println("All servos limp."); }
  else if (c == "f" || c == "forward") { walk(60, 60); walkT = 0; Serial.println(allOn() ? "Forward" : "Type stand first"); }
  else if (c == "b" || c == "back")    { walk(-60, -60); walkT = 0; Serial.println(allOn() ? "Backward" : "Type stand first"); }
  else if (c.startsWith("speed ")) {
    float lo = MIN_SPEED_FOR_LIFT[constrain((int)roundf(liftTarget), 0, 2)];
    speedScale = constrain(c.substring(6).toFloat(), lo, 4.0f);
    Serial.printf("Cycle %.2f s%s\n", BASE_PERIOD_S * speedScale, (lo > 1.0f && speedScale == lo) ? " (minimum for this lift)" : "");
  }
  else if (c == "lift 20" || c == "lift 40" || c == "lift 60") {
    int lv = c == "lift 20" ? 0 : (c == "lift 40" ? 1 : 2);
    if (speedScale < MIN_SPEED_FOR_LIFT[lv]) {
      speedScale = MIN_SPEED_FOR_LIFT[lv];
      Serial.printf("Speed set to %.1f (cycle %.2f s) for this lift\n", speedScale, BASE_PERIOD_S * speedScale);
    }
    liftTarget = lv;
    Serial.printf("Foot lift -> %d mm%s\n", 20 + 20 * lv, lv == 2 ? "  (CAUTION: ~8 mm shin-chassis clearance)" : "");
  }
  else if (c == "s" || c == "stop") { stopWalking(); Serial.println("Stop"); }
  else Serial.println("Unknown command - type help");
}

// ---------------- main ----------------
void setup() {
  Serial.begin(115200);
  pinMode(ESTOP_PIN, INPUT_PULLUP);
  for (int i = 0; i < 8; i++) { pwmInit(i); pwmRaw(i, 0); }
  loadCal();
  delay(300);
  Serial.println("\nrobodog forward/backward NEW HOME k100 + LIFT 20/40/60 (serial) - servos LIMP. Type stand, then f / b / s. Type help.");
  show();
}

void loop() {
  static uint32_t last = micros();
  if (digitalRead(ESTOP_PIN) == LOW && mode != LIMP) { limpAll(); Serial.println("E-STOP: all servos limp."); }
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') { command(line); line = ""; } else line += ch;
  }
  uint32_t now = micros();
  if (now - last < 10000) return;                 // 100 Hz
  float dt = (now - last) * 1e-6f; last = now;
  modeT += dt;

  for (int s = 0; s < 2; s++) { float e = stepTarget[s] - stepNow[s], m = STEP_RATE_MM_S * dt; stepNow[s] += constrain(e, -m, m); }
  { float e = liftTarget - liftNow, m = LIFT_RATE * dt; liftNow += constrain(e, -m, m); }

  switch (mode) {
    case BLEND_IN: {
      float b = smooth(modeT / BLEND_S);
      for (int i = 0; i < 8; i++) setDelta(i, blendFrom[i] + (gaitAt(i, 0, stepNow[sideOf(i)]) - blendFrom[i]) * b);
      if (modeT >= BLEND_S) { mode = TROT; phase = 0; }
      break;
    }
    case TROT:
      walkT += dt;
      if (walkT > WALK_MAX_S) { stopWalking(); Serial.println("(auto-stop after 60 s)"); }
      phase += dt / (BASE_PERIOD_S * speedScale);
      phase -= floorf(phase);
      for (int i = 0; i < 8; i++) setDelta(i, gaitAt(i, phase, stepNow[sideOf(i)]));
      break;
    case BLEND_OUT: {
      float b = smooth(modeT / BLEND_S);
      for (int i = 0; i < 8; i++) setDelta(i, blendFrom[i] * (1 - b));
      if (modeT >= BLEND_S) { mode = HOLD; }
      break;
    }
    case NUDGE:
      setDelta(sel, modeT < 1.5f ? NUDGE_RAD * smooth(modeT / 0.4f) : NUDGE_RAD * (1 - smooth((modeT - 1.5f) / 0.4f)));
      if (modeT > 2.0f) { setDelta(sel, 0); mode = HOLD; Serial.println("Nudge done."); }
      break;
    default: break;
  }
}
