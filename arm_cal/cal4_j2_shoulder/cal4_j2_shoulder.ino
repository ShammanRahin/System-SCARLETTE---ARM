// CAL 4: shoulder J2 (DRV8825 stepper STEP25 DIR26 EN27, AS5600 on the joint via mux channel 2).
// Serial Monitor: 115200 baud, line ending = Newline.
// Commands: check mux<n> z p + - s<deg> m<deg> h x | sgn stepcal spd<value> speedtest dir lo hi calc
// SAFETY: support the arm by hand during first tests. Release (x) lets it drop.

#include <Wire.h>
#include <Preferences.h>

const uint8_t MUXA = 0x73, AS = 0x36;
const int STEP_PIN = 25, DIR_PIN = 26, EN_PIN = 27;
Preferences prefs;
uint8_t muxCh = 2;
float spd = 171.74f;
float zeroDeg = 0;
int sgn = -1;
int dirSim = 0;
float lo = NAN, hi = NAN, jogDeg = 2;
bool askDir = false;
float recommendSps = 0;
uint8_t lastErr = 0, lastStatus = 0;

float wrap180(float a) { while (a > 180) a -= 360; while (a < -180) a += 360; return a; }

bool readAngle(float &deg) {
  lastErr = 0;
  Wire.beginTransmission(MUXA); Wire.write(1 << muxCh);
  if (Wire.endTransmission()) { lastErr = 1; return false; }
  Wire.beginTransmission(AS); Wire.write(0x0B);
  if (Wire.endTransmission(false)) { lastErr = 2; return false; }
  if (Wire.requestFrom(AS, (uint8_t)1) != 1) { lastErr = 2; return false; }
  lastStatus = Wire.read();
  if (!(lastStatus & 0x20)) { lastErr = 3; return false; }
  Wire.beginTransmission(AS); Wire.write(0x0C);
  if (Wire.endTransmission(false)) { lastErr = 2; return false; }
  if (Wire.requestFrom(AS, (uint8_t)2) != 2) { lastErr = 2; return false; }
  uint8_t hiB = Wire.read(); uint8_t loB = Wire.read();
  uint16_t r = (((uint16_t)hiB << 8) | loB) & 0x0FFF;
  deg = r * 360.0f / 4096.0f;
  return true;
}
bool readRetry(float &d) { for (int i = 0; i < 4; i++) { if (readAngle(d)) return true; delay(5); } return false; }
bool hwAngle(float &h) { float a; if (!readRetry(a)) return false; h = wrap180(a - zeroDeg); return true; }

void enable(bool on) { digitalWrite(EN_PIN, on ? LOW : HIGH); }

void stepMove(long n, float sps) {
  enable(true);
  digitalWrite(DIR_PIN, n >= 0 ? HIGH : LOW);
  delayMicroseconds(20);
  long cnt = labs(n);
  const float minS = 300;
  float cur = minS;
  for (long i = 0; i < cnt; i++) {
    long remain = cnt - i;
    if (cur < sps) cur += 6; else cur = sps;
    float lim = minS + remain * 6.0f;
    float use = fmaxf(minS, fminf(cur, lim));
    use = fminf(use, fmaxf(sps, minS));
    uint32_t half = (uint32_t)(500000.0f / use);
    digitalWrite(STEP_PIN, HIGH); delayMicroseconds(half);
    digitalWrite(STEP_PIN, LOW);  delayMicroseconds(half);
    if ((i & 255) == 0) yield();
  }
  delay(250);
}

void check() {
  float a;
  if (readRetry(a)) { Serial.printf("sensor OK (mux %d), raw %.2f deg, %.2f from zero\n", muxCh, a, wrap180(a - zeroDeg)); return; }
  if (lastErr == 1) Serial.println("mux 0x73 NOT answering: power, jammed bus, or SDA/SCL wiring. Power cycle.");
  else if (lastErr == 2) Serial.printf("mux OK but AS5600 on channel %d NOT answering: check that sensor's 4 wires.\n", muxCh);
  else Serial.printf("AS5600 answers but NO MAGNET detected (status 0x%02X): magnet missing, too far or off-centre.\n", lastStatus);
}
void showPos() { float h; if (hwAngle(h)) Serial.printf("  angle %.2f deg from zero\n", h); else Serial.println("  sensor lost"); }

void jog(int sign) {
  float h0, h1;
  if (!hwAngle(h0)) { Serial.println("sensor lost"); return; }
  stepMove((long)(sign * jogDeg * spd * sgn), 600);
  if (!hwAngle(h1)) { Serial.println("sensor lost"); return; }
  Serial.printf("  angle %.2f (moved %+.2f deg, asked %+.1f)\n", h1, wrap180(h1 - h0), sign * jogDeg);
}

bool goTo(float target) {
  for (int it = 0; it < 15; it++) {
    float h;
    if (!hwAngle(h)) { Serial.println("sensor lost"); return false; }
    float err = target - h;
    if (fabsf(err) < 0.3f) { Serial.printf("  at %.2f deg (error %.2f)\n", h, err); return true; }
    stepMove((long)(err * spd * sgn), fminf(fabsf(err) * 150 + 300, 1200));
  }
  showPos();
  Serial.println("  could not settle (stall or end stop?)");
  return false;
}

void sgnTest() {
  float h0, h1;
  if (!hwAngle(h0)) { Serial.println("sensor lost"); return; }
  stepMove(800, 500);
  if (!hwAngle(h1)) { Serial.println("sensor lost"); return; }
  float d = wrap180(h1 - h0);
  Serial.printf("  800 steps DIR=HIGH moved %+.2f deg\n", d);
  stepMove(-800, 500);
  if (fabsf(d) < 1.0f) { Serial.println("  no movement measured: motor not energized, current too low, or sensor not on the joint"); return; }
  sgn = d > 0 ? 1 : -1;
  prefs.putInt("sgn", sgn);
  Serial.printf("  step direction sign = %d (saved)\n", sgn);
}

void stepCal() {
  float h[5];
  Serial.println("stepcal: needs about 20 deg of free travel; support the arm");
  stepMove(300L * sgn, 400);
  if (!hwAngle(h[0])) { Serial.println("sensor lost"); return; }
  for (int i = 1; i <= 4; i++) {
    stepMove(600L * sgn, 400);
    if (!hwAngle(h[i])) { Serial.println("sensor lost"); return; }
    float seg = wrap180(h[i] - h[i - 1]);
    Serial.printf("  segment %d: 600 steps -> %.2f deg (%.1f steps/deg)\n", i, seg, 600.0f / fabsf(seg));
  }
  stepMove(-2700L * sgn, 400);
  float total = fabsf(wrap180(h[4] - h[1]));
  if (total < 2.0f) { Serial.println("  too little movement, cannot calibrate"); return; }
  float s = 1800.0f / total;
  Serial.printf("  steps per degree = %.2f over the last 1800 steps (NOT saved yet; type spd%.1f to save it)\n", s, s);
}

void speedTest() {
  float rates[] = {600, 1000, 1400, 1800, 2200};
  float goodMax = 0;
  Serial.println("speed test: +-10 deg moves, the arm must be free to move that far");
  goTo(0);
  for (float r : rates) {
    float h0, h1, h2;
    if (!hwAngle(h0)) { Serial.println("sensor lost"); return; }
    long n = (long)(10 * spd);
    stepMove(n * sgn, r);
    if (!hwAngle(h1)) return;
    stepMove(-n * sgn, r);
    if (!hwAngle(h2)) return;
    float got1 = fabsf(wrap180(h1 - h0)), back = fabsf(wrap180(h1 - h2));
    float lost = fabsf(10 - got1) + fabsf(10 - back);
    Serial.printf("  %4.0f sps: out %.2f back %.2f deg -> lost %.2f deg %s\n", r, got1, back, lost, lost < 0.8f ? "OK" : "LOSING STEPS");
    if (lost < 0.8f) goodMax = r; else break;
    goTo(0);
  }
  goTo(0);
  recommendSps = goodMax * 0.7f;
  Serial.printf("RESULT: reliable up to %.0f sps. Recommended max_speed for J2: %.1f deg/s (70%% margin)\n", goodMax, recommendSps / spd);
}

void handle(String s) {
  if (askDir) {
    if (s == "y" || s == "n") { dirSim = (s == "y") ? 1 : -1; askDir = false; Serial.printf("direction saved: dir %d\n", dirSim); goTo(0); }
    else Serial.println("answer y or n");
    return;
  }
  if (s == "check") { check(); return; }
  if (s.startsWith("spd")) { float v = s.substring(3).toFloat(); if (v > 50 && v < 400) { spd = v; prefs.putFloat("spd", spd); Serial.printf("steps per degree = %.2f (saved)\n", spd); } else Serial.println("spd 50..400"); return; }
  if (s == "p") { showPos(); return; }
  if (s.startsWith("mux")) { muxCh = constrain(s.substring(3).toInt(), 0, 7); prefs.putUChar("mux", muxCh); check(); return; }
  if (s == "z") { float a; if (readRetry(a)) { zeroDeg = a; prefs.putFloat("zero", zeroDeg); Serial.printf("zero set (raw %.2f, saved)\n", a); } else Serial.println("sensor lost"); return; }
  if (s == "+") { jog(1); return; }
  if (s == "-") { jog(-1); return; }
  if (s[0] == 's' && s.length() > 1 && (isDigit(s[1]) || s[1] == '.')) { jogDeg = constrain(s.substring(1).toFloat(), 0.2f, 10.0f); Serial.printf("jog size %.1f deg\n", jogDeg); return; }
  if (s[0] == 'm' && s.length() > 1 && (isDigit(s[1]) || s[1] == '-' || s[1] == '.')) { goTo(constrain(s.substring(1).toFloat(), -60, 60)); return; }
  if (s == "h") { enable(true); Serial.println("holding"); return; }
  if (s == "x") { enable(false); Serial.println("released (arm can drop!)"); return; }
  if (s == "sgn") { sgnTest(); return; }
  if (s == "stepcal") { stepCal(); return; }
  if (s == "speedtest") { speedTest(); return; }
  if (s == "dir") { goTo(10); Serial.println("Did the upper arm tip go UP?  y / n"); askDir = true; return; }
  if (s == "lo" || s == "hi") { float h; if (!hwAngle(h)) { Serial.println("sensor lost"); return; } if (s == "lo") lo = h; else hi = h; Serial.printf("%s = %.1f deg\n", s.c_str(), h); return; }
  if (s == "calc") {
    if (dirSim == 0 || isnan(lo) || isnan(hi)) { Serial.println("need: dir, lo and hi first"); return; }
    float q1 = dirSim * lo, q2 = dirSim * hi;
    Serial.printf("  J2:\n    dir: %d\n    zero_offset: 0\n    min: %.1f\n    max: %.1f\n    max_speed: %.1f\n    enabled: true\n",
                  dirSim, fminf(q1, q2), fmaxf(q1, q2), recommendSps > 0 ? recommendSps / spd : 10.0f);
    Serial.printf("  j2: {steps_per_deg: %.2f, sgn: %d}\n", spd, sgn);
    Serial.println("(zero, spd, sgn and mux are already saved on the ESP32)");
    return;
  }
  Serial.println("check mux<n> z p + - s<deg> m<deg> h x | sgn stepcal spd<value> speedtest dir lo hi calc");
}

void setup() {
  Serial.begin(115200);
  pinMode(STEP_PIN, OUTPUT); pinMode(DIR_PIN, OUTPUT); pinMode(EN_PIN, OUTPUT);
  digitalWrite(STEP_PIN, LOW); digitalWrite(DIR_PIN, LOW); digitalWrite(EN_PIN, HIGH);
  Wire.begin(21, 22); Wire.setClock(100000);
  prefs.begin("j2", false);
  zeroDeg = prefs.getFloat("zero", 0); spd = prefs.getFloat("spd", 171.74f);
  sgn = prefs.getInt("sgn", -1); muxCh = prefs.getUChar("mux", 2);
  delay(300);
  Serial.printf("CAL 4 shoulder J2. saved: steps/deg %.2f, sgn %d, mux %d. Motor is released: support the arm, then h.\n", spd, sgn, muxCh);
  check();
}

void loop() {
  if (!Serial.available()) return;
  String s = Serial.readStringUntil('\n'); s.trim(); s.toLowerCase();
  if (s.length()) handle(s);
}