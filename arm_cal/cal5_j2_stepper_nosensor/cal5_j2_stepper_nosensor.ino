// CAL 5: shoulder J2 stepper WITHOUT the sensor (open loop: position = counted steps).
// DRV8825 STEP25 DIR26 EN27. Serial Monitor 115200 baud, line ending = Newline.
// Commands: h x | +<deg> -<deg> (relative) | g<deg> (go to) | z (set zero here) | p
//           spd<steps/deg> sps<steps/s> | flip | dir | lo hi calc | test
// SAFETY: support the arm. x (release) lets it drop. The position is only counted, so it is
// lost on reset and wrong if the motor ever skips steps: re-zero (z) after any stall or reboot.

#include <Preferences.h>

const int STEP_PIN = 25, DIR_PIN = 26, EN_PIN = 27;
Preferences prefs;
float spd = 178.47f;      // steps per degree at the joint
float sps = 600;          // cruise speed, steps per second
int flipDir = 1;          // +1 or -1: swaps which way positive degrees turn
long pos = 0;             // counted steps from zero
int dirSim = 0;
float loD = NAN, hiD = NAN;
bool askDir = false;

void enable(bool on) { digitalWrite(EN_PIN, on ? LOW : HIGH); }

void stepMove(long n, float rate) {
  enable(true);
  digitalWrite(DIR_PIN, (n * flipDir) >= 0 ? HIGH : LOW);
  delayMicroseconds(20);
  long cnt = labs(n);
  const float minS = 300;
  float cur = minS;
  for (long i = 0; i < cnt; i++) {
    long remain = cnt - i;
    if (cur < rate) cur += 6; else cur = rate;
    float lim = minS + remain * 6.0f;
    float use = fmaxf(minS, fminf(cur, lim));
    use = fminf(use, fmaxf(rate, minS));
    uint32_t half = (uint32_t)(500000.0f / use);
    digitalWrite(STEP_PIN, HIGH); delayMicroseconds(half);
    digitalWrite(STEP_PIN, LOW);  delayMicroseconds(half);
    if ((i & 255) == 0) yield();
  }
  pos += n;
  delay(200);
}

float posDeg() { return pos / spd; }
void show() { Serial.printf("  position %.2f deg (%ld steps from zero)\n", posDeg(), pos); }
void goDeg(float d) { stepMove((long)(d * spd) - pos, sps); show(); }

void handle(String s) {
  if (askDir) {
    if (s == "y" || s == "n") {
      dirSim = (s == "y") ? 1 : -1; askDir = false;
      Serial.printf("direction saved: dir %d\n", dirSim); goDeg(0);
    } else Serial.println("answer y or n");
    return;
  }
  if (s == "h") { enable(true); Serial.println("holding"); return; }
  if (s == "x") { enable(false); Serial.println("released (arm can drop!)"); return; }
  if (s == "z") { pos = 0; Serial.println("zero set here"); return; }
  if (s == "p") { show(); return; }
  if (s == "flip") { flipDir = -flipDir; prefs.putInt("flip", flipDir); Serial.printf("positive degrees now turn the other way (flip %d, saved)\n", flipDir); return; }
  if (s.startsWith("spd")) { float v = s.substring(3).toFloat(); if (v > 50 && v < 400) { spd = v; prefs.putFloat("spd", spd); Serial.printf("steps/deg = %.2f (saved)\n", spd); } else Serial.println("spd 50..400"); return; }
  if (s.startsWith("sps")) { float v = s.substring(3).toFloat(); if (v >= 300 && v <= 2200) { sps = v; Serial.printf("speed %.0f steps/s\n", sps); } else Serial.println("sps 300..2200"); return; }
  if ((s[0] == '+' || s[0] == '-') && s.length() > 1) { float d = s.substring(1).toFloat(); if (d > 0 && d <= 30) { stepMove((long)(d * spd) * (s[0] == '+' ? 1 : -1), sps); show(); } else Serial.println("1..30 deg per move"); return; }
  if (s[0] == 'g' && s.length() > 1) { goDeg(constrain(s.substring(1).toFloat(), -90, 90)); return; }
  if (s == "dir") { goDeg(10); Serial.println("Did the upper arm tip go UP?  y / n"); askDir = true; return; }
  if (s == "lo") { loD = posDeg(); Serial.printf("lo = %.1f deg\n", loD); return; }
  if (s == "hi") { hiD = posDeg(); Serial.printf("hi = %.1f deg\n", hiD); return; }
  if (s == "test") {
    Serial.println("test: +20, -20 deg and back; the arm must be free to move 20 deg");
    goDeg(20); goDeg(-20); goDeg(0);
    Serial.println("Did it return to exactly where it started? If it is off, lower sps or raise the DRV8825 current.");
    return;
  }
  if (s == "calc") {
    if (dirSim == 0 || isnan(loD) || isnan(hiD)) { Serial.println("need: dir, lo and hi first"); return; }
    float q1 = dirSim * loD, q2 = dirSim * hiD;
    Serial.printf("  J2:\n    dir: %d\n    zero_offset: 0\n    min: %.1f\n    max: %.1f\n    max_speed: %.1f\n    enabled: true\n",
                  dirSim, fminf(q1, q2), fmaxf(q1, q2), sps * 0.7f / spd);
    Serial.printf("  j2: {steps_per_deg: %.2f, sgn: %d}\n", spd, flipDir);
    return;
  }
  Serial.println("h x | +<deg> -<deg> | g<deg> | z p | spd<n> sps<n> | flip dir lo hi calc test");
}

void setup() {
  Serial.begin(115200);
  pinMode(STEP_PIN, OUTPUT); pinMode(DIR_PIN, OUTPUT); pinMode(EN_PIN, OUTPUT);
  digitalWrite(STEP_PIN, LOW); digitalWrite(DIR_PIN, LOW); digitalWrite(EN_PIN, HIGH);
  prefs.begin("j2n", false);
  spd = prefs.getFloat("spd", 178.47f);
  flipDir = prefs.getInt("flip", 1);
  delay(300);
  Serial.printf("CAL 5 shoulder stepper, NO sensor. steps/deg %.2f, flip %d. Motor released: support the arm, then h.\n", spd, flipDir);
}

void loop() {
  if (!Serial.available()) return;
  String s = Serial.readStringUntil('\n'); s.trim(); s.toLowerCase();
  if (s.length()) handle(s);
}
