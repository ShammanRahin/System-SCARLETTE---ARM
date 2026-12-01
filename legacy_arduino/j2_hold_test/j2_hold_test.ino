// J2 shoulder test: NEMA17 + DRV8825 with AS5600 feedback on the shoulder axis.
// Serial Monitor: 115200 baud, line ending = Newline.
//
//   cal      calibrate: finds direction and steps-per-degree by moving a little each way
//   z        set the current position as 0 degrees (saved)
//   <number> go to that angle in degrees from zero and hold it   (30, -15.5, 0 ...)
//   h / x    hold the motor energized / release it
//   s<n>     raw move of n motor steps, no feedback (s100, s-100)
//   m<n>     choose the mux channel of the shoulder AS5600 (auto-detected at start)
//   v<sps>   top step speed (default 600)     g<k> correction gain 0.2-1.0 (default 0.7)
//   p        print angle, target and error
//
// No angle limits are applied. Keep the arm clear before running cal.

#include <Wire.h>
#include <Preferences.h>

const uint8_t MUX = 0x73, AS = 0x36;
const int STEP_PIN = 25, DIR_PIN = 26, EN_PIN = 27;
const float STEPS_PER_REV = 3200;   // 200 x 16 (1/16 microstep)
const bool  INVERT = false;         // flips the DIR pin sense (calibration finds the angle direction itself)
const long  MAXBURST = 150;         // most steps in one correction

Preferences prefs;
int   muxCh = -1;
float stepsPerDeg = 0;              // motor steps per degree of shoulder (from cal)
int   sgn = 1;                      // +1: positive steps increase the sensor angle
float zeroDeg = 0, cur = 0, target = 0;
bool  active = false, holdOn = true, reported = false;
float speedSps = 600, kpGain = 0.7;
long  moveSteps = 0; float moveLimit = 0;

float wrap180(float a) { while (a > 180) a -= 360; while (a < -180) a += 360; return a; }

bool selectMux(int ch) {
  Wire.beginTransmission(MUX); Wire.write(1 << ch);
  return Wire.endTransmission() == 0;
}

bool readAS(int ch, float &deg, uint8_t &st) {
  if (!selectMux(ch)) return false;
  Wire.beginTransmission(AS); Wire.write(0x0B);
  if (Wire.endTransmission(false)) return false;
  if (Wire.requestFrom(AS, (uint8_t)1) != 1) return false;
  st = Wire.read();
  if (!(st & 0x20)) return false;                       // magnet not detected
  Wire.beginTransmission(AS); Wire.write(0x0C);
  if (Wire.endTransmission(false)) return false;
  if (Wire.requestFrom(AS, (uint8_t)2) != 2) return false;
  uint16_t r = ((uint16_t)Wire.read() << 8) | Wire.read();
  r &= 0x0FFF;
  deg = r * 360.0f / 4096.0f;
  return true;
}

bool getAngle(float &a) {
  uint8_t st;
  for (int i = 0; i < 3; i++) { if (muxCh >= 0 && readAS(muxCh, a, st)) return true; delay(5); }
  return false;
}

void stepBurst(long n, float sps) {
  if (!n) return;
  bool fwd = n > 0;
  digitalWrite(DIR_PIN, (fwd != INVERT) ? HIGH : LOW);
  digitalWrite(EN_PIN, LOW);
  delayMicroseconds(50);
  long total = labs(n);
  float base = 1000000.0f / sps;
  for (long i = 0; i < total; i++) {
    float iv = base, ramp = 2000.0f - i * 120.0f;      // gentle start
    if (ramp > iv) iv = ramp;
    digitalWrite(STEP_PIN, HIGH); delayMicroseconds(5); digitalWrite(STEP_PIN, LOW);
    delayMicroseconds((uint32_t)iv - 5);
  }
  if (!holdOn) digitalWrite(EN_PIN, HIGH);
}

void findMux() {
  muxCh = -1;
  Serial.print("AS5600 found on mux channel(s):");
  for (int ch = 0; ch < 7; ch++) {                      // channel 7 is the base servo's sensor
    if (!selectMux(ch)) continue;
    Wire.beginTransmission(AS);
    if (Wire.endTransmission() == 0) { Serial.printf(" %d", ch); if (muxCh < 0) muxCh = ch; }
  }
  if (muxCh < 0) Serial.println(" none (use m<n>)");
  else Serial.printf("  -> using %d\n", muxCh);
}

void calibrate() {
  if (muxCh < 0) { Serial.println("no sensor channel - use m<n>"); return; }
  active = false;
  float a0;
  if (!getAngle(a0)) { Serial.println("cannot read the sensor (magnet?)"); return; }
  Serial.println("calibrating - the shoulder will move a little each way");
  long n = 200;
  float d = 0, back = 0, a1 = 0, a2 = 0;
  for (int t = 0; t < 5; t++) {
    stepBurst(n, 400); delay(500);
    if (!getAngle(a1)) { Serial.println("lost sensor"); return; }
    d = wrap180(a1 - a0);
    stepBurst(-n, 400); delay(500);
    if (!getAngle(a2)) { Serial.println("lost sensor"); return; }
    back = wrap180(a2 - a1);
    Serial.printf("  %ld steps -> %.2f deg   back %.2f deg   residual %.2f deg\n", n, d, back, wrap180(a2 - a0));
    if (fabsf(d) >= 3.0f) break;
    a0 = a2; n *= 2; if (n > 3200) break;
  }
  if (fabsf(d) < 3.0f) {
    Serial.println("FAILED: the sensor barely changes when the motor moves. Is the magnet on the shoulder axis, and is the motor turning?");
    return;
  }
  sgn = d > 0 ? 1 : -1;
  stepsPerDeg = n / ((fabsf(d) + fabsf(back)) / 2.0f);
  prefs.putFloat("spd", stepsPerDeg);
  prefs.putInt("sgn", sgn);
  Serial.printf("RESULT: %.2f steps per degree, direction %d, implied reduction about %.1f : 1\n",
                stepsPerDeg, sgn, stepsPerDeg * 360.0f / STEPS_PER_REV);
  Serial.println("Now move the shoulder to the position you want as 0 and type z, then type an angle.");
}

void setTarget(float t) {
  if (stepsPerDeg <= 0) { Serial.println("run cal first"); return; }
  float a;
  if (!getAngle(a)) { Serial.println("cannot read the sensor"); return; }
  cur = wrap180(a - zeroDeg);
  target = constrain(t, -180, 180);
  moveSteps = 0;
  moveLimit = fabsf(wrap180(target - cur)) * stepsPerDeg * 3.0f + 400;
  active = true; reported = false;
  Serial.printf("target %.2f  (now %.2f)\n", target, cur);
}

void control() {
  float a;
  if (!getAngle(a)) {
    if (active) { active = false; Serial.println("sensor lost - stopped correcting"); }
    return;
  }
  cur = wrap180(a - zeroDeg);
  if (!active) return;
  float err = wrap180(target - cur);
  float dead = fmaxf(0.3f, 3.0f / stepsPerDeg);
  if (fabsf(err) <= dead) {
    moveSteps = 0;
    if (!reported) { reported = true; Serial.printf("reached %.2f (error %.2f) - holding\n", cur, err); }
    return;
  }
  long n = lroundf(err * stepsPerDeg * sgn * kpGain);
  if (n == 0) n = (err * sgn > 0) ? 1 : -1;
  n = constrain(n, -MAXBURST, MAXBURST);
  moveSteps += labs(n);
  if (moveSteps > moveLimit) {
    active = false;
    Serial.printf("not converging (error %.2f deg) - blocked, losing steps, or wrong direction. Stopped.\n", err);
    return;
  }
  stepBurst(n, speedSps);
  delay(20);
}

void handleSerial() {
  if (!Serial.available()) return;
  String s = Serial.readStringUntil('\n'); s.trim(); s.toLowerCase();
  if (!s.length()) return;
  char c = s[0];
  if (s == "cal") { calibrate(); return; }
  if (c == '-' || c == '+' || c == '.' || isDigit(c)) { setTarget(s.toFloat()); return; }
  String v = s.substring(1);
  switch (c) {
    case 'z': { float a;
                if (getAngle(a)) { zeroDeg = a; prefs.putFloat("zero", zeroDeg); cur = 0; Serial.println("zero set here (saved)"); }
                else Serial.println("cannot read the sensor"); } break;
    case 'h': holdOn = true; digitalWrite(EN_PIN, LOW); Serial.println("hold ON"); break;
    case 'x': holdOn = false; active = false; digitalWrite(EN_PIN, HIGH); Serial.println("released (motor free)"); break;
    case 's': { long n = v.toInt(); float a0 = 0, a1 = 0; bool ok0 = getAngle(a0);
                stepBurst(n, 400); delay(300);
                bool ok1 = getAngle(a1);
                if (ok0 && ok1) Serial.printf("moved %ld steps, angle changed %.2f deg\n", n, wrap180(a1 - a0));
                else Serial.printf("moved %ld steps\n", n); } break;
    case 'm': muxCh = constrain(v.toInt(), 0, 7); prefs.putInt("mux", muxCh); Serial.printf("mux channel %d\n", muxCh); break;
    case 'v': speedSps = constrain(v.toFloat(), 100, 2000); Serial.printf("speed %.0f steps/s\n", speedSps); break;
    case 'g': kpGain = constrain(v.toFloat(), 0.1f, 1.0f); Serial.printf("gain %.2f\n", kpGain); break;
    case 'p': Serial.printf("angle %.2f   target %.2f   error %.2f   (%s)\n", cur, target, wrap180(target - cur), active ? "holding target" : "idle"); break;
    default: Serial.println("cal | z | <angle> | h | x | s<n> | m<n> | v<sps> | g<k> | p");
  }
}

void setup() {
  pinMode(EN_PIN, OUTPUT); digitalWrite(EN_PIN, HIGH);
  pinMode(STEP_PIN, OUTPUT); pinMode(DIR_PIN, OUTPUT);
  Serial.begin(115200);
  Wire.begin(21, 22); Wire.setClock(100000);
  prefs.begin("j2", false);
  zeroDeg = prefs.getFloat("zero", 0);
  stepsPerDeg = prefs.getFloat("spd", 0);
  sgn = prefs.getInt("sgn", 1);
  findMux();
  int saved = prefs.getInt("mux", -1);
  if (saved >= 0) { muxCh = saved; Serial.printf("using saved mux channel %d\n", muxCh); }
  digitalWrite(EN_PIN, LOW);                       // hold the shoulder
  float a;
  if (getAngle(a)) { cur = wrap180(a - zeroDeg); Serial.printf("shoulder angle %.2f deg\n", cur); }
  if (stepsPerDeg > 0) Serial.printf("calibrated: %.2f steps/deg, dir %d\n", stepsPerDeg, sgn);
  else Serial.println("not calibrated yet: type cal");
}

void loop() {
  handleSerial();
  static uint32_t last = 0;
  if (millis() - last >= 30) { last = millis(); control(); }
}
