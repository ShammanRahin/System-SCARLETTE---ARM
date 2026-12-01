// CAL 3: base J1 (continuous 360 servo on PCA CH15, AS5600 on mux channel 7).
// Finds the servo's stop pulse and dead zone, direction, zero (straight ahead) and travel limits,
// then prints a yaml block. Serial Monitor: 115200 baud, line ending = Newline.
// Saved on the ESP32 (used by the main firmware): stopUs, minD, sgn, zero.
//
//   check      sensor status and angle (magnet must be OK)
//   autocal    finds the dead zone / stop pulse / drive direction.  THE BASE WILL TURN SLOWLY - keep the arm and
//              cables clear. It aborts if the base turns more than 90 degrees in total.
//   stop<us>   set the stop pulse by hand (before autocal, if the base creeps at 1548)
//   j+ / j-    short jog pulse so the sensor angle increases / decreases (prints the angle)
//   z          set the current direction as ZERO = straight ahead (the arm's normal pose)
//   go<deg>    go to an angle from zero and hold (closed loop), e.g. go20 / go-20 / go0.  x = stop
//   dir        goes to +20 and asks: did the base turn COUNTER-CLOCKWISE seen from above?  then  y / n
//   lo / hi    mark the left / right travel limits (jog there with j- / j+, back off a few degrees first)
//   calc       prints the yaml block and the saved values
//   p          print angle

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <Preferences.h>

const uint8_t MUXA = 0x73, AS = 0x36, MUXCH = 7, SERVO_CH = 15;
Adafruit_PWMServoDriver pwm(0x40);
Preferences prefs;
int stopUs = 1548, sgn = 1, dirSim = 0;
float minD = 66, zeroDeg = 0, lo = NAN, hi = NAN;
bool askDir = false;

float wrap180(float a) { while (a > 180) a -= 360; while (a < -180) a += 360; return a; }

bool readAngle(float &deg) {
  Wire.beginTransmission(MUXA); Wire.write(1 << MUXCH);
  if (Wire.endTransmission()) return false;
  Wire.beginTransmission(AS); Wire.write(0x0B);
  if (Wire.endTransmission(false)) return false;
  if (Wire.requestFrom(AS, (uint8_t)1) != 1) return false;
  uint8_t st = Wire.read();
  if (!(st & 0x20)) return false;
  Wire.beginTransmission(AS); Wire.write(0x0C);
  if (Wire.endTransmission(false)) return false;
  if (Wire.requestFrom(AS, (uint8_t)2) != 2) return false;
  uint16_t r = (((uint16_t)Wire.read() << 8) | Wire.read()) & 0x0FFF;
  deg = r * 360.0f / 4096.0f;
  return true;
}
bool readRetry(float &d) { for (int i = 0; i < 4; i++) { if (readAngle(d)) return true; delay(5); } return false; }
void drive(int us) { pwm.writeMicroseconds(SERVO_CH, us); }
void halt() { drive(stopUs); }
float relAngle(bool &ok) { float a; ok = readRetry(a); return ok ? wrap180(a - zeroDeg) : 0; }

void check() {
  float a;
  if (readRetry(a)) Serial.printf("sensor OK, angle %.2f deg (raw), %.2f from zero\n", a, wrap180(a - zeroDeg));
  else Serial.println("sensor NOT readable: wiring on mux channel 7, or magnet missing / too weak (run cal1)");
}

float measure(int p, float &moved) {
  drive(p); delay(450);
  float a1, a2;
  if (!readRetry(a1)) return NAN;
  delay(350);
  if (!readRetry(a2)) return NAN;
  float d = wrap180(a2 - a1);
  moved += fabsf(d);
  return d / 0.35f;
}

void autocal() {
  float a;
  if (!readRetry(a)) { Serial.println("sensor not readable - run check"); return; }
  Serial.printf("autocal from %d us. The base will turn a little...\n", stopUs);
  const float THR = 2.0f;
  float moved = 0;
  float r0 = measure(stopUs, moved);
  if (isnan(r0)) { Serial.println("sensor lost"); halt(); return; }
  if (fabsf(r0) > THR) { Serial.printf("at %d us the base already turns (%.1f deg/s): set a pulse inside the dead zone with stop<us> (e.g. stop1500) and retry\n", stopUs, r0); halt(); return; }
  int U = stopUs, L = stopUs, signUp = 0;
  for (int p = stopUs + 6; p <= stopUs + 300; p += 6) {
    float r = measure(p, moved);
    if (isnan(r) || moved > 90) { halt(); Serial.println("aborted (sensor lost or base turned too much)"); return; }
    if (fabsf(r) > THR) { signUp = r > 0 ? 1 : -1; break; }
    U = p;
    Serial.printf("  %d us still\n", p);
  }
  halt(); delay(300);
  for (int p = stopUs - 6; p >= stopUs - 300; p -= 6) {
    float r = measure(p, moved);
    if (isnan(r) || moved > 90) { halt(); Serial.println("aborted (sensor lost or base turned too much)"); return; }
    if (fabsf(r) > THR) break;
    L = p;
    Serial.printf("  %d us still\n", p);
  }
  halt();
  if (!signUp) { Serial.println("no movement found above the dead zone (range limit reached): servo dead or not powered?"); return; }
  stopUs = (L + U) / 2;
  minD = (U - L) / 2.0f + 12;
  sgn = signUp;
  prefs.putInt("stopUs", stopUs); prefs.putFloat("minD", minD); prefs.putInt("sgn", sgn);
  halt();
  Serial.printf("RESULT: dead zone %d..%d us, stop %d us, minD %.0f, drive sign %d  (saved)\n", L, U, stopUs, minD, sgn);
  Serial.println("Now: j+ / j- to check, z to set zero straight ahead.");
}

void jog(int sign) {
  float a0; bool ok0 = readRetry(a0);
  drive(stopUs + sgn * sign * (int)(minD + 35)); delay(180); halt(); delay(250);
  float a1; bool ok1 = readRetry(a1);
  if (ok0 && ok1) Serial.printf("  angle %.2f (moved %+.2f), from zero %.2f\n", a1, wrap180(a1 - a0), wrap180(a1 - zeroDeg));
  else Serial.println("  sensor lost");
}

void goTo(float target) {
  Serial.printf("going to %.1f deg (x to stop)\n", target);
  uint32_t t0 = millis(); float err = 999, lastErr = 0; bool first = true; float errStart = 0;
  while (millis() - t0 < 20000) {
    if (Serial.available()) { String s = Serial.readStringUntil('\n'); s.trim(); if (s == "x") { halt(); Serial.println("stopped"); return; } }
    bool ok; float cur = relAngle(ok);
    if (!ok) { halt(); Serial.println("sensor lost"); return; }
    err = wrap180(target - cur);
    if (first) { errStart = fabsf(err); first = false; }
    if (fabsf(err) < 1.5f) { halt(); Serial.printf("reached %.2f (error %.2f)\n", cur, err); return; }
    if (lastErr * err < 0 && fabsf(err) < 8) { halt(); Serial.printf("reached %.2f (error %.2f)\n", cur, err); return; }
    lastErr = err;
    if (millis() - t0 > 1500 && fabsf(err) > errStart + 5) { halt(); Serial.println("moving the WRONG way - run autocal again"); return; }
    float mag = fminf(minD + 3.0f * fabsf(err), minD + 120);
    float cmd = sgn * (err > 0 ? 1 : -1) * mag;
    if (fabsf(err) < 10 && ((millis() / 20) % 4) != 0) cmd = 0;
    drive(stopUs + (int)cmd);
    delay(15);
  }
  halt(); Serial.printf("timeout, error %.2f\n", err);
}

void handle(String s) {
  if (askDir) {
    if (s == "y" || s == "n") {
      dirSim = (s == "y") ? 1 : -1;
      askDir = false;
      Serial.printf("direction saved: dir %d\n", dirSim);
      goTo(0);
    } else Serial.println("answer y or n");
    return;
  }
  if (s == "check" || s == "p") { check(); return; }
  if (s == "autocal") { autocal(); return; }
  if (s.startsWith("stop")) { stopUs = constrain(s.substring(4).toInt(), 1300, 1700); prefs.putInt("stopUs", stopUs); halt(); Serial.printf("stop pulse %d us\n", stopUs); return; }
  if (s == "j+") { jog(+1); return; }
  if (s == "j-") { jog(-1); return; }
  if (s == "z") { float a; if (readRetry(a)) { zeroDeg = a; prefs.putFloat("zero", zeroDeg); Serial.printf("zero set (raw %.2f)\n", a); } else Serial.println("sensor lost"); return; }
  if (s.startsWith("go")) { goTo(constrain(s.substring(2).toFloat(), -180, 180)); return; }
  if (s == "x") { halt(); Serial.println("stopped"); return; }
  if (s == "dir") { Serial.println("going to +20 ..."); goTo(20); Serial.println("Did the base turn COUNTER-CLOCKWISE seen from above?  y / n"); askDir = true; return; }
  if (s == "lo" || s == "hi") { bool ok; float r = relAngle(ok); if (!ok) { Serial.println("sensor lost"); return; } if (s == "lo") lo = r; else hi = r; Serial.printf("%s = %.1f deg from zero\n", s.c_str(), r); return; }
  if (s == "calc") {
    if (dirSim == 0 || isnan(lo) || isnan(hi)) { Serial.println("need: dir, lo and hi first"); return; }
    float q1 = dirSim * lo, q2 = dirSim * hi;
    Serial.printf("  J1:\n    dir: %d\n    zero_offset: 0\n    min: %.1f\n    max: %.1f\n    enabled: true\n", dirSim, fminf(q1, q2), fmaxf(q1, q2));
    Serial.printf("  j1: {stop_us: %d, min_drive: %.0f, sgn: %d}\n", stopUs, minD, sgn);
    Serial.println("(stop, minD, sgn and zero are already saved on the ESP32)");
    return;
  }
  Serial.println("check | autocal | stop<us> | j+ j- | z | go<deg> | x | dir | lo hi | calc");
}

void setup() {
  Serial.begin(115200);
  Wire.begin(21, 22); Wire.setClock(100000);
  pwm.begin(); pwm.setOscillatorFrequency(27000000); pwm.setPWMFreq(50);
  prefs.begin("j1", false);
  stopUs = prefs.getInt("stopUs", 1548); minD = prefs.getFloat("minD", 66);
  sgn = prefs.getInt("sgn", 1); zeroDeg = prefs.getFloat("zero", 0);
  halt();
  delay(300);
  Serial.printf("CAL 3 base J1. saved: stop %d us, minD %.0f, sign %d. Type check, then autocal.\n", stopUs, minD, sgn);
  check();
}

void loop() {
  if (!Serial.available()) return;
  String s = Serial.readStringUntil('\n'); s.trim(); s.toLowerCase();
  if (s.length()) handle(s);
}
