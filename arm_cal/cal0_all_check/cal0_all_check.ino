// CAL 0: check EVERYTHING. Serial Monitor 115200 baud, line ending = Newline.
// Commands: all | scan | sensors | j0..j4 (one joint) | base | off
// Joints: j0=J3 j1=J4 j2=J5 j3=J6 j4=GRIPPER. Base servo is on PCA channel 15, sensor on mux ch7.
// Shoulder (J2) sensor is on mux ch2; the stepper itself is tested in cal4.
// SAFETY: keep the arm supported. Tests move each servo about +-10 deg around its calibrated centre.

#include <Wire.h>
#include <Preferences.h>

const uint8_t PCA = 0x40, MUXA = 0x73, AS = 0x36;
Preferences prefs;

struct Joint { const char *name; uint8_t ch; float centre; };
Joint joints[5] = {
  {"J3", 14, 84}, {"J4", 13, 60}, {"J5", 12, 90}, {"J6", 11, 75}, {"GRIPPER", 10, 90}
};
uint16_t stopUs = 1548, minD = 84;
const uint8_t BASE_CH = 15, BASE_MUX = 7, SHOULDER_MUX = 2;

bool wr(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr); Wire.write(reg); Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool pcaInit() {
  if (!wr(PCA, 0x00, 0x10)) return false;   // sleep
  wr(PCA, 0xFE, 121);                       // prescale for 50 Hz
  wr(PCA, 0x00, 0x20);                      // wake, auto-increment
  delay(5);
  wr(PCA, 0x00, 0xA0);
  return true;
}

void setUs(uint8_t ch, float us) {
  uint16_t t = (uint16_t)(us * 4096.0f / 20000.0f + 0.5f);
  Wire.beginTransmission(PCA);
  Wire.write(0x06 + 4 * ch);
  Wire.write(0); Wire.write(0); Wire.write(t & 0xFF); Wire.write(t >> 8);
  Wire.endTransmission();
}
void chOff(uint8_t ch) {
  Wire.beginTransmission(PCA);
  Wire.write(0x06 + 4 * ch);
  Wire.write(0); Wire.write(0); Wire.write(0); Wire.write(0x10);
  Wire.endTransmission();
}
void setDeg(uint8_t ch, float deg) { setUs(ch, 500.0f + deg / 180.0f * 2000.0f); }

// 0 ok, 1 mux fail, 2 sensor fail, 3 no magnet
int readSensor(uint8_t mch, float &deg, uint8_t &agc) {
  Wire.beginTransmission(MUXA); Wire.write(1 << mch);
  if (Wire.endTransmission()) return 1;
  Wire.beginTransmission(AS); Wire.write(0x0B);
  if (Wire.endTransmission(false)) return 2;
  if (Wire.requestFrom(AS, (uint8_t)1) != 1) return 2;
  uint8_t st = Wire.read();
  Wire.beginTransmission(AS); Wire.write(0x1A);
  if (Wire.endTransmission(false)) return 2;
  if (Wire.requestFrom(AS, (uint8_t)1) != 1) return 2;
  agc = Wire.read();
  if (!(st & 0x20)) return 3;
  Wire.beginTransmission(AS); Wire.write(0x0C);
  if (Wire.endTransmission(false)) return 2;
  if (Wire.requestFrom(AS, (uint8_t)2) != 2) return 2;
  uint8_t hi = Wire.read(); uint8_t lo = Wire.read();
  uint16_t raw = ((((uint16_t)hi) << 8) | lo) & 0x0FFF;
  deg = raw * 360.0f / 4096.0f;
  return 0;
}
int readSensorRetry(uint8_t mch, float &deg, uint8_t &agc) {
  int r = 1;
  for (int i = 0; i < 4; i++) { r = readSensor(mch, deg, agc); if (r == 0) return 0; delay(5); }
  return r;
}
float wrap180(float a) { while (a > 180) a -= 360; while (a < -180) a += 360; return a; }

bool okScan = false, okSh = false, okBase = false, okBaseMove = false;

void scan() {
  Serial.println("--- I2C scan (main bus). Expected: 0x40 PCA9685, 0x73 mux, 0x70 all-call");
  int n = 0; bool has40 = false, has73 = false;
  for (uint8_t a = 0x08; a < 0x78; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      Serial.printf("  found 0x%02X\n", a); n++;
      if (a == 0x40) has40 = true;
      if (a == 0x73) has73 = true;
    }
  }
  if (n > 8) Serial.println("  MANY addresses answer: the bus is jammed. Full power cycle (unplug USB and 5 V).");
  okScan = has40 && has73 && n <= 8;
  Serial.printf("  PCA9685 0x40: %s   mux 0x73: %s\n", has40 ? "OK" : "MISSING", has73 ? "OK" : "MISSING");
}

void sensors() {
  Serial.println("--- Sensors (AGC near 0 or 255 means the magnet distance is at its limit)");
  uint8_t chs[2] = {SHOULDER_MUX, BASE_MUX};
  const char *nm[2] = {"shoulder J2 (mux 2)", "base J1 (mux 7)"};
  for (int i = 0; i < 2; i++) {
    float d = 0; uint8_t agc = 0;
    int r = readSensorRetry(chs[i], d, agc);
    if (r == 0) Serial.printf("  %-20s OK  angle %.1f deg, AGC %u\n", nm[i], d, agc);
    else if (r == 1) Serial.printf("  %-20s FAIL: mux 0x73 not answering\n", nm[i]);
    else if (r == 2) Serial.printf("  %-20s FAIL: AS5600 not answering (sensor wiring)\n", nm[i]);
    else Serial.printf("  %-20s FAIL: answers but NO MAGNET detected (AGC %u)\n", nm[i], agc);
    if (i == 0) okSh = (r == 0); else okBase = (r == 0);
  }
}

void testJoint(int i) {
  Joint &j = joints[i];
  Serial.printf("--- %s on PCA ch%u: watch it move +-10 deg around centre %.0f\n", j.name, j.ch, j.centre);
  setDeg(j.ch, j.centre);        delay(800);
  setDeg(j.ch, j.centre + 10);   delay(800);
  setDeg(j.ch, j.centre - 10);   delay(800);
  setDeg(j.ch, j.centre);        delay(800);
  chOff(j.ch);
  Serial.printf("  %s done (released). Did it move both ways smoothly, with no buzzing or stalling?\n", j.name);
}

void testBase() {
  Serial.println("--- Base J1 (continuous servo, PCA ch15): two short nudges, read by the sensor");
  float a0, a1, a2; uint8_t agc;
  if (readSensorRetry(BASE_MUX, a0, agc) != 0) { Serial.println("  base sensor not readable, cannot verify motion"); okBaseMove = false; return; }
  setUs(BASE_CH, stopUs + minD + 40); delay(400);
  setUs(BASE_CH, stopUs); delay(400);
  if (readSensorRetry(BASE_MUX, a1, agc) != 0) { Serial.println("  sensor lost"); return; }
  setUs(BASE_CH, stopUs - minD - 40); delay(400);
  setUs(BASE_CH, stopUs); delay(400);
  if (readSensorRetry(BASE_MUX, a2, agc) != 0) { Serial.println("  sensor lost"); return; }
  chOff(BASE_CH);
  float d1 = wrap180(a1 - a0), d2 = wrap180(a2 - a1);
  Serial.printf("  nudge +: %+.1f deg   nudge -: %+.1f deg\n", d1, d2);
  okBaseMove = fabsf(d1) > 1.0f && fabsf(d2) > 1.0f && (d1 * d2 < 0);
  Serial.printf("  base %s\n", okBaseMove ? "OK: moved both ways, stopped" : "CHECK: no or same-direction motion (stop pulse, power or sensor)");
}

void allOff() { for (int c = 0; c < 16; c++) chOff(c); Serial.println("all PWM channels released"); }

void runAll() {
  scan();
  if (!pcaInit()) { Serial.println("PCA9685 not answering: cannot test servos"); return; }
  sensors();
  for (int i = 0; i < 5; i++) testJoint(i);
  testBase();
  Serial.println("================ SUMMARY ================");
  Serial.printf("  I2C bus + PCA + mux : %s\n", okScan ? "OK" : "CHECK");
  Serial.printf("  shoulder sensor     : %s\n", okSh ? "OK" : "FAIL");
  Serial.printf("  base sensor         : %s\n", okBase ? "OK" : "FAIL");
  for (int i = 0; i < 5; i++) Serial.printf("  %-8s (ch%u)      : ran, you judge the motion\n", joints[i].name, joints[i].ch);
  Serial.printf("  base servo          : %s\n", okBaseMove ? "OK" : "CHECK");
  Serial.println("  stepper (J2 motor)  : test with cal4 (sgn, stepcal)");
}

void handle(String s) {
  if (s == "all") { runAll(); return; }
  if (s == "scan") { scan(); return; }
  if (s == "sensors") { sensors(); return; }
  if (s == "base") { pcaInit(); testBase(); return; }
  if (s == "off") { allOff(); return; }
  if (s.length() == 2 && s[0] == 'j' && s[1] >= '0' && s[1] <= '4') { pcaInit(); testJoint(s[1] - '0'); return; }
  Serial.println("all | scan | sensors | j0..j4 (J3 J4 J5 J6 GRIPPER) | base | off");
}

void setup() {
  Serial.begin(115200);
  Wire.begin(21, 22); Wire.setClock(100000);
  prefs.begin("j1", true);
  stopUs = prefs.getUShort("stopUs", 1548);
  minD = prefs.getUShort("minD", 84);
  for (int i = 0; i < 5; i++) {
    uint8_t c = prefs.getUChar(("ch" + String(i)).c_str(), 255);
    if (c < 16) joints[i].ch = c;
  }
  prefs.end();
  delay(300);
  Serial.printf("CAL 0 all-in-one check. base stop %u us, minD %u. Type all.\n", stopUs, minD);
  for (int i = 0; i < 5; i++) Serial.printf("  %s -> PCA ch%u\n", joints[i].name, joints[i].ch);
}

void loop() {
  if (!Serial.available()) return;
  String s = Serial.readStringUntil('\n'); s.trim(); s.toLowerCase();
  if (s.length()) handle(s);
}
