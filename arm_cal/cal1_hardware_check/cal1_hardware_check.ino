// CAL 1: hardware check - I2C devices, mux channels, AS5600 magnet strength, live angle.
// Serial Monitor: 115200 baud, line ending = Newline.  Run this FIRST.
//
//   scan      list every I2C device on the main bus and behind each mux channel
//   m         AS5600 report for every mux channel that has one (magnet OK / too weak / too strong)
//   m<ch>     report for one channel (m2, m7 ...)
//   l<ch>     live angle of the AS5600 on channel <ch> (5 per second); send any text to stop.
//             Turn the joint by hand / by command and watch the angle and the turn counter.
//   pca       check the PCA9685 servo driver answers
//   help
//
// Expected on your arm: 0x40 PCA9685, 0x70 (PCA all-call, normal), 0x73 mux, AS5600 (0x36) on
// mux channel 7 (base J1) and channel 2 (shoulder J2).

#include <Wire.h>

const uint8_t MUXA = 0x73, AS = 0x36, PCA = 0x40;

bool probe(uint8_t a) { Wire.beginTransmission(a); return Wire.endTransmission() == 0; }
bool muxPresent() { return probe(MUXA); }
void muxMask(uint8_t m) { Wire.beginTransmission(MUXA); Wire.write(m); Wire.endTransmission(); }
bool muxCh(int ch) { Wire.beginTransmission(MUXA); Wire.write(1 << ch); return Wire.endTransmission() == 0; }

bool rd(uint8_t reg, uint8_t n, uint8_t *buf) {
  Wire.beginTransmission(AS); Wire.write(reg);
  if (Wire.endTransmission(false)) return false;
  if (Wire.requestFrom(AS, n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

void scan() {
  bool base[128] = {false};
  if (muxPresent()) muxMask(0);
  Serial.println("Main bus:");
  for (int a = 1; a < 127; a++) if (probe(a)) { base[a] = true; Serial.printf("  0x%02X\n", a); }
  if (!base[MUXA]) { Serial.println("  !! mux 0x73 NOT found: check SDA/SCL, power, and its A0/A1 (3V3), A2 (GND), RST (3V3) pins"); return; }
  if (!base[PCA])  Serial.println("  !! PCA9685 0x40 NOT found");
  for (int ch = 0; ch < 8; ch++) {
    muxCh(ch);
    Serial.printf("Mux channel %d:", ch);
    bool any = false;
    for (int a = 1; a < 127; a++) if (!base[a] && probe(a)) { Serial.printf("  0x%02X%s", a, a == AS ? " (AS5600)" : ""); any = true; }
    if (!any) Serial.print("  nothing");
    Serial.println();
  }
  muxMask(0);
}

void report(int ch) {
  if (!muxCh(ch)) { Serial.printf("ch%d: mux error\n", ch); return; }
  if (!probe(AS)) { Serial.printf("ch%d: no AS5600 answers\n", ch); return; }
  uint8_t st, agc, mag[2], raw[2];
  if (!rd(0x0B, 1, &st) || !rd(0x1A, 1, &agc) || !rd(0x1B, 2, mag) || !rd(0x0C, 2, raw)) { Serial.printf("ch%d: read failed\n", ch); return; }
  uint16_t m = ((mag[0] & 0x0F) << 8) | mag[1];
  uint16_t r = ((raw[0] & 0x0F) << 8) | raw[1];
  bool md = st & 0x20, ml = st & 0x10, mh = st & 0x08;
  Serial.printf("ch%d: angle %.1f deg  magnitude %u  AGC %u  status:%s%s%s\n", ch, r * 360.0f / 4096, m, agc,
                md ? " magnet-detected" : " NO-MAGNET", ml ? " TOO-WEAK" : "", mh ? " TOO-STRONG" : "");
  if (!md) Serial.println("   -> no magnet seen: check it is centred over the chip (about 1-3 mm gap)");
  else if (ml) Serial.println("   -> magnet too weak: bring it closer (about 0.5-1.5 mm), or use a stronger magnet");
  else if (mh) Serial.println("   -> magnet too strong: move it away a little");
  else Serial.println("   -> magnet OK");
}

void live(int ch) {
  if (!muxCh(ch) || !probe(AS)) { Serial.println("no AS5600 on that channel"); return; }
  Serial.println("live angle (send any text to stop):");
  float prev = -1, total = 0, first = -1;
  while (!Serial.available()) {
    muxCh(ch);
    uint8_t raw[2], st;
    if (!rd(0x0B, 1, &st) || !rd(0x0C, 2, raw)) { Serial.println("  read failed"); delay(300); continue; }
    float a = (((raw[0] & 0x0F) << 8) | raw[1]) * 360.0f / 4096;
    if (first < 0) first = a;
    if (prev >= 0) { float d = a - prev; while (d > 180) d -= 360; while (d < -180) d += 360; total += d; }
    prev = a;
    Serial.printf("  %7.2f deg   turned %+8.2f deg since start%s\n", a, total, (st & 0x20) ? "" : "   (no magnet!)");
    delay(200);
  }
  while (Serial.available()) Serial.read();
  Serial.println("stopped");
}

void pcaCheck() {
  if (!probe(PCA)) { Serial.println("PCA9685 0x40 NOT found"); return; }
  Wire.beginTransmission(PCA); Wire.write(0x00); Wire.endTransmission(false);
  Wire.requestFrom(PCA, (uint8_t)1);
  Serial.printf("PCA9685 answers, MODE1 = 0x%02X\n", Wire.read());
}

void setup() {
  Serial.begin(115200);
  Wire.begin(21, 22); Wire.setClock(100000);
  delay(500);
  Serial.println("CAL 1 hardware check. Commands: scan | m | m<ch> | l<ch> | pca | help");
  scan();
}

void loop() {
  if (!Serial.available()) return;
  String s = Serial.readStringUntil('\n'); s.trim(); s.toLowerCase();
  if (!s.length()) return;
  if (s == "scan") scan();
  else if (s == "m") { for (int ch = 0; ch < 8; ch++) { if (muxCh(ch) && probe(AS)) report(ch); } muxMask(0); }
  else if (s[0] == 'm') report(constrain(s.substring(1).toInt(), 0, 7));
  else if (s[0] == 'l') live(constrain(s.substring(1).toInt(), 0, 7));
  else if (s == "pca") pcaCheck();
  else Serial.println("scan | m | m<ch> | l<ch> | pca");
}
