// CAL 2: servo setup for J3, J4, J5, J6 and the gripper (positional servos on the PCA9685).
// Finds each joint's PCA channel, its centre (zero pose), direction and safe limits, then prints a block
// to paste into arm_limits.yaml. Serial Monitor: 115200 baud, line ending = Newline.
//
// Per joint, in this order:
//   1. j3 / j4 / j5 / j6 / gr   pick the joint (it prints what "positive" means)
//   2. w<ch>                    wiggle a PCA channel to see which servo it is (w14 ...). ch15 is blocked (base).
//      ch<n>                    tell the sketch this joint is on channel n
//   3. Put the joint BY HAND near its straight/zero pose, then   on   (servo goes to 90 deg)
//   4. + / - / +5 / -5 / a<deg>  move the servo (servo degrees, slow). s<n> sets the jog size.
//   5. c                        mark CENTRE: the joint is in its straight / zero pose (J3: forearm in line with upper arm,
//                               J4 / J6: gripper level, J5: gripper in line with forearm)
//      dir                      moves the servo +15 deg and asks you: did it go in the POSITIVE direction?  then  y  or  n
//      lo / hi                  mark the lowest / highest servo angle the joint can safely reach (jog slowly to the stop,
//                               then back off 3-5 deg before marking)
//      gripper only: closed / open  mark the closed / open servo angles instead of c, lo, hi
//   6. calc                     prints the yaml block for this joint (and remembers the channel on the ESP32)
//   all                         prints the blocks of every joint you finished
//   off                         release the servo (stop signalling)
//
// SAFETY: servo angle 90 is where every servo is placed when you type "on". Put the joint near that pose first.

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <Preferences.h>

Adafruit_PWMServoDriver pwm(0x40);
Preferences prefs;
const int US_MIN = 500, US_MAX = 2500;

struct J {
  const char *key, *name, *positive;
  int ch;
  bool gripper;
  float cur;          // servo angle now
  bool on;
  float c, lo, hi, ac, ao;   // marks (NAN = not set)
  int dir;            // 0 unknown, +1, -1
};
J joints[5] = {
  {"j3", "J3 elbow (DS3218)",   "forearm tip goes UP (arm unbends upward)", 14, false, 90, false, NAN, NAN, NAN, NAN, NAN, 0},
  {"j4", "J4 forearm roll",     "CLOCKWISE when you look from the arm's base toward the claw", 13, false, 90, false, NAN, NAN, NAN, NAN, NAN, 0},
  {"j5", "J5 wrist pitch",      "claw tip goes UP", 12, false, 90, false, NAN, NAN, NAN, NAN, NAN, 0},
  {"j6", "J6 wrist roll",       "CLOCKWISE when you look from the arm's base toward the claw", 11, false, 90, false, NAN, NAN, NAN, NAN, NAN, 0},
  {"gr", "Gripper",             "the gripper OPENS", 10, true, 90, false, NAN, NAN, NAN, NAN, NAN, 0},
};
int sel = 0;
float stepSize = 2;
bool askDir = false;
float dirBase = 90;

int toUs(float d) { return US_MIN + (int)((d / 180.0f) * (US_MAX - US_MIN)); }
void put(J &j) { pwm.writeMicroseconds(j.ch, toUs(j.cur)); }

void moveTo(J &j, float t) {
  t = constrain(t, 0, 180);
  if (!j.on) { Serial.println("servo is off - type on first"); return; }
  while (fabsf(t - j.cur) > 0.01f) {
    float d = t - j.cur;
    j.cur += constrain(d, -1.0f, 1.0f);   // 1 deg per 20 ms = 50 deg/s
    put(j);
    delay(20);
  }
  Serial.printf("  servo angle %.1f\n", j.cur);
}

void wiggle(int ch) {
  if (ch == 15) { Serial.println("channel 15 is the continuous base servo - blocked here (use cal3)"); return; }
  if (ch < 0 || ch > 14) { Serial.println("channel 0-14"); return; }
  Serial.printf("wiggling channel %d around 90 deg (watch which servo moves)...\n", ch);
  float a = 90;
  pwm.writeMicroseconds(ch, toUs(a)); delay(400);
  for (int rep = 0; rep < 2; rep++) {
    for (float t : {105.0f, 75.0f, 90.0f}) {
      while (fabsf(t - a) > 0.01f) { a += constrain(t - a, -1.0f, 1.0f); pwm.writeMicroseconds(ch, toUs(a)); delay(20); }
      delay(150);
    }
  }
  pwm.setPWM(ch, 0, 4096);
  Serial.println("done (channel released)");
}

void printStatus(J &j) {
  Serial.printf("[%s] channel %d, servo %s at %.1f, dir %s\n", j.name, j.ch, j.on ? "ON" : "off", j.cur,
                j.dir == 0 ? "?" : (j.dir > 0 ? "+1" : "-1"));
  Serial.printf("   positive direction = %s\n", j.positive);
  if (j.gripper) Serial.printf("   closed %.1f  open %.1f\n", j.ac, j.ao);
  else Serial.printf("   centre %.1f  lo %.1f  hi %.1f\n", j.c, j.lo, j.hi);
}

bool calc(J &j, bool quiet) {
  if (j.dir == 0) { if (!quiet) Serial.println("run  dir  first"); return false; }
  const char *yk = j.gripper ? "GRIPPER" : (j.key[1] == '3' ? "J3" : j.key[1] == '4' ? "J4" : j.key[1] == '5' ? "J5" : "J6");
  float mn, mx, zoff;
  if (j.gripper) {
    if (isnan(j.ac) || isnan(j.ao)) { if (!quiet) Serial.println("mark  closed  and  open  first"); return false; }
    int dir = (j.ao > j.ac) ? 1 : -1;
    // the firmware maps percent = 50 + dir*(servo - 90)/1.8, with open = higher percent
    float pc = 50 + dir * (j.ac - 90) / 1.8f, po = 50 + dir * (j.ao - 90) / 1.8f;
    mn = pc; mx = po; zoff = 0;
    j.dir = dir;
  } else {
    if (isnan(j.c) || isnan(j.lo) || isnan(j.hi)) { if (!quiet) Serial.println("mark  c , lo  and  hi  first"); return false; }
    float q1 = j.dir * (j.lo - j.c), q2 = j.dir * (j.hi - j.c);
    mn = fminf(q1, q2); mx = fmaxf(q1, q2); zoff = j.c - 90;
  }
  Serial.printf("  %s:\n    pca_channel: %d\n    dir: %d\n    zero_offset: %.1f\n    min: %.1f\n    max: %.1f\n    enabled: true\n",
                yk, j.ch, j.dir, zoff, mn, mx);
  return true;
}

int idx(J &j) { return &j - joints; }

void handle(String s) {
  J &j = joints[sel];
  if (askDir) {
    if (s == "y" || s == "n") {
      j.dir = (s == "y") ? 1 : -1;
      Serial.printf("direction saved: %s\n", j.dir > 0 ? "+1" : "-1");
      moveTo(j, dirBase);
      askDir = false;
      return;
    }
    Serial.println("answer y or n");
    return;
  }
  for (int i = 0; i < 5; i++) if (s == joints[i].key) { sel = i; printStatus(joints[i]); return; }
  if (s == "p") { printStatus(j); return; }
  if (s[0] == 'w') { wiggle(s.substring(1).toInt()); return; }
  if (s.startsWith("ch")) {
    int c = s.substring(2).toInt();
    if (c < 0 || c > 14) { Serial.println("channel 0-14 (15 is the base)"); return; }
    if (j.on) pwm.setPWM(j.ch, 0, 4096);
    j.ch = c; if (j.on) put(j);
    Serial.printf("%s is now on channel %d\n", j.name, j.ch);
    return;
  }
  if (s == "on") { j.cur = 90; j.on = true; put(j); Serial.printf("%s energized at 90 deg on channel %d\n", j.name, j.ch); return; }
  if (s == "off") { pwm.setPWM(j.ch, 0, 4096); j.on = false; Serial.println("released"); return; }
  if (s[0] == 's' && s.length() > 1 && (isDigit(s[1]) || s[1] == '.')) { stepSize = constrain(s.substring(1).toFloat(), 0.2f, 20.0f); Serial.printf("jog size %.1f deg\n", stepSize); return; }
  if (s[0] == 'a') { moveTo(j, s.substring(1).toFloat()); return; }
  if (s[0] == '+' || s[0] == '-') {
    float d = s.length() > 1 ? s.substring(1).toFloat() : stepSize;
    moveTo(j, j.cur + (s[0] == '+' ? d : -d));
    return;
  }
  if (s == "c") { j.c = j.cur; Serial.printf("centre = %.1f\n", j.c); return; }
  if (s == "lo") { j.lo = j.cur; Serial.printf("lo = %.1f\n", j.lo); return; }
  if (s == "hi") { j.hi = j.cur; Serial.printf("hi = %.1f\n", j.hi); return; }
  if (s == "closed") { j.ac = j.cur; Serial.printf("closed = %.1f\n", j.ac); return; }
  if (s == "open") { j.ao = j.cur; Serial.printf("open = %.1f\n", j.ao); return; }
  if (s == "dir") {
    if (!j.on) { Serial.println("type on first"); return; }
    dirBase = j.cur;
    Serial.printf("moving +15 deg now...\n");
    moveTo(j, j.cur + 15);
    Serial.printf("Did the joint move in the POSITIVE direction (%s)?  y / n\n", j.positive);
    askDir = true;
    return;
  }
  if (s == "calc") {
    if (calc(j, false)) { prefs.putUChar(("ch" + String(sel)).c_str(), j.ch); Serial.println("(channel remembered on the ESP32 for the main firmware)"); }
    return;
  }
  if (s == "all") {
    Serial.println("joints:");
    for (int i = 0; i < 5; i++) { if (!calc(joints[i], true)) Serial.printf("  (%s not finished)\n", joints[i].name); else prefs.putUChar(("ch" + String(i)).c_str(), joints[i].ch); }
    return;
  }
  Serial.println("j3 j4 j5 j6 gr | w<ch> ch<n> | on off | + - +n -n a<deg> s<n> | c lo hi closed open dir | calc all");
}

void setup() {
  Serial.begin(115200);
  Wire.begin(21, 22); Wire.setClock(100000);
  pwm.begin(); pwm.setOscillatorFrequency(27000000); pwm.setPWMFreq(50);
  prefs.begin("j1", false);
  for (int i = 0; i < 5; i++) joints[i].ch = prefs.getUChar(("ch" + String(i)).c_str(), joints[i].ch);
  delay(300);
  Serial.println("CAL 2 servo setup. No servo is driven until you type on.");
  Serial.println("Start: pick a joint (j3 j4 j5 j6 gr). Use w<ch> to find channels. Commands: type ? for the list.");
  printStatus(joints[sel]);
}

void loop() {
  if (!Serial.available()) return;
  String s = Serial.readStringUntil('\n'); s.trim(); s.toLowerCase();
  if (!s.length()) return;
  if (s == "?") { Serial.println("j3 j4 j5 j6 gr | w<ch> ch<n> | on off | + - +n -n a<deg> s<n> | c lo hi closed open dir | calc all p"); return; }
  handle(s);
}
