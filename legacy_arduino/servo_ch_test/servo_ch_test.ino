// Serial test for every PCA9685 channel (0-15).
// Serial Monitor: 115200 baud, line ending = Newline.
//
//   c<n>   select channel 0-15        (c12 = CH12)
//   n / b  next / previous channel
//   d<deg> move to angle 0-180        (d90, d0, d180)
//   u<us>  raw pulse in microseconds  (u1500; u1548 stops the continuous base servo)
//   + / -  nudge 5 degrees
//   w      wiggle +/-20 degrees around the current angle (to identify a servo)
//   o      switch the selected channel's signal off
//   a      switch ALL channels off
//   p      print state
//
// CH15 is the continuous 360 base servo (J1): d/u spin it. Use u1548 to stop it, o to turn it off.

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pwm(0x40);
int   ch = 14;
float ang = 90;
int   lastUs = 1500;

int degToUs(float d) { return 500 + (int)(d / 180.0f * 2000); }

void sendDeg(float d) {
  ang = constrain(d, 0, 180);
  lastUs = degToUs(ang);
  pwm.writeMicroseconds(ch, lastUs);
  Serial.printf("CH%d  %.0f deg  (%d us)\n", ch, ang, lastUs);
}

void sendUs(int us) {
  us = constrain(us, 400, 2600);
  lastUs = us;
  ang = constrain((us - 500) * 180.0f / 2000.0f, 0, 180);
  pwm.writeMicroseconds(ch, us);
  Serial.printf("CH%d  %d us\n", ch, us);
}

void selectCh(int c) {
  ch = constrain(c, 0, 15);
  Serial.printf("selected CH%d (nothing sent yet)\n", ch);
  if (ch == 15) Serial.println("note: CH15 is the continuous base servo. d/u make it spin. u1548 stops it, o turns it off.");
}

void wiggle() {
  float c = ang;
  for (int i = 0; i < 3; i++) {
    sendDeg(c + 20); delay(400);
    sendDeg(c - 20); delay(400);
  }
  sendDeg(c);
}

void help() {
  Serial.println(F("c<n> select channel | n/b next/prev | d<deg> angle | u<us> raw pulse"));
  Serial.println(F("+ / - nudge 5 deg | w wiggle | o channel off | a all off | p state"));
}

void setup() {
  Serial.begin(115200);
  Wire.begin(21, 22);
  pwm.begin();
  pwm.setOscillatorFrequency(27000000);
  pwm.setPWMFreq(50);
  Wire.beginTransmission(0x40);
  Serial.println(Wire.endTransmission() == 0 ? "PCA9685 OK" : "PCA9685 NOT FOUND");
  help();
  selectCh(14);
}

void loop() {
  if (!Serial.available()) return;
  String s = Serial.readStringUntil('\n'); s.trim(); s.toLowerCase();
  if (!s.length()) return;
  char c = s[0];
  String v = s.substring(1);
  switch (c) {
    case 'c': selectCh(v.toInt()); break;
    case 'n': selectCh(ch + 1); break;
    case 'b': selectCh(ch - 1); break;
    case 'd': sendDeg(v.toFloat()); break;
    case 'u': sendUs(v.toInt()); break;
    case '+': sendDeg(ang + 5); break;
    case '-': sendDeg(ang - 5); break;
    case 'w': wiggle(); break;
    case 'o': pwm.setPWM(ch, 0, 4096); Serial.printf("CH%d signal off\n", ch); break;
    case 'a': for (int i = 0; i < 16; i++) pwm.setPWM(i, 0, 4096); Serial.println("all channels off"); break;
    case 'p': Serial.printf("CH%d  last %.0f deg / %d us\n", ch, ang, lastUs); break;
    default: help();
  }
}
