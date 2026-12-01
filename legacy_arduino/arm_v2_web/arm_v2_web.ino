// arm_v2 web control: page with a slider for every joint.
// The ESP32 joins your home Wi-Fi; open the IP printed in the Serial Monitor (or http://arm.local).
// If it cannot join, it makes its own Wi-Fi "arm_v2" (password arm12345) -> http://192.168.4.1
//
// Joints (slider order):
//   J1  base, continuous 360 servo + AS5600 (closed loop)   PCA9685 CH15, AS5600 on mux ch7
//   J2  shoulder, NEMA17 + DRV8825 (open loop for now)     STEP 25, DIR 26, EN 27
//   J3..J6, Gripper: normal positional servos (start at 90 deg)

#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <Preferences.h>
#include "esp_timer.h"

// ===================== CONFIG (edit here) =====================
const char* WIFI_SSID = "SHANTO";           // your home Wi-Fi
const char* WIFI_PASS = "CHANGE_ME";
const char* AP_SSID = "arm_v2";             // fallback hotspot if the home Wi-Fi is not found
const char* AP_PASS = "arm12345";           // at least 8 characters

// ---- J1 base (continuous servo + AS5600) ----
const uint8_t MUX = 0x73, AS = 0x36;
const uint8_t J1_MUX_CH = 7, J1_SERVO_CH = 15;
const float J1_LO = -90, J1_HI = 90;        // slider range, degrees from the saved zero
const float J1_TOL = 2.0, J1_REENGAGE = 4.0;

// ---- J2 shoulder (stepper) ----
const int   STEP_PIN = 25, DIR_PIN = 26, EN_PIN = 27;
const float STEPS_PER_REV = 3200;           // 200 x 16 (1/16 microstep)
const float J2_GEAR   = 1.0;                // reduction motor -> shoulder (slider degrees = joint degrees)
const bool  J2_INVERT = false;              // flip if the shoulder moves the wrong way
const float J2_ABS = 180;                   // hard safety cap for the range you can set on the page
float j2Lo = -45, j2Hi = 45;                // shoulder range (degrees from power-up position); set on the web page, saved
const float J2_MAX_SPS = 1200;              // top speed, steps/s
const float J2_ACCEL   = 1500;              // steps/s^2

// ---- Positional servos on the PCA9685 (power-up position assumed to be 90 deg) ----
struct Joint { const char* name; uint8_t ch; float lo, hi; float cur, tgt; };
Joint sv[] = {
  { "J3 (DS3218)",    14, 0, 180, 90, 90 },
  { "J4 (MG996R)",    13, 0, 180, 90, 90 },
  { "J5 (MG996R)",    12, 0, 180, 90, 90 },
  { "J6 wrist (MG90S)", 11, 0, 180, 90, 90 },
  { "Gripper (MG90S)", 10, 0, 180, 90, 90 },
};
const int NS = sizeof(sv) / sizeof(sv[0]);
const float SERVO_SPEED = 60;               // deg per second (smooth motion)
const int SERVO_US_MIN = 500, SERVO_US_MAX = 2500;
// ===============================================================

Adafruit_PWMServoDriver pwm(0x40);
Preferences prefs;
WebServer server(80);

// ---------- J1 state ----------
int   stopUs = 1548;
float minD = 66;
int   sgn = 1;
float zeroDeg = 0;
float kp = 3.0, maxExtra = 120;
float j1Cur = 0, j1Tgt = 0, j1ErrStart = 0, j1LastErr = 0;
bool  j1Run = false, j1Fault = false, j1DirChecked = false;
uint32_t j1Start = 0;

float wrap180(float a) { while (a > 180) a -= 360; while (a < -180) a += 360; return a; }

float readAngle(bool &ok) {
  Wire.beginTransmission(MUX); Wire.write(1 << J1_MUX_CH);
  if (Wire.endTransmission()) { ok = false; return 0; }
  Wire.beginTransmission(AS); Wire.write(0x0B); Wire.endTransmission(false);
  if (Wire.requestFrom(AS, (uint8_t)1) != 1) { ok = false; return 0; }
  uint8_t st = Wire.read();
  if (!(st & 0x20)) { ok = false; return 0; }
  Wire.beginTransmission(AS); Wire.write(0x0C); Wire.endTransmission(false);
  if (Wire.requestFrom(AS, (uint8_t)2) != 2) { ok = false; return 0; }
  uint16_t r = ((uint16_t)Wire.read() << 8) | Wire.read();
  r &= 0x0FFF;
  ok = true;
  return r * 360.0f / 4096.0f;
}

void j1Drive(float delta) { pwm.writeMicroseconds(J1_SERVO_CH, stopUs + (int)delta); }

void startJ1() {
  float e = wrap180(j1Tgt - j1Cur);
  j1Run = true; j1Start = millis(); j1DirChecked = false;
  j1ErrStart = fabsf(e); j1LastErr = e;
}

void j1Update() {
  bool ok; float a = readAngle(ok);
  if (!ok) { j1Drive(0); j1Run = false; j1Fault = true; return; }
  j1Cur = wrap180(a - zeroDeg);
  if (j1Fault) { j1Drive(0); return; }
  float err = wrap180(j1Tgt - j1Cur);
  if (!j1Run) {
    if (fabsf(err) > J1_REENGAGE) startJ1();      // pushed away from the target: correct it
    else { j1Drive(0); return; }
  }
  if (fabsf(err) < J1_TOL) { j1Run = false; j1Drive(0); return; }
  if (j1LastErr * err < 0 && fabsf(err) < 8) { j1Run = false; j1Drive(0); return; }
  j1LastErr = err;
  uint32_t t = millis() - j1Start;
  if (!j1DirChecked && t > 1000) {
    j1DirChecked = true;
    if (fabsf(err) > j1ErrStart + 5) { j1Run = false; j1Fault = true; j1Drive(0); return; }   // wrong way
  }
  if (t > 12000) { j1Run = false; j1Fault = true; j1Drive(0); return; }                       // stuck
  float mag = fminf(minD + kp * fabsf(err), minD + maxExtra);
  float cmd = sgn * (err > 0 ? 1 : -1) * mag;
  if (fabsf(err) < 10 && ((millis() / 20) % 4) != 0) cmd = 0;   // short pulses near the target
  j1Drive(cmd);
}

// ---------- positional servos ----------
int degToUs(float d) { return SERVO_US_MIN + (int)((d / 180.0f) * (SERVO_US_MAX - SERVO_US_MIN)); }
void writeServo(Joint &s) { pwm.writeMicroseconds(s.ch, degToUs(s.cur)); }

void servosUpdate() {
  float step = SERVO_SPEED * 0.02f;
  for (int i = 0; i < NS; i++) {
    Joint &s = sv[i];
    if (fabsf(s.tgt - s.cur) > 0.01f) {
      s.cur += constrain(s.tgt - s.cur, -step, step);
      writeServo(s);
    }
  }
}

// ---------- J2 stepper (runs from a 100 us timer, so the web server never stalls it) ----------
volatile long posS = 0, tgtS = 0;
volatile bool stepHigh = false, holdMotor = true;
float vS = 0; int curDir = 1;
uint32_t nextStepUs = 0, idleSince = 0;
const float V0 = 150;                        // start/stop speed, steps/s

static void stepperTick(void *) {
  if (stepHigh) { digitalWrite(STEP_PIN, LOW); stepHigh = false; }
  uint32_t now = (uint32_t)esp_timer_get_time();
  long remain = tgtS - posS;
  if (vS == 0) {
    if (remain == 0) {
      if (!holdMotor && (now - idleSince) > 2000000UL) digitalWrite(EN_PIN, HIGH);
      return;
    }
    digitalWrite(EN_PIN, LOW);
    curDir = remain > 0 ? 1 : -1;
    digitalWrite(DIR_PIN, ((curDir > 0) != J2_INVERT) ? HIGH : LOW);
    vS = V0; nextStepUs = now + 100;
    return;
  }
  if ((int32_t)(now - nextStepUs) < 0) return;
  long rem = (tgtS - posS) * curDir;
  if (rem == 0) { vS = 0; idleSince = now; return; }
  float dtS = 1.0f / vS;
  float stopDist = (vS * vS) / (2 * J2_ACCEL);
  if (rem < 0 || stopDist >= rem) vS -= J2_ACCEL * dtS;
  else if (vS < J2_MAX_SPS) { vS += J2_ACCEL * dtS; if (vS > J2_MAX_SPS) vS = J2_MAX_SPS; }
  if (rem < 0 && vS < V0) { vS = 0; idleSince = now; return; }   // stopped past target, will reverse
  if (vS < V0) vS = V0;
  digitalWrite(STEP_PIN, HIGH); stepHigh = true;
  posS = posS + curDir;
  nextStepUs = now + (uint32_t)(1000000.0f / vS);
}

float j2Deg() { return posS * 360.0f / (STEPS_PER_REV * J2_GEAR); }

// ---------- web page ----------
const char PAGE[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html><head><meta name="viewport" content="width=device-width,initial-scale=1">
<title>arm_v2</title>
<style>
body{font-family:system-ui,sans-serif;background:#111;color:#eee;max-width:560px;margin:auto;padding:12px}
.row{margin:16px 0}.top{display:flex;justify-content:space-between;margin-bottom:4px}
input[type=range]{width:100%;height:36px}
button{padding:10px 14px;margin:4px 4px 4px 0;border:0;border-radius:8px;font-size:15px;color:#fff}
.stop{background:#c0392b}.home{background:#2c7be5}.zero{background:#555}
.val{font-variant-numeric:tabular-nums}small{color:#9aa}
input[type=number]{width:64px;padding:6px;background:#222;color:#eee;border:1px solid #555;border-radius:6px}.rng{margin-top:6px;color:#9aa}
</style></head><body>
<h2>arm_v2 control</h2>
<div>
<button class="stop" onclick="fetch('/stop')">STOP</button>
<button class="home" onclick="goHome()">Home</button>
<button class="zero" onclick="if(confirm('Set J1 zero at its current position?'))fetch('/zero')">Set J1 zero</button>
<label><input type="checkbox" id="hold" checked onchange="fetch('/hold?v='+(this.checked?1:0))"> hold shoulder</label>
</div>
<div id="list"></div>
<div id="flt" style="color:#ff6b6b;margin-top:10px"></div>
<script>
var cfg=[],sl=[],lab=[],act=[],tm=[];
function send(i){if(tm[i])return;tm[i]=setTimeout(function(){tm[i]=0;fetch('/set?j='+i+'&v='+sl[i].value);},60);}
function build(){
 var L=document.getElementById('list');
 cfg.forEach(function(c,i){
  var d=document.createElement('div');d.className='row';
  d.innerHTML='<div class="top"><b>'+c.n+'</b><span><span class="val" id="v'+i+'"></span>&deg; <small id="a'+i+'"></small></span></div><input type="range" id="s'+i+'" min="'+c.lo+'" max="'+c.hi+'" step="1" value="'+c.v+'">';
  if(i==1){var e=document.createElement('div');e.className='rng';e.innerHTML='range <input id="rlo" type="number" value="'+c.lo+'"> to <input id="rhi" type="number" value="'+c.hi+'"> deg <button class="zero" onclick="setRange()">Set range</button>';d.appendChild(e);}
  if(i>=2){var g=document.createElement('div');g.className='rng';g.innerHTML='PCA channel <input type="number" min="0" max="14" value="'+c.ch+'" onchange="setCh('+i+',this.value)">';d.appendChild(g);}
  L.appendChild(d);
  var s=document.getElementById('s'+i);sl[i]=s;lab[i]=document.getElementById('v'+i);act[i]=document.getElementById('a'+i);
  lab[i].textContent=s.value;
  s.oninput=function(){lab[i].textContent=s.value;send(i);};
  s.onchange=function(){fetch('/set?j='+i+'&v='+s.value);};
 });
}
function setRange(){
 var lo=document.getElementById('rlo').value,hi=document.getElementById('rhi').value;
 fetch('/j2range?lo='+lo+'&hi='+hi).then(function(r){return r.json();}).then(function(j){
  if(j.err){alert(j.err);return;}
  var s=sl[1];s.min=j.lo;s.max=j.hi;cfg[1].lo=j.lo;cfg[1].hi=j.hi;
  if(+s.value<j.lo)s.value=j.lo;if(+s.value>j.hi)s.value=j.hi;lab[1].textContent=s.value;
  document.getElementById('rlo').value=j.lo;document.getElementById('rhi').value=j.hi;
 });
}
function setCh(i,v){fetch('/ch?j='+i+'&c='+v).then(function(r){return r.text();}).then(function(t){if(t!='ok')alert(t);});}
function goHome(){fetch('/home');cfg.forEach(function(c,i){var h=i<2?0:90;h=Math.min(c.hi,Math.max(c.lo,h));sl[i].value=h;lab[i].textContent=h;});}
function poll(){fetch('/state').then(function(r){return r.json();}).then(function(s){
 if(act[0])act[0].textContent='(now '+s.j1+')';
 if(act[1])act[1].textContent='(now '+s.j2+')';
 document.getElementById('flt').textContent=s.f?'J1 fault: sensor lost or stalled. Move the J1 slider to retry.':'';
}).catch(function(){});setTimeout(poll,700);}
fetch('/cfg').then(function(r){return r.json();}).then(function(j){cfg=j;build();poll();});
</script>
</body></html>
)rawliteral";

void handleRoot() { server.send_P(200, "text/html", PAGE); }

void handleCfg() {
  String j = "[";
  j += "{\"n\":\"J1 base (closed loop)\",\"lo\":" + String(J1_LO, 0) + ",\"hi\":" + String(J1_HI, 0) + ",\"v\":" + String(j1Tgt, 0) + "},";
  j += "{\"n\":\"J2 shoulder (stepper)\",\"lo\":" + String(j2Lo, 0) + ",\"hi\":" + String(j2Hi, 0) + ",\"v\":" + String(j2Deg(), 0) + "}";
  for (int i = 0; i < NS; i++) {
    j += ",{\"n\":\"" + String(sv[i].name) + "\",\"lo\":" + String(sv[i].lo, 0) + ",\"hi\":" + String(sv[i].hi, 0) + ",\"v\":" + String(sv[i].tgt, 0) + ",\"ch\":" + String(sv[i].ch) + "}";
  }
  j += "]";
  server.send(200, "application/json", j);
}

void handleSet() {
  int j = server.arg("j").toInt();
  float v = server.arg("v").toFloat();
  if (j == 0) {
    j1Tgt = constrain(v, J1_LO, J1_HI); j1Fault = false; startJ1();
  } else if (j == 1) {
    v = constrain(v, j2Lo, j2Hi);
    tgtS = lroundf(v / 360.0f * STEPS_PER_REV * J2_GEAR);
  } else if (j >= 2 && j < 2 + NS) {
    Joint &s = sv[j - 2];
    s.tgt = constrain(v, s.lo, s.hi);
  }
  server.send(200, "text/plain", "ok");
}

void handleState() {
  String s = "{\"j1\":" + String(j1Cur, 1) + ",\"j2\":" + String(j2Deg(), 1) + ",\"f\":" + String(j1Fault ? 1 : 0) + "}";
  server.send(200, "application/json", s);
}

void handleStop() {
  j1Run = false; j1Tgt = j1Cur; j1Drive(0);
  if (vS > 0) tgtS = posS + curDir * (long)ceilf((vS * vS) / (2 * J2_ACCEL) + 1);
  else tgtS = posS;
  for (int i = 0; i < NS; i++) sv[i].tgt = sv[i].cur;
  server.send(200, "text/plain", "stopped");
}

void handleHome() {
  j1Tgt = 0; j1Fault = false; startJ1();
  tgtS = lroundf(constrain(0.0f, j2Lo, j2Hi) / 360.0f * STEPS_PER_REV * J2_GEAR);
  for (int i = 0; i < NS; i++) sv[i].tgt = constrain(90.0f, sv[i].lo, sv[i].hi);
  server.send(200, "text/plain", "home");
}

void handleHold() {
  holdMotor = server.arg("v").toInt() != 0;
  if (holdMotor) digitalWrite(EN_PIN, LOW); else idleSince = (uint32_t)esp_timer_get_time();
  server.send(200, "text/plain", "ok");
}

void handleJ2Range() {
  float lo = server.arg("lo").toFloat(), hi = server.arg("hi").toFloat();
  if (!(lo < hi) || lo < -J2_ABS || hi > J2_ABS) {
    server.send(200, "application/json", "{\"err\":\"range must have min < max and stay within +/-180\"}");
    return;
  }
  j2Lo = lo; j2Hi = hi;
  prefs.putFloat("j2lo", j2Lo); prefs.putFloat("j2hi", j2Hi);
  long a = lroundf(j2Lo / 360.0f * STEPS_PER_REV * J2_GEAR), b = lroundf(j2Hi / 360.0f * STEPS_PER_REV * J2_GEAR);
  if (tgtS < a) tgtS = a;                     // if it is outside the new range it moves back inside
  if (tgtS > b) tgtS = b;
  server.send(200, "application/json", "{\"lo\":" + String(j2Lo, 0) + ",\"hi\":" + String(j2Hi, 0) + "}");
}

void handleCh() {
  int j = server.arg("j").toInt();
  int c = server.arg("c").toInt();
  int idx = j - 2;
  if (idx < 0 || idx >= NS) { server.send(200, "text/plain", "bad joint"); return; }
  if (c < 0 || c > 15 || c == J1_SERVO_CH) { server.send(200, "text/plain", "channel must be 0-14 (15 is J1)"); return; }
  pwm.setPWM(sv[idx].ch, 0, 4096);            // stop signalling on the old channel
  sv[idx].ch = c;
  writeServo(sv[idx]);                        // hold the current angle on the new channel
  prefs.putUChar(("ch" + String(idx)).c_str(), c);
  server.send(200, "text/plain", "ok");
}

void handleZero() {
  bool ok; float a = readAngle(ok);
  if (ok) { zeroDeg = a; prefs.putFloat("zero", zeroDeg); j1Cur = 0; j1Tgt = 0; j1Run = false; j1Fault = false; }
  server.send(200, ok ? "text/plain" : "text/plain", ok ? "zero set" : "no sensor");
}

void setup() {
  pinMode(EN_PIN, OUTPUT); digitalWrite(EN_PIN, HIGH);     // stepper off until set up
  pinMode(STEP_PIN, OUTPUT); pinMode(DIR_PIN, OUTPUT);
  Serial.begin(115200);

  Wire.begin(21, 22); Wire.setClock(100000);
  pwm.begin(); pwm.setOscillatorFrequency(27000000); pwm.setPWMFreq(50);

  prefs.begin("j1", false);
  stopUs  = prefs.getInt("stopUs", 1548);
  minD    = prefs.getFloat("minD", 66);
  sgn     = prefs.getInt("sgn", 1);
  zeroDeg = prefs.getFloat("zero", 0);
  j2Lo    = prefs.getFloat("j2lo", j2Lo);
  j2Hi    = prefs.getFloat("j2hi", j2Hi);

  // J1: hold still and aim at wherever it is now
  bool ok; float a = readAngle(ok);
  if (ok) { j1Cur = wrap180(a - zeroDeg); j1Tgt = j1Cur; } else { j1Fault = true; }
  j1Drive(0);

  // positional servos: write 90 deg (they are already there)
  for (int i = 0; i < NS; i++) {
    sv[i].ch = prefs.getUChar(("ch" + String(i)).c_str(), sv[i].ch);
    writeServo(sv[i]);
  }

  // shoulder
  if (holdMotor) digitalWrite(EN_PIN, LOW);
  esp_timer_handle_t t;
  esp_timer_create_args_t args = {};
  args.callback = &stepperTick;
  args.name = "stepper";
  esp_timer_create(&args, &t);
  esp_timer_start_periodic(t, 100);

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.print("Connecting to Wi-Fi");
  for (int i = 0; i < 40 && WiFi.status() != WL_CONNECTED; i++) { delay(500); Serial.print("."); }
  Serial.println();
  bool online = WiFi.status() == WL_CONNECTED;
  if (!online) { WiFi.mode(WIFI_AP); WiFi.softAP(AP_SSID, AP_PASS); }
  else MDNS.begin("arm");
  server.on("/", handleRoot);
  server.on("/cfg", handleCfg);
  server.on("/set", handleSet);
  server.on("/state", handleState);
  server.on("/stop", handleStop);
  server.on("/home", handleHome);
  server.on("/hold", handleHold);
  server.on("/zero", handleZero);
  server.on("/j2range", handleJ2Range);
  server.on("/ch", handleCh);
  server.begin();

  Serial.printf("J1 sensor %s, J1 angle %.1f\n", ok ? "OK" : "NOT FOUND", j1Cur);
  if (online) Serial.printf("Wi-Fi %s connected  ->  open http://%s  (or http://arm.local)\n", WIFI_SSID, WiFi.localIP().toString().c_str());
  else Serial.printf("Home Wi-Fi not found. Hotspot %s (password %s)  ->  open http://%s\n", AP_SSID, AP_PASS, WiFi.softAPIP().toString().c_str());
}

void loop() {
  server.handleClient();
  static uint32_t last = 0;
  if (millis() - last >= 20) {
    last = millis();
    j1Update();
    servosUpdate();
  }
}
