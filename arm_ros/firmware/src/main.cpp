// arm_v2 ESP32 firmware: micro-ROS over Wi-Fi + closed-loop joints.
//
//  Subscribes  /arm/joint_cmd    std_msgs/Float32MultiArray  [J1 J2 J3 J4 J5 J6 gripper]   degrees (gripper 0..100 %)
//  Publishes   /arm/joint_state  std_msgs/Float32MultiArray  [J1 .. gripper, faultBits]    measured / current
//
//  J1  base      continuous servo (PCA ch15) + AS5600 on mux ch7   closed loop
//  J2  shoulder  NEMA17 + DRV8825 (STEP25 DIR26 EN27) + AS5600     closed loop
//  J3..J6, gripper   positional servos on the PCA9685, smoothed at the max_speed in arm_limits.yaml
//
//  Angles are in the SIMULATION frame (zero = arm straight out). Limits, directions and speeds come
//  from arm_config.h, generated from arm_limits.yaml.
//
//  USB serial (115200):  z1 = set J1 zero here   z2 = set J2 zero here   p = status
//                        m<n> = J2 sensor mux channel   h / e = hold / release shoulder motor
#include <Arduino.h>
#include <WiFi.h>
#include <ArduinoOTA.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <Preferences.h>
#include "esp_timer.h"
#include <micro_ros_platformio.h>
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <std_msgs/msg/float32_multi_array.h>
#include <rmw_microros/rmw_microros.h>
#include "arm_config.h"
static float limMin[NJ], limMax[NJ];   // runtime limits: config values unless overridden from the PC (saved in flash)

// ------------------------- hardware constants -------------------------
static const uint8_t MUX = 0x73, AS = 0x36;
static const uint8_t J1_MUX_CH = 7, J1_SERVO_CH = 15;
static const int STEP_PIN = 25, DIR_PIN = 26, EN_PIN = 27;
static const bool J2_INVERT = false;
static const float J2_MAX_SPS_ABS = 2000, J2_ACCEL = 1500, V0 = 150;
static const float J1_TOL = 1.0, J1_REENGAGE = 3.0;

Adafruit_PWMServoDriver pwm(0x40);
Preferences pj1, pj2;

// ------------------------- shared state -------------------------
static volatile float cmdQ[NJ];      // commanded, simulation frame
static volatile float repQ[NJ];      // reported, simulation frame
static volatile uint8_t faultBits = 0;   // 1 J1 fault, 2 J2 fault, 4 J1 sensor lost, 8 J2 sensor lost
static volatile bool gotCmd = false;

static float wrap180(float a) { while (a > 180) a -= 360; while (a < -180) a += 360; return a; }
static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

// ------------------------- AS5600 -------------------------
static bool selectMux(int ch) {
  Wire.beginTransmission(MUX); Wire.write(1 << ch);
  return Wire.endTransmission() == 0;
}
static bool readAS(int ch, float &deg) {
  if (!selectMux(ch)) return false;
  Wire.beginTransmission(AS); Wire.write(0x0B);
  if (Wire.endTransmission(false)) return false;
  if (Wire.requestFrom(AS, (uint8_t)1) != 1) return false;
  uint8_t st = Wire.read();
  if (!(st & 0x20)) return false;
  Wire.beginTransmission(AS); Wire.write(0x0C);
  if (Wire.endTransmission(false)) return false;
  if (Wire.requestFrom(AS, (uint8_t)2) != 2) return false;
  uint16_t r = ((uint16_t)Wire.read() << 8) | Wire.read();
  deg = (r & 0x0FFF) * 360.0f / 4096.0f;
  return true;
}
static bool readRetry(int ch, float &deg) {
  for (int i = 0; i < 3; i++) { if (readAS(ch, deg)) return true; delay(3); }
  return false;
}

// ------------------------- J1 (continuous servo + AS5600) -------------------------
static int   j1StopUs = J1_STOP_US_DEFAULT;
static float j1MinD = J1_MIN_DRIVE_DEFAULT;
static int   j1Sgn = J1_SGN_DEFAULT;
static float j1Zero = 0, j1Cur = 0, j1Tgt = 0, j1ErrStart = 0, j1LastErr = 0;
static float kp1 = 3.0, maxExtra1 = 120;
static bool  j1Run = false, j1Fault = false, j1DirChecked = false;
static uint32_t j1Start = 0, j1FaultAt = 0;

static void j1Drive(float delta) { pwm.writeMicroseconds(J1_SERVO_CH, j1StopUs + (int)delta); }
static void j1Begin() {
  float e = wrap180(j1Tgt - j1Cur);
  j1Run = true; j1Start = millis(); j1DirChecked = false;
  j1ErrStart = fabsf(e); j1LastErr = e;
}
static void j1Failed() { j1Run = false; j1Fault = true; j1FaultAt = millis(); j1Drive(0); }

static void j1Update(float newTgt) {
  float a;
  if (!readAS(J1_MUX_CH, a)) { j1Drive(0); j1Run = false; faultBits |= 4; return; }
  faultBits &= ~4;
  j1Cur = wrap180(a - j1Zero);
  if (fabsf(newTgt - j1Tgt) > 0.4f) {
    j1Tgt = newTgt;
    if (j1Fault && millis() - j1FaultAt > 3000) j1Fault = false;     // retry after a pause
  }
  if (j1Fault) { j1Drive(0); faultBits |= 1; return; }
  faultBits &= ~1;
  float err = wrap180(j1Tgt - j1Cur);
  if (!j1Run) {
    if (fabsf(err) > J1_REENGAGE) j1Begin(); else { j1Drive(0); return; }
  }
  if (fabsf(err) < J1_TOL) { j1Run = false; j1Drive(0); return; }
  if (j1LastErr * err < 0 && fabsf(err) < 8) { j1Run = false; j1Drive(0); return; }
  j1LastErr = err;
  uint32_t t = millis() - j1Start;
  if (!j1DirChecked && t > 1000) {
    j1DirChecked = true;
    if (fabsf(err) > j1ErrStart + 5) { j1Failed(); return; }          // moving the wrong way
  }
  if (t > 12000) { j1Failed(); return; }                              // stuck
  float mag = fminf(j1MinD + kp1 * fabsf(err), j1MinD + maxExtra1);
  float cmd = j1Sgn * (err > 0 ? 1 : -1) * mag;
  if (fabsf(err) < 10 && ((millis() / 20) % 4) != 0) cmd = 0;         // short pulses near the target
  j1Drive(cmd);
}

// ------------------------- J2 stepper (100 us timer) -------------------------
static volatile long posS = 0, tgtS = 0;
static volatile bool stepHigh = false, holdMotor = true;
static float vS = 0; static int curDir = 1;
static uint32_t nextStepUs = 0;
static float j2MaxSps = 1200;

static void stepperTick(void *) {
  if (stepHigh) { digitalWrite(STEP_PIN, LOW); stepHigh = false; }
  uint32_t now = (uint32_t)esp_timer_get_time();
  long remain = tgtS - posS;
  if (vS == 0) {
    if (remain == 0) return;
    if (holdMotor) digitalWrite(EN_PIN, LOW);
    curDir = remain > 0 ? 1 : -1;
    digitalWrite(DIR_PIN, ((curDir > 0) != J2_INVERT) ? HIGH : LOW);
    vS = V0; nextStepUs = now + 100;
    return;
  }
  if ((int32_t)(now - nextStepUs) < 0) return;
  long rem = (tgtS - posS) * curDir;
  if (rem == 0) { vS = 0; return; }
  float dtS = 1.0f / vS;
  float stopDist = (vS * vS) / (2 * J2_ACCEL);
  if (rem < 0 || stopDist >= rem) vS -= J2_ACCEL * dtS;
  else if (vS < j2MaxSps) { vS += J2_ACCEL * dtS; if (vS > j2MaxSps) vS = j2MaxSps; }
  if (rem < 0 && vS < V0) { vS = 0; return; }
  if (vS < V0) vS = V0;
  digitalWrite(STEP_PIN, HIGH); stepHigh = true;
  posS = posS + curDir;
  nextStepUs = now + (uint32_t)(1000000.0f / vS);
}

static int   j2Mux = 2;
static float j2Spd = J2_STEPS_PER_DEG_DEFAULT;
static int   j2Sgn = J2_SGN_DEFAULT;
static float j2Zero = 0, j2Cur = 0, j2Tgt = 0;
static float j2MarkErr = 0; static long j2MarkPos = 0;
static bool  j2Fault = false; static uint32_t j2FaultAt = 0;
static const float KP2 = 0.8f; static const long MAXREM = 400;

static void j2Stop() { tgtS = posS; }
static void j2Update(float newTgt) {
  float a;
  if (!readRetry(j2Mux, a)) { j2Stop(); faultBits |= 8; return; }
  faultBits &= ~8;
  j2Cur = wrap180(a - j2Zero);
  if (fabsf(newTgt - j2Tgt) > 0.4f) {
    j2Tgt = newTgt; j2MarkErr = fabsf(wrap180(j2Tgt - j2Cur)); j2MarkPos = posS;
    if (j2Fault && millis() - j2FaultAt > 3000) j2Fault = false;
  }
  if (j2Fault) { j2Stop(); faultBits |= 2; return; }
  faultBits &= ~2;
  float err = wrap180(j2Tgt - j2Cur);
  float dead = fmaxf(0.3f, 3.0f / j2Spd);
  if (fabsf(err) <= dead) { j2Stop(); j2MarkErr = 0; j2MarkPos = posS; return; }
  // stall guard: moving lots of steps without the error shrinking
  if (fabsf(err) < j2MarkErr - 0.5f || j2MarkErr == 0) { j2MarkErr = fabsf(err); j2MarkPos = posS; }
  else if (labs(posS - j2MarkPos) > (long)(j2MarkErr * j2Spd * 2.0f) + 800) {
    j2Stop(); j2Fault = true; j2FaultAt = millis(); return;
  }
  long n = lroundf(err * j2Spd * j2Sgn * KP2);
  if (n == 0) n = (err * j2Sgn > 0) ? 1 : -1;
  n = constrain(n, -MAXREM, MAXREM);
  tgtS = posS + n;
}

// ------------------------- positional servos -------------------------
static float svCur[NJ];                       // servo degrees (index 2..6)
static int   svCh[NJ];
static int degToUs(float d) { return SERVO_US_MIN + (int)((d / 180.0f) * (SERVO_US_MAX - SERVO_US_MIN)); }
static float servoDegFor(int i, float q) {
  if (i == 6) return clampf(90 + DIRS[i] * (q - 50) * 1.8f + ZOFF[i], 0, 180);
  return clampf(90 + DIRS[i] * q + ZOFF[i], 0, 180);
}
static float qFromServo(int i, float s) {
  if (i == 6) return 50 + DIRS[i] * (s - 90 - ZOFF[i]) / 1.8f;
  return DIRS[i] * (s - 90 - ZOFF[i]);
}
static void servosUpdate(float dt) {
  for (int i = 2; i < NJ; i++) {
    if (!ENABLED[i]) continue;
    float tgt = servoDegFor(i, cmdQ[i]);
    float spd = MAX_SPEED[i] * (i == 6 ? 1.8f : 1.0f);
    float step = spd * dt;
    float d = tgt - svCur[i];
    if (fabsf(d) > 0.01f) {
      svCur[i] += clampf(d, -step, step);
      pwm.writeMicroseconds(svCh[i], degToUs(svCur[i]));
    }
    repQ[i] = qFromServo(i, svCur[i]);
  }
}

// ------------------------- control task -------------------------
static void ctrlTask(void *) {
  uint32_t last = millis(), lastJ2 = 0;
  for (;;) {
    uint32_t now = millis();
    float dt = (now - last) / 1000.0f; last = now;
    servosUpdate(dt);
    if (ENABLED[0]) {
      float tgt = DIRS[0] * clampf(cmdQ[0], limMin[0], limMax[0]) + ZOFF[0];
      j1Update(tgt);
      repQ[0] = DIRS[0] * (j1Cur - ZOFF[0]);
    }
    if (ENABLED[1] && now - lastJ2 >= 30) {
      lastJ2 = now;
      float tgt = DIRS[1] * clampf(cmdQ[1], limMin[1], limMax[1]) + ZOFF[1];
      j2Update(tgt);
      repQ[1] = DIRS[1] * (j2Cur - ZOFF[1]);
    }
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

// ------------------------- micro-ROS -------------------------
static rcl_publisher_t pub;
static rcl_subscription_t sub;
static rcl_timer_t timer;
static rclc_executor_t executor;
static rclc_support_t support;
static rcl_allocator_t allocator;
static rcl_node_t node;
static std_msgs__msg__Float32MultiArray inMsg, outMsg;
static float inBuf[24], outBuf[16];

// after z1/z2 the joint ignores ROS commands until ROS sends a value near where the joint now is (i.e. it re-synced)
static volatile bool zLock[2] = {false, false};
static void onCmd(const void *msgin) {
  const std_msgs__msg__Float32MultiArray *m = (const std_msgs__msg__Float32MultiArray *)msgin;
  if (m->data.size >= 22 && m->data.data[21] > 1.5f) {      // "set limits": [7..13] min, [14..20] max, [21]=2
    for (int i = 0; i < NJ; i++) {
      float lo = m->data.data[7 + i], hi = m->data.data[14 + i];
      if (!(lo < hi)) continue;
      limMin[i] = lo; limMax[i] = hi;
      char k1[8], k2[8]; snprintf(k1, sizeof k1, "ln%d", i); snprintf(k2, sizeof k2, "lx%d", i);
      pj1.putFloat(k1, lo); pj1.putFloat(k2, hi);
    }
    Serial.println("limits saved");
  }
  if (m->data.size >= 15 && m->data.data[14] > 0.5f) {      // "save HOME" message: [0..6] cmd, [7..13] home per joint, [14]=1
    for (int i = 2; i < NJ; i++) {
      char hk[8]; snprintf(hk, sizeof hk, "hm%d", i);
      pj1.putFloat(hk, clampf(m->data.data[7 + i], limMin[i], limMax[i]));
    }
    Serial.println("home saved");
  }
  for (size_t i = 0; i < NJ && i < m->data.size; i++) {
    float v = m->data.data[i];
    if (isnan(v)) continue;
    if (i < 2 && zLock[i]) {
      if (fabsf(v - repQ[i]) < 3.0f) zLock[i] = false; else continue;
    }
    cmdQ[i] = clampf(v, limMin[i], limMax[i]);
  }
  gotCmd = true;
}
static void onTimer(rcl_timer_t *t, int64_t) {
  if (!t) return;
  for (int i = 0; i < NJ; i++) outBuf[i] = repQ[i];
  outBuf[NJ] = (float)faultBits;
  outMsg.data.size = NJ + 1;
  rcl_publish(&pub, &outMsg, NULL);
}

static bool createEntities() {
  allocator = rcl_get_default_allocator();
  if (rclc_support_init(&support, 0, NULL, &allocator) != RCL_RET_OK) return false;
  if (rclc_node_init_default(&node, "arm_v2_esp32", "", &support) != RCL_RET_OK) return false;
  if (rclc_subscription_init_default(&sub, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray), "/arm/joint_cmd") != RCL_RET_OK) return false;
  if (rclc_publisher_init_default(&pub, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray), "/arm/joint_state") != RCL_RET_OK) return false;
  if (rclc_timer_init_default(&timer, &support, RCL_MS_TO_NS(50), onTimer) != RCL_RET_OK) return false;
  if (rclc_executor_init(&executor, &support.context, 2, &allocator) != RCL_RET_OK) return false;
  if (rclc_executor_add_subscription(&executor, &sub, &inMsg, &onCmd, ON_NEW_DATA) != RCL_RET_OK) return false;
  if (rclc_executor_add_timer(&executor, &timer) != RCL_RET_OK) return false;
  return true;
}
static void destroyEntities() {
  rmw_context_t *rmw = rcl_context_get_rmw_context(&support.context);
  (void)rmw_uros_set_context_entity_destroy_session_timeout(rmw, 0);
  rcl_subscription_fini(&sub, &node);
  rcl_publisher_fini(&pub, &node);
  rcl_timer_fini(&timer);
  rclc_executor_fini(&executor);
  rcl_node_fini(&node);
  rclc_support_fini(&support);
}

enum State { WAITING_AGENT, AGENT_AVAILABLE, AGENT_CONNECTED, AGENT_DISCONNECTED };
static State state = WAITING_AGENT;

// ------------------------- setup / serial -------------------------
static void handleSerial() {
  if (!Serial.available()) return;
  String s = Serial.readStringUntil('\n'); s.trim(); s.toLowerCase();
  if (!s.length()) return;
  float a;
  if (s == "z1") {
    if (readAS(J1_MUX_CH, a)) {
      j1Zero = a; pj1.putFloat("zero", a);
      // re-anchor: hold exactly here, otherwise the old target (set under the old zero) drives the joint away
      j1Cur = 0; j1Tgt = 0; j1Run = false; j1Fault = false; j1Drive(0);
      cmdQ[0] = DIRS[0] * (0 - ZOFF[0]); repQ[0] = cmdQ[0]; zLock[0] = true;
      Serial.println("J1 zero set here (ignoring ROS J1 until it re-syncs)");
    } else Serial.println("J1 sensor not readable");
  }
  else if (s == "z2") {
    if (readRetry(j2Mux, a)) {
      j2Zero = a; pj2.putFloat("zero", a);
      j2Cur = 0; j2Tgt = 0; j2Stop(); j2Fault = false;
      cmdQ[1] = DIRS[1] * (0 - ZOFF[1]); repQ[1] = cmdQ[1]; zLock[1] = true;
      Serial.println("J2 zero set here");
    } else Serial.println("J2 sensor not readable");
  }
  else if (s[0] == 'm') { j2Mux = constrain(s.substring(1).toInt(), 0, 6); pj2.putInt("mux", j2Mux); Serial.printf("J2 mux channel %d\n", j2Mux); }
  else if (s == "lc") { for (int i = 0; i < NJ; i++) { char k1[8], k2[8]; snprintf(k1, sizeof k1, "ln%d", i); snprintf(k2, sizeof k2, "lx%d", i); pj1.remove(k1); pj1.remove(k2); } Serial.println("limit overrides cleared - reset the board to use arm_config.h limits"); }
  else if (s == "h") { holdMotor = true; digitalWrite(EN_PIN, LOW); Serial.println("shoulder held"); }
  else if (s == "e") { holdMotor = false; tgtS = posS; digitalWrite(EN_PIN, HIGH); Serial.println("shoulder released"); }
  else if (s == "p") {
    Serial.printf("wifi %s ip %s  agent %s:%d  state %d  cmd %s  fault %d\n",
      WiFi.status() == WL_CONNECTED ? "ok" : "DOWN", WiFi.localIP().toString().c_str(), AGENT_IP, AGENT_PORT, (int)state, gotCmd ? "yes" : "none", faultBits);
    for (int i = 0; i < NJ; i++) Serial.printf("  %d cmd %.1f  now %.1f  %s\n", i + 1, (float)cmdQ[i], (float)repQ[i], ENABLED[i] ? "" : "(disabled)");
  } else Serial.println("z1 | z2 | m<n> | h | e | p");
}

void setup() {
  pinMode(EN_PIN, OUTPUT); digitalWrite(EN_PIN, LOW);   // energise the shoulder from the first instant: never release it at boot
  pinMode(STEP_PIN, OUTPUT); pinMode(DIR_PIN, OUTPUT);
  Serial.begin(115200);
  Wire.begin(21, 22); Wire.setClock(100000);
  pwm.begin(); pwm.setOscillatorFrequency(27000000); pwm.setPWMFreq(50);

  pj1.begin("j1", false);
  for (int i = 0; i < NJ; i++) {
    char k1[8], k2[8]; snprintf(k1, sizeof k1, "ln%d", i); snprintf(k2, sizeof k2, "lx%d", i);
    limMin[i] = pj1.isKey(k1) ? pj1.getFloat(k1, LIM_MIN[i]) : LIM_MIN[i];
    limMax[i] = pj1.isKey(k2) ? pj1.getFloat(k2, LIM_MAX[i]) : LIM_MAX[i];
  }
  j1StopUs = pj1.getInt("stopUs", J1_STOP_US_DEFAULT);
  j1MinD   = pj1.getFloat("minD", J1_MIN_DRIVE_DEFAULT);
  j1Sgn    = pj1.getInt("sgn", J1_SGN_DEFAULT);
  j1Zero   = pj1.getFloat("zero", 0);
  pj2.begin("j2", false);
  j2Zero = pj2.getFloat("zero", 0);
  j2Spd  = pj2.getFloat("spd", J2_STEPS_PER_DEG_DEFAULT);
  j2Sgn  = pj2.getInt("sgn", J2_SGN_DEFAULT);
  j2Mux  = pj2.getInt("mux", 2);
  j2MaxSps = constrain(MAX_SPEED[1] * j2Spd, 100.0f, J2_MAX_SPS_ABS);

  // servo channels: config, overridden by channels you set on the old web page (prefs ch0..ch4 = J3..J6, gripper)
  for (int i = 2; i < NJ; i++) {
    svCh[i] = pj1.getUChar(("ch" + String(i - 2)).c_str(), (uint8_t)PCA_CH[i]);
    char hk[8]; snprintf(hk, sizeof hk, "hm%d", i);
    float hq = pj1.isKey(hk) ? pj1.getFloat(hk, 0) : qFromServo(i, 90);   // saved HOME, else neutral
    float sd = servoDegFor(i, hq);
    svCur[i] = sd;
    if (ENABLED[i]) pwm.writeMicroseconds(svCh[i], degToUs(sd));
    cmdQ[i] = hq; repQ[i] = hq;
  }
  // J1 / J2: hold still where they are now
  float a;
  if (readAS(J1_MUX_CH, a)) j1Cur = wrap180(a - j1Zero); else j1Fault = true;
  j1Tgt = j1Cur; j1Drive(0);
  cmdQ[0] = DIRS[0] * (j1Cur - ZOFF[0]); repQ[0] = cmdQ[0];
  if (readRetry(j2Mux, a)) j2Cur = wrap180(a - j2Zero);
  j2Tgt = j2Cur;
  cmdQ[1] = DIRS[1] * (j2Cur - ZOFF[1]); repQ[1] = cmdQ[1];

  if (holdMotor) digitalWrite(EN_PIN, LOW);
  esp_timer_handle_t t; esp_timer_create_args_t args = {};
  args.callback = &stepperTick; args.name = "stepper";
  esp_timer_create(&args, &t); esp_timer_start_periodic(t, 100);

  inMsg.data.data = inBuf; inMsg.data.capacity = 24; inMsg.data.size = 0;
  inMsg.layout.dim.data = NULL; inMsg.layout.dim.size = 0; inMsg.layout.dim.capacity = 0; inMsg.layout.data_offset = 0;
  outMsg.data.data = outBuf; outMsg.data.capacity = 16; outMsg.data.size = 0;
  outMsg.layout.dim.data = NULL; outMsg.layout.dim.size = 0; outMsg.layout.dim.capacity = 0; outMsg.layout.data_offset = 0;

  IPAddress agentIp; agentIp.fromString(AGENT_IP);
  set_microros_wifi_transports((char *)WIFI_SSID, (char *)WIFI_PASS, agentIp, AGENT_PORT);
  WiFi.setSleep(false);   // modem sleep adds 100-300 ms latency, which made the agent ping time out
  ArduinoOTA.setHostname("arm"); ArduinoOTA.begin();

  Serial.printf("Wi-Fi %s  IP %s   agent %s:%d\n", WIFI_SSID, WiFi.localIP().toString().c_str(), AGENT_IP, AGENT_PORT);
  Serial.printf("J1 %.1f deg, J2 %.1f deg (mux %d, %.2f steps/deg, dir %d)\n", (float)j1Cur, (float)j2Cur, j2Mux, j2Spd, j2Sgn);
  xTaskCreatePinnedToCore(ctrlTask, "ctrl", 8192, NULL, 2, NULL, 1);
}

void loop() {
  ArduinoOTA.handle();
  handleSerial();
  switch (state) {
    case WAITING_AGENT:
      static uint32_t lastPing = 0;
      if (millis() - lastPing > 1000) {
        lastPing = millis();
        if (rmw_uros_ping_agent(500, 2) == RMW_RET_OK) { state = AGENT_AVAILABLE; Serial.println("agent answered"); }
      }
      break;
    case AGENT_AVAILABLE:
      if (createEntities()) { state = AGENT_CONNECTED; Serial.println("micro-ROS connected"); }
      else { Serial.println("micro-ROS entity setup failed, retrying"); destroyEntities(); state = WAITING_AGENT; }
      break;
    case AGENT_CONNECTED: {
      static uint32_t lastChk = 0;
      if (millis() - lastChk > 500) {
        lastChk = millis();
        if (rmw_uros_ping_agent(300, 3) != RMW_RET_OK) { state = AGENT_DISCONNECTED; Serial.println("agent lost"); break; }
      }
      rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10));
      break;
    }
    case AGENT_DISCONNECTED:
      destroyEntities(); state = WAITING_AGENT;
      break;
  }
  delay(2);
}
