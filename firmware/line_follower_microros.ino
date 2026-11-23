/**************************************************************************************
 * LINE FOLLOWER + micro-ROS TELEMETRY   (HIGH-SPEED VERSION)
 * ESP32 DevKit v1 | TB6612FNG | 2x N20 6V (600 rpm) | 5x TCRT5000 digital | GY-87 MPU6050
 * PC: Ubuntu 22.04 + ROS 2 Humble + micro-ROS agent (WiFi/UDP)
 *
 * WHAT CHANGED vs the previous sketch (pins, sensors, ROS topics are the same):
 *  - PID works on a NORMALISED error (-2 … +2 sensor spacings) with a dt-based,
 *    low-pass-filtered derivative. The old gains (Kp=45 on a ±200 error) saturated
 *    the output for almost any error -> bang-bang -> the robot kept hard-pivoting
 *    ("stop, adjust, go"). Now steering is proportional and smooth.
 *  - Speed scheduling: full speed on straights, automatically slower the further
 *    the line is off-centre (this is what makes max speed usable).
 *  - Wheel mixer keeps the DIFFERENCE between wheels when one wheel hits 255
 *    (the old code just clipped it, so steering authority vanished at high speed).
 *  - Pivot / reverse of the inner wheel only when the steer demand needs it.
 *  - Short line-loss gaps are ridden through (hold) before the recovery spin starts.
 *  - Fixed 500 Hz control loop (was delay(3) + variable I2C time).
 *  - IMU read at 100 Hz instead of every loop; soft-start / acceleration limit.
 *  - Motor dead-zone compensation + 20 kHz PWM (quieter, smoother low-speed torque).
 *  - Battery monitoring stays removed.
 **********************************************************************/
#include <micro_ros_arduino.h>  // MUST be first
#include <rmw_microros/rmw_microros.h>
#include <WiFi.h>
#include <WiFiUdp.h>

#include "secrets.h"
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <std_msgs/msg/int16_multi_array.h>
#include <std_msgs/msg/float32.h>
#include <std_msgs/msg/float32_multi_array.h>
#include <std_msgs/msg/bool.h>

#include <Wire.h>
#include <math.h>

/* ============================ USER CONFIG ============================ */

const char* AGENT_IP = "192.168.1.72";  // PC IP from: hostname -I
const uint16_t AGENT_PORT = 8888;
const uint16_t LOCAL_PORT = 8889;

#define REQUIRE_ROS_ENABLE 0  // 0 = drive at power-on \
                              // 1 = stand still until /robot/enable true

#define TELEMETRY_MS 20  // 50 Hz fast telemetry

/* ============================ PINS (unchanged) ============================ */
#define SENSOR_COUNT 5
const uint8_t sensorPins[SENSOR_COUNT] = { 18, 19, 23, 25, 13 };

#define PWMA 26
#define AIN1 27
#define AIN2 32
#define PWMB 33
#define BIN1 5
#define BIN2 4

#define SDA_PIN 21
#define SCL_PIN 22

#define PIN_LED 2  // onboard LED = ROS heartbeat

/* ============================ MPU (unchanged) ============================ */
#define MPU_ADDR 0x68
#define MPU_PWR_MGMT_1 0x6B
#define MPU_ACCEL_CONFIG 0x1C
#define MPU_GYRO_CONFIG 0x1B
#define MPU_CONFIG 0x1A
#define MPU_ACCEL_XOUT_H 0x3B
#define MPU_WHO_AM_I 0x75

/* ============================ PID ============================
 * NEW SCALE: error is in "sensor spacings" (-2.0 … +2.0),
 *            derivative is in spacings per SECOND,
 *            output (steer) is in PWM counts.
 * Old gains are NOT compatible with this scale. Tune from these starting values.
 */
volatile float Kp = 55.0;  // volatile: tunable live over ROS
volatile float Kd = 1.5;
volatile float Ki = 0.0;

float previousError = 0.0;
float dFilt = 0.0;  // filtered derivative
volatile float integral = 0.0;

/* ============================ SPEED / DRIVE TUNING ============================ */
const int MAX_PWM = 255;
int straightSpeed = 255;  // speed when the line is centred (max = 255)
int turnSpeed = 110;      // speed when the line is at the outermost sensor
                          // (speed is blended between the two by |error|)

const float MAX_STEER = 200.0;  // max wheel-speed difference / 2
const int MAX_REVERSE = 120;    // max reverse PWM of the inner wheel (0 = never reverse)
const int ACCEL_STEP = 2;       // PWM added per loop when speeding up (2 @500 Hz = 1000/s)
                                // slowing down is instant
const int MIN_PWM = 30;         // motor dead-zone: lowest PWM that really turns the N20

/* derivative filter + integrator */
const float D_TAU = 0.012f;     // seconds, derivative low-pass
const float INT_LIMIT = 1.0f;   // anti-windup (error*seconds)

/* line-loss behaviour */
const uint32_t LOST_HOLD_MS = 40;  // ride through gaps/flicker this long
const int LOST_SPEED = 80;         // speed during recovery spin (was 90)
const float LOST_STEER = 140.0;    // pivot strength during recovery (was 170: it whipped past the line)

/* corner handling (anti-overshoot) */
const float TURN_FULL_ERR = 1.2f;  // |error| (spacings) at which speed is already down to turnSpeed (was 2.0)
const float DSLOW_GAIN = 2.0f;     // anticipatory braking: PWM removed per (spacing/s) while the error is growing
const float EDGE_ERR = 1.0f;       // beyond this |error| (line under an outer sensor) extra steering is added
const float EDGE_BOOST = 90.0f;    // extra steer PWM when the line is under the outermost sensor

/* loop timing */
const uint32_t LOOP_US = 2000;    // 500 Hz control loop
const uint32_t PITCH_US = 10000;  // IMU read every 10 ms
#define PWM_FREQ 20000            // Hz (TB6612 handles up to 100 kHz)

/* climb logic (same idea as before) */
const float PITCH_START = 5.0;  // deg. If it slows down on flat ground while
const float PITCH_GAIN = 3.0;   // accelerating, raise PITCH_START.
const int MIN_CLIMB_SPEED = 60;

/* IMU zero-calibration at boot: put the robot on LEVEL ground and keep it still.
 * Samples that stay within +/-IMU_CAL_BAND deg of the running average count as "still".
 * After IMU_CAL_MS of that, the average becomes pitch = 0 and the robot starts driving.
 * Single noisy/glitchy samples outside the band are simply ignored; only a sustained
 * out-of-band period (real movement) restarts the countdown. */
#define IMU_CAL_ENABLE 1
const uint32_t IMU_CAL_MS = 5000;          // how long it must stay within the band
const float IMU_CAL_BAND = 5.0;             // deg: allowed error range around the average
const int IMU_CAL_OUTLIER_MAX = 15;         // this many consecutive out-of-band samples (~150 ms) = movement -> restart
const uint32_t IMU_CAL_TIMEOUT_MS = 30000;  // never wait forever: zero with what was collected
float pitchOffset = 0.0;                    // mounting-tilt offset found by the calibration

int lastLineDirection = 0;
float lastPosition = 0.0;  // last valid line position (spacings)
bool lineLost = false;
bool mpuOK = false;
float pitchFiltered = 0.0;

/* ====================== SHARED TELEMETRY STATE ====================== */
/* written by control loop (core 1), read by ROS task (core 0) */
volatile int16_t motorLNow = 0, motorRNow = 0, speedNow = 0;  // signed: negative = reverse
volatile int16_t sensorState[SENSOR_COUNT];                   // raw digitalRead, 0 = line
volatile float errNow = 0, intNow = 0, dNow = 0;
volatile float pNow = 0, iNow = 0, dTermNow = 0, corrNow = 0;
volatile float linePosNow = 0, pitchNow = 0;  // linePos kept in old ±200 units
volatile bool robotEnabled = (REQUIRE_ROS_ENABLE == 0);
volatile bool agentOK = false;

/* IMU calibration status for the dashboard: 0 = no IMU / disabled, 1 = calibrating, 2 = done */
volatile uint8_t imuCalState = 0;
volatile float imuCalElapsed = 0, imuCalDev = 0;  // seconds held in band, max deviation seen (deg)

/* ================= micro-ROS TRANSPORT: WiFi UDP ================= */
WiFiUDP uxr_udp;
typedef struct {
  IPAddress ip;
  uint16_t port;
} agent_addr_t;
agent_addr_t agent_addr;
bool udp_bound = false;

bool microros_udp_open(uxrCustomTransport* t) {
  (void)t;
  if (!udp_bound) udp_bound = (uxr_udp.begin(LOCAL_PORT) == 1);
  return udp_bound;
}
bool microros_udp_close(uxrCustomTransport* t) {
  (void)t;
  return true;
}

size_t microros_udp_write(uxrCustomTransport* t, const uint8_t* buf, size_t len, uint8_t* errcode) {
  (void)errcode;
  agent_addr_t* a = (agent_addr_t*)t->args;
  uxr_udp.beginPacket(a->ip, a->port);
  size_t n = uxr_udp.write(buf, len);
  uxr_udp.endPacket();
  return n;
}
size_t microros_udp_read(uxrCustomTransport* t, uint8_t* buf, size_t len, int timeout_ms, uint8_t* errcode) {
  (void)t;
  (void)errcode;
  uint32_t t0 = millis();
  while ((int32_t)(millis() - t0) < (int32_t)timeout_ms) {
    int pkt = uxr_udp.parsePacket();
    if (pkt > 0) {
      int n = uxr_udp.read(buf, ((size_t)pkt < len) ? (size_t)pkt : len);
      return (n > 0) ? (size_t)n : 0;
    }
    delay(1);
  }
  return 0;
}

/* ============================ ROS ENTITIES ============================ */
rcl_allocator_t allocator;
rclc_support_t support;
rcl_node_t node;
rcl_publisher_t pub_motors, pub_sensors, pub_pid, pub_gains, pub_linepos, pub_pitch, pub_imucal;
rcl_subscription_t sub_gains, sub_enable;
rclc_executor_t executor;

std_msgs__msg__Int16MultiArray msg_motors;   // [L, R, speed]
std_msgs__msg__Int16MultiArray msg_sensors;  // 5 x 0/1
std_msgs__msg__Float32MultiArray msg_pid;    // [err, int, d, P, I, D, corr]
std_msgs__msg__Float32MultiArray msg_gains;  // [kp, ki, kd]
std_msgs__msg__Float32 msg_linepos, msg_pitch;
std_msgs__msg__Float32MultiArray msg_sub_gains;
std_msgs__msg__Float32MultiArray msg_imucal;  // [state, held_s, required_s, max_dev, band, offset]
std_msgs__msg__Bool msg_sub_enable;

#define RCCHECK(x) \
  { \
    if ((x) != RCL_RET_OK) return false; \
  }
#define RCSOFT(x) \
  { \
    rcl_ret_t rc_ = (x); \
    (void)rc_; \
  }

void cb_set_gains(const void* msgin) {
  const std_msgs__msg__Float32MultiArray* m = (const std_msgs__msg__Float32MultiArray*)msgin;
  if (m->data.size >= 3) {
    float nk = m->data.data[0], ni = m->data.data[1], nd = m->data.data[2];
    if (nk != Kp || ni != Ki || nd != Kd) {  // ignore repeats from `pub --rate 1`
      Kp = nk;
      Ki = ni;
      Kd = nd;
      integral = 0.0;  // reset integrator on gain change
      Serial.printf("[ROS] gains -> Kp=%.2f Ki=%.3f Kd=%.3f\n", nk, ni, nd);
    }
  }
}
void cb_enable(const void* msgin) {
  const std_msgs__msg__Bool* m = (const std_msgs__msg__Bool*)msgin;
  robotEnabled = m->data;
  if (!robotEnabled) integral = 0.0;
  Serial.printf("[ROS] robot %s\n", robotEnabled ? "ENABLED" : "STOPPED");
}

bool ros_create_entities() {
  allocator = rcl_get_default_allocator();
  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));
  RCCHECK(rclc_node_init_default(&node, "line_follower", "", &support));
  RCCHECK(rclc_publisher_init_default(&pub_motors, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int16MultiArray), "/telemetry/motor_pwm"));
  RCCHECK(rclc_publisher_init_default(&pub_sensors, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int16MultiArray), "/telemetry/line_sensors"));
  RCCHECK(rclc_publisher_init_default(&pub_pid, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray), "/telemetry/pid"));
  RCCHECK(rclc_publisher_init_default(&pub_gains, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray), "/telemetry/pid_gains"));
  RCCHECK(rclc_publisher_init_default(&pub_linepos, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32), "/telemetry/line_position"));
  RCCHECK(rclc_publisher_init_default(&pub_pitch, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32), "/telemetry/imu_pitch"));
  RCCHECK(rclc_publisher_init_default(&pub_imucal, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray), "/telemetry/imu_cal"));
  RCCHECK(rclc_subscription_init_default(&sub_gains, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray), "/pid/set_gains"));
  RCCHECK(rclc_subscription_init_default(&sub_enable, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool), "/robot/enable"));
  RCCHECK(rclc_executor_init(&executor, &support.context, 2, &allocator));
  RCCHECK(rclc_executor_add_subscription(&executor, &sub_gains, &msg_sub_gains, &cb_set_gains, ON_NEW_DATA));
  RCCHECK(rclc_executor_add_subscription(&executor, &sub_enable, &msg_sub_enable, &cb_enable, ON_NEW_DATA));
  agentOK = true;
  return true;
}

void ros_destroy_entities() {
  rclc_executor_fini(&executor);
  rcl_subscription_fini(&sub_gains, &node);
  rcl_subscription_fini(&sub_enable, &node);
  rcl_publisher_fini(&pub_motors, &node);
  rcl_publisher_fini(&pub_sensors, &node);
  rcl_publisher_fini(&pub_pid, &node);
  rcl_publisher_fini(&pub_gains, &node);
  rcl_publisher_fini(&pub_linepos, &node);
  rcl_publisher_fini(&pub_pitch, &node);
  rcl_publisher_fini(&pub_imucal, &node);
  rcl_node_fini(&node);
  rclc_support_fini(&support);
  agentOK = false;
}

void ros_publish_fast() {
  msg_motors.data.data[0] = motorLNow;
  msg_motors.data.data[1] = motorRNow;
  msg_motors.data.data[2] = speedNow;  // commanded speed after scheduling
  RCSOFT(rcl_publish(&pub_motors, &msg_motors, NULL));

  for (int i = 0; i < SENSOR_COUNT; i++) msg_sensors.data.data[i] = sensorState[i];
  RCSOFT(rcl_publish(&pub_sensors, &msg_sensors, NULL));

  float p[7] = { errNow, intNow, dNow, pNow, iNow, dTermNow, corrNow };
  memcpy(msg_pid.data.data, p, sizeof(p));
  RCSOFT(rcl_publish(&pub_pid, &msg_pid, NULL));

  msg_linepos.data = linePosNow;
  RCSOFT(rcl_publish(&pub_linepos, &msg_linepos, NULL));

  msg_pitch.data = pitchNow;
  RCSOFT(rcl_publish(&pub_pitch, &msg_pitch, NULL));

  digitalWrite(PIN_LED, !digitalRead(PIN_LED));  // heartbeat
}

void ros_publish_slow() {
  msg_gains.data.data[0] = Kp;
  msg_gains.data.data[1] = Ki;
  msg_gains.data.data[2] = Kd;
  RCSOFT(rcl_publish(&pub_gains, &msg_gains, NULL));

  msg_imucal.data.data[0] = (float)imuCalState;
  msg_imucal.data.data[1] = imuCalElapsed;
  msg_imucal.data.data[2] = IMU_CAL_MS / 1000.0f;
  msg_imucal.data.data[3] = imuCalDev;
  msg_imucal.data.data[4] = IMU_CAL_BAND;
  msg_imucal.data.data[5] = pitchOffset;
  RCSOFT(rcl_publish(&pub_imucal, &msg_imucal, NULL));
}

/* ROS task on core 0. Robot keeps driving through every state below. */
void rosTask(void* arg) {
  (void)arg;
  enum { WAIT_WIFI,
         WAIT_AGENT,
         RUN } st = WAIT_WIFI;
  uint32_t lastPub = 0, lastSlow = 0, lastPing = 0, wifiRetry = 0, ledT = 0;

  for (;;) {
    if (st == WAIT_WIFI) {  // slow blink
      if (WiFi.status() == WL_CONNECTED) {
        Serial.printf("[ROS] WiFi up, IP %s — waiting for agent...\n", WiFi.localIP().toString().c_str());
        st = WAIT_AGENT;
      } else {
        if (millis() - wifiRetry > 20000) {
          wifiRetry = millis();
          WiFi.disconnect();
          WiFi.begin(WIFI_SSID, WIFI_PASS);
        }
        if (millis() - ledT > 500) {
          ledT = millis();
          digitalWrite(PIN_LED, !digitalRead(PIN_LED));
        }
        vTaskDelay(pdMS_TO_TICKS(100));
      }
    } else if (st == WAIT_AGENT) {  // fast blink
      if (WiFi.status() != WL_CONNECTED) {
        st = WAIT_WIFI;
        continue;
      }
      if (millis() - ledT > 150) {
        ledT = millis();
        digitalWrite(PIN_LED, !digitalRead(PIN_LED));
      }
      if (rmw_uros_ping_agent(100, 1) == RMW_RET_OK) {
        if (ros_create_entities()) {
          st = RUN;
          lastPub = lastSlow = lastPing = millis();
          Serial.println("[ROS] agent connected — publishing");
        } else ros_destroy_entities();
      } else vTaskDelay(pdMS_TO_TICKS(100));
    } else {  // RUN
      rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10));
      uint32_t now = millis();
      if (now - lastPub >= TELEMETRY_MS) {
        lastPub = now;
        ros_publish_fast();
      }
      if (now - lastSlow >= 500) {
        lastSlow = now;
        ros_publish_slow();
      }

      if (now - lastPing >= 500) {
        lastPing = now;
        if (rmw_uros_ping_agent(20, 1) != RMW_RET_OK) {
          Serial.println("[ROS] agent lost — reconnecting (robot keeps running)");
#if REQUIRE_ROS_ENABLE
          robotEnabled = false;  // only stop robot if ROS-gated mode
#endif
          ros_destroy_entities();
          st = WAIT_AGENT;
          vTaskDelay(pdMS_TO_TICKS(200));
        }
      }
      vTaskDelay(pdMS_TO_TICKS(1));
    }
  }
}

/* ================= MOTOR CONTROL =================
 * Negative = reverse. Motor A is reversed (your wiring).
 * Dead-zone compensation: any non-zero command is remapped to MIN_PWM…255,
 * so small commands (e.g. the inner wheel in a gentle curve) still turn the
 * motor instead of stalling — a stalled inner wheel looks like "stopping".
 */
static inline int applyDeadzone(int v) {
  int a = abs(v);
  if (a < 3) return 0;
  a = map(a, 1, 255, MIN_PWM, 255);
  return (v < 0) ? -a : a;
}

void setMotors(int leftSpeed, int rightSpeed) {
  leftSpeed = applyDeadzone(constrain(leftSpeed, -255, 255));
  rightSpeed = applyDeadzone(constrain(rightSpeed, -255, 255));

  // LEFT MOTOR A — YOUR MOTOR A IS REVERSED
  if (leftSpeed >= 0) {
    digitalWrite(AIN1, LOW);
    digitalWrite(AIN2, HIGH);
  } else {
    digitalWrite(AIN1, HIGH);
    digitalWrite(AIN2, LOW);
    leftSpeed = -leftSpeed;
  }

  // RIGHT MOTOR B
  if (rightSpeed >= 0) {
    digitalWrite(BIN1, HIGH);
    digitalWrite(BIN2, LOW);
  } else {
    digitalWrite(BIN1, LOW);
    digitalWrite(BIN2, HIGH);
    rightSpeed = -rightSpeed;
  }

  analogWrite(PWMA, constrain(leftSpeed, 0, MAX_PWM));
  analogWrite(PWMB, constrain(rightSpeed, 0, MAX_PWM));
}

/* ================= READ 5 IR SENSORS =================
 * Returns line position in SENSOR SPACINGS: -2 (far left) … 0 … +2 (far right).
 * Sets lineLost = true when no sensor sees the line (returns last valid position).
 */
float readLine() {
  const float weights[5] = { -2.0f, -1.0f, 0.0f, 1.0f, 2.0f };
  float weightedSum = 0;
  int detectedCount = 0;

  for (int i = 0; i < SENSOR_COUNT; i++) {
    int state = digitalRead(sensorPins[i]);
    sensorState[i] = (int16_t)state;  // LOW = BLACK = line
    if (state == LOW) {
      weightedSum += weights[i];
      detectedCount++;
    }
  }

  if (detectedCount == 0) {
    lineLost = true;
    return lastPosition;
  }

  lineLost = false;
  float position = weightedSum / detectedCount;
  lastPosition = position;
  if (position < -0.2f) lastLineDirection = -1;
  else if (position > 0.2f) lastLineDirection = 1;
  return position;
}

/* ================= MPU6050 ================= */
void writeMPU(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(value);
  Wire.endTransmission();
}

bool readMPU(uint8_t reg, uint8_t* buffer, uint8_t length) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  uint8_t received = Wire.requestFrom(MPU_ADDR, length, true);
  if (received != length) return false;
  for (uint8_t i = 0; i < length; i++) buffer[i] = Wire.read();
  return true;
}

bool initMPU6050() {
  writeMPU(MPU_PWR_MGMT_1, 0x00);
  delay(100);
  writeMPU(MPU_ACCEL_CONFIG, 0x10);  // ±8 g
  writeMPU(MPU_GYRO_CONFIG, 0x08);   // ±500 °/s
  writeMPU(MPU_CONFIG, 0x04);        // DLPF
  uint8_t whoAmI = 0;
  if (!readMPU(MPU_WHO_AM_I, &whoAmI, 1)) return false;
  Serial.printf("MPU WHO_AM_I = 0x%X\n", whoAmI);
  return (whoAmI == 0x68);
}

/* raw accelerometer pitch in degrees (no offset, no filter); false if the read failed */
bool readPitchRaw(float& out) {
  uint8_t data[14];
  if (!readMPU(MPU_ACCEL_XOUT_H, data, 14)) return false;

  float ax = (((int16_t)data[0] << 8) | data[1]) / 4096.0;
  float ay = (((int16_t)data[2] << 8) | data[3]) / 4096.0;
  float az = (((int16_t)data[4] << 8) | data[5]) / 4096.0;

  out = atan2(ax, sqrt(ay * ay + az * az)) * 180.0 / PI;
  return true;
}

/* called at 100 Hz (filter constants adjusted for that rate); 0 = the calibrated "flat" */
float getPitch() {
  float raw;
  if (!readPitchRaw(raw)) return pitchFiltered;
  pitchFiltered = (0.85 * pitchFiltered) + (0.15 * (raw - pitchOffset));
  return pitchFiltered;
}

/* Blocks (motors off) until the pitch has stayed within +/-IMU_CAL_BAND of its running
 * average for IMU_CAL_MS, then stores that average as the zero offset. */
void calibrateIMU() {
#if IMU_CAL_ENABLE
  if (!mpuOK) return;
  setMotors(0, 0);
  imuCalState = 1;
  Serial.println("\n[CAL] Put the robot on LEVEL ground and keep it still...");
  Serial.printf("[CAL] error range +/-%.1f deg, hold %lu s, timeout %lu s\n",
                IMU_CAL_BAND, (unsigned long)(IMU_CAL_MS / 1000), (unsigned long)(IMU_CAL_TIMEOUT_MS / 1000));

  double sum = 0;
  uint32_t n = 0, rejected = 0;
  int streak = 0;
  float mean = 0, maxDev = 0;
  uint32_t tAll = millis(), tStart = tAll, tPrint = tAll;
  bool timedOut = false;

  for (;;) {
    float p;
    if (readPitchRaw(p)) {
      pitchNow = p;  // dashboard shows the live raw tilt while calibrating
      if (n == 0) {
        sum = p;
        n = 1;
        mean = p;
        streak = 0;
      } else {
        float dev = fabsf(p - mean);
        if (dev <= IMU_CAL_BAND) {  // inside the error range: accept
          sum += p;
          n++;
          mean = (float)(sum / n);
          streak = 0;
          if (dev > maxDev) maxDev = dev;
        } else {  // outside: ignore it, unless it keeps happening (= really moving)
          rejected++;
          if (++streak >= IMU_CAL_OUTLIER_MAX) {
            Serial.printf("[CAL] moved (%.1f deg off average) - restarting countdown\n", p - mean);
            sum = p;
            n = 1;
            mean = p;
            streak = 0;
            rejected = 0;
            maxDev = 0;
            tStart = millis();
            tPrint = tStart;
          }
        }
      }
    }

    uint32_t now = millis();
    uint32_t el = now - tStart;
    imuCalElapsed = el / 1000.0f;
    imuCalDev = maxDev;
    if (el >= IMU_CAL_MS && n >= 50) break;
    if (now - tAll >= IMU_CAL_TIMEOUT_MS) {
      timedOut = true;
      break;
    }
    if (now - tPrint >= 1000) {
      tPrint = now;
      Serial.printf("[CAL] still %lu / %lu s   raw %.1f   avg %.1f   max dev %.2f   ignored %lu\n",
                    (unsigned long)(el / 1000), (unsigned long)(IMU_CAL_MS / 1000),
                    pitchNow, mean, maxDev, (unsigned long)rejected);
    }
    delay(10);  // ~100 Hz sampling
  }

  if (n > 0) pitchOffset = mean;
  imuCalElapsed = IMU_CAL_MS / 1000.0f;
  imuCalState = 2;  // dashboard: calibration done
  pitchFiltered = 0.0;
  pitchNow = 0.0;
  if (timedOut) Serial.printf("[CAL] TIMEOUT - zeroed with %lu samples, may be inaccurate. ", (unsigned long)n);
  else Serial.print("[CAL] done. ");
  Serial.printf("offset = %.2f deg (pitch is now 0 here). Starting line following.\n", pitchOffset);
#endif
}

/* ================= SETUP ================= */
void setup() {
  Serial.begin(115200);
  delay(200);

  for (int i = 0; i < SENSOR_COUNT; i++) pinMode(sensorPins[i], INPUT);
  pinMode(PWMA, OUTPUT);
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(PWMB, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);
  pinMode(PIN_LED, OUTPUT);

#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  analogWriteResolution(PWMA, 8);  // core 3.x: per-pin (pin, bits)
  analogWriteResolution(PWMB, 8);
  analogWriteFrequency(PWMA, PWM_FREQ);
  analogWriteFrequency(PWMB, PWM_FREQ);
#endif
  setMotors(0, 0);

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);

  Serial.println("\nStarting GY-87...");
  mpuOK = initMPU6050();
  Serial.println(mpuOK ? "MPU6050 FOUND" : "MPU6050 NOT FOUND — continuing without pitch control");
  if (mpuOK) delay(300);  // pitch zero is set by calibrateIMU() at the end of setup()

  /* ROS message buffers (MultiArrays need manual storage) */
  msg_motors.data.data = (int16_t*)malloc(3 * sizeof(int16_t));
  msg_motors.data.capacity = 3;
  msg_motors.data.size = 3;
  msg_sensors.data.data = (int16_t*)malloc(SENSOR_COUNT * sizeof(int16_t));
  msg_sensors.data.capacity = SENSOR_COUNT;
  msg_sensors.data.size = SENSOR_COUNT;
  msg_pid.data.data = (float*)malloc(7 * sizeof(float));
  msg_pid.data.capacity = 7;
  msg_pid.data.size = 7;
  msg_gains.data.data = (float*)malloc(3 * sizeof(float));
  msg_gains.data.capacity = 3;
  msg_gains.data.size = 3;
  msg_sub_gains.data.data = (float*)malloc(3 * sizeof(float));
  msg_sub_gains.data.capacity = 3;
  msg_sub_gains.data.size = 3;
  msg_imucal.data.data = (float*)malloc(6 * sizeof(float));
  msg_imucal.data.capacity = 6;
  msg_imucal.data.size = 6;

  /* WiFi — NON-blocking: robot starts driving immediately, telemetry joins later */
  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  agent_addr.ip.fromString(AGENT_IP);
  agent_addr.port = AGENT_PORT;
  rmw_uros_set_custom_transport(false, &agent_addr,
                                microros_udp_open, microros_udp_close, microros_udp_write, microros_udp_read);

  xTaskCreatePinnedToCore(rosTask, "microROS", 16384, NULL, 3, NULL, 0);

  Serial.println("\n================================");
  Serial.println("5-IR LINE FOLLOWER (HIGH SPEED) + micro-ROS READY");
  Serial.println("================================");
  Serial.println("Robot runs autonomously. On the PC run:");
  Serial.println("  ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888");

  calibrateIMU();  // motors stay off until the robot has been still for IMU_CAL_MS
}

/* ================= MAIN LOOP (fixed 500 Hz) ================= */
void loop() {
  uint32_t t0 = micros();
  static uint32_t tPrev = t0;
  float dt = (t0 - tPrev) * 1e-6f;
  tPrev = t0;
  dt = constrain(dt, 0.0005f, 0.02f);

  /* ---------- line ---------- */
  float error = readLine();  // -2 … +2 spacings (holds last value while lost)

  static bool lostActive = false;
  static uint32_t lostSince = 0;
  static bool wasRecovering = false;
  uint32_t nowMs = millis();
  bool recovering = false;
  if (lineLost) {
    if (!lostActive) {
      lostActive = true;
      lostSince = nowMs;
    }
    recovering = (nowMs - lostSince) >= LOST_HOLD_MS;  // short gaps are ridden through
  } else {
    lostActive = false;
  }

  /* ---------- steering + target speed ---------- */
  float steer = 0;
  float targetSpeed;

  if (recovering) {
    /* line gone for longer than the hold time: pivot toward where it was last seen */
    steer = lastLineDirection * LOST_STEER;
    targetSpeed = LOST_SPEED;
    integral = 0.0;
    dFilt = 0.0;
    previousError = error;
  } else {
    if (wasRecovering) {  // line just found again: don't let the old error cause a D-kick
      previousError = error;
      dFilt = 0.0;
    }
    float dRaw = (error - previousError) / dt;  // spacings / second
    previousError = error;
    dFilt += (dRaw - dFilt) * (dt / (D_TAU + dt));  // low-pass: digital sensors give spiky D

    integral += error * dt;
    integral = constrain(integral, -INT_LIMIT, INT_LIMIT);

    steer = (Kp * error) + (Ki * integral) + (Kd * dFilt);
    /* corner boost: line under an outer sensor = real corner -> steer harder, earlier */
    float edge = fabsf(error) - EDGE_ERR;
    if (edge > 0) steer += ((error > 0) ? 1.0f : -1.0f) * EDGE_BOOST * (edge / (2.0f - EDGE_ERR));
    steer = constrain(steer, -MAX_STEER, MAX_STEER);

    /* speed scheduling: reach turnSpeed by |error| = TURN_FULL_ERR, and brake early while the
       error is growing (= entering a corner) instead of waiting until it is already large */
    float turnFactor = constrain(fabsf(error) / TURN_FULL_ERR, 0.0f, 1.0f);
    targetSpeed = straightSpeed - (straightSpeed - turnSpeed) * turnFactor;
    if (dFilt * error > 0) targetSpeed -= DSLOW_GAIN * fabsf(dFilt);
    targetSpeed = max(targetSpeed, (float)turnSpeed);
  }
  wasRecovering = recovering;

  /* ---------- IMU (100 Hz) + climb slow-down ---------- */
  static uint32_t pitchT = 0;
  static float pitch = 0;
  if (mpuOK && (t0 - pitchT) >= PITCH_US) {
    pitchT = t0;
    pitch = getPitch();
  }
  float angle = fabsf(pitch);
  if (mpuOK && angle > PITCH_START) {
    float reduction = (angle - PITCH_START) * PITCH_GAIN;
    float floorSpeed = min((float)MIN_CLIMB_SPEED, targetSpeed);
    targetSpeed = max(targetSpeed - reduction, floorSpeed);
  }

  /* ---------- speed limiter: brake instantly, accelerate smoothly ---------- */
  static float speedCmd = 0;
  if (!robotEnabled) {
    speedCmd = 0;
    integral = 0.0;
  } else if (targetSpeed < speedCmd) {
    speedCmd = targetSpeed;
  } else {
    speedCmd = min(targetSpeed, speedCmd + (float)ACCEL_STEP);
  }

  /* ---------- wheel mixer (differential drive, keeps the wheel DIFFERENCE) ---------- */
  float L = 0, R = 0;
  if (robotEnabled) {
    L = speedCmd + steer;
    R = speedCmd - steer;
    if (L > MAX_PWM) {  // outer wheel saturated -> take the excess off the inner wheel
      R -= (L - MAX_PWM);
      L = MAX_PWM;
    }
    if (R > MAX_PWM) {
      L -= (R - MAX_PWM);
      R = MAX_PWM;
    }
    L = constrain(L, -(float)MAX_REVERSE, (float)MAX_PWM);  // inner wheel may reverse
    R = constrain(R, -(float)MAX_REVERSE, (float)MAX_PWM);
  }
  int leftSpeed = (int)lroundf(L);
  int rightSpeed = (int)lroundf(R);
  setMotors(leftSpeed, rightSpeed);

  /* ---------- snapshot for the ROS task ---------- */
  linePosNow = error * 100.0f;  // keep the old ±200 scale for existing plots
  errNow = error;               // NEW: spacings (-2 … +2)
  intNow = integral;
  dNow = dFilt;
  pNow = Kp * error;
  iNow = Ki * integral;
  dTermNow = Kd * dFilt;
  corrNow = steer;
  motorLNow = leftSpeed;
  motorRNow = rightSpeed;
  speedNow = (int16_t)speedCmd;
  pitchNow = pitch;

  /* ---------- hold a fixed loop period ---------- */
  uint32_t spent = micros() - t0;
  if (spent < LOOP_US) delayMicroseconds(LOOP_US - spent);
}
