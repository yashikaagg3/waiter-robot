#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_BNO055.h>
#include <Adafruit_Sensor.h>

// ===================== IMU =====================
Adafruit_BNO055 bno = Adafruit_BNO055(55);

// ===================== Encoder =====================
volatile long left_ticks = 0;
volatile long right_ticks = 0;

// Use interrupt-capable pins on MEGA
const int LEFT_A  = 2;   // INT0
const int LEFT_B  = 3;   // INT1
const int RIGHT_A = 18;  // INT5
const int RIGHT_B = 19;  // INT4

void leftA_ISR() {
  if (digitalRead(LEFT_A) == digitalRead(LEFT_B)) left_ticks++;
  else left_ticks--;
}
void rightA_ISR() {
  if (digitalRead(RIGHT_A) == digitalRead(RIGHT_B)) right_ticks++;
  else right_ticks--;
}

// ===================== MDD20A (PWM+DIR) =====================
// Pick PWM-capable pins for *_PWM (e.g., 5, 6, 7, 8, 9, 10, 11, 12, 13, 44–46 on MEGA; avoid 2 & 3 used above)
const int LEFT_PWM  = 5;
const int LEFT_DIR  = 22;
const int RIGHT_PWM = 6;
const int RIGHT_DIR = 23;

// ===================== Robot params =====================
const float WHEEL_RADIUS_M   = 0.0635f;   // 127mm diameter
const float TRACK_WIDTH_M    = 0.48f;     // wheel center-to-center
const float WHEEL_MAX_RPM    = 219.0f;    // from your motor spec at rated voltage
const float WHEEL_MAX_RPS    = WHEEL_MAX_RPM / 60.0f;
const float WHEEL_MAX_MPS    = 2.0f * PI * WHEEL_RADIUS_M * WHEEL_MAX_RPS; // ≈1.456 m/s

// Scaling & safety
const uint8_t PWM_MAX        = 255;
const uint8_t PWM_DEADBAND   = 10;   // to overcome static friction; tweak as needed
const float   SPEED_SCALE    = 1.0f; // <1.0 if your battery/driver can’t hit rated RPM
const uint32_t COMMAND_TIMEOUT_MS = 500;

// Optional slew-rate limiter (reduce jerk)
const uint8_t PWM_SLEW_STEP  = 6;    // max change per loop
uint8_t last_pwm_left = 0, last_pwm_right = 0;

// ===================== IMU values =====================
float ax=0, ay=0, az=0;
float gx=0, gy=0, gz=0;

// ===================== Command state =====================
String rx_line = "";
float cmd_vx = 0.0f;     // m/s
float cmd_wz = 0.0f;     // rad/s
uint32_t last_cmd_ms = 0;

// ------------------------------------------------------
// Read sensors (IMU; encoders are counted in ISRs)
void readSensors() {
  sensors_event_t angVel, linAcc;
  bno.getEvent(&angVel, Adafruit_BNO055::VECTOR_GYROSCOPE);
  bno.getEvent(&linAcc, Adafruit_BNO055::VECTOR_LINEARACCEL);

  ax = linAcc.acceleration.x;
  ay = linAcc.acceleration.y;
  az = linAcc.acceleration.z;

  gx = angVel.gyro.x;
  gy = angVel.gyro.y;
  gz = angVel.gyro.z;
}

// Tiny helper to clamp
template<typename T>
T clamp(T v, T lo, T hi) { return (v < lo) ? lo : (v > hi) ? hi : v; }

// Slew-limit a PWM step
uint8_t slew(uint8_t prev, uint8_t target) {
  if (target > prev) {
    uint16_t step = prev + PWM_SLEW_STEP;
    return (uint8_t)((step > target) ? target : step);
  } else if (target < prev) {
    int16_t step = (int16_t)prev - PWM_SLEW_STEP;
    return (uint8_t)((step < target) ? target : step);
  }
  return prev;
}

// Set one motor (linear m/s) → PWM+DIR
void setMotor(float wheel_mps, int pwmPin, int dirPin, uint8_t &last_pwm_cache) {
  // Scale target speed to PWM
  float v = clamp(wheel_mps * SPEED_SCALE, -WHEEL_MAX_MPS, WHEEL_MAX_MPS);
  int dir = (v >= 0.0f) ? HIGH : LOW;
  float mag = fabs(v) / WHEEL_MAX_MPS;

  uint8_t pwm = (uint8_t)roundf(mag * PWM_MAX);
  if (pwm > 0 && pwm < PWM_DEADBAND) pwm = PWM_DEADBAND; // deadband lift

  // Slew-limit
  pwm = slew(last_pwm_cache, pwm);
  last_pwm_cache = pwm;

  digitalWrite(dirPin, dir);
  analogWrite(pwmPin, pwm);
}

// Apply command to both motors
void driveFromCmd(float vx, float wz) {
  // Differential drive kinematics (wheel linear speeds)
  float v_left  = vx - 0.5f * TRACK_WIDTH_M * wz;
  float v_right = vx + 0.5f * TRACK_WIDTH_M * wz;

  setMotor(v_left,  LEFT_PWM,  LEFT_DIR,  last_pwm_left);
  setMotor(v_right, RIGHT_PWM, RIGHT_DIR, last_pwm_right);
}

// Stop motors (failsafe / timeout)
void stopMotors() {
  last_pwm_left = last_pwm_right = 0;
  analogWrite(LEFT_PWM, 0);
  analogWrite(RIGHT_PWM, 0);
}

// ------------------------------------------------------
// Minimal parser for {"vx":..., "wz":...} without extra libs
bool extractFloatAfterKey(const String &s, const char *key, float &out) {
  int k = s.indexOf(key);
  if (k < 0) return false;
  // find colon after key
  int colon = s.indexOf(':', k);
  if (colon < 0) return false;
  // read until comma or closing brace
  int end = s.indexOf(',', colon + 1);
  if (end < 0) end = s.indexOf('}', colon + 1);
  if (end < 0) end = s.length();
  String num = s.substring(colon + 1, end);
  num.trim();
  out = num.toFloat(); // handles +/- and decimals
  return true;
}

void handleCommand(String s) {
  float vx, wz;
  bool ok1 = extractFloatAfterKey(s, "\"vx\"", vx);
  bool ok2 = extractFloatAfterKey(s, "\"wz\"", wz);
  if (ok1 && ok2) {
    cmd_vx = vx;
    cmd_wz = wz;
    last_cmd_ms = millis();
  }
  // else ignore malformed command
}

// ===================== Setup & Loop =====================
void setup() {
  Serial.begin(115200);

  // IMU init
  if (!bno.begin()) {
    Serial.println("BNO055 not detected!");
    while (1) { delay(10); }
  }
  delay(100);

  // Encoders
  pinMode(LEFT_A, INPUT_PULLUP);
  pinMode(LEFT_B, INPUT_PULLUP);
  pinMode(RIGHT_A, INPUT_PULLUP);
  pinMode(RIGHT_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(LEFT_A),  leftA_ISR,  CHANGE);
  attachInterrupt(digitalPinToInterrupt(RIGHT_A), rightA_ISR, CHANGE);

  // Motors
  pinMode(LEFT_DIR, OUTPUT);
  pinMode(RIGHT_DIR, OUTPUT);
  pinMode(LEFT_PWM, OUTPUT);
  pinMode(RIGHT_PWM, OUTPUT);
  stopMotors();

  last_cmd_ms = millis();
}

void loop() {
  // ---- read incoming commands line-by-line ----
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      handleCommand(rx_line);
      rx_line = "";
    } else {
      rx_line += c;
    }
  }

  // ---- safety timeout ----
  if (millis() - last_cmd_ms > COMMAND_TIMEOUT_MS) {
    cmd_vx = 0.0f; cmd_wz = 0.0f;
  }

  // ---- drive motors from latest command ----
  driveFromCmd(cmd_vx, cmd_wz);

  // ---- read sensors (IMU; encoders are already ticking) ----
  readSensors();

  // ---- stream telemetry JSON (encoders + IMU) ----
  Serial.print("{\"enc\":[");
  Serial.print(left_ticks);
  Serial.print(",");
  Serial.print(right_ticks);
  Serial.print("],\"imu\":[");
  Serial.print(ax); Serial.print(",");
  Serial.print(ay); Serial.print(",");
  Serial.print(az); Serial.print(",");
  Serial.print(gx); Serial.print(",");
  Serial.print(gy); Serial.print(",");
  Serial.print(gz);
  Serial.println("]}");

  delay(10); // ~100 Hz loop
}
