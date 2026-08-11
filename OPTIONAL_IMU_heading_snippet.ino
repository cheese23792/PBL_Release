/*
 * ============================================================
 *  OPTIONAL — GY91 IMU HEADING  (the new navigation core)
 *  Arduino Mega 2560 + GY-91 (MPU6500 + BMP280)  |  I2C
 *  Library: MPU9250_WE by Wolfgang "Wolle" Ewald
 *            (install via Arduino Library Manager -> "MPU9250_WE")
 * ============================================================
 *
 *  WHAT THIS SHOWS
 *    - Initialise the GY-91 and auto-calibrate the gyro (removes drift)
 *    - Integrate gyro yaw into a heading, 0..360 degrees
 *    - Turn the robot to an ABSOLUTE heading (N/E/S/W style)
 *    - Drive straight while holding a heading
 *
 *  WHY A HEADING / GYRO?
 *  The robot's facing when a run starts is remembered as NORTH (0 deg).
 *  Every turn then targets a fixed absolute heading -- "turn EAST" = turn
 *  to 90 deg, every time -- so heading errors never accumulate across legs.
 *  This is how CubeCourier_IMU.ino navigates.
 *
 *  HARDWARE
 *    GY-91 -> Mega:  VCC (3.3/5V), GND, SDA -> 20, SCL -> 21
 *    Many GY-91 boards carry the MPU6500 die (WHO_AM_I 0x70); the
 *    MPU9250_WE init accepts it.
 *
 *  CALIBRATION
 *    - Keep the robot STILL at boot: imu.autoOffsets() measures the gyro
 *      bias so the heading does not drift (~1 deg/s otherwise).
 *    - The AK8963 magnetometer can re-anchor the heading to absolute, but
 *      many GY-91 boards have it missing/dead -- gyro yaw alone still works.
 * ============================================================
 */

#include <Wire.h>
#include <MPU9250_WE.h>

MPU9250_WE imu(&Wire, 0x68);   // GY-91 on the Mega I2C bus

// ---------------- PINS / DRIVE (from IMPORTANT snippet) ----------------
#define PWM_FL 5
#define IN1_FL 22
#define IN2_FL 23
#define PWM_FR 6
#define IN1_FR 24
#define IN2_FR 25
#define PWM_RL 7
#define IN1_RL 26
#define IN2_RL 27
#define PWM_RR 8
#define IN1_RR 28
#define IN2_RR 29

void setWheel(int pwmPin, int in1Pin, int in2Pin, int speed) {
  if (speed > 0) {
    digitalWrite(in2Pin, LOW);
    digitalWrite(in1Pin, HIGH);
  } else if (speed < 0) {
    digitalWrite(in1Pin, LOW);
    digitalWrite(in2Pin, HIGH);
  } else {
    digitalWrite(in1Pin, LOW);
    digitalWrite(in2Pin, LOW);
  }
  analogWrite(pwmPin, constrain(abs(speed), 0, 255));
}

void driveSides(int leftSpeed, int rightSpeed) {
  setWheel(PWM_FL, IN1_FL, IN2_FL, leftSpeed);
  setWheel(PWM_RL, IN1_RL, IN2_RL, leftSpeed);
  setWheel(PWM_FR, IN1_FR, IN2_FR, rightSpeed);
  setWheel(PWM_RR, IN1_RR, IN2_RR, rightSpeed);
}

void stopAll() { driveSides(0, 0); }

// ---------------- TUNING ----------------
#define GYRO_UPDATE_MS    10    // heading integration rate
#define HEADING_GAIN       2    // PWM of steering per degree of error
#define HEADING_STEER_MAX 30    // max heading-steering PWM
#define HEADING_DEADBAND   2    // deg of error ignored (kills jitter)
#define GYRO_DAMP_GAIN    25    // steering PWM per deg/s of yaw rate
#define GYRO_DAMP_MAX     25    // max gyro-damping PWM
#define HEADING_TOLERANCE  6    // deg of error before a turn is "done"
#define TURN_NEAR_MS     400    // accept a turn hovering close this long
#define TURN_TIMEOUT_MS 3000    // safety net: accept a stuck turn after this

// ---------------- HEADING STATE ----------------
bool imuOk = false;
float headingDeg = 0;      // current heading, 0..360
float headingZero = 0;     // reference: 0 = facing at start / after 'v'
float gyroYaw = 0;
float gyroRateZ = 0;       // cached yaw rate (deg/s) for steering damping
unsigned long lastGyroMs = 0;

unsigned long turnTickStartMs = 0;   // per-turn timeout clock
unsigned long turnNearMs = 0;        // hover-accept timer

// ---------------- ANGLE HELPERS ----------------
float wrap360(float h) {
  while (h < 0)    h += 360.0f;
  while (h >= 360) h -= 360.0f;
  return h;
}

// Heading relative to the zero reference, 0..360 (this IS your absolute
// heading once you zero it at the start: NORTH = 0).
float relHeading() { return wrap360(headingDeg - headingZero); }

// Shortest signed error to `target`, -180..180.
float headingError(float target) {
  float e = target - relHeading();
  while (e > 180.0f)  e -= 360.0f;
  while (e < -180.0f) e += 360.0f;
  return e;
}

// ---------------- IMU SETUP ----------------
void imuSetup() {
  Serial.print(F("IMU init... "));
  imuOk = imu.init();            // accepts MPU6500 (0x70) / MPU9250 (0x71)
  Serial.println(imuOk ? F("OK") : F("FAILED"));
  if (!imuOk) return;

  imu.setGyrRange(MPU9250_GYRO_RANGE_250);
  Serial.println(F("calibrating gyro offset -- keep robot STILL..."));
  imu.autoOffsets();             // removes the ~1 deg/s zero-rate drift
  Serial.println(F("gyro offset done"));

  // Optional -- a working AK8963 magnetometer re-anchors the heading to
  // absolute each sample. Many GY-91 boards have it missing/dead; gyro
  // yaw alone is fine. If present:
  //   bool magOk = imu.initMagnetometer();
}

// ---------------- HEADING UPDATE ----------------
// Integrate the gyro yaw rate every GYRO_UPDATE_MS (non-blocking).
// heading increases on a RIGHT turn; flip the `g.z` sign if yours is opposite.
void updateHeading() {
  unsigned long now = millis();
  if (!imuOk || now - lastGyroMs < GYRO_UPDATE_MS) return;
  if (lastGyroMs != 0) {
    float dt = (now - lastGyroMs) / 1000.0f;   // seconds
    xyzFloat g = imu.getGyrValues();           // deg/s
    gyroRateZ = g.z;                           // cache for damping
    gyroYaw += g.z * dt;
    gyroYaw = wrap360(gyroYaw);
  }
  lastGyroMs = now;
  headingDeg = gyroYaw;
}

// ---------------- DRIVE STRAIGHT ----------------
// Hold `target` heading. A deadband stops gyro-noise jitter and the
// gyro-rate damping brakes side-to-side sway before it can oscillate.
void driveStraight(float targetDeg, int speed) {
  float herr = headingError(targetDeg);
  if (herr > -HEADING_DEADBAND && herr < HEADING_DEADBAND) herr = 0;

  int steer = constrain((int)(herr * HEADING_GAIN), -HEADING_STEER_MAX, HEADING_STEER_MAX);

  int damp = constrain((int)(gyroRateZ * GYRO_DAMP_GAIN), -GYRO_DAMP_MAX, GYRO_DAMP_MAX);
  steer -= damp;                     // brake rotation -> no overshoot sway

  driveSides(constrain(speed + steer, -255, 255),
             constrain(speed - steer, -255, 255));
}

// ---------------- TURN TO A HEADING ----------------
// Non-blocking. Returns true when the turn is done.
// The PWM eases off near the target so we settle instead of slamming past;
// hovering close for TURN_NEAR_MS or hitting TURN_TIMEOUT_MS also counts
// as done, so a turn can never get stuck.
bool turnToHeading(float targetDeg, int pwm) {
  float err = headingError(targetDeg);
  float dist = abs(err);

  if (turnTickStartMs == 0) turnTickStartMs = millis();

  if (dist <= HEADING_TOLERANCE) { stopAll(); turnTickStartMs = 0; turnNearMs = 0; return true; }

  if (dist <= HEADING_TOLERANCE * 2.5f) {
    if (turnNearMs == 0) turnNearMs = millis();
    else if (millis() - turnNearMs >= TURN_NEAR_MS) {
      stopAll(); turnTickStartMs = 0; turnNearMs = 0; return true;
    }
  } else {
    turnNearMs = 0;
  }

  if (millis() - turnTickStartMs > TURN_TIMEOUT_MS) {
    stopAll(); turnTickStartMs = 0; turnNearMs = 0; return true;
  }

  int turnPwm = pwm;
  const float rampSpan = HEADING_TOLERANCE * 4.0f;
  if (dist < rampSpan) {
    turnPwm = (int)(pwm * dist / rampSpan);
    turnPwm = max(turnPwm, 80);   // friction floor -- tune for your chassis
  }

  if (err > 0) driveSides( turnPwm, -turnPwm);   // err>0 -> turn right
  else         driveSides(-turnPwm,  turnPwm);
  return false;
}

// ---------------- SETUP ----------------
void setup() {
  Serial.begin(115200);

  for (int i = 0; i < 4; i++) {
    pinMode(PWM_FL + i, OUTPUT);            // PWM 5,6,7,8
  }
  pinMode(IN1_FL, OUTPUT); pinMode(IN2_FL, OUTPUT);
  pinMode(IN1_FR, OUTPUT); pinMode(IN2_FR, OUTPUT);
  pinMode(IN1_RL, OUTPUT); pinMode(IN2_RL, OUTPUT);
  pinMode(IN1_RR, OUTPUT); pinMode(IN2_RR, OUTPUT);
  stopAll();

  Wire.begin();
  imuSetup();

  headingZero = headingDeg;   // remember the start facing as NORTH (0 deg)
  Serial.println(F("start facing = NORTH (0 deg). 'y' prints heading."));
}

// ---------------- DEMO ----------------
// 1) turn to EAST (90 deg)   2) drive straight NORTH (0 deg) for 4 s
enum class Demo { TURN, DRIVE, DONE };
Demo demo = Demo::TURN;
unsigned long demoStart = 0;

void loop() {
  updateHeading();            // keep the heading fresh (cheap, non-blocking)

  // 'y' = live heading readout (turn the robot by hand to check it follows)
  if (Serial.available()) {
    if (Serial.read() == 'y') {
      Serial.print(F("heading=")); Serial.println(relHeading());
    }
  }

  switch (demo) {
    case Demo::TURN:
      if (turnToHeading(90, 170)) {          // EAST
        Serial.println(F("at EAST (90) -- driving straight NORTH"));
        demoStart = millis();
        demo = Demo::DRIVE;
      }
      break;

    case Demo::DRIVE:
      driveStraight(0, 150);                 // hold NORTH while driving
      if (millis() - demoStart >= 4000) {
        stopAll();
        Serial.println(F("done"));
        demo = Demo::DONE;
      }
      break;

    case Demo::DONE:
      stopAll();
      break;
  }
}
