/*
 * ============================================================
 *  OPTIONAL — BASIC NON-BLOCKING STATE MACHINE
 *  A simple robot routine without a single delay().
 *  Arduino Mega 2560 + 2x L298N (skid steer)
 * ============================================================
 *
 *  WHAT A STATE MACHINE IS
 *  The robot is always in exactly ONE state (e.g. DRIVING,
 *  TURNING, WAITING). Every loop() you look at the state,
 *  decide whether it is time to move to the next one, and
 *  act. Because there are no delay() calls, the loop() keeps
 *  spinning fast and can react to sensors/abort instantly.
 *
 *  THE PATTERN (memorise this)
 *    enum class State { ... };
 *    State state = State::IDLE;
 *    unsigned long stateEnteredAt = 0;
 *
 *    void setState(State s) {
 *      state = s;
 *      stateEnteredAt = millis();   // start the clock for the new state
 *    }
 *    unsigned long timeInState() {
 *      return millis() - stateEnteredAt;
 *    }
 *
 *  In each state: do work, then "if (timeInState() >= X) setState(NEXT);"
 *
 *  USES
 *  - IMPORTANT_LowLevelMotor_snippet.ino  (driveSides / stopAll)
 *
 *  IN THE FULL ROBOT (CubeCourier_IMU.ino)
 *  The whole mission is exactly this pattern, with bigger enums:
 *  MissionStep (LEG1_FORWARD -> STEP_A_APPROACH -> STEP_D_TURN ->
 *  STEP_E_APPROACH_ZONE -> STEP_F_DROP -> ...). Every state is ticked
 *  from loop(); turns call turnToHeading() from the IMU snippet, and the
 *  cube approach is its own sub-state-machine (ApproachState).
 * ============================================================
 */

#include <Arduino.h>   // (optional in the Arduino IDE, needed for plain C++)

// ---------------- PINS (same as IMPORTANT snippet) ----------------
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

// ---------------- TIMING / SPEED ----------------
#define DRIVE_MS    2000   // how long to drive forward
#define TURN_MS     1000   // how long to turn
#define BACK_MS     1000   // how long to reverse
#define CRUISE_SPEED 150
#define TURN_SPEED   170

// ---------------- STATE ----------------
// The routine we want to run:
//   IDLE -> DRIVE (2 s) -> TURN (1 s) -> BACK (1 s) -> DONE
enum class State {
  IDLE,
  DRIVE_FORWARD,
  TURN_RIGHT,
  BACK_UP,
  DONE
};

State state = State::IDLE;
unsigned long stateEnteredAt = 0;

void setState(State newState) {
  state = newState;
  stateEnteredAt = millis();
}

unsigned long timeInState() {
  return millis() - stateEnteredAt;
}

// ---------------- LOW-LEVEL DRIVE (from IMPORTANT snippet) ----------------
// Guarantees IN1 and IN2 are never both HIGH.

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

void stopAll() {
  driveSides(0, 0);
}

// ---------------- SETUP ----------------

void setup() {
  Serial.begin(9600);

  pinMode(PWM_FL, OUTPUT); pinMode(IN1_FL, OUTPUT); pinMode(IN2_FL, OUTPUT);
  pinMode(PWM_FR, OUTPUT); pinMode(IN1_FR, OUTPUT); pinMode(IN2_FR, OUTPUT);
  pinMode(PWM_RL, OUTPUT); pinMode(IN1_RL, OUTPUT); pinMode(IN2_RL, OUTPUT);
  pinMode(PWM_RR, OUTPUT); pinMode(IN1_RR, OUTPUT); pinMode(IN2_RR, OUTPUT);
  stopAll();

  setState(State::DRIVE_FORWARD);   // start the routine immediately
}

// ---------------- NON-BLOCKING MAIN LOOP ----------------

void loop() {
  switch (state) {

    case State::IDLE:
      stopAll();
      break;

    case State::DRIVE_FORWARD:
      driveSides(CRUISE_SPEED, CRUISE_SPEED);      // both sides forward
      if (timeInState() >= DRIVE_MS) {
        stopAll();
        setState(State::TURN_RIGHT);
      }
      break;

    case State::TURN_RIGHT:
      // In the full robot this calls turnToHeading(targetDeg, pwm) from
      // OPTIONAL_IMU_heading_snippet.ino instead of a fixed time.
      driveSides( TURN_SPEED, -TURN_SPEED);        // left fwd, right back
      if (timeInState() >= TURN_MS) {
        stopAll();
        setState(State::BACK_UP);
      }
      break;

    case State::BACK_UP:
      driveSides(-CRUISE_SPEED, -CRUISE_SPEED);    // both sides reverse
      if (timeInState() >= BACK_MS) {
        stopAll();
        setState(State::DONE);
      }
      break;

    case State::DONE:
      stopAll();                                   // routine finished
      break;
  }

  // Add an emergency stop that works from ANY state:
  if (digitalRead(A0) == HIGH) {   // example: a bumper switch on A0
    stopAll();
    setState(State::IDLE);
  }
}
