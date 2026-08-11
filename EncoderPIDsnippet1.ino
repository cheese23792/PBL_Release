#include <PID_v1.h>

#define PID_SAMPLING_TIME 100

double Kp = 2;
double Ki = 5;
double Kd = 1;

double inputFL, outputFL, setpointFL;
PID pidFL(&inputFL, &outputFL, &setpointFL, Kp, Ki, Kd, DIRECT);

double inputFR, outputFR, setpointFR;
PID pidFR(&inputFR, &outputFR, &setpointFR, Kp, Ki, Kd, DIRECT);

double inputRL, outputRL, setpointRL;
PID pidRL(&inputRL, &outputRL, &setpointRL, Kp, Ki, Kd, DIRECT);

double inputRR, outputRR, setpointRR;
PID pidRR(&inputRR, &outputRR, &setpointRR, Kp, Ki, Kd, DIRECT);


volatile long tickFL = 0;
volatile long tickFR = 0;
volatile long tickRL = 0;
volatile long tickRR = 0;
long previousTickFL = 0;
long previousTickFR = 0;
long previousTickRL = 0;
long previousTickRR = 0;

unsigned long lastRecalibrateTime = 0;


void FLencoderISR() {
  tickFL++;
}
void FRencoderISR() {
  tickFR++;
}
void RLencoderISR() {
  tickRL++;
}
void RRencoderISR() {
  tickRR++;
}


void encoderSetup() {
  pinMode(ENC_FL, INPUT);
  pinMode(ENC_FR, INPUT);
  pinMode(ENC_RL, INPUT);
  pinMode(ENC_RR, INPUT);

  attachInterrupt(
    digitalPinToInterrupt(ENC_FL),
    FLencoderISR,
    RISING);

  attachInterrupt(
    digitalPinToInterrupt(ENC_FR),
    FRencoderISR,
    RISING);

  attachInterrupt(
    digitalPinToInterrupt(ENC_RL),
    RLencoderISR,
    RISING);

  attachInterrupt(
    digitalPinToInterrupt(ENC_RR),
    RRencoderISR,
    RISING);
}
void resetEncoders() {
  noInterrupts();

  tickFL = 0;
  tickFR = 0;
  tickRL = 0;
  tickRR = 0;

  interrupts();

  previousTickFL = 0;
  previousTickFR = 0;
  previousTickRL = 0;
  previousTickRR = 0;

  lastRecalibrateTime = millis();
}


void autoSetupPID() {
  pidFL.SetSampleTime(PID_SAMPLING_TIME);
  pidFR.SetSampleTime(PID_SAMPLING_TIME);
  pidRL.SetSampleTime(PID_SAMPLING_TIME);
  pidRR.SetSampleTime(PID_SAMPLING_TIME);

  pidFL.SetOutputLimits(0, 255);
  pidFR.SetOutputLimits(0, 255);
  pidRL.SetOutputLimits(0, 255);
  pidRR.SetOutputLimits(0, 255);
}
void setSpeedPID(double setPoint) {
  setpointFL = setPoint;
  setpointFR = setPoint;
  setpointRL = setPoint;
  setpointRR = setPoint;
}
void startPID() {
  pidFL.SetMode(AUTOMATIC);
  pidFR.SetMode(AUTOMATIC);
  pidRL.SetMode(AUTOMATIC);
  pidRR.SetMode(AUTOMATIC);
}
void endPID() {
  pidFL.SetMode(MANUAL);
  pidFR.SetMode(MANUAL);
  pidRL.SetMode(MANUAL);
  pidRR.SetMode(MANUAL);
}
void recalibrateSpeed() {
  unsigned long now = millis();
  if (now - lastRecalibrateTime < PID_SAMPLING_TIME) {
    return;
  }
  lastRecalibrateTime = now;

  long currentFL, currentFR, currentRL, currentRR;

  noInterrupts();
  currentFL = tickFL;
  currentFR = tickFR;
  currentRL = tickRL;
  currentRR = tickRR;
  interrupts();

  inputFL = currentFL - previousTickFL;
  inputFR = currentFR - previousTickFR;
  inputRL = currentRL - previousTickRL;
  inputRR = currentRR - previousTickRR;

  previousTickFL = currentFL;
  previousTickFR = currentFR;
  previousTickRL = currentRL;
  previousTickRR = currentRR;

  pidFL.Compute();
  pidFR.Compute();
  pidRL.Compute();
  pidRR.Compute();

  analogWrite(EN_FL, (int)outputFL);
  analogWrite(EN_FR, (int)outputFR);
  analogWrite(EN_RL, (int)outputRL);
  analogWrite(EN_RR, (int)outputRR);
}