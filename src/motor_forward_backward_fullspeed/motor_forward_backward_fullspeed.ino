#include <Arduino.h>

/*
  Forward, backward, brake, and rotation test
  Board: ESP32-S3
  Driver: TB6612FNG

  Important:
  - Lift the robot so the wheels are off the ground before testing.
*/

const uint8_t PIN_MOTOR_STBY = 4;

const uint8_t PIN_LEFT_IN1 = 5;
const uint8_t PIN_LEFT_IN2 = 6;
const uint8_t PIN_LEFT_PWM = 7;

const uint8_t PIN_RIGHT_IN1 = 15;
const uint8_t PIN_RIGHT_IN2 = 16;
const uint8_t PIN_RIGHT_PWM = 17;

const uint8_t FULL_SPEED = 255;
const uint8_t TURN_SPEED = 220;
const uint8_t CURVE_SPEED = 140;
const unsigned long RUN_TIME_MS = 2000;
const unsigned long STOP_TIME_MS = 1000;
const unsigned long BRAKE_TIME_MS = 500;

void setMotor(uint8_t in1, uint8_t in2, uint8_t pwmPin, int speedValue) {
  if (speedValue > 0) {
    digitalWrite(in1, HIGH);
    digitalWrite(in2, LOW);
  } else if (speedValue < 0) {
    digitalWrite(in1, LOW);
    digitalWrite(in2, HIGH);
  } else {
    digitalWrite(in1, LOW);
    digitalWrite(in2, LOW);
  }

  analogWrite(pwmPin, abs(speedValue));
}

void driveBoth(int leftSpeed, int rightSpeed) {
  digitalWrite(PIN_MOTOR_STBY, HIGH);
  setMotor(PIN_LEFT_IN1, PIN_LEFT_IN2, PIN_LEFT_PWM, leftSpeed);
  setMotor(PIN_RIGHT_IN1, PIN_RIGHT_IN2, PIN_RIGHT_PWM, rightSpeed);
}

void stopMotors() {
  setMotor(PIN_LEFT_IN1, PIN_LEFT_IN2, PIN_LEFT_PWM, 0);
  setMotor(PIN_RIGHT_IN1, PIN_RIGHT_IN2, PIN_RIGHT_PWM, 0);
}

void brakeMotor(uint8_t in1, uint8_t in2, uint8_t pwmPin, uint8_t brakePower) {
  digitalWrite(in1, HIGH);
  digitalWrite(in2, HIGH);
  analogWrite(pwmPin, brakePower);
}

void brakeBoth(uint8_t brakePower, unsigned long brakeTimeMs) {
  digitalWrite(PIN_MOTOR_STBY, HIGH);
  brakeMotor(PIN_LEFT_IN1, PIN_LEFT_IN2, PIN_LEFT_PWM, brakePower);
  brakeMotor(PIN_RIGHT_IN1, PIN_RIGHT_IN2, PIN_RIGHT_PWM, brakePower);
  delay(brakeTimeMs);
  stopMotors();
}

void runStep(int leftSpeed, int rightSpeed, unsigned long runTimeMs) {
  driveBoth(leftSpeed, rightSpeed);
  delay(runTimeMs);
  brakeBoth(255, BRAKE_TIME_MS);
  delay(STOP_TIME_MS);
}

void setup() {
  pinMode(PIN_MOTOR_STBY, OUTPUT);
  pinMode(PIN_LEFT_IN1, OUTPUT);
  pinMode(PIN_LEFT_IN2, OUTPUT);
  pinMode(PIN_LEFT_PWM, OUTPUT);
  pinMode(PIN_RIGHT_IN1, OUTPUT);
  pinMode(PIN_RIGHT_IN2, OUTPUT);
  pinMode(PIN_RIGHT_PWM, OUTPUT);

  stopMotors();
  digitalWrite(PIN_MOTOR_STBY, HIGH);
  delay(2000);
}

void loop() {
  runStep(FULL_SPEED, FULL_SPEED, RUN_TIME_MS);
  runStep(-FULL_SPEED, -FULL_SPEED, RUN_TIME_MS);

  // In-place spins
  runStep(FULL_SPEED, -FULL_SPEED, RUN_TIME_MS);
  runStep(-FULL_SPEED, FULL_SPEED, RUN_TIME_MS);

  // Pivot turns
  runStep(FULL_SPEED, 0, RUN_TIME_MS);
  runStep(0, FULL_SPEED, RUN_TIME_MS);
  runStep(-FULL_SPEED, 0, RUN_TIME_MS);
  runStep(0, -FULL_SPEED, RUN_TIME_MS);

  // Curved rotations
  runStep(FULL_SPEED, CURVE_SPEED, RUN_TIME_MS);
  runStep(CURVE_SPEED, FULL_SPEED, RUN_TIME_MS);
  runStep(-FULL_SPEED, -CURVE_SPEED, RUN_TIME_MS);
  runStep(-CURVE_SPEED, -FULL_SPEED, RUN_TIME_MS);

  // Faster rotation test
  runStep(TURN_SPEED, -TURN_SPEED, RUN_TIME_MS);
  runStep(-TURN_SPEED, TURN_SPEED, RUN_TIME_MS);
}
