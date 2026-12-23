#include <Arduino.h>

/*
  Motor test for:
  - ESP32-S3
  - TB6612FNG
  - 2 DC geared motors

  Uses the same pins selected for your sumo robot project.

  Important:
  - Lift the robot so the wheels do not touch the floor.
  - Turn power off immediately if a motor or driver gets hot.
*/

// --------------------------------------------------
// TB6612FNG pins
// --------------------------------------------------
const uint8_t PIN_MOTOR_STBY = 4;

const uint8_t PIN_LEFT_IN1 = 5;
const uint8_t PIN_LEFT_IN2 = 6;
const uint8_t PIN_LEFT_PWM = 7;

const uint8_t PIN_RIGHT_IN1 = 15;
const uint8_t PIN_RIGHT_IN2 = 16;
const uint8_t PIN_RIGHT_PWM = 17;

// --------------------------------------------------
// Test tuning
// --------------------------------------------------
const uint8_t TEST_SPEED = 180;
const unsigned long TEST_RUN_MS = 2000;
const unsigned long TEST_PAUSE_MS = 1000;

void setMotorRaw(uint8_t in1, uint8_t in2, uint8_t pwmPin, int speedValue) {
  int pwmValue = constrain(abs(speedValue), 0, 255);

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

  analogWrite(pwmPin, pwmValue);
}

void driveLeftMotor(int speedValue) {
  digitalWrite(PIN_MOTOR_STBY, HIGH);
  setMotorRaw(PIN_LEFT_IN1, PIN_LEFT_IN2, PIN_LEFT_PWM, speedValue);
}

void driveRightMotor(int speedValue) {
  digitalWrite(PIN_MOTOR_STBY, HIGH);
  setMotorRaw(PIN_RIGHT_IN1, PIN_RIGHT_IN2, PIN_RIGHT_PWM, speedValue);
}

void driveBothMotors(int leftSpeed, int rightSpeed) {
  digitalWrite(PIN_MOTOR_STBY, HIGH);
  setMotorRaw(PIN_LEFT_IN1, PIN_LEFT_IN2, PIN_LEFT_PWM, leftSpeed);
  setMotorRaw(PIN_RIGHT_IN1, PIN_RIGHT_IN2, PIN_RIGHT_PWM, rightSpeed);
}

void stopMotors() {
  setMotorRaw(PIN_LEFT_IN1, PIN_LEFT_IN2, PIN_LEFT_PWM, 0);
  setMotorRaw(PIN_RIGHT_IN1, PIN_RIGHT_IN2, PIN_RIGHT_PWM, 0);
}

void standbyMotors() {
  stopMotors();
  digitalWrite(PIN_MOTOR_STBY, LOW);
}

void runStep(const char *label, int leftSpeed, int rightSpeed, unsigned long runTimeMs) {
  Serial.println(label);
  driveBothMotors(leftSpeed, rightSpeed);
  delay(runTimeMs);
  stopMotors();
  delay(TEST_PAUSE_MS);
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  pinMode(PIN_MOTOR_STBY, OUTPUT);
  pinMode(PIN_LEFT_IN1, OUTPUT);
  pinMode(PIN_LEFT_IN2, OUTPUT);
  pinMode(PIN_LEFT_PWM, OUTPUT);
  pinMode(PIN_RIGHT_IN1, OUTPUT);
  pinMode(PIN_RIGHT_IN2, OUTPUT);
  pinMode(PIN_RIGHT_PWM, OUTPUT);

  standbyMotors();

  Serial.println();
  Serial.println("TB6612 Motor Test Starting");
  Serial.println("Pins:");
  Serial.println("STBY=4, AIN1=5, AIN2=6, PWMA=7, BIN1=15, BIN2=16, PWMB=17");
  Serial.println("Lift the robot before testing.");
  delay(2000);
}

void loop() {
  runStep("Left motor forward", TEST_SPEED, 0, TEST_RUN_MS);
  runStep("Left motor backward", -TEST_SPEED, 0, TEST_RUN_MS);

  runStep("Right motor forward", 0, TEST_SPEED, TEST_RUN_MS);
  runStep("Right motor backward", 0, -TEST_SPEED, TEST_RUN_MS);

  runStep("Both motors forward", TEST_SPEED, TEST_SPEED, TEST_RUN_MS);
  runStep("Both motors backward", -TEST_SPEED, -TEST_SPEED, TEST_RUN_MS);

  runStep("Spin left", -TEST_SPEED, TEST_SPEED, TEST_RUN_MS);
  runStep("Spin right", TEST_SPEED, -TEST_SPEED, TEST_RUN_MS);

  Serial.println("Test cycle complete. Restarting...");
  delay(2000);
}
