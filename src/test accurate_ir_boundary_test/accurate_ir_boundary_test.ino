#include <Arduino.h>

/*
  Accurate IR boundary test for ESP32-S3 sumo robot

  Hardware:
  - ESP32-S3
  - TB6612FNG
  - 2 DC motors
  - 5x TCRT5000 IR edge sensors

  Arena:
  - white surface = safe
  - black boundary line = danger

  Goal:
  - more reliable boundary detection
  - less false triggers from noisy sensor readings
  - safe motor reaction for testing
*/

// --------------------------------------------------
// Motor pins
// --------------------------------------------------
const uint8_t PIN_MOTOR_STBY = 4;
const uint8_t PIN_LEFT_IN1 = 5;
const uint8_t PIN_LEFT_IN2 = 6;
const uint8_t PIN_LEFT_PWM = 7;
const uint8_t PIN_RIGHT_IN1 = 15;
const uint8_t PIN_RIGHT_IN2 = 16;
const uint8_t PIN_RIGHT_PWM = 17;

// --------------------------------------------------
// IR sensor pins
// --------------------------------------------------
const uint8_t PIN_EDGE_FRONT_LEFT  = 9;
const uint8_t PIN_EDGE_FRONT_RIGHT = 8;
const uint8_t PIN_EDGE_REAR_LEFT   = 18;
const uint8_t PIN_EDGE_REAR_RIGHT  = 11;
const uint8_t PIN_EDGE_BACK_MIDDLE = 10;

// --------------------------------------------------
// Tuning
// --------------------------------------------------
const uint8_t EDGE_TRIGGER_LEVEL = LOW;   // Change to HIGH if your sensor logic is reversed

const int FORWARD_SPEED = 130;
const int REVERSE_SPEED = 165;
const int TURN_SPEED = 185;

const unsigned long FRONT_REVERSE_MS = 220;
const unsigned long FRONT_TURN_MS = 240;
const unsigned long REAR_FORWARD_MS = 200;
const unsigned long REAR_TURN_MS = 220;
const unsigned long PRINT_INTERVAL_MS = 250;

const uint8_t SENSOR_SAMPLE_COUNT = 5;    // Majority vote on each sensor
const uint8_t EDGE_CONFIRM_COUNT = 2;     // Require 2 consecutive confirmed loops

// --------------------------------------------------
// State
// --------------------------------------------------
struct EdgeState {
  bool frontLeft;
  bool frontRight;
  bool rearLeft;
  bool rearRight;
  bool backMiddle;
};

unsigned long lastPrintMs = 0;
uint8_t frontEdgeConfirmCounter = 0;
uint8_t rearEdgeConfirmCounter = 0;

// --------------------------------------------------
// Motor helpers
// --------------------------------------------------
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

void drive(int leftSpeed, int rightSpeed) {
  digitalWrite(PIN_MOTOR_STBY, HIGH);
  setMotorRaw(PIN_LEFT_IN1, PIN_LEFT_IN2, PIN_LEFT_PWM, leftSpeed);
  setMotorRaw(PIN_RIGHT_IN1, PIN_RIGHT_IN2, PIN_RIGHT_PWM, rightSpeed);
}

void stopMotors() {
  setMotorRaw(PIN_LEFT_IN1, PIN_LEFT_IN2, PIN_LEFT_PWM, 0);
  setMotorRaw(PIN_RIGHT_IN1, PIN_RIGHT_IN2, PIN_RIGHT_PWM, 0);
}

// --------------------------------------------------
// Sensor helpers
// --------------------------------------------------
bool readStableSensor(uint8_t pin) {
  uint8_t triggerCount = 0;

  for (uint8_t i = 0; i < SENSOR_SAMPLE_COUNT; i++) {
    if (digitalRead(pin) == EDGE_TRIGGER_LEVEL) {
      triggerCount++;
    }
    delayMicroseconds(80);
  }

  return triggerCount >= ((SENSOR_SAMPLE_COUNT / 2) + 1);
}

EdgeState readEdgeSensors() {
  EdgeState edge;
  edge.frontLeft = readStableSensor(PIN_EDGE_FRONT_LEFT);
  edge.frontRight = readStableSensor(PIN_EDGE_FRONT_RIGHT);
  edge.rearLeft = readStableSensor(PIN_EDGE_REAR_LEFT);
  edge.rearRight = readStableSensor(PIN_EDGE_REAR_RIGHT);
  edge.backMiddle = readStableSensor(PIN_EDGE_BACK_MIDDLE);
  return edge;
}

bool frontBoundaryDetected(const EdgeState &edge) {
  return edge.frontLeft || edge.frontRight;
}

bool rearBoundaryDetected(const EdgeState &edge) {
  return edge.rearLeft || edge.rearRight || edge.backMiddle;
}

bool confirmedFrontBoundary(const EdgeState &edge) {
  if (frontBoundaryDetected(edge)) {
    if (frontEdgeConfirmCounter < 255) {
      frontEdgeConfirmCounter++;
    }
  } else {
    frontEdgeConfirmCounter = 0;
  }

  return frontEdgeConfirmCounter >= EDGE_CONFIRM_COUNT;
}

bool confirmedRearBoundary(const EdgeState &edge) {
  if (rearBoundaryDetected(edge)) {
    if (rearEdgeConfirmCounter < 255) {
      rearEdgeConfirmCounter++;
    }
  } else {
    rearEdgeConfirmCounter = 0;
  }

  return rearEdgeConfirmCounter >= EDGE_CONFIRM_COUNT;
}

void resetConfirmCounters() {
  frontEdgeConfirmCounter = 0;
  rearEdgeConfirmCounter = 0;
}

void printSensors(const EdgeState &edge) {
  if (millis() - lastPrintMs < PRINT_INTERVAL_MS) {
    return;
  }

  lastPrintMs = millis();

  Serial.print("FL:");
  Serial.print(edge.frontLeft);
  Serial.print(" FR:");
  Serial.print(edge.frontRight);
  Serial.print(" RL:");
  Serial.print(edge.rearLeft);
  Serial.print(" RR:");
  Serial.print(edge.rearRight);
  Serial.print(" BM:");
  Serial.print(edge.backMiddle);
  Serial.print(" | FC:");
  Serial.print(frontEdgeConfirmCounter);
  Serial.print(" RC:");
  Serial.println(rearEdgeConfirmCounter);
}

// --------------------------------------------------
// Boundary reactions
// --------------------------------------------------
void reactFrontBoundary(const EdgeState &edge) {
  stopMotors();
  delay(15);

  drive(-REVERSE_SPEED, -REVERSE_SPEED);
  delay(FRONT_REVERSE_MS);

  if (edge.frontLeft && !edge.frontRight) {
    drive(-TURN_SPEED, TURN_SPEED);
  } else if (edge.frontRight && !edge.frontLeft) {
    drive(TURN_SPEED, -TURN_SPEED);
  } else {
    drive(-TURN_SPEED, TURN_SPEED);
  }

  delay(FRONT_TURN_MS);
  stopMotors();
  delay(20);
  resetConfirmCounters();
}

void reactRearBoundary(const EdgeState &edge) {
  stopMotors();
  delay(15);

  drive(FORWARD_SPEED, FORWARD_SPEED);
  delay(REAR_FORWARD_MS);

  if (edge.rearLeft && !edge.rearRight) {
    drive(TURN_SPEED, -TURN_SPEED);
  } else if (edge.rearRight && !edge.rearLeft) {
    drive(-TURN_SPEED, TURN_SPEED);
  } else {
    drive(TURN_SPEED, -TURN_SPEED);
  }

  delay(REAR_TURN_MS);
  stopMotors();
  delay(20);
  resetConfirmCounters();
}

// --------------------------------------------------
// Setup
// --------------------------------------------------
void setup() {
  Serial.begin(115200);
  delay(400);

  pinMode(PIN_MOTOR_STBY, OUTPUT);
  pinMode(PIN_LEFT_IN1, OUTPUT);
  pinMode(PIN_LEFT_IN2, OUTPUT);
  pinMode(PIN_LEFT_PWM, OUTPUT);
  pinMode(PIN_RIGHT_IN1, OUTPUT);
  pinMode(PIN_RIGHT_IN2, OUTPUT);
  pinMode(PIN_RIGHT_PWM, OUTPUT);

  pinMode(PIN_EDGE_FRONT_LEFT, INPUT);
  pinMode(PIN_EDGE_FRONT_RIGHT, INPUT);
  pinMode(PIN_EDGE_REAR_LEFT, INPUT);
  pinMode(PIN_EDGE_REAR_RIGHT, INPUT);
  pinMode(PIN_EDGE_BACK_MIDDLE, INPUT);

  stopMotors();
  digitalWrite(PIN_MOTOR_STBY, HIGH);

  Serial.println("Accurate IR boundary test started");
  Serial.println("White = safe, black = boundary");
  Serial.println("If wrong, change EDGE_TRIGGER_LEVEL");
}

// --------------------------------------------------
// Main loop
// --------------------------------------------------
void loop() {
  EdgeState edge = readEdgeSensors();
  printSensors(edge);

  if (confirmedFrontBoundary(edge)) {
    reactFrontBoundary(edge);
    return;
  }

  if (confirmedRearBoundary(edge)) {
    reactRearBoundary(edge);
    return;
  }

  drive(FORWARD_SPEED, FORWARD_SPEED);
}
