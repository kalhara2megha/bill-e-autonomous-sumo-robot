#include <Arduino.h>
#include <Wire.h>
#include <VL53L0X.h>
#include <esp_arduino_version.h>

// ----------------------------
// Pin mapping
// ----------------------------
#define PIN_I2C_SDA 8
#define PIN_I2C_SCL 9

#define PIN_TB6612_STBY 4
#define PIN_TB6612_PWMA 5
#define PIN_TB6612_AIN1 6
#define PIN_TB6612_AIN2 7
#define PIN_TB6612_PWMB 15
#define PIN_TB6612_BIN1 16
#define PIN_TB6612_BIN2 17

#define PIN_VL53_LEFT_XSHUT 18
#define PIN_VL53_RIGHT_XSHUT 21

#define PIN_HCSR04_TRIG 38
#define PIN_HCSR04_ECHO 39

#define PIN_LINE_FRONT_LEFT 10
#define PIN_LINE_FRONT_CENTER_LEFT 11
#define PIN_LINE_FRONT_CENTER_RIGHT 12
#define PIN_LINE_FRONT_RIGHT 13
#define PIN_LINE_LEFT_SIDE 14
#define PIN_LINE_RIGHT_SIDE 1
#define PIN_LINE_REAR_LEFT 2
#define PIN_LINE_REAR_RIGHT 3

// ----------------------------
// Robot tuning
// ----------------------------
const uint8_t LINE_ACTIVE_LEVEL = LOW;
const bool LEFT_MOTOR_REVERSED = false;
const bool RIGHT_MOTOR_REVERSED = true;

const uint8_t SEARCH_SPEED = 135;
const uint8_t SEARCH_TURN_SPEED = 150;
const uint8_t ATTACK_SPEED = 255;
const uint8_t ATTACK_STEER_REDUCTION = 90;
const uint8_t ESCAPE_SPEED = 200;
const uint8_t RECOVERY_SPEED = 180;

const uint16_t START_DELAY_MS = 5000;
const uint16_t BACK_UP_TIME_MS = 180;
const uint16_t FORWARD_RECOVER_TIME_MS = 140;
const uint16_t TURN_TIME_MS = 220;
const uint16_t FRONT_CENTER_BACK_UP_TIME_MS = 240;
const uint16_t SIDE_PIVOT_TIME_MS = 150;
const uint16_t INWARD_DRIVE_TIME_MS = 110;
const uint16_t SPIN_RECOVER_TIME_MS = 120;
const uint16_t STALL_BACK_TIME_MS = 120;
const uint16_t STALL_TURN_TIME_MS = 150;
const uint16_t FAILURE_DECAY_TIME_MS = 2200;
const uint16_t RECENTER_BACK_UP_TIME_MS = 150;
const uint16_t RECENTER_TURN_TIME_MS = 280;
const uint16_t RECENTER_DRIVE_TIME_MS = 220;

const uint16_t TOF_ATTACK_DISTANCE_MM = 550;
const uint16_t TOF_SEARCH_DISTANCE_MM = 1100;
const uint16_t ULTRASONIC_ATTACK_DISTANCE_CM = 70;
const uint16_t ULTRASONIC_SEARCH_DISTANCE_CM = 120;

const float SPIN_ALERT_DPS = 260.0f;
const float STALL_MIN_RPM = 8.0f;
const uint16_t STALL_TIMEOUT_MS = 280;
const uint8_t FAILURE_SCORE_TRIGGER = 4;
const uint8_t FAILURE_SCORE_BOUNDARY = 2;
const uint8_t FAILURE_SCORE_SPIN = 1;
const uint8_t FAILURE_SCORE_STALL = 2;

const uint32_t PWM_FREQUENCY = 20000;
const uint8_t PWM_RESOLUTION_BITS = 8;
const uint8_t LEFT_PWM_CHANNEL = 0;
const uint8_t RIGHT_PWM_CHANNEL = 1;

const uint8_t VL53_LEFT_ADDRESS = 0x30;
const uint8_t VL53_RIGHT_ADDRESS = 0x31;
const uint8_t MPU6050_ADDRESS = 0x68;
const uint8_t AS5600_ADDRESS = 0x36;

struct BoundaryReadings {
  bool frontLeft;
  bool frontCenterLeft;
  bool frontCenterRight;
  bool frontRight;
  bool leftSide;
  bool rightSide;
  bool rearLeft;
  bool rearRight;
};

struct OpponentReadings {
  uint16_t leftDistanceMm;
  uint16_t rightDistanceMm;
  uint16_t centerDistanceCm;
  bool targetClose;
  bool targetMaybeVisible;
  int steerDirection;
};

VL53L0X leftTof;
VL53L0X rightTof;

bool leftTofReady = false;
bool rightTofReady = false;
bool gyroReady = false;
bool wheelSensorReady = false;

float gyroZBiasRaw = 0.0f;
float wheelRpm = 0.0f;

bool searchClockwise = true;
bool wheelAngleKnown = false;

int lastLeftMotorCommand = 0;
int lastRightMotorCommand = 0;

unsigned long lastSearchDirectionChangeMs = 0;
unsigned long stallStartMs = 0;
unsigned long lastWheelReadMs = 0;
unsigned long lastFailureEventMs = 0;

uint16_t lastWheelAngle = 0;
uint8_t failureScore = 0;

void setupPins();
void setupI2CBus();
void setupMotorDriver();
void setupDistanceSensors();
void setupGyroSensor();
void setupWheelSensor();

void loopRobot();

BoundaryReadings readBoundarySensors();
OpponentReadings readOpponentSensors();

bool boundaryDetected(const BoundaryReadings &boundary);
bool frontBoundaryDetected(const BoundaryReadings &boundary);
bool frontCenterBoundaryDetected(const BoundaryReadings &boundary);
bool frontLeftArcDetected(const BoundaryReadings &boundary);
bool frontRightArcDetected(const BoundaryReadings &boundary);
bool rearBoundaryDetected(const BoundaryReadings &boundary);
bool leftBoundaryDetected(const BoundaryReadings &boundary);
bool rightBoundaryDetected(const BoundaryReadings &boundary);
bool handleBoundaryProtection();
bool handleSpinProtection();
bool handleStallProtection();
void updateFailureScore();
void registerFailureEvent(uint8_t points);
bool shouldRunRecoveryMode();
void runRecoveryMode();

void attackOpponent(const OpponentReadings &opponent);
void searchForOpponent(const OpponentReadings &opponent);

void driveRobot(int leftPwm, int rightPwm);
void stopRobot();
void driveForward(int speed);
void driveBackward(int speed);
void spinLeft(int speed);
void spinRight(int speed);
void curveLeft(int fastSpeed, int slowSpeed);
void curveRight(int fastSpeed, int slowSpeed);
void setMotor(bool isLeftMotor, int pwm);

void escapeFromFrontArc(const BoundaryReadings &boundary);
void escapeFromFrontEdge(bool leftActive, bool rightActive);
void escapeFromRearEdge(bool leftActive, bool rightActive);
void escapeFromLeftEdge();
void escapeFromRightEdge();
void recoverFromSpin(float gyroZRate);
void freeStuckRobot();

uint16_t readUltrasonicDistanceCm();
void updateWheelSpeed();
bool readWheelAngle(uint16_t &angleRaw);

bool initMPU6050();
void calibrateGyro();
float readGyroZDegreesPerSecond();

bool writeRegister8(uint8_t address, uint8_t reg, uint8_t value);
bool readRegisters(uint8_t address, uint8_t reg, uint8_t *buffer, size_t len);

void setup() {
  Serial.begin(115200);
  delay(300);

  setupPins();
  setupI2CBus();
  setupMotorDriver();
  setupDistanceSensors();
  setupGyroSensor();
  setupWheelSensor();

  stopRobot();

  Serial.println("Sumo robot ready.");
  Serial.println("Keep robot still. Match starts after countdown.");
  delay(START_DELAY_MS);
}

void loop() {
  loopRobot();
}

void loopRobot() {
  updateWheelSpeed();
  updateFailureScore();

  if (handleBoundaryProtection()) {
    return;
  }

  if (handleSpinProtection()) {
    return;
  }

  if (shouldRunRecoveryMode()) {
    runRecoveryMode();
    return;
  }

  OpponentReadings opponent = readOpponentSensors();

  if (opponent.targetClose) {
    attackOpponent(opponent);
  } else {
    searchForOpponent(opponent);
  }

  if (handleStallProtection()) {
    return;
  }
}

void setupPins() {
  pinMode(PIN_LINE_FRONT_LEFT, INPUT);
  pinMode(PIN_LINE_FRONT_CENTER_LEFT, INPUT);
  pinMode(PIN_LINE_FRONT_CENTER_RIGHT, INPUT);
  pinMode(PIN_LINE_FRONT_RIGHT, INPUT);
  pinMode(PIN_LINE_LEFT_SIDE, INPUT);
  pinMode(PIN_LINE_RIGHT_SIDE, INPUT);
  pinMode(PIN_LINE_REAR_LEFT, INPUT);
  pinMode(PIN_LINE_REAR_RIGHT, INPUT);

  pinMode(PIN_HCSR04_TRIG, OUTPUT);
  pinMode(PIN_HCSR04_ECHO, INPUT);
  digitalWrite(PIN_HCSR04_TRIG, LOW);

  pinMode(PIN_VL53_LEFT_XSHUT, OUTPUT);
  pinMode(PIN_VL53_RIGHT_XSHUT, OUTPUT);
  digitalWrite(PIN_VL53_LEFT_XSHUT, LOW);
  digitalWrite(PIN_VL53_RIGHT_XSHUT, LOW);

  pinMode(PIN_TB6612_STBY, OUTPUT);
  pinMode(PIN_TB6612_AIN1, OUTPUT);
  pinMode(PIN_TB6612_AIN2, OUTPUT);
  pinMode(PIN_TB6612_BIN1, OUTPUT);
  pinMode(PIN_TB6612_BIN2, OUTPUT);
}

void setupI2CBus() {
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(400000);
}

void setupMotorDriver() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttachChannel(PIN_TB6612_PWMA, PWM_FREQUENCY, PWM_RESOLUTION_BITS, LEFT_PWM_CHANNEL);
  ledcAttachChannel(PIN_TB6612_PWMB, PWM_FREQUENCY, PWM_RESOLUTION_BITS, RIGHT_PWM_CHANNEL);
#else
  ledcSetup(LEFT_PWM_CHANNEL, PWM_FREQUENCY, PWM_RESOLUTION_BITS);
  ledcSetup(RIGHT_PWM_CHANNEL, PWM_FREQUENCY, PWM_RESOLUTION_BITS);
  ledcAttachPin(PIN_TB6612_PWMA, LEFT_PWM_CHANNEL);
  ledcAttachPin(PIN_TB6612_PWMB, RIGHT_PWM_CHANNEL);
#endif

  digitalWrite(PIN_TB6612_STBY, HIGH);
}

void setupDistanceSensors() {
  delay(20);

  digitalWrite(PIN_VL53_LEFT_XSHUT, HIGH);
  delay(20);
  if (leftTof.init()) {
    leftTof.setAddress(VL53_LEFT_ADDRESS);
    leftTof.setTimeout(40);
    leftTof.startContinuous(25);
    leftTofReady = true;
  } else {
    Serial.println("Left VL53L0X not found.");
  }

  digitalWrite(PIN_VL53_RIGHT_XSHUT, HIGH);
  delay(20);
  if (rightTof.init()) {
    rightTof.setAddress(VL53_RIGHT_ADDRESS);
    rightTof.setTimeout(40);
    rightTof.startContinuous(25);
    rightTofReady = true;
  } else {
    Serial.println("Right VL53L0X not found.");
  }
}

void setupGyroSensor() {
  gyroReady = initMPU6050();

  if (gyroReady) {
    calibrateGyro();
  } else {
    Serial.println("MPU6050 not found.");
  }
}

void setupWheelSensor() {
  uint16_t angle = 0;
  wheelSensorReady = readWheelAngle(angle);

  if (wheelSensorReady) {
    lastWheelAngle = angle;
    lastWheelReadMs = millis();
    wheelAngleKnown = true;
  } else {
    Serial.println("AS5600 not found.");
  }
}

BoundaryReadings readBoundarySensors() {
  BoundaryReadings boundary;
  boundary.frontLeft = digitalRead(PIN_LINE_FRONT_LEFT) == LINE_ACTIVE_LEVEL;
  boundary.frontCenterLeft = digitalRead(PIN_LINE_FRONT_CENTER_LEFT) == LINE_ACTIVE_LEVEL;
  boundary.frontCenterRight = digitalRead(PIN_LINE_FRONT_CENTER_RIGHT) == LINE_ACTIVE_LEVEL;
  boundary.frontRight = digitalRead(PIN_LINE_FRONT_RIGHT) == LINE_ACTIVE_LEVEL;
  boundary.leftSide = digitalRead(PIN_LINE_LEFT_SIDE) == LINE_ACTIVE_LEVEL;
  boundary.rightSide = digitalRead(PIN_LINE_RIGHT_SIDE) == LINE_ACTIVE_LEVEL;
  boundary.rearLeft = digitalRead(PIN_LINE_REAR_LEFT) == LINE_ACTIVE_LEVEL;
  boundary.rearRight = digitalRead(PIN_LINE_REAR_RIGHT) == LINE_ACTIVE_LEVEL;
  return boundary;
}

OpponentReadings readOpponentSensors() {
  OpponentReadings opponent = {};

  opponent.leftDistanceMm = leftTofReady ? leftTof.readRangeContinuousMillimeters() : 0;
  opponent.rightDistanceMm = rightTofReady ? rightTof.readRangeContinuousMillimeters() : 0;
  opponent.centerDistanceCm = readUltrasonicDistanceCm();

  bool leftClose = opponent.leftDistanceMm > 0 && opponent.leftDistanceMm < TOF_ATTACK_DISTANCE_MM;
  bool rightClose = opponent.rightDistanceMm > 0 && opponent.rightDistanceMm < TOF_ATTACK_DISTANCE_MM;
  bool centerClose = opponent.centerDistanceCm > 0 && opponent.centerDistanceCm < ULTRASONIC_ATTACK_DISTANCE_CM;

  bool leftSeen = opponent.leftDistanceMm > 0 && opponent.leftDistanceMm < TOF_SEARCH_DISTANCE_MM;
  bool rightSeen = opponent.rightDistanceMm > 0 && opponent.rightDistanceMm < TOF_SEARCH_DISTANCE_MM;
  bool centerSeen = opponent.centerDistanceCm > 0 && opponent.centerDistanceCm < ULTRASONIC_SEARCH_DISTANCE_CM;

  opponent.targetClose = leftClose || rightClose || centerClose;
  opponent.targetMaybeVisible = leftSeen || rightSeen || centerSeen;
  opponent.steerDirection = 0;

  if (leftClose && rightClose) {
    int difference = static_cast<int>(opponent.leftDistanceMm) - static_cast<int>(opponent.rightDistanceMm);
    if (abs(difference) > 80) {
      opponent.steerDirection = difference < 0 ? -1 : 1;
    }
  } else if (leftClose) {
    opponent.steerDirection = -1;
  } else if (rightClose) {
    opponent.steerDirection = 1;
  } else if (leftSeen && !rightSeen) {
    opponent.steerDirection = -1;
  } else if (rightSeen && !leftSeen) {
    opponent.steerDirection = 1;
  }

  return opponent;
}

bool boundaryDetected(const BoundaryReadings &boundary) {
  return frontBoundaryDetected(boundary) ||
         rearBoundaryDetected(boundary) ||
         boundary.leftSide ||
         boundary.rightSide;
}

bool frontBoundaryDetected(const BoundaryReadings &boundary) {
  return boundary.frontLeft ||
         boundary.frontCenterLeft ||
         boundary.frontCenterRight ||
         boundary.frontRight;
}

bool frontCenterBoundaryDetected(const BoundaryReadings &boundary) {
  return boundary.frontCenterLeft || boundary.frontCenterRight;
}

bool frontLeftArcDetected(const BoundaryReadings &boundary) {
  return boundary.frontLeft || boundary.frontCenterLeft;
}

bool frontRightArcDetected(const BoundaryReadings &boundary) {
  return boundary.frontRight || boundary.frontCenterRight;
}

bool rearBoundaryDetected(const BoundaryReadings &boundary) {
  return boundary.rearLeft || boundary.rearRight;
}

bool leftBoundaryDetected(const BoundaryReadings &boundary) {
  return boundary.frontLeft ||
         boundary.frontCenterLeft ||
         boundary.leftSide ||
         boundary.rearLeft;
}

bool rightBoundaryDetected(const BoundaryReadings &boundary) {
  return boundary.frontRight ||
         boundary.frontCenterRight ||
         boundary.rightSide ||
         boundary.rearRight;
}

bool handleBoundaryProtection() {
  BoundaryReadings boundary = readBoundarySensors();

  if (!boundaryDetected(boundary)) {
    return false;
  }

  if (frontBoundaryDetected(boundary)) {
    escapeFromFrontArc(boundary);
  } else if (rearBoundaryDetected(boundary)) {
    escapeFromRearEdge(boundary.rearLeft, boundary.rearRight);
  } else if (boundary.leftSide) {
    escapeFromLeftEdge();
  } else if (boundary.rightSide) {
    escapeFromRightEdge();
  }

  registerFailureEvent(FAILURE_SCORE_BOUNDARY);
  searchClockwise = !searchClockwise;
  return true;
}

void escapeFromFrontArc(const BoundaryReadings &boundary) {
  bool leftArc = frontLeftArcDetected(boundary);
  bool rightArc = frontRightArcDetected(boundary);
  bool centerArc = frontCenterBoundaryDetected(boundary);

  if (centerArc) {
    driveBackward(ESCAPE_SPEED);
    delay(FRONT_CENTER_BACK_UP_TIME_MS);

    if (leftArc && !rightArc) {
      spinRight(RECOVERY_SPEED);
    } else if (rightArc && !leftArc) {
      spinLeft(RECOVERY_SPEED);
    } else if (searchClockwise) {
      spinRight(RECOVERY_SPEED);
    } else {
      spinLeft(RECOVERY_SPEED);
    }

    delay(TURN_TIME_MS);
    driveForward(SEARCH_SPEED);
    delay(INWARD_DRIVE_TIME_MS);
    stopRobot();
    return;
  }

  escapeFromFrontEdge(leftArc, rightArc);
}

bool handleSpinProtection() {
  if (!gyroReady) {
    return false;
  }

  int motorLoad = max(abs(lastLeftMotorCommand), abs(lastRightMotorCommand));
  if (motorLoad < 150) {
    return false;
  }

  float gyroZRate = readGyroZDegreesPerSecond();
  if (fabsf(gyroZRate) <= SPIN_ALERT_DPS) {
    return false;
  }

  recoverFromSpin(gyroZRate);
  registerFailureEvent(FAILURE_SCORE_SPIN);
  return true;
}

bool handleStallProtection() {
  if (!wheelSensorReady) {
    return false;
  }

  int motorLoad = max(abs(lastLeftMotorCommand), abs(lastRightMotorCommand));
  if (motorLoad <= 170) {
    stallStartMs = 0;
    return false;
  }

  if (wheelRpm >= STALL_MIN_RPM) {
    stallStartMs = 0;
    return false;
  }

  if (stallStartMs == 0) {
    stallStartMs = millis();
    return false;
  }

  if (millis() - stallStartMs > STALL_TIMEOUT_MS) {
    freeStuckRobot();
    stallStartMs = 0;
    registerFailureEvent(FAILURE_SCORE_STALL);
    return true;
  }

  return false;
}

void updateFailureScore() {
  if (failureScore == 0 || lastFailureEventMs == 0) {
    return;
  }

  if (millis() - lastFailureEventMs > FAILURE_DECAY_TIME_MS) {
    failureScore--;
    lastFailureEventMs = millis();
  }
}

void registerFailureEvent(uint8_t points) {
  int nextScore = failureScore + points;
  if (nextScore > 10) {
    nextScore = 10;
  }
  failureScore = nextScore;
  lastFailureEventMs = millis();
}

bool shouldRunRecoveryMode() {
  return failureScore >= FAILURE_SCORE_TRIGGER;
}

void runRecoveryMode() {
  stopRobot();
  delay(20);

  driveBackward(ESCAPE_SPEED);
  delay(RECENTER_BACK_UP_TIME_MS);

  if (searchClockwise) {
    spinLeft(RECOVERY_SPEED);
  } else {
    spinRight(RECOVERY_SPEED);
  }

  delay(RECENTER_TURN_TIME_MS);
  driveForward(ATTACK_SPEED);
  delay(RECENTER_DRIVE_TIME_MS);
  stopRobot();

  failureScore = 0;
  stallStartMs = 0;
  searchClockwise = !searchClockwise;
}

void attackOpponent(const OpponentReadings &opponent) {
  int leftSpeed = ATTACK_SPEED;
  int rightSpeed = ATTACK_SPEED;

  if (opponent.steerDirection < 0) {
    leftSpeed = ATTACK_SPEED - ATTACK_STEER_REDUCTION;
  } else if (opponent.steerDirection > 0) {
    rightSpeed = ATTACK_SPEED - ATTACK_STEER_REDUCTION;
  }

  driveRobot(leftSpeed, rightSpeed);
}

void searchForOpponent(const OpponentReadings &opponent) {
  if (opponent.steerDirection < 0) {
    curveLeft(SEARCH_TURN_SPEED, SEARCH_SPEED / 2);
    searchClockwise = false;
    return;
  }

  if (opponent.steerDirection > 0) {
    curveRight(SEARCH_TURN_SPEED, SEARCH_SPEED / 2);
    searchClockwise = true;
    return;
  }

  if (opponent.targetMaybeVisible) {
    driveForward(SEARCH_SPEED);
    return;
  }

  if (millis() - lastSearchDirectionChangeMs > 900) {
    searchClockwise = !searchClockwise;
    lastSearchDirectionChangeMs = millis();
  }

  if (searchClockwise) {
    spinRight(SEARCH_TURN_SPEED);
  } else {
    spinLeft(SEARCH_TURN_SPEED);
  }
}

void driveRobot(int leftPwm, int rightPwm) {
  lastLeftMotorCommand = leftPwm;
  lastRightMotorCommand = rightPwm;
  setMotor(true, leftPwm);
  setMotor(false, rightPwm);
}

void stopRobot() {
  driveRobot(0, 0);
}

void driveForward(int speed) {
  driveRobot(speed, speed);
}

void driveBackward(int speed) {
  driveRobot(-speed, -speed);
}

void spinLeft(int speed) {
  driveRobot(-speed, speed);
}

void spinRight(int speed) {
  driveRobot(speed, -speed);
}

void curveLeft(int fastSpeed, int slowSpeed) {
  driveRobot(slowSpeed, fastSpeed);
}

void curveRight(int fastSpeed, int slowSpeed) {
  driveRobot(fastSpeed, slowSpeed);
}

void setMotor(bool isLeftMotor, int pwm) {
  int input1 = isLeftMotor ? PIN_TB6612_AIN1 : PIN_TB6612_BIN1;
  int input2 = isLeftMotor ? PIN_TB6612_AIN2 : PIN_TB6612_BIN2;
  int channel = isLeftMotor ? LEFT_PWM_CHANNEL : RIGHT_PWM_CHANNEL;
  bool reverseDirection = isLeftMotor ? LEFT_MOTOR_REVERSED : RIGHT_MOTOR_REVERSED;

  pwm = constrain(pwm, -255, 255);
  int duty = abs(pwm);
  bool forward = pwm >= 0;

  if (reverseDirection) {
    forward = !forward;
  }

  if (duty == 0) {
    digitalWrite(input1, LOW);
    digitalWrite(input2, LOW);
  } else if (forward) {
    digitalWrite(input1, HIGH);
    digitalWrite(input2, LOW);
  } else {
    digitalWrite(input1, LOW);
    digitalWrite(input2, HIGH);
  }

#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWriteChannel(channel, duty);
#else
  ledcWrite(channel, duty);
#endif
}

void escapeFromLeftEdge() {
  spinRight(RECOVERY_SPEED);
  delay(SIDE_PIVOT_TIME_MS);
  driveForward(SEARCH_SPEED);
  delay(INWARD_DRIVE_TIME_MS);
  stopRobot();
}

void escapeFromRightEdge() {
  spinLeft(RECOVERY_SPEED);
  delay(SIDE_PIVOT_TIME_MS);
  driveForward(SEARCH_SPEED);
  delay(INWARD_DRIVE_TIME_MS);
  stopRobot();
}

void escapeFromFrontEdge(bool leftActive, bool rightActive) {
  driveBackward(ESCAPE_SPEED);
  delay(BACK_UP_TIME_MS);

  if (leftActive && !rightActive) {
    spinRight(RECOVERY_SPEED);
  } else if (rightActive && !leftActive) {
    spinLeft(RECOVERY_SPEED);
  } else if (searchClockwise) {
    spinRight(RECOVERY_SPEED);
  } else {
    spinLeft(RECOVERY_SPEED);
  }

  delay(TURN_TIME_MS);
  driveForward(SEARCH_SPEED);
  delay(INWARD_DRIVE_TIME_MS);
  stopRobot();
}

void escapeFromRearEdge(bool leftActive, bool rightActive) {
  driveForward(ESCAPE_SPEED);
  delay(FORWARD_RECOVER_TIME_MS);

  if (leftActive && !rightActive) {
    curveRight(RECOVERY_SPEED, SEARCH_SPEED);
  } else if (rightActive && !leftActive) {
    curveLeft(RECOVERY_SPEED, SEARCH_SPEED);
  } else if (searchClockwise) {
    curveRight(RECOVERY_SPEED, SEARCH_SPEED);
  } else {
    curveLeft(RECOVERY_SPEED, SEARCH_SPEED);
  }

  delay(TURN_TIME_MS);
  stopRobot();
}

void recoverFromSpin(float gyroZRate) {
  if (gyroZRate > 0.0f) {
    spinLeft(RECOVERY_SPEED);
  } else {
    spinRight(RECOVERY_SPEED);
  }

  delay(SPIN_RECOVER_TIME_MS);
  stopRobot();
}

void freeStuckRobot() {
  driveBackward(ESCAPE_SPEED);
  delay(STALL_BACK_TIME_MS);

  if (searchClockwise) {
    spinLeft(RECOVERY_SPEED);
  } else {
    spinRight(RECOVERY_SPEED);
  }

  delay(STALL_TURN_TIME_MS);
  stopRobot();
  searchClockwise = !searchClockwise;
}

uint16_t readUltrasonicDistanceCm() {
  digitalWrite(PIN_HCSR04_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_HCSR04_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_HCSR04_TRIG, LOW);

  unsigned long duration = pulseIn(PIN_HCSR04_ECHO, HIGH, 10000);
  if (duration == 0) {
    return 0;
  }

  return static_cast<uint16_t>(duration / 58UL);
}

void updateWheelSpeed() {
  uint16_t currentAngle = 0;
  if (!readWheelAngle(currentAngle)) {
    return;
  }

  unsigned long now = millis();

  if (wheelAngleKnown && now > lastWheelReadMs) {
    int delta = static_cast<int>(currentAngle) - static_cast<int>(lastWheelAngle);

    if (delta > 2048) {
      delta -= 4096;
    } else if (delta < -2048) {
      delta += 4096;
    }

    float turns = static_cast<float>(delta) / 4096.0f;
    float minutes = static_cast<float>(now - lastWheelReadMs) / 60000.0f;

    if (minutes > 0.0f) {
      float currentRpm = fabsf(turns / minutes);
      wheelRpm = wheelRpm * 0.7f + currentRpm * 0.3f;
    }
  }

  lastWheelAngle = currentAngle;
  lastWheelReadMs = now;
  wheelAngleKnown = true;
}

bool readWheelAngle(uint16_t &angleRaw) {
  uint8_t buffer[2];

  if (!readRegisters(AS5600_ADDRESS, 0x0C, buffer, 2)) {
    return false;
  }

  angleRaw = (static_cast<uint16_t>(buffer[0]) << 8 | buffer[1]) & 0x0FFF;
  return true;
}

bool initMPU6050() {
  if (!writeRegister8(MPU6050_ADDRESS, 0x6B, 0x00)) {
    return false;
  }

  if (!writeRegister8(MPU6050_ADDRESS, 0x1B, 0x08)) {
    return false;
  }

  if (!writeRegister8(MPU6050_ADDRESS, 0x1A, 0x03)) {
    return false;
  }

  return true;
}

void calibrateGyro() {
  const int sampleCount = 200;
  long total = 0;
  uint8_t buffer[2];

  for (int i = 0; i < sampleCount; i++) {
    if (readRegisters(MPU6050_ADDRESS, 0x47, buffer, 2)) {
      int16_t rawValue = static_cast<int16_t>((buffer[0] << 8) | buffer[1]);
      total += rawValue;
    }
    delay(5);
  }

  gyroZBiasRaw = static_cast<float>(total) / sampleCount;
}

float readGyroZDegreesPerSecond() {
  if (!gyroReady) {
    return 0.0f;
  }

  uint8_t buffer[2];
  if (!readRegisters(MPU6050_ADDRESS, 0x47, buffer, 2)) {
    return 0.0f;
  }

  int16_t rawValue = static_cast<int16_t>((buffer[0] << 8) | buffer[1]);
  float corrected = static_cast<float>(rawValue) - gyroZBiasRaw;
  return corrected / 65.5f;
}

bool writeRegister8(uint8_t address, uint8_t reg, uint8_t value) {
  Wire.beginTransmission(address);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool readRegisters(uint8_t address, uint8_t reg, uint8_t *buffer, size_t len) {
  Wire.beginTransmission(address);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) {
    return false;
  }

  size_t bytesReceived = Wire.requestFrom(static_cast<int>(address), static_cast<int>(len));
  if (bytesReceived != len) {
    return false;
  }

  for (size_t i = 0; i < len; i++) {
    buffer[i] = Wire.read();
  }

  return true;
}
