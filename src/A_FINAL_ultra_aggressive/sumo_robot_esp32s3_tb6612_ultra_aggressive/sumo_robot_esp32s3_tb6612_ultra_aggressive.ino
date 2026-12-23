#include <Arduino.h>
#include <Wire.h>
#include <VL53L0X.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>

/*
  ULTRA AGGRESSIVE MATCH VERSION
  Use this only after the safe and aggressive versions are already stable.

  Hardware:
  - ESP32-S3-N16R8
  - TB6612FNG
  - 4x TCRT5000
  - 1x HC-SR04
  - 2x VL53L0X
  - 1x MPU6050
*/

// --------------------------------------------------
// Pin assignment
// --------------------------------------------------
const uint8_t PIN_MOTOR_STBY = 4;

const uint8_t PIN_LEFT_IN1 = 5;
const uint8_t PIN_LEFT_IN2 = 6;
const uint8_t PIN_LEFT_PWM = 7;

const uint8_t PIN_RIGHT_IN1 = 15;
const uint8_t PIN_RIGHT_IN2 = 16;
const uint8_t PIN_RIGHT_PWM = 17;

const uint8_t PIN_EDGE_FRONT_LEFT  = 8;
const uint8_t PIN_EDGE_FRONT_RIGHT = 9;
const uint8_t PIN_EDGE_REAR_LEFT   = 10;
const uint8_t PIN_EDGE_REAR_RIGHT  = 11;

const uint8_t PIN_HCSR04_TRIG = 12;
const uint8_t PIN_HCSR04_ECHO = 13;

const uint8_t PIN_I2C_SDA = 1;
const uint8_t PIN_I2C_SCL = 2;
const uint8_t PIN_VL53_LEFT_XSHUT = 14;
const uint8_t PIN_VL53_RIGHT_XSHUT = 21;

const uint8_t VL53_LEFT_ADDRESS = 0x30;
const uint8_t VL53_RIGHT_ADDRESS = 0x31;
const uint8_t MPU6050_ADDRESS = 0x68;

// Change LOW to HIGH if your TCRT5000 sensors are reversed.
const uint8_t EDGE_WHITE_LEVEL = LOW;

// --------------------------------------------------
// Ultra aggressive tuning
// --------------------------------------------------
const uint8_t SEARCH_SPEED = 210;
const uint8_t TURN_SPEED = 245;
const uint8_t ATTACK_SPEED = 255;
const uint8_t ESCAPE_SPEED = 235;
const uint8_t RECOVERY_SPEED = 210;

const unsigned long START_DELAY_MS = 5000;
const unsigned long OPENING_BURST_MS = 320;
const unsigned long SEARCH_SWITCH_MS = 480;
const unsigned long SEARCH_BURST_MS = 420;
const unsigned long ESCAPE_REVERSE_MS = 220;
const unsigned long ESCAPE_TURN_MS = 240;
const unsigned long RECOVERY_REVERSE_MS = 150;
const unsigned long RECOVERY_TURN_MS = 170;
const unsigned long PRINT_INTERVAL_MS = 180;

const uint16_t FRONT_ATTACK_DISTANCE_CM = 85;
const uint16_t SIDE_DETECT_DISTANCE_MM = 750;
const float TILT_LIMIT_DEG = 40.0f;

VL53L0X leftVL53;
VL53L0X rightVL53;
Adafruit_MPU6050 mpu;

bool leftVL53Ready = false;
bool rightVL53Ready = false;
bool mpuReady = false;

unsigned long lastSearchSwitchMs = 0;
unsigned long lastPrintMs = 0;
unsigned long runStartMs = 0;
bool searchSpinLeft = true;

float basePitchDeg = 0.0f;
float baseRollDeg = 0.0f;

struct EdgeState {
  bool frontLeft;
  bool frontRight;
  bool rearLeft;
  bool rearRight;
};

struct OpponentState {
  bool leftSeen;
  bool centerSeen;
  bool rightSeen;
  uint16_t frontDistanceCm;
  uint16_t leftDistanceMm;
  uint16_t rightDistanceMm;
};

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

void standbyMotors() {
  stopMotors();
  digitalWrite(PIN_MOTOR_STBY, LOW);
}

bool isWhiteEdge(uint8_t pin) {
  return digitalRead(pin) == EDGE_WHITE_LEVEL;
}

EdgeState readEdgeSensors() {
  EdgeState state;
  state.frontLeft = isWhiteEdge(PIN_EDGE_FRONT_LEFT);
  state.frontRight = isWhiteEdge(PIN_EDGE_FRONT_RIGHT);
  state.rearLeft = isWhiteEdge(PIN_EDGE_REAR_LEFT);
  state.rearRight = isWhiteEdge(PIN_EDGE_REAR_RIGHT);
  return state;
}

bool anyEdgeDetected(const EdgeState &edge) {
  return edge.frontLeft || edge.frontRight || edge.rearLeft || edge.rearRight;
}

uint16_t readFrontDistanceCm() {
  digitalWrite(PIN_HCSR04_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_HCSR04_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_HCSR04_TRIG, LOW);

  unsigned long durationUs = pulseIn(PIN_HCSR04_ECHO, HIGH, 20000UL);
  if (durationUs == 0) {
    return 999;
  }

  return static_cast<uint16_t>(durationUs / 58UL);
}

uint16_t readVL53Distance(VL53L0X &sensor, bool ready) {
  if (!ready) {
    return 8190;
  }

  uint16_t distance = sensor.readRangeContinuousMillimeters();
  if (sensor.timeoutOccurred()) {
    return 8190;
  }

  return distance;
}

void initVL53Sensors() {
  pinMode(PIN_VL53_LEFT_XSHUT, OUTPUT);
  pinMode(PIN_VL53_RIGHT_XSHUT, OUTPUT);

  digitalWrite(PIN_VL53_LEFT_XSHUT, LOW);
  digitalWrite(PIN_VL53_RIGHT_XSHUT, LOW);
  delay(20);

  digitalWrite(PIN_VL53_LEFT_XSHUT, HIGH);
  delay(20);
  if (leftVL53.init()) {
    leftVL53.setAddress(VL53_LEFT_ADDRESS);
    leftVL53.setTimeout(35);
    leftVL53.startContinuous(18);
    leftVL53Ready = true;
  }

  digitalWrite(PIN_VL53_RIGHT_XSHUT, HIGH);
  delay(20);
  if (rightVL53.init()) {
    rightVL53.setAddress(VL53_RIGHT_ADDRESS);
    rightVL53.setTimeout(35);
    rightVL53.startContinuous(18);
    rightVL53Ready = true;
  }
}

void computePitchRoll(float ax, float ay, float az, float &pitchDeg, float &rollDeg) {
  pitchDeg = atan2(ax, sqrt(ay * ay + az * az)) * 180.0f / PI;
  rollDeg = atan2(ay, sqrt(ax * ax + az * az)) * 180.0f / PI;
}

void calibrateMPUBaseline() {
  if (!mpuReady) {
    return;
  }

  float pitchSum = 0.0f;
  float rollSum = 0.0f;
  const uint8_t samples = 20;

  for (uint8_t i = 0; i < samples; i++) {
    sensors_event_t accel;
    sensors_event_t gyro;
    sensors_event_t temp;
    mpu.getEvent(&accel, &gyro, &temp);

    float pitchDeg = 0.0f;
    float rollDeg = 0.0f;
    computePitchRoll(accel.acceleration.x, accel.acceleration.y, accel.acceleration.z, pitchDeg, rollDeg);

    pitchSum += pitchDeg;
    rollSum += rollDeg;
    delay(20);
  }

  basePitchDeg = pitchSum / samples;
  baseRollDeg = rollSum / samples;
}

bool unsafeTiltDetected() {
  if (!mpuReady) {
    return false;
  }

  sensors_event_t accel;
  sensors_event_t gyro;
  sensors_event_t temp;
  mpu.getEvent(&accel, &gyro, &temp);

  float pitchDeg = 0.0f;
  float rollDeg = 0.0f;
  computePitchRoll(accel.acceleration.x, accel.acceleration.y, accel.acceleration.z, pitchDeg, rollDeg);

  float pitchDelta = fabs(pitchDeg - basePitchDeg);
  float rollDelta = fabs(rollDeg - baseRollDeg);

  return (pitchDelta > TILT_LIMIT_DEG) || (rollDelta > TILT_LIMIT_DEG);
}

OpponentState readOpponentSensors() {
  OpponentState state;
  state.frontDistanceCm = readFrontDistanceCm();
  state.leftDistanceMm = readVL53Distance(leftVL53, leftVL53Ready);
  state.rightDistanceMm = readVL53Distance(rightVL53, rightVL53Ready);

  state.centerSeen = state.frontDistanceCm > 0 && state.frontDistanceCm < FRONT_ATTACK_DISTANCE_CM;
  state.leftSeen = state.leftDistanceMm < SIDE_DETECT_DISTANCE_MM;
  state.rightSeen = state.rightDistanceMm < SIDE_DETECT_DISTANCE_MM;

  return state;
}

void escapeFromEdge(const EdgeState &edge) {
  if (edge.frontLeft || edge.frontRight) {
    drive(-ESCAPE_SPEED, -ESCAPE_SPEED);
    delay(ESCAPE_REVERSE_MS);

    if (edge.frontLeft && !edge.frontRight) {
      drive(-TURN_SPEED, TURN_SPEED);
    } else if (edge.frontRight && !edge.frontLeft) {
      drive(TURN_SPEED, -TURN_SPEED);
    } else {
      drive(-TURN_SPEED, TURN_SPEED);
    }

    delay(ESCAPE_TURN_MS);
    return;
  }

  if (edge.rearLeft || edge.rearRight) {
    drive(ESCAPE_SPEED, ESCAPE_SPEED);
    delay(ESCAPE_REVERSE_MS);

    if (edge.rearLeft && !edge.rearRight) {
      drive(TURN_SPEED, -TURN_SPEED);
    } else if (edge.rearRight && !edge.rearLeft) {
      drive(-TURN_SPEED, TURN_SPEED);
    } else {
      drive(TURN_SPEED, -TURN_SPEED);
    }

    delay(ESCAPE_TURN_MS);
  }
}

void recoverFromTilt() {
  drive(-RECOVERY_SPEED, -RECOVERY_SPEED);
  delay(RECOVERY_REVERSE_MS);
  drive(-TURN_SPEED, TURN_SPEED);
  delay(RECOVERY_TURN_MS);
}

void searchForOpponent() {
  unsigned long now = millis();

  if (now - lastSearchSwitchMs >= SEARCH_SWITCH_MS) {
    lastSearchSwitchMs = now;
    searchSpinLeft = !searchSpinLeft;
  }

  if ((now - runStartMs) < OPENING_BURST_MS) {
    drive(ATTACK_SPEED, ATTACK_SPEED);
    return;
  }

  if ((now % 950UL) < SEARCH_BURST_MS) {
    drive(ATTACK_SPEED, ATTACK_SPEED);
    return;
  }

  if (searchSpinLeft) {
    drive(-SEARCH_SPEED, SEARCH_SPEED);
  } else {
    drive(SEARCH_SPEED, -SEARCH_SPEED);
  }
}

void attackOpponent(const OpponentState &opponent) {
  if (opponent.centerSeen) {
    drive(ATTACK_SPEED, ATTACK_SPEED);
    return;
  }

  if (opponent.leftSeen && opponent.rightSeen) {
    drive(ATTACK_SPEED, ATTACK_SPEED);
    return;
  }

  if (opponent.leftSeen) {
    drive(-70, TURN_SPEED);
    return;
  }

  if (opponent.rightSeen) {
    drive(TURN_SPEED, -70);
    return;
  }

  searchForOpponent();
}

void printStatus(const EdgeState &edge, const OpponentState &opponent, bool tiltAlarm) {
  if (millis() - lastPrintMs < PRINT_INTERVAL_MS) {
    return;
  }

  lastPrintMs = millis();

  Serial.print("ULTRA | EDGE FL:");
  Serial.print(edge.frontLeft);
  Serial.print(" FR:");
  Serial.print(edge.frontRight);
  Serial.print(" RL:");
  Serial.print(edge.rearLeft);
  Serial.print(" RR:");
  Serial.print(edge.rearRight);
  Serial.print(" | FRONT:");
  Serial.print(opponent.frontDistanceCm);
  Serial.print("cm");
  Serial.print(" | LEFT:");
  Serial.print(opponent.leftDistanceMm);
  Serial.print("mm");
  Serial.print(" | RIGHT:");
  Serial.print(opponent.rightDistanceMm);
  Serial.print("mm");
  Serial.print(" | TILT:");
  Serial.println(tiltAlarm ? "ALERT" : "OK");
}

void setupMotorPins() {
  pinMode(PIN_MOTOR_STBY, OUTPUT);
  pinMode(PIN_LEFT_IN1, OUTPUT);
  pinMode(PIN_LEFT_IN2, OUTPUT);
  pinMode(PIN_LEFT_PWM, OUTPUT);
  pinMode(PIN_RIGHT_IN1, OUTPUT);
  pinMode(PIN_RIGHT_IN2, OUTPUT);
  pinMode(PIN_RIGHT_PWM, OUTPUT);
  standbyMotors();
}

void setupEdgePins() {
  pinMode(PIN_EDGE_FRONT_LEFT, INPUT);
  pinMode(PIN_EDGE_FRONT_RIGHT, INPUT);
  pinMode(PIN_EDGE_REAR_LEFT, INPUT);
  pinMode(PIN_EDGE_REAR_RIGHT, INPUT);
}

void setupHCSR04Pins() {
  pinMode(PIN_HCSR04_TRIG, OUTPUT);
  pinMode(PIN_HCSR04_ECHO, INPUT);
  digitalWrite(PIN_HCSR04_TRIG, LOW);
}

void setup() {
  Serial.begin(115200);
  delay(500);

  setupMotorPins();
  setupEdgePins();
  setupHCSR04Pins();

  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(400000);

  initVL53Sensors();

  mpuReady = mpu.begin(MPU6050_ADDRESS, &Wire);
  if (mpuReady) {
    mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
    mpu.setGyroRange(MPU6050_RANGE_500_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
    calibrateMPUBaseline();
  }

  Serial.println();
  Serial.println("ULTRA AGGRESSIVE MATCH VERSION");
  Serial.println("Place robot flat and keep it still.");
  Serial.println("Starting in 5 seconds...");
  delay(START_DELAY_MS);

  runStartMs = millis();
}

void loop() {
  EdgeState edge = readEdgeSensors();

  if (anyEdgeDetected(edge)) {
    escapeFromEdge(edge);
    return;
  }

  bool tiltAlarm = unsafeTiltDetected();
  if (tiltAlarm) {
    recoverFromTilt();
    return;
  }

  OpponentState opponent = readOpponentSensors();
  printStatus(edge, opponent, tiltAlarm);
  attackOpponent(opponent);
}
