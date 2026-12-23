#include <Arduino.h>
#include <Wire.h>

/*
  Stable sonar + IR + MPU6050 sumo robot
  with stronger IR filtering for dust/noise

  Uses:
  - TB6612FNG
  - 2 DC motors
  - 5x TCRT5000 IR sensors
  - 1x HC-SR04 sonar
  - 1x MPU6050

  Main change:
  - IR sensors are filtered in two stages:
    1. multiple fast reads per sensor
    2. per-sensor score filtering across loops

  This helps ignore:
  - tiny black dust
  - very short flickers
  - noisy single-sample false triggers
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
const uint8_t PIN_EDGE_FRONT_LEFT = 9;
const uint8_t PIN_EDGE_FRONT_RIGHT = 8;
const uint8_t PIN_EDGE_REAR_LEFT = 18;
const uint8_t PIN_EDGE_REAR_RIGHT = 11;
const uint8_t PIN_EDGE_BACK_MIDDLE = 10;

// --------------------------------------------------
// Sonar pins
// --------------------------------------------------
const uint8_t PIN_HCSR04_TRIG = 12;
const uint8_t PIN_HCSR04_ECHO = 13;

// --------------------------------------------------
// MPU6050 pins / address
// --------------------------------------------------
const uint8_t PIN_I2C_SDA = 1;
const uint8_t PIN_I2C_SCL = 2;
const uint8_t MPU_ADDR_1 = 0x68;
const uint8_t MPU_ADDR_2 = 0x69;

const uint8_t REG_WHO_AM_I = 0x75;
const uint8_t REG_PWR_MGMT_1 = 0x6B;
const uint8_t REG_ACCEL_XOUT_H = 0x3B;

// --------------------------------------------------
// Tuning
// --------------------------------------------------
const uint8_t EDGE_TRIGGER_LEVEL = LOW;   // Change to HIGH if your sensors are reversed

const int OPEN_FORWARD_SPEED = 110;
const int SEARCH_ROTATE_SPEED = 95;
const int ATTACK_SPEED = 220;

const int ESCAPE_REVERSE_FAST = 180;
const int ESCAPE_REVERSE_SLOW = 90;
const int ESCAPE_FORWARD_FAST = 170;
const int ESCAPE_FORWARD_SLOW = 85;

const unsigned long OPEN_FORWARD_TIME_MS = 2000;
const unsigned long OPEN_STOP_TIME_MS = 250;
const unsigned long FRONT_SINGLE_BACKUP_MS = 150;
const unsigned long FRONT_DOUBLE_BACKUP_MS = 240;
const unsigned long FRONT_SINGLE_ARC_MS = 220;
const unsigned long FRONT_DOUBLE_ARC_MS = 300;
const unsigned long REAR_SINGLE_DRIVE_MS = 140;
const unsigned long REAR_CENTER_DRIVE_MS = 180;
const unsigned long REAR_DOUBLE_DRIVE_MS = 220;
const unsigned long REAR_ARC_MS = 210;
const unsigned long ESCAPE_SETTLE_TIME_MS = 50;
const unsigned long EDGE_SEARCH_COOLDOWN_MS = 180;
const unsigned long LOCK_MEMORY_MS = 350;
const unsigned long PRINT_INTERVAL_MS = 200;
const unsigned long SEARCH_SWAP_MS = 1400;

const float OPPONENT_DETECT_CM = 50.0f;
const float SONAR_MAX_VALID_CM = 200.0f;
const uint8_t SONAR_SAMPLE_COUNT = 3;

// IR dust/noise filtering
const uint8_t EDGE_RAW_SAMPLE_COUNT = 7;
const uint8_t EDGE_RAW_HIT_THRESHOLD = 5;
const unsigned int EDGE_RAW_SAMPLE_DELAY_US = 80;
const uint8_t EDGE_SCORE_MAX = 3;
const uint8_t EDGE_SCORE_ON_THRESHOLD = 2;

// MPU helper thresholds using only accel X and Y
const int16_t MPU_TILT_LIMIT_X = 8500;
const int16_t MPU_TILT_LIMIT_Y = 8500;
const int16_t MPU_SHOCK_DELTA_LIMIT = 7000;
const unsigned long MPU_RECOVERY_BACKUP_MS = 160;
const unsigned long MPU_RECOVERY_ARC_MS = 210;
const unsigned long MPU_RECOVERY_COOLDOWN_MS = 250;

// --------------------------------------------------
// State
// --------------------------------------------------
enum RobotMode {
  MODE_OPEN_FORWARD,
  MODE_OPEN_STOP,
  MODE_SEARCH,
  MODE_ATTACK
};

enum SearchDirection {
  SEARCH_LEFT,
  SEARCH_RIGHT
};

struct EdgeState {
  bool frontLeft;
  bool frontRight;
  bool rearLeft;
  bool rearRight;
  bool backMiddle;
};

struct EdgeScores {
  uint8_t frontLeft;
  uint8_t frontRight;
  uint8_t rearLeft;
  uint8_t rearRight;
  uint8_t backMiddle;
};

RobotMode currentMode = MODE_OPEN_FORWARD;
SearchDirection lastSearchDirection = SEARCH_LEFT;
unsigned long modeStartMs = 0;
unsigned long lastPrintMs = 0;
unsigned long lastTargetSeenMs = 0;
unsigned long edgeRecoveryUntilMs = 0;
unsigned long lastMpuRecoveryMs = 0;

uint8_t mpuAddress = 0;
bool mpuReady = false;
int16_t accelXOffset = 0;
int16_t accelYOffset = 0;
int16_t lastAccelX = 0;
int16_t lastAccelY = 0;
bool hasLastAccelSample = false;

EdgeScores edgeScores = {0, 0, 0, 0, 0};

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
// IR helpers
// --------------------------------------------------
bool readRawEdgePin(uint8_t pin) {
  uint8_t hitCount = 0;

  for (uint8_t i = 0; i < EDGE_RAW_SAMPLE_COUNT; i++) {
    if (digitalRead(pin) == EDGE_TRIGGER_LEVEL) {
      hitCount++;
    }
    delayMicroseconds(EDGE_RAW_SAMPLE_DELAY_US);
  }

  return hitCount >= EDGE_RAW_HIT_THRESHOLD;
}

void updateEdgeScore(uint8_t &score, bool rawHit) {
  if (rawHit) {
    if (score < EDGE_SCORE_MAX) {
      score++;
    }
  } else {
    if (score > 0) {
      score--;
    }
  }
}

void resetEdgeScores() {
  edgeScores.frontLeft = 0;
  edgeScores.frontRight = 0;
  edgeScores.rearLeft = 0;
  edgeScores.rearRight = 0;
  edgeScores.backMiddle = 0;
}

EdgeState readFilteredEdgeSensors() {
  bool rawFrontLeft = readRawEdgePin(PIN_EDGE_FRONT_LEFT);
  bool rawFrontRight = readRawEdgePin(PIN_EDGE_FRONT_RIGHT);
  bool rawRearLeft = readRawEdgePin(PIN_EDGE_REAR_LEFT);
  bool rawRearRight = readRawEdgePin(PIN_EDGE_REAR_RIGHT);
  bool rawBackMiddle = readRawEdgePin(PIN_EDGE_BACK_MIDDLE);

  updateEdgeScore(edgeScores.frontLeft, rawFrontLeft);
  updateEdgeScore(edgeScores.frontRight, rawFrontRight);
  updateEdgeScore(edgeScores.rearLeft, rawRearLeft);
  updateEdgeScore(edgeScores.rearRight, rawRearRight);
  updateEdgeScore(edgeScores.backMiddle, rawBackMiddle);

  EdgeState edge;
  edge.frontLeft = edgeScores.frontLeft >= EDGE_SCORE_ON_THRESHOLD;
  edge.frontRight = edgeScores.frontRight >= EDGE_SCORE_ON_THRESHOLD;
  edge.rearLeft = edgeScores.rearLeft >= EDGE_SCORE_ON_THRESHOLD;
  edge.rearRight = edgeScores.rearRight >= EDGE_SCORE_ON_THRESHOLD;
  edge.backMiddle = edgeScores.backMiddle >= EDGE_SCORE_ON_THRESHOLD;
  return edge;
}

bool frontBoundaryDetected(const EdgeState &edge) {
  return edge.frontLeft || edge.frontRight;
}

bool rearBoundaryDetected(const EdgeState &edge) {
  return edge.rearLeft || edge.rearRight || edge.backMiddle;
}

bool anyBoundaryDetected(const EdgeState &edge) {
  return frontBoundaryDetected(edge) || rearBoundaryDetected(edge);
}

// --------------------------------------------------
// Sonar helpers
// --------------------------------------------------
float readOneDistanceCm() {
  digitalWrite(PIN_HCSR04_TRIG, LOW);
  delayMicroseconds(3);

  digitalWrite(PIN_HCSR04_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_HCSR04_TRIG, LOW);

  unsigned long duration = pulseIn(PIN_HCSR04_ECHO, HIGH, 25000UL);
  if (duration == 0) {
    return -1.0f;
  }

  return duration / 58.0f;
}

void sortSmallArray(float *values, uint8_t count) {
  for (uint8_t i = 0; i < count; i++) {
    for (uint8_t j = i + 1; j < count; j++) {
      if (values[j] < values[i]) {
        float temp = values[i];
        values[i] = values[j];
        values[j] = temp;
      }
    }
  }
}

float readFilteredDistanceCm() {
  float samples[SONAR_SAMPLE_COUNT];
  uint8_t validCount = 0;

  for (uint8_t i = 0; i < SONAR_SAMPLE_COUNT; i++) {
    float d = readOneDistanceCm();

    if (d > 0.0f && d <= SONAR_MAX_VALID_CM) {
      samples[validCount++] = d;
    }

    delay(6);
  }

  if (validCount == 0) {
    return -1.0f;
  }

  sortSmallArray(samples, validCount);
  return samples[validCount / 2];
}

bool opponentDetected(float distanceCm) {
  return distanceCm > 0.0f && distanceCm <= OPPONENT_DETECT_CM;
}

// --------------------------------------------------
// Raw MPU6050 helpers
// --------------------------------------------------
bool writeRegister(uint8_t deviceAddress, uint8_t reg, uint8_t value) {
  Wire.beginTransmission(deviceAddress);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool readRegisters(uint8_t deviceAddress, uint8_t startReg, uint8_t *buffer, uint8_t count) {
  Wire.beginTransmission(deviceAddress);
  Wire.write(startReg);

  if (Wire.endTransmission(false) != 0) {
    return false;
  }

  uint8_t received = Wire.requestFrom((int)deviceAddress, (int)count);
  if (received != count) {
    return false;
  }

  for (uint8_t i = 0; i < count; i++) {
    buffer[i] = Wire.read();
  }

  return true;
}

int16_t makeInt16(uint8_t highByte, uint8_t lowByte) {
  return (int16_t)((highByte << 8) | lowByte);
}

bool detectMPU(uint8_t address) {
  uint8_t whoAmI = 0;
  if (!readRegisters(address, REG_WHO_AM_I, &whoAmI, 1)) {
    return false;
  }

  return whoAmI == 0x68;
}

bool initMPU() {
  if (detectMPU(MPU_ADDR_1)) {
    mpuAddress = MPU_ADDR_1;
  } else if (detectMPU(MPU_ADDR_2)) {
    mpuAddress = MPU_ADDR_2;
  }

  if (mpuAddress == 0) {
    return false;
  }

  if (!writeRegister(mpuAddress, REG_PWR_MGMT_1, 0x00)) {
    return false;
  }

  delay(100);
  return true;
}

bool readAccelXY(int16_t &accelX, int16_t &accelY) {
  if (!mpuReady) {
    return false;
  }

  uint8_t rawData[6];
  if (!readRegisters(mpuAddress, REG_ACCEL_XOUT_H, rawData, 6)) {
    return false;
  }

  accelX = makeInt16(rawData[0], rawData[1]);
  accelY = makeInt16(rawData[2], rawData[3]);
  return true;
}

void calibrateMpuXY() {
  if (!mpuReady) {
    return;
  }

  const uint16_t sampleCount = 120;
  long sumX = 0;
  long sumY = 0;
  uint16_t validCount = 0;

  for (uint16_t i = 0; i < sampleCount; i++) {
    int16_t ax = 0;
    int16_t ay = 0;

    if (readAccelXY(ax, ay)) {
      sumX += ax;
      sumY += ay;
      validCount++;
    }

    delay(4);
  }

  if (validCount == 0) {
    return;
  }

  accelXOffset = sumX / validCount;
  accelYOffset = sumY / validCount;
  lastAccelX = 0;
  lastAccelY = 0;
  hasLastAccelSample = false;
}

bool unsafeBodyMotionDetected() {
  if (!mpuReady) {
    return false;
  }

  if (millis() - lastMpuRecoveryMs < MPU_RECOVERY_COOLDOWN_MS) {
    return false;
  }

  int16_t ax = 0;
  int16_t ay = 0;
  if (!readAccelXY(ax, ay)) {
    return false;
  }

  int16_t correctedX = ax - accelXOffset;
  int16_t correctedY = ay - accelYOffset;

  int16_t deltaX = 0;
  int16_t deltaY = 0;

  if (hasLastAccelSample) {
    deltaX = correctedX - lastAccelX;
    deltaY = correctedY - lastAccelY;
  }

  lastAccelX = correctedX;
  lastAccelY = correctedY;
  hasLastAccelSample = true;

  bool strongTilt = abs(correctedX) > MPU_TILT_LIMIT_X || abs(correctedY) > MPU_TILT_LIMIT_Y;
  bool suddenShock = abs(deltaX) > MPU_SHOCK_DELTA_LIMIT || abs(deltaY) > MPU_SHOCK_DELTA_LIMIT;
  return strongTilt || suddenShock;
}

// --------------------------------------------------
// Status helpers
// --------------------------------------------------
const char *modeName(RobotMode mode) {
  if (mode == MODE_OPEN_FORWARD) {
    return "OPEN_FORWARD";
  }

  if (mode == MODE_OPEN_STOP) {
    return "OPEN_STOP";
  }

  if (mode == MODE_SEARCH) {
    return "SEARCH";
  }

  return "ATTACK";
}

const char *searchName(SearchDirection direction) {
  return direction == SEARCH_LEFT ? "LEFT" : "RIGHT";
}

void printStatus(const EdgeState &edge, float distanceCm, bool bodyAlarm) {
  if (millis() - lastPrintMs < PRINT_INTERVAL_MS) {
    return;
  }

  lastPrintMs = millis();

  Serial.print("MODE:");
  Serial.print(modeName(currentMode));
  Serial.print(" | SONAR:");
  Serial.print(distanceCm, 1);
  Serial.print("cm");
  Serial.print(" | SEARCH:");
  Serial.print(searchName(lastSearchDirection));
  Serial.print(" | MPU:");
  Serial.print(mpuReady ? "OK" : "OFF");
  Serial.print(" | BODY:");
  Serial.print(bodyAlarm ? "ALERT" : "OK");
  Serial.print(" | FL:");
  Serial.print(edge.frontLeft);
  Serial.print(" FR:");
  Serial.print(edge.frontRight);
  Serial.print(" RL:");
  Serial.print(edge.rearLeft);
  Serial.print(" RR:");
  Serial.print(edge.rearRight);
  Serial.print(" BM:");
  Serial.print(edge.backMiddle);
  Serial.print(" | SCORE FL:");
  Serial.print(edgeScores.frontLeft);
  Serial.print(" FR:");
  Serial.print(edgeScores.frontRight);
  Serial.print(" RL:");
  Serial.print(edgeScores.rearLeft);
  Serial.print(" RR:");
  Serial.print(edgeScores.rearRight);
  Serial.print(" BM:");
  Serial.println(edgeScores.backMiddle);
}

// --------------------------------------------------
// Mode helpers
// --------------------------------------------------
void setMode(RobotMode newMode) {
  if (currentMode == newMode) {
    return;
  }

  currentMode = newMode;
  modeStartMs = millis();
}

// --------------------------------------------------
// Stable edge escape
// --------------------------------------------------
void reverseStraight(unsigned long timeMs) {
  drive(-ESCAPE_REVERSE_FAST, -ESCAPE_REVERSE_FAST);
  delay(timeMs);
}

void forwardStraight(unsigned long timeMs) {
  drive(ESCAPE_FORWARD_FAST, ESCAPE_FORWARD_FAST);
  delay(timeMs);
}

void reverseArcRight(unsigned long timeMs) {
  drive(-ESCAPE_REVERSE_FAST, -ESCAPE_REVERSE_SLOW);
  delay(timeMs);
}

void reverseArcLeft(unsigned long timeMs) {
  drive(-ESCAPE_REVERSE_SLOW, -ESCAPE_REVERSE_FAST);
  delay(timeMs);
}

void forwardArcRight(unsigned long timeMs) {
  drive(ESCAPE_FORWARD_FAST, ESCAPE_FORWARD_SLOW);
  delay(timeMs);
}

void forwardArcLeft(unsigned long timeMs) {
  drive(ESCAPE_FORWARD_SLOW, ESCAPE_FORWARD_FAST);
  delay(timeMs);
}

void stableEscapeFromBoundary(const EdgeState &edge) {
  setMode(MODE_SEARCH);
  edgeRecoveryUntilMs = millis() + EDGE_SEARCH_COOLDOWN_MS;

  stopMotors();
  delay(ESCAPE_SETTLE_TIME_MS);

  if (edge.frontLeft && !edge.frontRight) {
    reverseStraight(FRONT_SINGLE_BACKUP_MS);
    reverseArcRight(FRONT_SINGLE_ARC_MS);
    lastSearchDirection = SEARCH_RIGHT;
  } else if (edge.frontRight && !edge.frontLeft) {
    reverseStraight(FRONT_SINGLE_BACKUP_MS);
    reverseArcLeft(FRONT_SINGLE_ARC_MS);
    lastSearchDirection = SEARCH_LEFT;
  } else if (edge.frontLeft && edge.frontRight) {
    reverseStraight(FRONT_DOUBLE_BACKUP_MS);
    if (lastSearchDirection == SEARCH_LEFT) {
      reverseArcRight(FRONT_DOUBLE_ARC_MS);
      lastSearchDirection = SEARCH_RIGHT;
    } else {
      reverseArcLeft(FRONT_DOUBLE_ARC_MS);
      lastSearchDirection = SEARCH_LEFT;
    }
  } else if (edge.rearLeft && !edge.rearRight && !edge.backMiddle) {
    forwardStraight(REAR_SINGLE_DRIVE_MS);
    forwardArcRight(REAR_ARC_MS);
    lastSearchDirection = SEARCH_RIGHT;
  } else if (edge.rearRight && !edge.rearLeft && !edge.backMiddle) {
    forwardStraight(REAR_SINGLE_DRIVE_MS);
    forwardArcLeft(REAR_ARC_MS);
    lastSearchDirection = SEARCH_LEFT;
  } else if (edge.backMiddle && !edge.rearLeft && !edge.rearRight) {
    forwardStraight(REAR_CENTER_DRIVE_MS);
    if (lastSearchDirection == SEARCH_LEFT) {
      forwardArcRight(REAR_ARC_MS);
      lastSearchDirection = SEARCH_RIGHT;
    } else {
      forwardArcLeft(REAR_ARC_MS);
      lastSearchDirection = SEARCH_LEFT;
    }
  } else if (edge.rearLeft && edge.backMiddle && !edge.rearRight) {
    forwardStraight(REAR_DOUBLE_DRIVE_MS);
    forwardArcRight(REAR_ARC_MS);
    lastSearchDirection = SEARCH_RIGHT;
  } else if (edge.rearRight && edge.backMiddle && !edge.rearLeft) {
    forwardStraight(REAR_DOUBLE_DRIVE_MS);
    forwardArcLeft(REAR_ARC_MS);
    lastSearchDirection = SEARCH_LEFT;
  } else if (edge.rearLeft && edge.rearRight) {
    forwardStraight(REAR_DOUBLE_DRIVE_MS);
    if (lastSearchDirection == SEARCH_LEFT) {
      forwardArcRight(REAR_ARC_MS);
      lastSearchDirection = SEARCH_RIGHT;
    } else {
      forwardArcLeft(REAR_ARC_MS);
      lastSearchDirection = SEARCH_LEFT;
    }
  } else if (edge.rearLeft) {
    forwardStraight(REAR_SINGLE_DRIVE_MS);
    forwardArcRight(REAR_ARC_MS);
    lastSearchDirection = SEARCH_RIGHT;
  } else if (edge.rearRight) {
    forwardStraight(REAR_SINGLE_DRIVE_MS);
    forwardArcLeft(REAR_ARC_MS);
    lastSearchDirection = SEARCH_LEFT;
  }

  stopMotors();
  delay(ESCAPE_SETTLE_TIME_MS);
  resetEdgeScores();
}

void recoverFromBodyMotion() {
  setMode(MODE_SEARCH);
  edgeRecoveryUntilMs = millis() + EDGE_SEARCH_COOLDOWN_MS;
  lastMpuRecoveryMs = millis();

  stopMotors();
  delay(ESCAPE_SETTLE_TIME_MS);

  reverseStraight(MPU_RECOVERY_BACKUP_MS);

  if (lastSearchDirection == SEARCH_LEFT) {
    reverseArcRight(MPU_RECOVERY_ARC_MS);
    lastSearchDirection = SEARCH_RIGHT;
  } else {
    reverseArcLeft(MPU_RECOVERY_ARC_MS);
    lastSearchDirection = SEARCH_LEFT;
  }

  stopMotors();
  delay(ESCAPE_SETTLE_TIME_MS);
  resetEdgeScores();
}

// --------------------------------------------------
// Main behavior
// --------------------------------------------------
void runOpenForward() {
  drive(OPEN_FORWARD_SPEED, OPEN_FORWARD_SPEED);

  if (millis() - modeStartMs >= OPEN_FORWARD_TIME_MS) {
    stopMotors();
    setMode(MODE_OPEN_STOP);
  }
}

void runOpenStop() {
  stopMotors();

  if (millis() - modeStartMs >= OPEN_STOP_TIME_MS) {
    setMode(MODE_SEARCH);
  }
}

void updateSearchDirectionByTime() {
  unsigned long block = (millis() / SEARCH_SWAP_MS) % 2UL;
  lastSearchDirection = block == 0 ? SEARCH_LEFT : SEARCH_RIGHT;
}

void runSearch(float distanceCm) {
  if (millis() >= edgeRecoveryUntilMs) {
    updateSearchDirectionByTime();
  }

  if (lastSearchDirection == SEARCH_LEFT) {
    drive(-SEARCH_ROTATE_SPEED, SEARCH_ROTATE_SPEED);
  } else {
    drive(SEARCH_ROTATE_SPEED, -SEARCH_ROTATE_SPEED);
  }

  if (millis() < edgeRecoveryUntilMs) {
    return;
  }

  if (opponentDetected(distanceCm)) {
    lastTargetSeenMs = millis();
    stopMotors();
    setMode(MODE_ATTACK);
  }
}

void runAttack(float distanceCm) {
  if (opponentDetected(distanceCm)) {
    lastTargetSeenMs = millis();
  }

  if (millis() - lastTargetSeenMs > LOCK_MEMORY_MS) {
    setMode(MODE_SEARCH);
    return;
  }

  drive(ATTACK_SPEED, ATTACK_SPEED);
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

  pinMode(PIN_HCSR04_TRIG, OUTPUT);
  pinMode(PIN_HCSR04_ECHO, INPUT);
  digitalWrite(PIN_HCSR04_TRIG, LOW);

  stopMotors();
  digitalWrite(PIN_MOTOR_STBY, HIGH);

  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(100000);

  mpuReady = initMPU();
  if (mpuReady) {
    calibrateMpuXY();
  }

  currentMode = MODE_OPEN_FORWARD;
  lastSearchDirection = SEARCH_LEFT;
  modeStartMs = millis();
  lastTargetSeenMs = 0;

  Serial.println("Stable sonar + IR + MPU dust-filter sumo ready");
  Serial.println("IR sensors use multi-read + score filtering");
  Serial.print("MPU6050: ");
  Serial.println(mpuReady ? "OK" : "NOT FOUND");
}

// --------------------------------------------------
// Main loop
// --------------------------------------------------
void loop() {
  EdgeState edge = readFilteredEdgeSensors();

  if (anyBoundaryDetected(edge)) {
    stableEscapeFromBoundary(edge);
    return;
  }

  bool bodyAlarm = unsafeBodyMotionDetected();
  if (bodyAlarm) {
    recoverFromBodyMotion();
    return;
  }

  float distanceCm = readFilteredDistanceCm();
  printStatus(edge, distanceCm, bodyAlarm);

  if (currentMode == MODE_OPEN_FORWARD) {
    runOpenForward();
    return;
  }

  if (currentMode == MODE_OPEN_STOP) {
    runOpenStop();
    return;
  }

  if (currentMode == MODE_SEARCH) {
    runSearch(distanceCm);
    return;
  }

  runAttack(distanceCm);
}
```

If it still reacts to tiny dust, make it stricter by changing:

```cpp
const uint8_t EDGE_SCORE_ON_THRESHOLD = 2;
```

to:

```cpp
const uint8_t EDGE_SCORE_ON_THRESHOLD = 3;
```

And if you want, I can make a second version that uses the `analog output` of TCRT5000 for even better dust rejection.```
