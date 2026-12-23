#include <Arduino.h>
#include <Wire.h>
#include <VL53L0X.h>
#include <esp_arduino_version.h>

// ----------------------------
// Pin mapping
// Rewire here if you move sensors or motors to different GPIO pins.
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
#define PIN_LINE_FRONT_RIGHT 11
#define PIN_LINE_REAR_LEFT 12
#define PIN_LINE_REAR_RIGHT 13

// ----------------------------
// Behavior tuning
// ----------------------------
constexpr uint8_t LINE_ACTIVE_LEVEL = LOW;
constexpr bool LEFT_MOTOR_REVERSED = false;
constexpr bool RIGHT_MOTOR_REVERSED = true;

constexpr uint8_t SEARCH_PWM = 135;
constexpr uint8_t SEARCH_TURN_PWM = 150;
constexpr uint8_t ATTACK_PWM = 255;
constexpr uint8_t ATTACK_STEER_DROP = 90;
constexpr uint8_t ESCAPE_PWM = 200;
constexpr uint8_t RECOVER_PWM = 180;

constexpr uint16_t START_DELAY_MS = 5000;
constexpr uint16_t LINE_BACK_MS = 180;
constexpr uint16_t LINE_FORWARD_MS = 140;
constexpr uint16_t LINE_TURN_MS = 220;
constexpr uint16_t SPIN_RECOVER_MS = 120;
constexpr uint16_t UNSTICK_BACK_MS = 120;
constexpr uint16_t UNSTICK_TURN_MS = 150;

constexpr uint16_t TOF_ATTACK_MM = 550;
constexpr uint16_t TOF_HINT_MM = 1100;
constexpr uint16_t US_ATTACK_CM = 70;
constexpr uint16_t US_HINT_CM = 120;

constexpr float SPIN_ALERT_DPS = 260.0f;
constexpr float STALL_MIN_RPM = 8.0f;
constexpr uint16_t STALL_DETECT_MS = 280;

constexpr uint32_t PWM_FREQ = 20000;
constexpr uint8_t PWM_RESOLUTION_BITS = 8;
constexpr uint8_t PWM_CHANNEL_LEFT = 0;
constexpr uint8_t PWM_CHANNEL_RIGHT = 1;

constexpr uint8_t VL53_LEFT_ADDRESS = 0x30;
constexpr uint8_t VL53_RIGHT_ADDRESS = 0x31;
constexpr uint8_t MPU6050_ADDRESS = 0x68;
constexpr uint8_t AS5600_ADDRESS = 0x36;

VL53L0X tofLeft;
VL53L0X tofRight;

bool tofLeftReady = false;
bool tofRightReady = false;
bool mpuReady = false;
bool as5600Ready = false;

float gyroZBiasRaw = 0.0f;
float wheelRpm = 0.0f;
bool searchClockwise = true;

int lastLeftCommand = 0;
int lastRightCommand = 0;
unsigned long lastSearchFlipAt = 0;
unsigned long stallSince = 0;
unsigned long lastWheelUpdateAt = 0;
uint16_t lastWheelAngle = 0;
bool wheelAngleValid = false;

struct BoundaryState {
  bool frontLeft;
  bool frontRight;
  bool rearLeft;
  bool rearRight;
};

struct TargetState {
  uint16_t leftMm;
  uint16_t rightMm;
  uint16_t centerCm;
  bool attackSeen;
  bool hintSeen;
  int steer;
};

void stopRobot();
void drive(int leftPwm, int rightPwm);
void searchForOpponent(const TargetState &target);
void attackOpponent(const TargetState &target);
void avoidBoundary(const BoundaryState &boundary);
void recoverFromSpin(float gyroZDps);
void unstickRobot();
BoundaryState readBoundary();
TargetState readTargets();
bool anyBoundary(const BoundaryState &boundary);
bool validatePinMap();
void setupMotorDriver();
bool setupVl53Pair();
bool initMPU6050();
void calibrateGyro();
float readGyroZDps();
bool readAS5600Angle(uint16_t &angleRaw);
void updateWheelSpeedEstimate();
uint16_t readUltrasonicCm();
bool writeRegister8(uint8_t address, uint8_t reg, uint8_t value);
bool readRegisters(uint8_t address, uint8_t reg, uint8_t *buffer, size_t len);

void setup() {
  Serial.begin(115200);
  delay(300);

  if (!validatePinMap()) {
    Serial.println("Pin mapping is incomplete. Fill all -1 values before upload.");
    while (true) {
      delay(1000);
    }
  }

  pinMode(PIN_LINE_FRONT_LEFT, INPUT);
  pinMode(PIN_LINE_FRONT_RIGHT, INPUT);
  pinMode(PIN_LINE_REAR_LEFT, INPUT);
  pinMode(PIN_LINE_REAR_RIGHT, INPUT);
  pinMode(PIN_HCSR04_TRIG, OUTPUT);
  pinMode(PIN_HCSR04_ECHO, INPUT);
  digitalWrite(PIN_HCSR04_TRIG, LOW);

  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(400000);

  setupMotorDriver();
  stopRobot();

  tofLeftReady = setupVl53Pair();
  tofRightReady = tofLeftReady;

  mpuReady = initMPU6050();
  if (mpuReady) {
    calibrateGyro();
  }

  uint16_t startupAngle = 0;
  as5600Ready = readAS5600Angle(startupAngle);
  if (as5600Ready) {
    lastWheelAngle = startupAngle;
    wheelAngleValid = true;
    lastWheelUpdateAt = millis();
  }

  Serial.println("Sumo robot armed.");
  Serial.println("Keep robot still during countdown.");
  delay(START_DELAY_MS);
}

void loop() {
  updateWheelSpeedEstimate();

  BoundaryState boundary = readBoundary();
  if (anyBoundary(boundary)) {
    avoidBoundary(boundary);
    return;
  }

  float gyroZDps = readGyroZDps();
  if (fabsf(gyroZDps) > SPIN_ALERT_DPS && lastLeftCommand > 150 && lastRightCommand > 150) {
    recoverFromSpin(gyroZDps);
    return;
  }

  TargetState target = readTargets();

  if (target.attackSeen) {
    attackOpponent(target);
  } else {
    searchForOpponent(target);
  }

  if (as5600Ready && max(abs(lastLeftCommand), abs(lastRightCommand)) > 170) {
    if (wheelRpm < STALL_MIN_RPM) {
      if (stallSince == 0) {
        stallSince = millis();
      } else if (millis() - stallSince > STALL_DETECT_MS) {
        unstickRobot();
        stallSince = 0;
      }
    } else {
      stallSince = 0;
    }
  } else {
    stallSince = 0;
  }
}

bool validatePinMap() {
  const int requiredPins[] = {
    PIN_TB6612_STBY,
    PIN_TB6612_PWMA,
    PIN_TB6612_AIN1,
    PIN_TB6612_AIN2,
    PIN_TB6612_PWMB,
    PIN_TB6612_BIN1,
    PIN_TB6612_BIN2,
    PIN_VL53_LEFT_XSHUT,
    PIN_VL53_RIGHT_XSHUT,
    PIN_HCSR04_TRIG,
    PIN_HCSR04_ECHO,
    PIN_LINE_FRONT_LEFT,
    PIN_LINE_FRONT_RIGHT,
    PIN_LINE_REAR_LEFT,
    PIN_LINE_REAR_RIGHT
  };

  for (size_t i = 0; i < sizeof(requiredPins) / sizeof(requiredPins[0]); ++i) {
    if (requiredPins[i] < 0) {
      return false;
    }
  }

  return true;
}

void setupMotorDriver() {
  pinMode(PIN_TB6612_STBY, OUTPUT);
  pinMode(PIN_TB6612_AIN1, OUTPUT);
  pinMode(PIN_TB6612_AIN2, OUTPUT);
  pinMode(PIN_TB6612_BIN1, OUTPUT);
  pinMode(PIN_TB6612_BIN2, OUTPUT);

#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttachChannel(PIN_TB6612_PWMA, PWM_FREQ, PWM_RESOLUTION_BITS, PWM_CHANNEL_LEFT);
  ledcAttachChannel(PIN_TB6612_PWMB, PWM_FREQ, PWM_RESOLUTION_BITS, PWM_CHANNEL_RIGHT);
#else
  ledcSetup(PWM_CHANNEL_LEFT, PWM_FREQ, PWM_RESOLUTION_BITS);
  ledcSetup(PWM_CHANNEL_RIGHT, PWM_FREQ, PWM_RESOLUTION_BITS);
  ledcAttachPin(PIN_TB6612_PWMA, PWM_CHANNEL_LEFT);
  ledcAttachPin(PIN_TB6612_PWMB, PWM_CHANNEL_RIGHT);
#endif

  digitalWrite(PIN_TB6612_STBY, HIGH);
}

void setMotorSide(bool leftSide, int pwm) {
  const int in1 = leftSide ? PIN_TB6612_AIN1 : PIN_TB6612_BIN1;
  const int in2 = leftSide ? PIN_TB6612_AIN2 : PIN_TB6612_BIN2;
  const uint8_t channel = leftSide ? PWM_CHANNEL_LEFT : PWM_CHANNEL_RIGHT;
  const bool reversed = leftSide ? LEFT_MOTOR_REVERSED : RIGHT_MOTOR_REVERSED;

  pwm = constrain(pwm, -255, 255);
  bool forward = pwm >= 0;
  int duty = abs(pwm);

  if (reversed) {
    forward = !forward;
  }

  if (duty == 0) {
    digitalWrite(in1, LOW);
    digitalWrite(in2, LOW);
  } else if (forward) {
    digitalWrite(in1, HIGH);
    digitalWrite(in2, LOW);
  } else {
    digitalWrite(in1, LOW);
    digitalWrite(in2, HIGH);
  }

#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWriteChannel(channel, duty);
#else
  ledcWrite(channel, duty);
#endif
}

void drive(int leftPwm, int rightPwm) {
  lastLeftCommand = leftPwm;
  lastRightCommand = rightPwm;
  setMotorSide(true, leftPwm);
  setMotorSide(false, rightPwm);
}

void stopRobot() {
  drive(0, 0);
}

BoundaryState readBoundary() {
  BoundaryState boundary;
  boundary.frontLeft = digitalRead(PIN_LINE_FRONT_LEFT) == LINE_ACTIVE_LEVEL;
  boundary.frontRight = digitalRead(PIN_LINE_FRONT_RIGHT) == LINE_ACTIVE_LEVEL;
  boundary.rearLeft = digitalRead(PIN_LINE_REAR_LEFT) == LINE_ACTIVE_LEVEL;
  boundary.rearRight = digitalRead(PIN_LINE_REAR_RIGHT) == LINE_ACTIVE_LEVEL;
  return boundary;
}

bool anyBoundary(const BoundaryState &boundary) {
  return boundary.frontLeft || boundary.frontRight || boundary.rearLeft || boundary.rearRight;
}

void avoidBoundary(const BoundaryState &boundary) {
  if (boundary.frontLeft || boundary.frontRight) {
    drive(-ESCAPE_PWM, -ESCAPE_PWM);
    delay(LINE_BACK_MS);

    if (boundary.frontLeft && !boundary.frontRight) {
      drive(RECOVER_PWM, -RECOVER_PWM);
    } else if (boundary.frontRight && !boundary.frontLeft) {
      drive(-RECOVER_PWM, RECOVER_PWM);
    } else {
      drive(RECOVER_PWM, -RECOVER_PWM);
    }

    delay(LINE_TURN_MS);
  } else {
    drive(ESCAPE_PWM, ESCAPE_PWM);
    delay(LINE_FORWARD_MS);

    if (boundary.rearLeft && !boundary.rearRight) {
      drive(RECOVER_PWM, -RECOVER_PWM);
    } else if (boundary.rearRight && !boundary.rearLeft) {
      drive(-RECOVER_PWM, RECOVER_PWM);
    } else {
      drive(-RECOVER_PWM, RECOVER_PWM);
    }

    delay(LINE_TURN_MS);
  }

  stopRobot();
  searchClockwise = !searchClockwise;
}

bool setupVl53Pair() {
  pinMode(PIN_VL53_LEFT_XSHUT, OUTPUT);
  pinMode(PIN_VL53_RIGHT_XSHUT, OUTPUT);

  digitalWrite(PIN_VL53_LEFT_XSHUT, LOW);
  digitalWrite(PIN_VL53_RIGHT_XSHUT, LOW);
  delay(20);

  digitalWrite(PIN_VL53_LEFT_XSHUT, HIGH);
  delay(20);
  if (!tofLeft.init()) {
    Serial.println("Left VL53L0X init failed.");
    return false;
  }
  tofLeft.setAddress(VL53_LEFT_ADDRESS);
  tofLeft.setTimeout(40);
  tofLeft.startContinuous(25);

  digitalWrite(PIN_VL53_RIGHT_XSHUT, HIGH);
  delay(20);
  if (!tofRight.init()) {
    Serial.println("Right VL53L0X init failed.");
    return false;
  }
  tofRight.setAddress(VL53_RIGHT_ADDRESS);
  tofRight.setTimeout(40);
  tofRight.startContinuous(25);

  return true;
}

TargetState readTargets() {
  TargetState target = {};

  target.leftMm = tofLeftReady ? tofLeft.readRangeContinuousMillimeters() : 0;
  target.rightMm = tofRightReady ? tofRight.readRangeContinuousMillimeters() : 0;
  target.centerCm = readUltrasonicCm();

  const bool leftAttack = target.leftMm > 0 && target.leftMm < TOF_ATTACK_MM;
  const bool rightAttack = target.rightMm > 0 && target.rightMm < TOF_ATTACK_MM;
  const bool leftHint = target.leftMm > 0 && target.leftMm < TOF_HINT_MM;
  const bool rightHint = target.rightMm > 0 && target.rightMm < TOF_HINT_MM;
  const bool centerAttack = target.centerCm > 0 && target.centerCm < US_ATTACK_CM;
  const bool centerHint = target.centerCm > 0 && target.centerCm < US_HINT_CM;

  target.attackSeen = leftAttack || rightAttack || centerAttack;
  target.hintSeen = leftHint || rightHint || centerHint;
  target.steer = 0;

  if (leftAttack && rightAttack) {
    int diff = static_cast<int>(target.leftMm) - static_cast<int>(target.rightMm);
    if (abs(diff) > 80) {
      target.steer = diff < 0 ? -1 : 1;
    }
  } else if (leftAttack) {
    target.steer = -1;
  } else if (rightAttack) {
    target.steer = 1;
  } else if (leftHint && !rightHint) {
    target.steer = -1;
  } else if (rightHint && !leftHint) {
    target.steer = 1;
  }

  return target;
}

void attackOpponent(const TargetState &target) {
  int left = ATTACK_PWM;
  int right = ATTACK_PWM;

  if (target.steer < 0) {
    left = ATTACK_PWM - ATTACK_STEER_DROP;
  } else if (target.steer > 0) {
    right = ATTACK_PWM - ATTACK_STEER_DROP;
  }

  drive(left, right);
}

void searchForOpponent(const TargetState &target) {
  if (target.steer < 0) {
    drive(-SEARCH_PWM / 2, SEARCH_TURN_PWM);
    searchClockwise = false;
    return;
  }

  if (target.steer > 0) {
    drive(SEARCH_TURN_PWM, -SEARCH_PWM / 2);
    searchClockwise = true;
    return;
  }

  if (target.hintSeen) {
    drive(SEARCH_PWM, SEARCH_PWM);
    return;
  }

  if (millis() - lastSearchFlipAt > 900) {
    searchClockwise = !searchClockwise;
    lastSearchFlipAt = millis();
  }

  if (searchClockwise) {
    drive(SEARCH_TURN_PWM, -SEARCH_TURN_PWM);
  } else {
    drive(-SEARCH_TURN_PWM, SEARCH_TURN_PWM);
  }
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
  const int samples = 200;
  long sum = 0;
  uint8_t buffer[2];

  for (int i = 0; i < samples; ++i) {
    if (readRegisters(MPU6050_ADDRESS, 0x47, buffer, 2)) {
      int16_t raw = static_cast<int16_t>((buffer[0] << 8) | buffer[1]);
      sum += raw;
    }
    delay(5);
  }

  gyroZBiasRaw = static_cast<float>(sum) / samples;
}

float readGyroZDps() {
  if (!mpuReady) {
    return 0.0f;
  }

  uint8_t buffer[2];
  if (!readRegisters(MPU6050_ADDRESS, 0x47, buffer, 2)) {
    return 0.0f;
  }

  int16_t raw = static_cast<int16_t>((buffer[0] << 8) | buffer[1]);
  float corrected = static_cast<float>(raw) - gyroZBiasRaw;
  return corrected / 65.5f;
}

void recoverFromSpin(float gyroZDps) {
  if (gyroZDps > 0.0f) {
    drive(RECOVER_PWM, -RECOVER_PWM);
  } else {
    drive(-RECOVER_PWM, RECOVER_PWM);
  }

  delay(SPIN_RECOVER_MS);
  stopRobot();
}

bool readAS5600Angle(uint16_t &angleRaw) {
  uint8_t buffer[2];
  if (!readRegisters(AS5600_ADDRESS, 0x0C, buffer, 2)) {
    return false;
  }

  angleRaw = (static_cast<uint16_t>(buffer[0]) << 8 | buffer[1]) & 0x0FFF;
  return true;
}

void updateWheelSpeedEstimate() {
  uint16_t angleRaw = 0;
  if (!readAS5600Angle(angleRaw)) {
    return;
  }

  unsigned long now = millis();
  if (wheelAngleValid && now > lastWheelUpdateAt) {
    int delta = static_cast<int>(angleRaw) - static_cast<int>(lastWheelAngle);
    if (delta > 2048) {
      delta -= 4096;
    } else if (delta < -2048) {
      delta += 4096;
    }

    float turns = static_cast<float>(delta) / 4096.0f;
    float minutes = static_cast<float>(now - lastWheelUpdateAt) / 60000.0f;
    if (minutes > 0.0f) {
      float rpm = fabsf(turns / minutes);
      wheelRpm = wheelRpm * 0.7f + rpm * 0.3f;
    }
  }

  lastWheelAngle = angleRaw;
  lastWheelUpdateAt = now;
  wheelAngleValid = true;
}

void unstickRobot() {
  drive(-ESCAPE_PWM, -ESCAPE_PWM);
  delay(UNSTICK_BACK_MS);

  if (searchClockwise) {
    drive(-RECOVER_PWM, RECOVER_PWM);
  } else {
    drive(RECOVER_PWM, -RECOVER_PWM);
  }

  delay(UNSTICK_TURN_MS);
  stopRobot();
  searchClockwise = !searchClockwise;
}

uint16_t readUltrasonicCm() {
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

  size_t received = Wire.requestFrom(static_cast<int>(address), static_cast<int>(len));
  if (received != len) {
    return false;
  }

  for (size_t i = 0; i < len; ++i) {
    buffer[i] = Wire.read();
  }

  return true;
}
