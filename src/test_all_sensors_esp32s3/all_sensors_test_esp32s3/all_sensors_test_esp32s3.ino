#include <Arduino.h>
#include <Wire.h>
#include <VL53L0X.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>

/*
  All sensors test for your ESP32-S3 sumo robot

  Sensors tested:
  - 5x TCRT5000 edge sensors
  - 1x HC-SR04
  - 2x VL53L0X
  - 1x MPU6050

  Important:
  - HC-SR04 ECHO must be reduced from 5V to 3.3V before GPIO 13.
  - This sketch assumes your edge color is BLACK.
  - If TCRT5000 logic is reversed, change EDGE_TRIGGER_LEVEL.
*/

// --------------------------------------------------
// Pin assignment
// --------------------------------------------------
const uint8_t PIN_EDGE_FRONT_LEFT = 8;
const uint8_t PIN_EDGE_FRONT_RIGHT = 9;
const uint8_t PIN_EDGE_REAR_LEFT = 10;
const uint8_t PIN_EDGE_REAR_RIGHT = 11;
const uint8_t PIN_HCSR04_TRIG = 12;
const uint8_t PIN_HCSR04_ECHO = 13;
const uint8_t PIN_VL53_LEFT_XSHUT = 14;
const uint8_t PIN_EDGE_BACK_MIDDLE = 18;
const uint8_t PIN_VL53_RIGHT_XSHUT = 21;

const uint8_t PIN_I2C_SDA = 1;
const uint8_t PIN_I2C_SCL = 2;

// --------------------------------------------------
// I2C addresses
// --------------------------------------------------
const uint8_t VL53_LEFT_ADDRESS = 0x30;
const uint8_t VL53_RIGHT_ADDRESS = 0x31;
const uint8_t MPU6050_ADDRESS = 0x68;

// --------------------------------------------------
// Sensor logic
// Most TCRT5000 modules output LOW on black.
// If your readings are reversed, change LOW to HIGH.
// --------------------------------------------------
const uint8_t EDGE_TRIGGER_LEVEL = LOW;

const unsigned long PRINT_INTERVAL_MS = 250;

VL53L0X leftVL53;
VL53L0X rightVL53;
Adafruit_MPU6050 mpu;

bool leftVL53Ready = false;
bool rightVL53Ready = false;
bool mpuReady = false;

unsigned long lastPrintMs = 0;

struct EdgeState {
  bool frontLeft;
  bool frontRight;
  bool rearLeft;
  bool rearRight;
  bool backMiddle;
};

bool edgeDetected(uint8_t pin) {
  return digitalRead(pin) == EDGE_TRIGGER_LEVEL;
}

EdgeState readEdgeSensors() {
  EdgeState edge;
  edge.frontLeft = edgeDetected(PIN_EDGE_FRONT_LEFT);
  edge.frontRight = edgeDetected(PIN_EDGE_FRONT_RIGHT);
  edge.rearLeft = edgeDetected(PIN_EDGE_REAR_LEFT);
  edge.rearRight = edgeDetected(PIN_EDGE_REAR_RIGHT);
  edge.backMiddle = edgeDetected(PIN_EDGE_BACK_MIDDLE);
  return edge;
}

uint16_t readFrontDistanceCm() {
  digitalWrite(PIN_HCSR04_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_HCSR04_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_HCSR04_TRIG, LOW);

  unsigned long durationUs = pulseIn(PIN_HCSR04_ECHO, HIGH, 25000UL);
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
    leftVL53.setTimeout(40);
    leftVL53.startContinuous(20);
    leftVL53Ready = true;
  }

  digitalWrite(PIN_VL53_RIGHT_XSHUT, HIGH);
  delay(20);
  if (rightVL53.init()) {
    rightVL53.setAddress(VL53_RIGHT_ADDRESS);
    rightVL53.setTimeout(40);
    rightVL53.startContinuous(20);
    rightVL53Ready = true;
  }
}

void printEdgeState(const EdgeState &edge) {
  Serial.print("EDGE FL:");
  Serial.print(edge.frontLeft);
  Serial.print(" FR:");
  Serial.print(edge.frontRight);
  Serial.print(" RL:");
  Serial.print(edge.rearLeft);
  Serial.print(" RR:");
  Serial.print(edge.rearRight);
  Serial.print(" BM:");
  Serial.print(edge.backMiddle);
}

void printHCSR04State(uint16_t frontDistanceCm) {
  Serial.print(" | HC-SR04:");
  Serial.print(frontDistanceCm);
  Serial.print("cm");
}

void printVL53State(uint16_t leftDistanceMm, uint16_t rightDistanceMm) {
  Serial.print(" | VL53L0X L:");
  Serial.print(leftDistanceMm);
  Serial.print("mm");
  Serial.print(" R:");
  Serial.print(rightDistanceMm);
  Serial.print("mm");
}

void printMPUState() {
  if (!mpuReady) {
    Serial.print(" | MPU6050:NOT FOUND");
    return;
  }

  sensors_event_t accel;
  sensors_event_t gyro;
  sensors_event_t temp;
  mpu.getEvent(&accel, &gyro, &temp);

  Serial.print(" | ACC(");
  Serial.print(accel.acceleration.x, 2);
  Serial.print(",");
  Serial.print(accel.acceleration.y, 2);
  Serial.print(",");
  Serial.print(accel.acceleration.z, 2);
  Serial.print(")");

  Serial.print(" | GYRO(");
  Serial.print(gyro.gyro.x, 2);
  Serial.print(",");
  Serial.print(gyro.gyro.y, 2);
  Serial.print(",");
  Serial.print(gyro.gyro.z, 2);
  Serial.print(")");
}

void setupEdgePins() {
  pinMode(PIN_EDGE_FRONT_LEFT, INPUT);
  pinMode(PIN_EDGE_FRONT_RIGHT, INPUT);
  pinMode(PIN_EDGE_REAR_LEFT, INPUT);
  pinMode(PIN_EDGE_REAR_RIGHT, INPUT);
  pinMode(PIN_EDGE_BACK_MIDDLE, INPUT);
}

void setupFrontDistancePins() {
  pinMode(PIN_HCSR04_TRIG, OUTPUT);
  pinMode(PIN_HCSR04_ECHO, INPUT);
  digitalWrite(PIN_HCSR04_TRIG, LOW);
}

void setup() {
  Serial.begin(115200);
  delay(600);

  setupEdgePins();
  setupFrontDistancePins();

  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(400000);

  initVL53Sensors();

  mpuReady = mpu.begin(MPU6050_ADDRESS, &Wire);
  if (mpuReady) {
    mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
    mpu.setGyroRange(MPU6050_RANGE_500_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
  }

  Serial.println();
  Serial.println("ESP32-S3 All Sensors Test");
  Serial.println("Move each edge sensor over the black border.");
  Serial.println("Put your hand in front of HC-SR04.");
  Serial.println("Put objects near left and right VL53L0X sensors.");
  Serial.println("Tilt the MPU6050 board and watch ACC/GYRO values change.");
  Serial.print("Left VL53L0X: ");
  Serial.println(leftVL53Ready ? "OK" : "NOT FOUND");
  Serial.print("Right VL53L0X: ");
  Serial.println(rightVL53Ready ? "OK" : "NOT FOUND");
  Serial.print("MPU6050: ");
  Serial.println(mpuReady ? "OK" : "NOT FOUND");
  Serial.println("-------------------------------------------------------------");
}

void loop() {
  if (millis() - lastPrintMs < PRINT_INTERVAL_MS) {
    return;
  }

  lastPrintMs = millis();

  EdgeState edge = readEdgeSensors();
  uint16_t frontDistanceCm = readFrontDistanceCm();
  uint16_t leftDistanceMm = readVL53Distance(leftVL53, leftVL53Ready);
  uint16_t rightDistanceMm = readVL53Distance(rightVL53, rightVL53Ready);

  printEdgeState(edge);
  printHCSR04State(frontDistanceCm);
  printVL53State(leftDistanceMm, rightDistanceMm);
  printMPUState();
  Serial.println();
}
