#include <Arduino.h>
#include <Wire.h>

/*
  Raw MPU6050 test for ESP32-S3

  This version does NOT need Adafruit libraries.
  It:
  - scans the I2C bus
  - tries MPU6050 addresses 0x68 and 0x69
  - wakes the sensor directly
  - prints raw accelerometer, gyro, and temperature data

  Pins:
  - SDA -> GPIO 1
  - SCL -> GPIO 2
*/

const uint8_t SDA_PIN = 1;
const uint8_t SCL_PIN = 2;

const uint8_t MPU_ADDR_1 = 0x68;
const uint8_t MPU_ADDR_2 = 0x69;

const uint8_t REG_WHO_AM_I = 0x75;
const uint8_t REG_PWR_MGMT_1 = 0x6B;
const uint8_t REG_ACCEL_XOUT_H = 0x3B;

uint8_t mpuAddress = 0;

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

void scanI2CBus() {
  Serial.println("Scanning I2C bus...");

  bool foundAny = false;

  for (uint8_t address = 1; address < 127; address++) {
    Wire.beginTransmission(address);
    if (Wire.endTransmission() == 0) {
      Serial.print("Found I2C device at 0x");
      if (address < 16) {
        Serial.print('0');
      }
      Serial.println(address, HEX);
      foundAny = true;
      delay(5);
    }
  }

  if (!foundAny) {
    Serial.println("No I2C devices found.");
  }
}

bool detectMPU(uint8_t address) {
  uint8_t whoAmI = 0;

  if (!readRegisters(address, REG_WHO_AM_I, &whoAmI, 1)) {
    return false;
  }

  Serial.print("Address 0x");
  if (address < 16) {
    Serial.print('0');
  }
  Serial.print(address, HEX);
  Serial.print(" WHO_AM_I = 0x");
  if (whoAmI < 16) {
    Serial.print('0');
  }
  Serial.println(whoAmI, HEX);

  // Many MPU6050 boards return 0x68 from WHO_AM_I.
  return whoAmI == 0x68;
}

bool setupMPU(uint8_t address) {
  if (!writeRegister(address, REG_PWR_MGMT_1, 0x00)) {
    return false;
  }

  delay(100);
  return true;
}

void setup() {
  Serial.begin(115200);
  delay(2500);

  Serial.println();
  Serial.println("ESP32-S3 MPU6050 raw I2C test");

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);
  delay(100);

  scanI2CBus();

  if (detectMPU(MPU_ADDR_1)) {
    mpuAddress = MPU_ADDR_1;
  } else if (detectMPU(MPU_ADDR_2)) {
    mpuAddress = MPU_ADDR_2;
  }

  if (mpuAddress == 0) {
    Serial.println("MPU6050 not found at 0x68 or 0x69.");
    Serial.println("Check SDA, SCL, VCC, GND, and AD0.");
    return;
  }

  if (!setupMPU(mpuAddress)) {
    Serial.println("MPU6050 found but wake-up failed.");
    return;
  }

  Serial.print("MPU6050 ready at 0x");
  if (mpuAddress < 16) {
    Serial.print('0');
  }
  Serial.println(mpuAddress, HEX);
  Serial.println("Move or tilt the sensor and watch the numbers change.");
}

void loop() {
  if (mpuAddress == 0) {
    delay(1000);
    return;
  }

  uint8_t rawData[14];
  if (!readRegisters(mpuAddress, REG_ACCEL_XOUT_H, rawData, 14)) {
    Serial.println("Read failed.");
    delay(500);
    return;
  }

  int16_t accelX = makeInt16(rawData[0], rawData[1]);
  int16_t accelY = makeInt16(rawData[2], rawData[3]);
  int16_t accelZ = makeInt16(rawData[4], rawData[5]);
  int16_t tempRaw = makeInt16(rawData[6], rawData[7]);
  int16_t gyroX = makeInt16(rawData[8], rawData[9]);
  int16_t gyroY = makeInt16(rawData[10], rawData[11]);
  int16_t gyroZ = makeInt16(rawData[12], rawData[13]);

  float tempC = (tempRaw / 340.0f) + 36.53f;

  Serial.print("ACC ");
  Serial.print(accelX);
  Serial.print(" ");
  Serial.print(accelY);
  Serial.print(" ");
  Serial.print(accelZ);

  Serial.print(" | GYRO ");
  Serial.print(gyroX);
  Serial.print(" ");
  Serial.print(gyroY);
  Serial.print(" ");
  Serial.print(gyroZ);

  Serial.print(" | TEMP ");
  Serial.println(tempC, 2);

  delay(200);
}
