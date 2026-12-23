#include <Arduino.h>

#define IR_ENABLE_PIN 10

#define IR1_PIN 1
#define IR2_PIN 2
#define IR3_PIN 3
#define IR4_PIN 4
#define IR5_PIN 5
#define IR6_PIN 6
#define IR7_PIN 7
#define IR8_PIN 8

// Many IR line arrays output LOW on black and HIGH on white.
// If your result is reversed, change LOW to HIGH.
const uint8_t BLACK_LEVEL = LOW;

const uint8_t sensorPins[8] = {
  IR1_PIN, IR2_PIN, IR3_PIN, IR4_PIN,
  IR5_PIN, IR6_PIN, IR7_PIN, IR8_PIN
};

void setup() {
  Serial.begin(115200);
  delay(1000);

  pinMode(IR_ENABLE_PIN, OUTPUT);
  digitalWrite(IR_ENABLE_PIN, HIGH);

  for (int i = 0; i < 8; i++) {
    pinMode(sensorPins[i], INPUT);
  }

  Serial.println();
  Serial.println("ESP32-C3 Super Mini IR Array Test");
  Serial.println("Reading sensors as BLACK / WHITE");
  Serial.println("---------------------------------");
}

void loop() {
  for (int i = 0; i < 8; i++) {
    int value = digitalRead(sensorPins[i]);

    Serial.print("D");
    Serial.print(i + 1);
    Serial.print(": ");

    if (value == BLACK_LEVEL) {
      Serial.print("BLACK");
    } else {
      Serial.print("WHITE");
    }

    if (i < 7) {
      Serial.print("   ");
    }
  }

  Serial.println();
  delay(300);
}
