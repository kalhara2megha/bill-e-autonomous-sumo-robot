#include <Arduino.h>

/*
  Sumo robot using only:
  - TB6612FNG motor driver
  - 2 DC motors
  - 5x TCRT5000 IR edge sensors
  - 1x HC-SR04 sonar sensor

  Behavior:
  1. Move forward slowly for 2 seconds
  2. Stop briefly
  3. Rotate slowly to search for opponent
  4. If sonar sees opponent at 50 cm or less, lock target
  5. Push forward to drive opponent out
  6. If boundary is detected, escape immediately

  Arena:
  - white surface = safe
  - black line = danger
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
// Tuning
// --------------------------------------------------
const uint8_t EDGE_TRIGGER_LEVEL = HIGH;   // Change to HIGH if your sensors are reversed

const int FORWARD_SLOW_SPEED = 100;
const int SEARCH_ROTATE_SPEED = 105;
const int ATTACK_SPEED = 200;
const int ESCAPE_REVERSE_SPEED = 190;
const int ESCAPE_TURN_SPEED = 195;

const unsigned long OPEN_FORWARD_TIME_MS = 2000;
const unsigned long OPEN_STOP_TIME_MS = 250;
const unsigned long FRONT_ESCAPE_REVERSE_MS = 260;
const unsigned long FRONT_ESCAPE_TURN_MS = 320;
const unsigned long REAR_ESCAPE_FORWARD_MS = 220;
const unsigned long REAR_ESCAPE_TURN_MS = 300;
const unsigned long LOCK_MEMORY_MS = 350;
const unsigned long PRINT_INTERVAL_MS = 200;

const float OPPONENT_DETECT_CM = 50.0f;
const float SONAR_MAX_VALID_CM = 200.0f;
const uint8_t SONAR_SAMPLE_COUNT = 3;

// --------------------------------------------------
// State
// --------------------------------------------------
enum RobotMode {
  MODE_OPEN_FORWARD,
  MODE_OPEN_STOP,
  MODE_SEARCH,
  MODE_ATTACK
};

struct EdgeState {
  bool frontLeft;
  bool frontRight;
  bool rearLeft;
  bool rearRight;
  bool backMiddle;
};

RobotMode currentMode = MODE_OPEN_FORWARD;
unsigned long modeStartMs = 0;
unsigned long lastPrintMs = 0;
unsigned long lastTargetSeenMs = 0;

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

bool anyEdgeDetected(const EdgeState &edge) {
  return edge.frontLeft || edge.frontRight || edge.rearLeft || edge.rearRight || edge.backMiddle;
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
// Debug helpers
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

void printStatus(const EdgeState &edge, float distanceCm) {
  if (millis() - lastPrintMs < PRINT_INTERVAL_MS) {
    return;
  }

  lastPrintMs = millis();

  Serial.print("MODE:");
  Serial.print(modeName(currentMode));
  Serial.print(" | SONAR:");
  Serial.print(distanceCm, 1);
  Serial.print("cm");
  Serial.print(" | FL:");
  Serial.print(edge.frontLeft);
  Serial.print(" FR:");
  Serial.print(edge.frontRight);
  Serial.print(" RL:");
  Serial.print(edge.rearLeft);
  Serial.print(" RR:");
  Serial.print(edge.rearRight);
  Serial.print(" BM:");
  Serial.println(edge.backMiddle);
}

// --------------------------------------------------
// Mode control
// --------------------------------------------------
void setMode(RobotMode newMode) {
  if (currentMode == newMode) {
    return;
  }

  currentMode = newMode;
  modeStartMs = millis();
}

// --------------------------------------------------
// Boundary reaction
// --------------------------------------------------
void escapeFromBoundary(const EdgeState &edge) {
  setMode(MODE_SEARCH);

  if (edge.frontLeft || edge.frontRight) {
    drive(-ESCAPE_REVERSE_SPEED, -ESCAPE_REVERSE_SPEED);
    delay(FRONT_ESCAPE_REVERSE_MS);

    if (edge.frontLeft && !edge.frontRight) {
      drive(-ESCAPE_TURN_SPEED, ESCAPE_TURN_SPEED);
    } else if (edge.frontRight && !edge.frontLeft) {
      drive(ESCAPE_TURN_SPEED, -ESCAPE_TURN_SPEED);
    } else {
      drive(-ESCAPE_TURN_SPEED, ESCAPE_TURN_SPEED);
    }

    delay(FRONT_ESCAPE_TURN_MS);
    stopMotors();
    return;
  }

  if (edge.rearLeft || edge.rearRight || edge.backMiddle) {
    drive(FORWARD_SLOW_SPEED, FORWARD_SLOW_SPEED);
    delay(REAR_ESCAPE_FORWARD_MS);

    if (edge.rearLeft && !edge.rearRight) {
      drive(ESCAPE_TURN_SPEED, -ESCAPE_TURN_SPEED);
    } else if (edge.rearRight && !edge.rearLeft) {
      drive(-ESCAPE_TURN_SPEED, ESCAPE_TURN_SPEED);
    } else {
      drive(ESCAPE_TURN_SPEED, -ESCAPE_TURN_SPEED);
    }

    delay(REAR_ESCAPE_TURN_MS);
    stopMotors();
  }
}

// --------------------------------------------------
// Main behavior
// --------------------------------------------------
void runOpenForward() {
  drive(FORWARD_SLOW_SPEED, FORWARD_SLOW_SPEED);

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

void runSearch(float distanceCm) {
  drive(-SEARCH_ROTATE_SPEED, SEARCH_ROTATE_SPEED);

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

  currentMode = MODE_OPEN_FORWARD;
  modeStartMs = millis();
  lastTargetSeenMs = 0;

  Serial.println("Sonar + IR sumo robot ready");
  Serial.println("Moves forward for 2 seconds, then searches with sonar");
  Serial.println("Opponent detect range: 50 cm or less");
}

// --------------------------------------------------
// Main loop
// --------------------------------------------------
void loop() {
  EdgeState edge = readEdgeSensors();
  if (anyEdgeDetected(edge)) {
    escapeFromBoundary(edge);
    return;
  }

  float distanceCm = readFilteredDistanceCm();
  printStatus(edge, distanceCm);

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