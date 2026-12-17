#include <IRremote.h>

enum DriveMode {
  MODE_STOP,
  MODE_FWD,
  MODE_BWD,
  MODE_LEFT,
  MODE_RIGHT
};

void applyDriveMode(DriveMode mode);

const int IR_PIN = 11;

// Left side (L293D)
const int LEFT_FWD = 4;
const int LEFT_BWD = 5;

// Right side (L293D)
const int RIGHT_FWD = 6;
const int RIGHT_BWD = 7;

// HC-SR04 ultrasonic sensor
const int TRIG_PIN = 8;
const int ECHO_PIN = 9;

// LEDs
const int LED_GREEN = A0;
const int LED_RED   = A1;

// IR button codes
const unsigned long BTN_FWD   = 4111122176;
const unsigned long BTN_BWD   = 4144545536;
const unsigned long BTN_LEFT  = 4211392256;
const unsigned long BTN_RIGHT = 4177968896;
const unsigned long BTN_STOP  = 4194680576;

const int OBSTACLE_CM = 20;

bool carEnabled = false;
DriveMode currentMode = MODE_STOP;

unsigned long lastBlinkTime = 0;
bool redBlinkState = false;
unsigned long lastSensorReadTime = 0;
long cachedDistance = 999;

void stopMotors() {
  digitalWrite(LEFT_FWD, LOW);
  digitalWrite(LEFT_BWD, LOW);
  digitalWrite(RIGHT_FWD, LOW);
  digitalWrite(RIGHT_BWD, LOW);
}

void moveForward() {
  digitalWrite(LEFT_FWD, HIGH);
  digitalWrite(LEFT_BWD, LOW);
  digitalWrite(RIGHT_FWD, HIGH);
  digitalWrite(RIGHT_BWD, LOW);
}

void moveBackward() {
  digitalWrite(LEFT_FWD, LOW);
  digitalWrite(LEFT_BWD, HIGH);
  digitalWrite(RIGHT_FWD, LOW);
  digitalWrite(RIGHT_BWD, HIGH);
}

void turnLeft() { 
  digitalWrite(LEFT_FWD, HIGH);
  digitalWrite(LEFT_BWD, LOW);
  digitalWrite(RIGHT_FWD, HIGH);
  digitalWrite(RIGHT_BWD, LOW);
}

void turnRight() {
  digitalWrite(LEFT_FWD, LOW);
  digitalWrite(LEFT_BWD, HIGH);
  digitalWrite(RIGHT_FWD, LOW);
  digitalWrite(RIGHT_BWD, HIGH);
}

long readDistanceSingleCm() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  long duration = pulseIn(ECHO_PIN, HIGH, 25000);
  if (duration == 0) {
    return 999;
  }
  return duration / 58;
}

long getStableDistanceCm() {
  if (millis() - lastSensorReadTime < 60) {
    return cachedDistance;
  }
  lastSensorReadTime = millis();

  long d1 = readDistanceSingleCm();
  long d2 = readDistanceSingleCm();
  cachedDistance = (d1 < d2) ? d1 : d2;
  return cachedDistance;
}

void applyDriveMode(DriveMode mode) {
  switch (mode) {
    case MODE_FWD:
      moveForward();
      break;
    case MODE_BWD:
      moveBackward();
      break;
    case MODE_LEFT:
      turnLeft();
      break;
    case MODE_RIGHT:
      turnRight();
      break;
    case MODE_STOP:
    default:
      stopMotors();
      break;
  }
}

void updateLeds(bool obstacleDetected) {
  if (!carEnabled) {
    digitalWrite(LED_GREEN, LOW);
    digitalWrite(LED_RED, HIGH);
    redBlinkState = false;
    return;
  }

  if (obstacleDetected) {
    digitalWrite(LED_GREEN, LOW);
    if (millis() - lastBlinkTime >= 200) {
      lastBlinkTime = millis();
      redBlinkState = !redBlinkState;
      digitalWrite(LED_RED, redBlinkState ? HIGH : LOW);
    }
  } else {
    digitalWrite(LED_GREEN, HIGH);
    digitalWrite(LED_RED, LOW);
    redBlinkState = false;
  }
}

void setup() {
  Serial.begin(9600);
  IrReceiver.begin(IR_PIN, ENABLE_LED_FEEDBACK);

  pinMode(LEFT_FWD, OUTPUT);
  pinMode(LEFT_BWD, OUTPUT);
  pinMode(RIGHT_FWD, OUTPUT);
  pinMode(RIGHT_BWD, OUTPUT);

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  pinMode(LED_GREEN, OUTPUT);
  pinMode(LED_RED, OUTPUT);

  stopMotors();
  carEnabled = false;
  currentMode = MODE_STOP;
  Serial.println("Ready!");
}

void loop() {
  long distance = getStableDistanceCm();
  bool obstacleDetected = (distance <= OBSTACLE_CM);

  if (IrReceiver.decode()) {
    unsigned long code = IrReceiver.decodedIRData.decodedRawData;

    if (code != 0) {
      if (code == BTN_STOP) {
        carEnabled = false;
        currentMode = MODE_STOP;
        stopMotors();
        Serial.println("Car OFF");
      } else if (code == BTN_FWD) {
        carEnabled = true;
        currentMode = MODE_FWD;
        Serial.println("Forward");
      } else if (code == BTN_BWD) {
        carEnabled = true;
        currentMode = MODE_BWD;
        Serial.println("Backward");
      } else if (code == BTN_LEFT) {
        carEnabled = true;
        currentMode = MODE_LEFT;
        Serial.println("Left");
      } else if (code == BTN_RIGHT) {
        carEnabled = true;
        currentMode = MODE_RIGHT;
        Serial.println("Right");
      }
    }

    IrReceiver.resume();
  }

  if (!carEnabled) {
    stopMotors();
    updateLeds(false);
    return;
  }

  if (obstacleDetected && currentMode != MODE_BWD) {
    // Поворачиваем, пока впереди препятствие
    turnRight();
    updateLeds(true);
  } else {
    applyDriveMode(currentMode);
    updateLeds(obstacleDetected);
  }
}
