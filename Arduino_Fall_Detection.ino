
#include "Arduino_BMI270_BMM150.h"
#include <ArduinoBLE.h>

#define DEBUG_SERIAL 0

#if DEBUG_SERIAL
  #define LOG(x) Serial.println(x)
#else
  #define LOG(x)
#endif

// ---------- BLUETOOTH ----------
BLEService sensorService(
  "19B10000-E8F2-537E-4F6C-D104768A1214"
);

BLECharacteristic dataChar(
  "19B10001-E8F2-537E-4F6C-D104768A1214",
  BLERead | BLENotify, 16
);

BLEByteCharacteristic fallChar(
  "19B10002-E8F2-537E-4F6C-D104768A1214",
  BLERead | BLENotify
);

struct __attribute__((packed)) Sample {
  uint32_t t_ms;
  float ax, ay, az;
};

// ---------- VIBRATION MOTOR ----------
const int motorPin = 9;
const int MOTOR_POWER = 200;

const unsigned long MOTOR_ON_MS = 800;
const unsigned long MOTOR_OFF_MS = 300;
const int MOTOR_PULSES = 4;

bool motorActive = false;
bool motorOn = false;

int pulsesCompleted = 0;
unsigned long motorChangeTime = 0;

void startMotorAlert() {
  motorActive = true;
  motorOn = true;
  pulsesCompleted = 0;
  motorChangeTime = millis();

  analogWrite(motorPin, MOTOR_POWER);
}

void updateMotorAlert() {
  if (!motorActive) return;

  unsigned long now = millis();

  if (motorOn &&
      now - motorChangeTime >= MOTOR_ON_MS) {

    analogWrite(motorPin, 0);

    motorOn = false;
    motorChangeTime = now;
    pulsesCompleted++;

    if (pulsesCompleted >= MOTOR_PULSES) {
      motorActive = false;
    }
  }
  else if (!motorOn &&
           now - motorChangeTime >= MOTOR_OFF_MS) {

    analogWrite(motorPin, MOTOR_POWER);

    motorOn = true;
    motorChangeTime = now;
  }
}

// ---------- FALL DETECTION SETTINGS ----------
const float IMPACT_G = 2.5;
const float FREEFALL_G = 0.5;

const unsigned long FREEFALL_WINDOW_MS = 500;
const bool REQUIRE_FREEFALL = false;

const unsigned long SETTLE_MS = 1000;
const unsigned long STILL_MS = 2000;

const float MOTION_BAND_G = 0.35;
const float MAX_MOTION_FRAC = 0.15;

const float ANGLE_TH_DEG = 45.0;

// ---------- FALL STATES ----------
enum FallState {
  IDLE,
  CHECKING,
  FALL_DETECTED
};

FallState currentState = IDLE;

float gRef[3] = {0, 0, 1};
bool haveRef = false;

unsigned long lastFreeFall = 0;
unsigned long impactTime = 0;

float gSum[3];

int nWin = 0;
int nMoving = 0;

bool connected = false;

// ---------- HELPER FUNCTIONS ----------
void blinkForever(int ms) {
  while (1) {
    digitalWrite(
      LED_BUILTIN,
      !digitalRead(LED_BUILTIN)
    );
    delay(ms);
  }
}

void onConnect(BLEDevice central) {
  connected = true;
  digitalWrite(LED_BUILTIN, HIGH);
}

void onDisconnect(BLEDevice central) {
  connected = false;
  BLE.advertise();
}

// ---------- FALL DETECTION ----------
bool updateFallDetection(float ax, float ay, float az) {

  if (currentState == FALL_DETECTED) {
    return false;
  }

  float mag = sqrt(ax * ax + ay * ay + az * az);
  unsigned long now = millis();

  switch (currentState) {

    case IDLE: {

      if (mag < FREEFALL_G) {
        lastFreeFall = now;
      }

      // Track reference gravity direction.
      if (fabs(mag - 1.0) < 0.1) {

        if (!haveRef) {
          gRef[0] = ax;
          gRef[1] = ay;
          gRef[2] = az;
          haveRef = true;
        }
        else {
          gRef[0] = 0.98 * gRef[0] + 0.02 * ax;
          gRef[1] = 0.98 * gRef[1] + 0.02 * ay;
          gRef[2] = 0.98 * gRef[2] + 0.02 * az;
        }
      }

      // Detect an impact.
      if (mag > IMPACT_G && haveRef) {

        bool freeFall =
          (lastFreeFall != 0) &&
          (now - lastFreeFall < FREEFALL_WINDOW_MS);

        if (!REQUIRE_FREEFALL || freeFall) {

          currentState = CHECKING;
          impactTime = now;

          nWin = 0;
          nMoving = 0;

          gSum[0] = 0;
          gSum[1] = 0;
          gSum[2] = 0;

          LOG("Impact -> CHECKING");
        }
      }

      break;
    }

    case CHECKING: {

      unsigned long dt = now - impactTime;

      // Wait for bouncing to settle.
      if (dt < SETTLE_MS) {
        break;
      }

      // Collect stillness data.
      if (dt < SETTLE_MS + STILL_MS) {

        nWin++;

        gSum[0] += ax;
        gSum[1] += ay;
        gSum[2] += az;

        if (fabs(mag - 1.0) > MOTION_BAND_G) {
          nMoving++;
        }

        break;
      }

      // Evaluate the stillness window.
      currentState = IDLE;

      if (nWin == 0) {
        break;
      }

      float gx = gSum[0] / nWin;
      float gy = gSum[1] / nWin;
      float gz = gSum[2] / nWin;

      float dot =
        gx * gRef[0] +
        gy * gRef[1] +
        gz * gRef[2];

      float n1 = sqrt(
        gx * gx + gy * gy + gz * gz
      );

      float n2 = sqrt(
        gRef[0] * gRef[0] +
        gRef[1] * gRef[1] +
        gRef[2] * gRef[2]
      );

      float angle = 0;

      if (n1 > 0.01 && n2 > 0.01) {

        float c = dot / (n1 * n2);

        if (c > 1) c = 1;
        if (c < -1) c = -1;

        angle = acos(c) * 180.0 / PI;
      }

      float movingFrac = (float)nMoving / nWin;

#if DEBUG_SERIAL
      Serial.print("Moving fraction: ");
      Serial.println(movingFrac);

      Serial.print("Angle change: ");
      Serial.println(angle);
#endif

      // Confirm fall based on stillness.
      if (movingFrac <= MAX_MOTION_FRAC) {

        currentState = FALL_DETECTED;

        LOG("FALL CONFIRMED");

        return true;
      }
      else {
        LOG("Rejected -> IDLE");
      }

      break;
    }

    case FALL_DETECTED:
      break;
  }

  return false;
}

// ---------- SETUP ----------
void setup() {

#if DEBUG_SERIAL
  Serial.begin(115200);
  while (!Serial);
#endif

  pinMode(LED_BUILTIN, OUTPUT);

  // Motor starts OFF.
  pinMode(motorPin, OUTPUT);
  analogWrite(motorPin, 0);

  if (!IMU.begin()) {
    blinkForever(100);
  }

  if (!BLE.begin()) {
    blinkForever(100);
  }

  BLE.setLocalName("MySensor");
  BLE.setDeviceName("MySensor");

  BLE.setAdvertisedService(sensorService);

  sensorService.addCharacteristic(dataChar);
  sensorService.addCharacteristic(fallChar);

  BLE.addService(sensorService);

  fallChar.writeValue((uint8_t)0);

  BLE.setEventHandler(BLEConnected, onConnect);
  BLE.setEventHandler(BLEDisconnected, onDisconnect);

  BLE.advertise();

  LOG("Advertising");
}

// ---------- MAIN LOOP ----------
void loop() {

  // Keep Bluetooth active.
  BLE.poll();

  // Update motor vibration pattern.
  updateMotorAlert();

  if (!connected) {
    digitalWrite(
      LED_BUILTIN,
      (millis() / 500) % 2
    );
  }

  // Stop acceleration recording after a fall.
  if (currentState == FALL_DETECTED) {
    return;
  }

  if (!IMU.accelerationAvailable()) {
    return;
  }

  float ax, ay, az;
  IMU.readAcceleration(ax, ay, az);

  // Check for a confirmed fall.
  if (updateFallDetection(ax, ay, az)) {

    // Notify Python that a fall occurred.
    fallChar.writeValue((uint8_t)1);

    // Activate the vibration motor.
    startMotorAlert();

    // Stop sending acceleration samples.
    return;
  }

  // Stream acceleration approximately every 20 ms.
  static unsigned long lastSend = 0;

  if (connected && millis() - lastSend >= 20) {

    lastSend = millis();

    Sample s = {
      (uint32_t)millis(),
      ax,
      ay,
      az
    };

    dataChar.writeValue(
      (uint8_t*)&s,
      sizeof(s)
    );
  }
}
