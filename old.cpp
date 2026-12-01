#include <Arduino.h>
#include <Adafruit_ICM20X.h>
#include <Adafruit_ICM20948.h>
#include <Adafruit_Sensor.h>
#include <SPI.h>

// ==========================================
// 1. PIN DEFINITIONS (Conflict-Free Map)
// ==========================================
// ICM-20948 (SPI)
const int ICM_SCK  = 18;
const int ICM_MISO = 19;
const int ICM_MOSI = 23;
const int ICM_CS   = 32;

// TB6612FNG Motor Driver
const int STBY_PIN = 33;
const int PWMA_PIN = 25;
const int AIN1_PIN = 26;
const int AIN2_PIN = 27;
const int PWMB_PIN = 14;
const int BIN1_PIN = 12;
const int BIN2_PIN = 13;

// FS-iA6B Receiver (i-BUS on UART2)
const int IBUS_RX_PIN = 16;
const int IBUS_TX_PIN = 17; // Unused

// Status LED
const int LED_PIN  = 2;

// PWM Config (20 kHz, 8-bit: 0-255)
const int PWM_FREQ = 20000;
const int PWM_RES  = 8;

// ==========================================
// 2. SHARED DATA BETWEEN CORES
// ==========================================
Adafruit_ICM20948 icm;

portMUX_TYPE sharedMux = portMUX_INITIALIZER_UNLOCKED;

// Written by Core 0 (Receiver), Read by Core 1 (Drive & Sensors)
volatile bool  sharedArmed      = false;
volatile float sharedThrottle   = 0.0f; // -1.0 (Reverse) to +1.0 (Forward)
volatile float sharedSteer      = 0.0f; // -1.0 (Left) to +1.0 (Right)
volatile bool  sharedRxConnected = false;

// Written by Core 1 (Sensors), Read by Core 0 (Telemetry)
volatile float sharedRpm        = 0.0f;
volatile float sharedHeadingDeg = 0.0f;

// ==========================================
// 3. MOTOR CONTROL HELPERS (Used by Core 1)
// ==========================================
float currentMotorA = 0.0f;
float currentMotorB = 0.0f;

void setRawMotors(int speedA, int speedB) {
  speedA = constrain(speedA, -255, 255);
  speedB = constrain(speedB, -255, 255);

  // Motor A (Left)
  if (speedA > 0) {
    digitalWrite(AIN1_PIN, HIGH);
    digitalWrite(AIN2_PIN, LOW);
  } else if (speedA < 0) {
    digitalWrite(AIN1_PIN, LOW);
    digitalWrite(AIN2_PIN, HIGH);
  } else {
    digitalWrite(AIN1_PIN, LOW);
    digitalWrite(AIN2_PIN, LOW);
  }
  ledcWrite(PWMA_PIN, abs(speedA));

  // Motor B (Right)
  if (speedB > 0) {
    digitalWrite(BIN1_PIN, HIGH);
    digitalWrite(BIN2_PIN, LOW);
  } else if (speedB < 0) {
    digitalWrite(BIN1_PIN, LOW);
    digitalWrite(BIN2_PIN, HIGH);
  } else {
    digitalWrite(BIN1_PIN, LOW);
    digitalWrite(BIN2_PIN, LOW);
  }
  ledcWrite(PWMB_PIN, abs(speedB));
}

// ==========================================
// 4. CORE 1: IMU Tracking & Smooth RC Car Drive
// ==========================================
void driveAndSensorTask(void *pvParameters) {
  sensors_event_t accel, gyro, mag, temp;

  // Calibrate stationary gyro Z bias (~0.4s on boot)
  float gyroZBias = 0.0f;
  for (int i = 0; i < 200; i++) {
    icm.getEvent(&accel, &gyro, &temp, &mag);
    gyroZBias += gyro.gyro.z;
    vTaskDelay(pdMS_TO_TICKS(2));
  }
  gyroZBias /= 200.0f;

  float headingRad = 0.0f;
  uint32_t lastMicros = micros();

  for (;;) {
    // 1. Read ICM-20948 over SPI & track heading
    icm.getEvent(&accel, &gyro, &temp, &mag);

    uint32_t now = micros();
    float dt = (now - lastMicros) * 1e-6f;
    lastMicros = now;

    float omegaRad = gyro.gyro.z - gyroZBias;
    if (fabs(omegaRad) < 0.025f) omegaRad = 0.0f;

    headingRad += omegaRad * dt;
    while (headingRad >= TWO_PI) headingRad -= TWO_PI;
    while (headingRad < 0.0f)    headingRad += TWO_PI;

    // 2. Read latest RC commands safely from Core 0
    bool armed, rxOk;
    float throttle, steer;
    portENTER_CRITICAL(&sharedMux);
    armed    = sharedArmed;
    rxOk     = sharedRxConnected;
    throttle = sharedThrottle;
    steer    = sharedSteer;
    sharedRpm        = (omegaRad * 60.0f) / TWO_PI;
    sharedHeadingDeg = headingRad * RAD_TO_DEG;
    portEXIT_CRITICAL(&sharedMux);

    // 3. Drive Logic (Smooth RC Car Arcade Mix)
    if (!armed || !rxOk) {
      // Disarmed or Signal Lost: Hardware disable TB6612FNG
      digitalWrite(STBY_PIN, LOW);
      currentMotorA = 0.0f;
      currentMotorB = 0.0f;
      setRawMotors(0, 0);

      // Slow blink blue LED (2 Hz) when disarmed
      digitalWrite(LED_PIN, (millis() / 250) % 2);
    } else {
      digitalWrite(STBY_PIN, HIGH);
      digitalWrite(LED_PIN, HIGH); // Solid LED when armed

      // Arcade steering mix (-1.0 to +1.0)
      float targetA = (throttle + steer) * 255.0f;
      float targetB = (throttle - steer) * 255.0f;
      targetA = constrain(targetA, -255.0f, 255.0f);
      targetB = constrain(targetB, -255.0f, 255.0f);

      // Smooth acceleration/deceleration filter (slew rate limit)
      const float accelRate = 1200.0f; // PWM units per second (~0.21s 0-to-full)
      float maxStep = accelRate * dt;

      currentMotorA += constrain(targetA - currentMotorA, -maxStep, maxStep);
      currentMotorB += constrain(targetB - currentMotorB, -maxStep, maxStep);

      setRawMotors((int)roundf(currentMotorA), (int)roundf(currentMotorB));
    }

    vTaskDelay(1); // ~1 kHz loop rate
  }
}

// ==========================================
// 5. CORE 0: i-BUS Receiver & Serial Telemetry
// ==========================================
uint16_t channels[14] = {0};

bool readIBus() {
  static uint8_t buffer[32];
  static uint8_t index = 0;
  static uint32_t lastByteMs = 0;
  bool newPacket = false;

  while (Serial2.available()) {
    uint8_t b = Serial2.read();
    uint32_t now = millis();

    if (now - lastByteMs > 3) index = 0;
    lastByteMs = now;

    if (index == 0 && b != 0x20) continue;
    if (index == 1 && b != 0x40) {
      index = (b == 0x20) ? 1 : 0;
      continue;
    }

    buffer[index++] = b;

    if (index == 32) {
      index = 0;
      uint16_t checksum = 0xFFFF;
      for (int i = 0; i < 30; i++) checksum -= buffer[i];
      uint16_t rxChecksum = buffer[30] | (buffer[31] << 8);

      if (checksum == rxChecksum) {
        for (int ch = 0; ch < 14; ch++) {
          channels[ch] = buffer[2 + ch * 2] | (buffer[3 + ch * 2] << 8);
        }
        newPacket = true;
      }
    }
  }
  return newPacket;
}

float normalizeStick(uint16_t raw, uint16_t deadband = 25) {
  int offset = (int)raw - 1500;
  if (abs(offset) <= deadband) return 0.0f;
  float val = (float)(offset - (offset > 0 ? deadband : -deadband)) / (500.0f - deadband);
  return constrain(val, -1.0f, 1.0f);
}

void receiverAndTelemTask(void *pvParameters) {
  uint32_t lastValidRxMs = 0;
  uint32_t lastPrintMs = 0;
  bool localArmed = false;

  for (;;) {
    if (readIBus()) {
      lastValidRxMs = millis();

      // Right Stick: CH1 = Steer (X), CH2 = Forward/Back (Y)
      float steer    = normalizeStick(channels[0]);
      float throttle = normalizeStick(channels[1]);

      // CH5 (SWA - Far Left): Arm Switch (>1500 = Down/On)
      bool wantArm = (channels[4] > 1500);

      // Safety Interlock: Only allow arming if sticks are near center
      if (!localArmed && wantArm) {
        if (fabs(throttle) < 0.08f && fabs(steer) < 0.08f) {
          localArmed = true;
        }
      } else if (!wantArm) {
        localArmed = false;
      }

      portENTER_CRITICAL(&sharedMux);
      sharedRxConnected = true;
      sharedArmed       = localArmed;
      sharedThrottle    = throttle;
      sharedSteer       = steer;
      portEXIT_CRITICAL(&sharedMux);
    }

    // Failsafe: Disarm immediately if no valid packet for > 150ms
    bool rxOk = (millis() - lastValidRxMs) < 150;
    if (!rxOk) {
      localArmed = false;
      portENTER_CRITICAL(&sharedMux);
      sharedRxConnected = false;
      sharedArmed       = false;
      sharedThrottle    = 0.0f;
      sharedSteer       = 0.0f;
      portEXIT_CRITICAL(&sharedMux);
    }

    // Print telemetry at 10 Hz
    if (millis() - lastPrintMs >= 100) {
      lastPrintMs = millis();
      float rpm, deg, thr, str;
      bool arm;
      portENTER_CRITICAL(&sharedMux);
      rpm = sharedRpm;
      deg = sharedHeadingDeg;
      thr = sharedThrottle;
      str = sharedSteer;
      arm = sharedArmed;
      portEXIT_CRITICAL(&sharedMux);

      Serial.printf("RX:%s | %s | Thr:%+5.2f Str:%+5.2f | Gyro RPM:%6.1f | Heading:%5.1f deg\n",
                    rxOk ? "OK " : "LST",
                    arm ? "ARMED   " : "DISARMED",
                    thr, str, rpm, deg);
    }

    vTaskDelay(pdMS_TO_TICKS(5)); // 200 Hz receiver polling
  }
}

// ==========================================
// 6. SETUP
// ==========================================
void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);

  // Setup TB6612FNG
  pinMode(STBY_PIN, OUTPUT);
  pinMode(AIN1_PIN, OUTPUT);
  pinMode(AIN2_PIN, OUTPUT);
  pinMode(BIN1_PIN, OUTPUT);
  pinMode(BIN2_PIN, OUTPUT);
  ledcAttach(PWMA_PIN, PWM_FREQ, PWM_RES);
  ledcAttach(PWMB_PIN, PWM_FREQ, PWM_RES);
  digitalWrite(STBY_PIN, LOW);
  setRawMotors(0, 0);

  // Setup FS-iA6B i-BUS on Serial2
  Serial2.begin(115200, SERIAL_8N1, IBUS_RX_PIN, IBUS_TX_PIN);

  // Setup ICM-20948 over SPI
  SPI.begin(ICM_SCK, ICM_MISO, ICM_MOSI, ICM_CS);
  if (!icm.begin_SPI(ICM_CS, &SPI, 7000000)) {
    Serial.println("Failed to find ICM-20948 over SPI!");
    while (1) delay(10);
  }
  icm.setAccelRange(ICM20948_ACCEL_RANGE_16_G);
  icm.setGyroRange(ICM20948_GYRO_RANGE_2000_DPS);
  icm.setAccelRateDivisor(0);
  icm.setGyroRateDivisor(0);

  Serial.println("Calibrating gyro (keep still)...");

  // Launch Core 1 (Sensors + Smooth Motor Drive) & Core 0 (i-BUS + Telemetry)
  xTaskCreatePinnedToCore(driveAndSensorTask, "DriveCore1", 4096, NULL, configMAX_PRIORITIES - 1, NULL, 1);
  xTaskCreatePinnedToCore(receiverAndTelemTask, "RxCore0", 4096, NULL, 2, NULL, 0);
}

void loop() {
  vTaskDelete(NULL);
}
