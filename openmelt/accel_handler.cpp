#include <Arduino.h>
#include "accel_handler.h"
#include <Adafruit_ICM20X.h>
#include <Adafruit_ICM20948.h>

Adafruit_ICM20948 icm;

float headingRad = 0.0f;
unit32_t lastMicros = micros();
float gyroZBias;
sensors_event_t accel, gyro, mag, temp;

void init_accel() {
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

    float gyroZBias = 0.0f;
    for (int i = 0; i < 200; i++) {
        icm.getEvent(&event, &gyro, &temp, &mag);
        gyroZBias += gyro.gyro.z;
        vTaskDelay(pdMS_TO_TICKS(2));
    }
    gyroZBias /= 200.0f;
}

std::tuple<float, float, float, float> sensor_event() {
    icm.getEvent(&accel, &gyro, &temp, &mag);
    
    uint32_t now = micros();
    float dt = (now - lastMicros) * 1e-6f;
    lastMicros = now;

    float omegaRad = gyro.gyro.z - gyroZBias;
    if (fabs(omegaRad) < 0.025f) omegaRad = 0.0f;

    headingRad += omegaRad * dt;
    
}

//reads accel and converts to G's
//ACCEL_MAX_SCALE needs to match ACCEL_RANGE value
float get_accel_force_g() {
  int16_t x, y, z;
  xl.readAxes(x, y, z);
  return xl.convertToG(ACCEL_MAX_SCALE,x);
}