// Handles calculating G force, acceleration, gyro heading
// strictly mathematics calculator, does not actually control anything

#include <Arduino.h>
#include <Adafruit_ICM20X.h>
#include <Adafruit_ICM20948.h>
#include <Adafruit_Sensor.h>
#include <SPI.h>
#include "accel.h"

Adafruit_ICM20948 icm;
sensors_event_t accel, gyro, mag, temp;
float gyroZBias;
float headingRad;
uint32_t lastMicros;

bool init_accel() {
    SPI.begin(ICM_SCK, ICM_MISO, ICM_MOSI, ICM_CS);
    if (!icm.begin_SPI(ICM_CS, &SPI, 7000000)) {
        Serial.println("Failed to init ICM-20948 over SPI.");
        return false;
    }
    icm.setAccelRange(ICM_20948_ACCEL_RANGE_16_G);
    icm.setGyroRange(ICM20948_GYRO_RANGE_2000_DPS);
    icm.setAccelRateDivisor(0);
    icm.setGyroRateDivisor(0);

    lastMicros = micros();

    Serial.println("Calibrating gyro...");

    gyroZBias = 0.0f;
    for (int i = 0; i < 200; i++) {
        icm.getEvent(&accel, &gyro, &temp, &mag);
        gyroZBias += gyro.gyro.z;
        vTaskDelay(pdMS_TO_TICKS(2));
    }
    gyroZBias /= 200.0f;

    lastMicros = micros();
    return true;
}