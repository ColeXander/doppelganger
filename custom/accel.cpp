// Handles calculating G force, acceleration, gyro heading
// strictly mathematics calculator, does not actually control anything

#include <Adafruit_ICM20X.h>
#include <Adafruit_ICM20948.h>
#include <Adafruit_Sensor.h>
#include <SPI.h>
#include "accel.h"

static Adafruit_ICM20948 icm;
static Adafruit_Sensor *icm_accel = icm.getAccelerometerSensor();
static Adafruit_Sensor *icm_gyro  = icm.getGyroSensor();
static sensors_event_t accel, gyro;

static uint32_t lastMicros  = 0;
static float gyroZBias      = 0.0f;
static float headingRad     = 0.0f;
static float omegaRad       = 0.0f;
static float filteredAccelZ = 9.81f;
static bool isInverted      = false;

static float imuRadiusM    = 0.00769275f;

static constexpr float GYRO_HANDOFF_RAD_S = 31.0f;
static constexpr float ACCEL_SAT_LIMIT    = 152.0f;
static constexpr float BOTTOM_LED_OFFSET  = PI / 4.0f;
static constexpr float INVERT_THRESHOLD   = 4.0f;
static constexpr float Z_FILTER_ALPHA     = 0.02f;

void calibrate_gyro() {
    if (!icm_gyro) return;

    float sumZ = 0.0f;
    float sumAccelZ = 0.0f;
    for (int i = 0; i < 200; i++) {
        icm_gyro->getEvent(&gyro);
        icm_accel->getEvent(&accel);
        sumZ += gyro.gyro.z;
        sumAccelZ += accel.acceleration.z;
        vTaskDelay(pdMS_TO_TICKS(2));
    }
    gyroZBias = sumZ / 200.0f;
    filteredAccelZ = sumAccelZ / 200.0f;
    isInverted = (filteredAccelZ < 0.0f);
    lastMicros = micros();
}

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

    icm.setMagDataRate(AK09916_MAG_DATARATE_SHUTDOWN);

    icm_accel = icm.getAccelerometerSensor();
    icm_gyro  = icm.getGyroSensor();

    calibrate_gyro();
    return true;
}

MeltyState update_accel() {
    icm_accel->getEvent(&accel);
    icm_gyro->getEvent(&gyro);

    uint32_t now = micros();
    float dt = (now - lastMicros) * 1e-6f;
    lastMicros = now;

    filteredAccelZ += Z_FILTER_ALPHA * (accel.acceleration.z - filteredAccelZ);
    bool wasInverted = isInverted;
    if (!isInverted && filteredAccelZ < -INVERT_THRESHOLD) {
        isInverted = true;
    } else if (isInverted && filteredAccelZ > INVERT_THRESHOLD) {
        isInverted = false;
    }

    if (isInverted != wasInverted) {
        headingRad += isInverted ? BOTTOM_LED_OFFSET : -BOTTOM_LED_OFFSET;
    }

    float gyroOmega = gyro.gyro.z - gyroZBias;
    if (fabsf(gyroOmega) < 0.025f) {
        gyroOmega = 0.0f;
    }

    static float localSpinDir = 1.0f;
    if (fabsf(gyroOmega) > 1.0f) {
        localSpinDir = (gyroOmega > 0.0f) ? 1.0f : -1.0f;
    }

    float accelRadial = hypotf(accel.acceleration.x, accel.acceleration.y);

    float localOmega = 0.0f;
    if (fabsf(gyroOmega) < GYRO_HANDOFF_RAD_S) {
        localOmega = gyroOmega;
    } else if (imuRadiusM > 0.0f) {
        localOmega = localSpinDir * sqrtf(accelRadial / imuRadiusM);
    }

    omegaRad = isInverted ? -localOmega : localOmega;

    headingRad += omegaRad * dt;
    while (headingRad >= TWO_PI) headingRad -= TWO_PI;
    while (headingRad < 0.0f)    headingRad += TWO_PI;

    bool saturated = (accelRadial >= ACCEL_SAT_LIMIT);

    return {headingRad, omegaRad, accelRadial, saturated};
}

void set_imu_radius(float radiusMeters) {
    if (radiusMeters > 0.001f) {
        imuRadiusM = radiusMeters;
    }
}

void reset_heading() {
    headingRad = 0.0f;
}