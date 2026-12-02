#pragma once
#include <Arduino.h>

#define ICM_SCK  18
#define ICM_MISO 19
#define ICM_MOSI 23
#define ICM_CS   32

struct MeltyState {
    float headingRad;   // Current angle (0 to 2*PI)
    float omegaRad;     // Current spin speed (rad/s)
    float accelRadial;  // Centrifugal force (m/s^2) - useful for telemetry/debugging
    bool  isSaturated;  // True if hitting the 16G accel ceiling
};

// Core lifecycle functions
bool init_accel() {}
MeltyState update_accel();

// Calibration & live tuning functions
void calibrate_gyro();
void set_imu_radius(float radiusMeters);
float get_imu_radius();
void reset_heading();