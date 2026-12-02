#pragma once
#include <Arduino.h>
#include "control.h"

// TB6612FNG Motor Driver
#define STBY_PIN = 33;
#define PWMA_PIN = 25;
#define AIN1_PIN = 26;
#define AIN2_PIN = 27;
#define PWMB_PIN = 14;
#define BIN1_PIN = 12;
#define BIN2_PIN = 13;

// PWM Config (20 kHz, 8-bit: 0-255)
#define PWM_FREQ = 20000;
#define PWM_RES  = 8;

void init_rotation();

void update_rotation(const ControlState& ctrl, float headingRad, float dt);

void stop_rotation();