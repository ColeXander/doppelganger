#pragma once
#include <Arduino.h>

#define IBUS_RX_PIN 16
#define IBUS_TX_PIN 17
// Transmitter pin not currently used

enum DriveMode {
    MODE_OFF    = 0,
    MODE_RC_CAR = 1,
    MODE_MELTY  = 2
};

struct ControlState {
    bool      armed;
    bool      rxConnected;
    DriveMode driveMode;
    bool      brake;
    float     spinThrottle;
    float     headingTurn;
    float     moveY;
    float     moveX;
    float     leftKnob;
    float     rightKnob;
};

void init_control();
void update_control();

ControlState get_control_state(); // Core friendy function