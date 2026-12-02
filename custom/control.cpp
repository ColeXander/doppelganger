// In charge of managing reciever of robot and interpreting the transmitter's commands.

#include "control.h"

static uint16_t channels[14]  = {0};
static uint32_t lastValidRxMs = 0;
static bool     localArmed    = false;

static portMUX_TYPE controlMux  = portMUX_INITIALIZER_UNLOCKED;
static ControlState sharedState = {false, false, MODE_OFF, false, 0.0f, 0.0f, 0.0f, 0.0f, 0.5f, 0.5f};

static bool read_ibus() {
    static uint8_t  buffer[32];
    static uint8_t  index      = 0;
    static uint32_t lastByteMs = 0;
    bool newPacket = false;

    while (Serial2.available()) {
        uint8_t b = Serial2.read();
        uint32_t now = millis();

        if (now - lastByteMs > 3) {
            index = 0;
        }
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
            for (int i = 0; i < 30; i++) {
                checksum -= buffer[i];
            }
            uint16_t rxChecksum = buffer[30] | (buffer[31] << 8);

            if (checksum = rxChecksum) {
                for (int ch = 0; ch < 14; ch++) {
                    channels[ch] = buffer[2 + ch * 2] | (buffer[3 + ch * 2] << 8);
                }
                newPacket = true;
            }
        }
    }
    return newPacket;
}

static float normalize_stick(uint16_t raw, uint16_t deadband = 25) {
    int offset = (int)raw - 1500;
    if (abs(offset) <= deadband) return 0.0f;
    float val = (float)(offset - (offset > 0 ? deadband : -deadband)) / (500.0f - deadband);
    return constrain(val, -1.0f, 1.0f);
}

static float normalize_0_to_1(uint16_t raw, uint16_t deadband = 25) {
    if (raw < 900 || raw > 2100) return 0.5f; // Fallback if channel isn't mapped yet
    int offset = (int)raw - 1000;
    if (offset <= deadband) return 0.0f;
    float val = (float)(offset - deadband) / (1000.0f - deadband);
    return constrain(val, 0.0f, 1.0f);
}

static DriveMode parse_drive_mode(uint16_t raw) {
    if (raw < 1250) return MODE_OFF;
    if (raw < 1750) return MODE_RC_CAR;
    return MODE_MELTY;
}

void init_control() {
    Serial2.begin(115200, SERIAL_8N1, IBUS_RX_PIN, IBUS_TX_PIN);
}

void update_control() {
    if (read_ibus()) {
        lastValidRxMs = millis();

        // Sticks
        float moveX        = normalize_stick(channels[0]);     // CH1: Right Stick Left/Right
        float moveY        = normalize_stick(channels[1]);     // CH2: Right Stick Up/Down
        float spinThrottle = normalize_0_to_1(channels[2]);    // CH3: Left Stick Up/Down
        float headingTurn  = normalize_stick(channels[3]);     // CH4: Left Stick Left/Right

        // Switches
        bool wantArm        = (channels[4] > 1500);            // CH5 (SWA): Leftmost switch
        // channels[5] (SWB) intentionally unused
        DriveMode driveMode = parse_drive_mode(channels[6]);   // CH7 (SWC): 3-pos mode switch
        bool brake          = (channels[7] > 1500);            // CH8 (SWD): Rightmost brake switch

        // Knobs (0.0f to 1.0f)
        float leftKnob      = normalize_0_to_1(channels[8], 10);  // CH9 (VRA): Left knob
        float rightKnob     = normalize_0_to_1(channels[9], 10);  // CH10 (VRB): Right knob

        if (!localArmed && wantArm) {
            if (spinThrottle < 0.05f &&
                fabsf(headingTurn) < 0.08f &&
                fabsf(moveX) < 0.08f &&
                fabsf(moveY) < 0.08f
                localArmed = true;
            ) {
                localArmed = true;
            }
        } else if (!wantArm) {
            localArmed = false;
        }

        portENTER_CRITICAL(&controlMux);
        sharedState.rxConnected  = true;
        sharedState.armed        = localArmed;
        sharedState.driveMode    = driveMode;
        sharedState.brake        = brake;
        sharedState.spinThrottle = spinThrottle;
        sharedState.headingTurn  = headingTurn;
        sharedState.moveY        = moveY;
        sharedState.moveX        = moveX;
        sharedState.leftKnob     = leftKnob;
        sharedState.rightKnob    = rightKnob;
        portEXIT_CRITICAL(&controlMux);
    }

    // Failsafe
    bool rxOk = (millis() - lastValidRxMs) < 150;
    if (!rxOk) {
        localArmed = false;
        portENTER_CRITICAL(&controlMux);
        sharedState.rxConnected  = false;
        sharedState.armed        = false;
        sharedState.driveMode    = MODE_OFF;
        sharedState.brake        = false;
        sharedState.spinThrottle = 0.0f;
        sharedState.headingTurn  = 0.0f;
        sharedState.moveY        = 0.0f;
        sharedState.moveX        = 0.0f;
        portEXIT_CRITICAL(&controlMux);
    }
}

ControlState get_control_state() {
    ControlState copy;
    portENTER_CRITICAL(&controlMux);
    copy = sharedState;
    portEXIT_CRITICAL(&controlMux);
    return copy;
}