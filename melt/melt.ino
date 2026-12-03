// Head file in control of everything
// Instructs control to recieve instructions, translates what bot should do
// Controls feeding accel.cpp into rotation.cpp and handling speed control

#include <Arduino.h>
#include "accel.h"
#include "control.h"
#include "lights.h"
#include "rotation.h"

const int STATUS_LED_PIN = 2;

// LED Map: Top 8-pixel RGBW stick + Bottom Mini RGB pixel
const LedMapEntry MELTY_LED_MAP[] = {
    { CHAIN_TOP_STICK,   0, 0.0f, 0.25f,   0, 255, 0, 150 },
    { CHAIN_TOP_STICK,   1, 0.0f, 0.25f,   0, 255, 0, 150 },
    { CHAIN_TOP_STICK,   2, 0.0f, 0.25f,   0, 255, 0, 150 },
    { CHAIN_TOP_STICK,   3, 0.0f, 0.25f,   0, 255, 0, 150 },
    { CHAIN_TOP_STICK,   4, 0.0f, 0.25f,   0, 255, 0, 150 },
    { CHAIN_TOP_STICK,   5, 0.0f, 0.25f,   0, 255, 0, 150 },
    { CHAIN_TOP_STICK,   6, 0.0f, 0.25f,   0, 255, 0, 150 },
    { CHAIN_TOP_STICK,   7, 0.0f, 0.25f,   0, 255, 0, 150 },
    { CHAIN_BOTTOM_MINI, 0, 0.0f, 0.30f,   0, 180, 255, 0 }
};
const size_t MELTY_LED_COUNT = sizeof(MELTY_LED_MAP) / sizeof(MELTY_LED_MAP[0]);

// Shared snapshot for Core 0 serial printing
portMUX_TYPE telemMux = portMUX_INITIALIZER_UNLOCKED;
volatile float telemRpm        = 0.0f;
volatile float telemHeadingDeg = 0.0f;
volatile bool  telemSaturated  = false;

// Core 1
// Controls IMU, LEDs, and Motors
void driveAndSensorCore(void *pvParameters) {
    uint32_t lastLoopMicros = micros();
    float userHeadingOffset = 0.0f;

    for (;;) {
        uint32_t imuTimestamp = micros();
        MeltyState imu = update_accel();

        float dt = (imuTimestamp - lastLoopMicros) * 1e-6f;
        lastLoopMicros = imuTimestamp;

        ControlState ctrl = get_control_state();

        const float MIN_TURN_RATE = 0.5f;
        const float MAX_TURN_RATE = 8.0f;
        float turnRateRadS = MIN_TURN_RATE + ctrl.rightKnob * (MAX_TURN_RATE - MIN_TURN_RATE);

        if (ctrl.armed && ctrl.driveMode == MODE_MELTY && fabsf(ctrl.headingTurn) > 0.0f) {
            userHeadingOffset -= ctrl.headingTurn * turnRateRadS * dt;
            while (userHeadingOffset >= TWO_PI) userHeadingOffset -= TWO_PI;
            while (userHeadingOffset < 0.0f)    userHeadingOffset += TWO_PI;
        }

        float aimedHeadingRad = imu.headingRad + userHeadingOffset;
        while (aimedHeadingRad >= TWO_PI) aimedHeadingRad -= TWO_PI;
        while (aimedHeadingRad < 0.0f)    aimedHeadingRad += TWO_PI;

        if (!ctrl.rxConnected) {
            digitalWrite(STATUS_LED_PIN, (millis() / 250) % 2);
            lights_all_off();
        } else {
            digitalWrite(STATUS_LED_PIN, ctrl.armed ? HIGH : ((millis() / 250) % 2));
            update_lights(MELTY_LED_MAP, MELTY_LED_COUNT, aimedHeadingRad, imu.omegaRad,
                          imuTimestamp, ctrl.leftKnob, ctrl.rightKnob);
        }

        update_rotation(ctrl, aimedHeadingRad, imu.omegaRad, dt);

        portENTER_CRITICAL(&telemMux);
        telemRpm        = (imu.omegaRad * 60.0f) / TWO_PI;
        telemHeadingDeg = aimedHeadingRad * RAD_TO_DEG;
        telemSaturated  = imu.isSaturated;
        portEXIT_CRITICAL(&telemMux);

        vTaskDelay(1);
    }
}

void recieverAndTelemCore(void *pvParameters) {
    uint32_t lastPrintMs = 0;

    for (;;) {
        update_control();

        if (millis() - lastPrintMs >= 100) {
            lastPrintMs = millis();
            ControlState ctrl = get_control_state();

            float rpm, deg;
            bool sat;
            portENTER_CRITICAL(&telemMux);
            rpm = telemRpm;
            deg = telemHeadingDeg;
            sat = telemSaturated;
            portEXIT_CRITICAL(&telemMux);

            Serial.printf("RX:%s | %s | Mode:%d | RPM:%6.1f%s | Hdg:%5.1f | L:%.0f%% R:%.0f%%\n",
                          ctrl.rxConnected ? "OK " : "LST",
                          ctrl.armed ? "ARMED   " : "DISARMED",
                          (int)ctrl.driveMode,
                          rpm,
                          sat ? "!" : " ",
                          deg,
                          ctrl.leftKnob * 100.0f,
                          ctrl.rightKnob * 100.0f);
        }

        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

void setup() {
    Serial.begin(115200);
    pinMode(STATUS_LED_PIN, OUTPUT);

    init_rotation();
    init_lights();
    init_control();

    if (!init_accel()) {
        Serial.println("IMU init failed! Halting.");
        while (1) delay(10);
    }

    xTaskCreatePinnedToCore(driveAndSensorCore, "DriveCore1", 4096, NULL, configMAX_PRIORITIES - 1, NULL, 1);
    xTaskCreatePinnedToCore(recieverAndTelemCore, "RxCore0", 4096, NULL, 2, NULL, 0);
}

void loop() {
    vTaskDelete(NULL);
}