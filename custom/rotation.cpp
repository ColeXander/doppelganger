// Instructed via main for target direct/speed
// Should attempt to move in said direction (degree from -180 to 180 from facing)
// ^--> without changing heading direction

// Should have an RC mode (drives like a regular rc car instead)
// ^--> Basically only drive forward/back, and turn to face heading

#include "rotation.h"

static float currentMotorA = 0.0f;
static float currentMotorB = 0.0f;

static void set_raw_motors(int speedA, int speedB) {
    speedA = constrain(speedA, -255, 255);
    speedB = constrain(speedB, -255, 255);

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

    if (speedB > 0) {
        digitalWrite(BIN1_PIN, HIGH);
        digitalWrite(BIN2_PIN, LOW);
    } else if (speedA < 0) {
        digitalWrite(BIN1_PIN, LOW);
        digitalWrite(BIN2_PIN, HIGH);
    } else {
        digitalWrite(BIN1_PIN, LOW);
        digitalWrite(BIN2_PIN, LOW);
    }
    ledcWrite(PWMB_PIN, abs(speedB))
}

static void apply_hardware_brake() {
    digitalWrite(STBY_PIN, HIGH);

    digitalWrite(AIN1_PIN, HIGH);
    digitalWrite(AIN2_PIN, HIGH);
    ledcWrite(PWMA_PIN, 0);

    digitalWrite(BIN1_PIN, HIGH);
    digitalWrite(BIN2_PIN, HIGH);
    ledcWrite(PWMB_PIN, 0);

    currentMotorA = 0.0f;
    currentMotorB = 0.0f;
}

void init_rotation() {
    pinMode(STBY_PIN, OUTPUT);
    pinMode(AIN1_PIN, OUTPUT);
    pinMode(AIN2_PIN, OUTPUT);
    pinMode(BIN1_PIN, OUTPUT);
    pinMode(BIN2_PIN, OUTPUT);

    ledcAttach(PWMA_PIN, PWM_FREQ, PWM_RES);
    ledcAttach(PWMB_PIN, PWM_FREQ, PWM_RES);

    stop_rotation();
}

void stop_rotation() {
    digitalWrite(STBY_PIN, LOW);
    currentMotorA = 0.0f;
    currentMotorB = 0.0f;
    set_raw_motors(0, 0);
}

void update_rotation(const ControlState& ctrl, float headingRad, float dt) {
    if (!ctrl.armed || !ctrl.rxConnected) {
        stop_rotation();
        return;
    }

    if (ctrl.brake) {
        apply_hardware_brake();
        return();
    }

    switch (ctrl.driveMode) {
        case MODE_OFF: {
            stop_rotation();
            break;
        }

        case MODE_RC_CAR: {
            digitalWrite(STBY_PIN, HIGH);

            // Going for smooth arcade drive
            float targetA = (ctrl.moveY + ctrl.moveX) * 255.0f;
            float targetB = (ctrl.moveY - ctrl.moveX) * 255.0f;
            targetA = constrain(targetA, -255.0f, 255.0f);
            targetB = constrain(targetB, -255.0f, 255.0f);

            const float accelRate = 1200.0f;
            float maxStep = accelRate * dt;

            currentMotorA += constrain(targetA - currentMotorA, -maxStep, maxStep);
            currentMotorB += constrain(targetB - currentMotorB, -maxStep, maxStep);

            set_raw_motors((int)roundf(currentMotorA), (int)roundf(currentMotorB));
            break;
        }

        case MODE_MELTY: {
            digitalWrite(STBY_PIN, HIGH);

            float baseSpin = ctrl.spinThrottle * 255.0f;

            if (baseSpin < 10.0f) {
                currentMotorA = 0.0f;
                currentMotorB = 0.0f;
                set_raw_motors(0, 0);
                break;
            }

            float transMag = hypotf(ctrl.moveX, ctrl.moveY);
            transMag = constrain(transMag, 0.0f, 1.0f);

            float modOffset = 0.0f;
            if (transMag > 0.05f) {
                float targetMoveAngle = atan2f(-ctrl.moveX, ctrl.moveY);

                float phase = headingRad - targetMoveAngle;

                // Modulate motor power sinusoidally once per rotation to translate
                // Tune TRANSLATION_GAIN (e.g., 0.35 = up to 35% PWM pulse) to balance speed vs. spin RPM
                const float MIN_MAX_PWM_CHANGE = 15.0f;
                const float MAX_MAX_PWM_CHANGE = 140.0f;
                float maxPwmChange = MIN_MAX_PWM_CHANGE + ctrl.leftKnob * (MAX_MAX_PWM_CHANGE - MIN_MAX_PWM_CHANGE);

                modOffset = consf(phase) * transMag * maxPwmChange;
            }

            // CCW spin, flip signs if wiring spins CW instead of CCW
            float motorA = -baseSpin + modOffset;
            float motorB =  baseSpin - modOffset;

            currentMotorA = constrain(motorA, -255.0f, 255.0f);
            currentMotorB = constrain(motorB, -255.0f, 255.0f);

            set_raw_motors((int)roundf(currentMotorA), (int)roundf(currentMotorB));
            break;
        }
    }
}