// Strictly toggles lighting, not in control of pulsing leds whatsoever, strictly just when to toggle on/off
// Recieves led map to follow, and is told direction, if meets direction location (using acceleration to predict actual location)
//      light correspoding led

#include "lights.h"
#include <Adafruit_NeoPixel.h>

static Adafruit_NeoPixel topStick(TOP_STICK_COUNT, TOP_STICK_PIN, NEO_GRBW + NEO_KHZ800);
static Adafruit_NeoPixel bottomMini(BOTTOM_MINI_COUNT, BOTTOM_MINI_PIN, NEO_GRB + NEO_KHZ800);

static float    prevOmegaRad   = 0.0f;
static uint32_t prevImuMicros  = 0;
static float    cachedAlphaRad = 0.0f;

static float shortest_angle_diff(float a, float b) {
    float diff = fmodf(fabsf(a - b), TWO_PI);
    return (diff > PI) ? (TWO_PI - diff) : diff;
}

static float wrap_2pi(float angle) {
    angle = fmodf(angle, TWO_PI);
    if (angle < 0.0f) {
        angle += TWO_PI;
    }
    return angle;
}

static void startup_white_pulse() {
    for (int level = 0; level <= 255; level += 5) {
        topStick.fill(topStick.Color(0, 0, 0, level));
        bottomMini.fill(bottomMini.Color(level, level, level));
        topStick.show();
        bottomMini.show();
        delay(5);
    }

    for (int level = 255; level >= 0; level -= 3) {
        topStick.fill(topStick.Color(0, 0, 0, level));
        bottomMini.fill(bottomMini.Color(level, level, level));
        topStick.show();
        bottomMini.show();
        delay(4);
    }

    topStick.clear();
    topStick.show();
    bottomMini.clear();
    bottomMini.show();
}

void init_lights() {
    topStick.begin();
    topStick.setBrightness(255);
    topStick.clear();
    topStick.show();

    bottomMini.begin();
    bottomMini.setBrightness(255);
    bottomMini.clear();
    bottomMini.show();

    startup_white_pulse();

    prevImuMicros = micros();
}

void update_lights(const LedMapEntry* ledMap,
    size_t count,
    float headingRad,
    float omegaRad,
    uint32_t imuTimestampMicros
) {
    if (!ledMap || count == 0) return;

    if (imuTimestampMicros != prevImuMicros) {
        float imuDt = (imuTimestampMicros - prevImuMicros) * 1e-6f;
        if (imuDt > 0.0f && imuDt < 0.1f) {
            float rawAlpha = (omegaRad - prevOmegaRad) / imuDt;
            cachedAlphaRad += 0.25f * (rawAlpha - cachedAlphaRad);
        }
        prevOmegaRad  = omegaRad;
        prevImuMicros = imuTimestampMicros;
    }

    float dtNow = (micros() - imuTimestampMicros) * 1e-6f; // bug fix line

    float predictedHeading = headingRad
                           + (omegaRad * dtNow)
                           + (0.5f * cachedAlphaRad * dtNow * dtNow);
    predictedHeading = wrap_2pi(predictedHeading);

    bool topDirty    = false;
    bool bottomDirty = false;

    for (size_t i = 0; i < count; i++) {
        const LedMapEntry& entry = ledMap[i];
        float err = shortest_angle_diff(predictedHeading, entry.angleRad);
        bool shouldLight = (err <= entry.halfWidthRad);

        if (entry.chain == CHAIN_TOP_STICK) {
            uint32_t targetColor = shouldLight
                ? topStick.Color(entry.r, entry.g, entry.b, entry.w)
                : 0;
            if (topStick.getPixelColor(entry.pixelIndex) != targetColor) {
                topStick.setPixelColor(entry.pixelIndex, targetColor);
                topDirty = true;
            }
        } else {
            uint32_t targetColor = shouldLight
                ? bottomMini.Color(entry.r, entry.g, entry.b)
                : 0;
            if (bottomMini.getPixelColor(entry.pixelIndex) != targetColor) {
                bottomMini.setPixelColor(entry.pixelIndex, targetColor);
                bottomDirty = true;
            }
        }
    }

    if (topDirty) {
        topStick.show();
    }
    if (bottomDirty) {
        bottomMini.show();
    }
}

void lights_all_off() {
    topStick.clear();
    topStick.show();
    bottomMini.clear();
    bottomMini.show();
}