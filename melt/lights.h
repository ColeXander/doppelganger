#pragma once
#include <Arduino.h>

#define TOP_STICK_PIN  4
#define BOTTOM_MINI_PIN 21

#define TOP_STICK_COUNT    8
#define BOTTOM_MINI_COUNT 1

enum NeoPixelChain {
    CHAIN_TOP_STICK  =  0,
    CHAIN_BOTTOM_MINI = 1
};

struct LedMapEntry {
    NeoPixelChain chain;
    uint8_t       pixelIndex;
    float         angleRad;
    float         halfWidthRad;
    uint8_t       r;
    uint8_t       g;
    uint8_t       b;
    uint8_t       w;
};

void init_lights();

void update_lights(const LedMapEntry* ledMap,
                   size_t count,
                   float headingRad,
                   float omegaRad,
                   uint32_t imuTimestampMicros,
                   float leftKnob,
                   float rightKnob);

void lights_all_off();