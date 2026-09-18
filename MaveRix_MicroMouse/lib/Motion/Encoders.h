#pragma once
#include <Arduino.h>

extern volatile long encoderTicksLeft;
extern volatile long encoderTicksRight;

// Declare the ISRs so the setup function knows they exist,
// but the actual execution math will live in main.cpp!
void IRAM_ATTR leftEncoderISR();
void IRAM_ATTR rightEncoderISR();

class Encoders {
public:
    static void begin() {
        pinMode(48, INPUT_PULLUP);
        pinMode(47, INPUT_PULLUP);
        pinMode(18, INPUT_PULLUP);
        pinMode(21, INPUT_PULLUP);
        
        attachInterrupt(digitalPinToInterrupt(48), leftEncoderISR, RISING);
        attachInterrupt(digitalPinToInterrupt(18), rightEncoderISR, RISING);
    }
};