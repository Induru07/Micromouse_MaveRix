// lib/Hardware/Motors.h
#pragma once
#include <Arduino.h>

// --- Motor Pins ---
// --- Left Motor (Physical Motor B) ---
#define MOT_LEFT_IN1 11
#define MOT_LEFT_IN2 10
#define ENC_LEFT_C1  48
#define ENC_LEFT_C2  47

// --- Right Motor (Physical Motor A) ---
#define MOT_RIGHT_IN1 12
#define MOT_RIGHT_IN2 13
#define ENC_RIGHT_C1  18
#define ENC_RIGHT_C2  21

// Global volatile variables for hardware interrupts
extern volatile long encoderTicksLeft;
extern volatile long encoderTicksRight;

class Motors {
  public:
    // Initialize pins and attach interrupts
    static void begin();
    
    // Set speeds from -255 to 255
    static void setSpeeds(int leftSpeed, int rightSpeed);
    
    // Reset encoder counters to zero
    static void resetEncoders();
};