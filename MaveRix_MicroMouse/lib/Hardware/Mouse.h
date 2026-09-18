#pragma once
#include <Arduino.h>

class Mouse {
public:
    // Expose the IR readings so main.cpp can send them via BLE
    static int ir_R90;
    static int ir_RF;
    static int ir_LF;
    static int ir_L90;

    static void begin();
    static void updateIR();
    
    static bool wallRight();
    static bool wallLeft();
    static bool wallFront();

    static void turn(float degreesToTurn);
    static bool driveDistanceMm(float distanceMm);
    static bool driveOneCell();
    static bool setSpeedLevel(uint8_t level);
    static uint8_t speedLevel();
};