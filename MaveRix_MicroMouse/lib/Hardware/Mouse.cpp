#include "Mouse.h"
#include "../Motion/Motors.h"

// Allocate memory for the static variables
int Mouse::ir_R90 = 0;
int Mouse::ir_RF = 0;
int Mouse::ir_LF = 0;
int Mouse::ir_L90 = 0;

// Link to the variables living in main.cpp
extern float currentAngleZ; 
extern volatile long encoderTicksLeft; 
extern bool mazeActive;
extern float targetVelocityLeft;
extern float targetVelocityRight;
extern void runCoreKinematics(); // Allows us to update the PID during loops!

// --- TUNING CONSTANTS ---
// Individual thresholds for custom hardware!
const int THRESH_L90 = 580;   // (Open: ~0   | Wall: ~580)
const int THRESH_R90 = 1200;  // (Open: ~170 | Wall: ~2300)

// PLACEHOLDERS (We need to calibrate these next!)
const int THRESH_LF = 900; 
const int THRESH_RF = 1500;

const float TICKS_PER_MM = 15.5; 
const float CELL_DISTANCE_MM = 180.0;
const long TICKS_PER_CELL = CELL_DISTANCE_MM * TICKS_PER_MM;

void Mouse::begin() {
    // Power Emitters (Start OFF)
    pinMode(14, OUTPUT); digitalWrite(14, LOW);
    pinMode(15, OUTPUT); digitalWrite(15, LOW);
    pinMode(16, OUTPUT); digitalWrite(16, LOW);
    pinMode(17, OUTPUT); digitalWrite(17, LOW);
}

void Mouse::updateIR() {
    // 1. Read Ambient Noise (Emitters OFF)
    digitalWrite(14, LOW); digitalWrite(15, LOW);
    digitalWrite(16, LOW); digitalWrite(17, LOW);
    delayMicroseconds(300);
    int amb_r90 = analogRead(4);
    int amb_rf  = analogRead(5);
    int amb_lf  = analogRead(6);
    int amb_l90 = analogRead(7);

    // 2. Read Active Reflection (Emitters ON)
    digitalWrite(14, HIGH);
    delayMicroseconds(200);
    int act_r90 = analogRead(4);
    digitalWrite(14, LOW);
    
    digitalWrite(15, HIGH);
    delayMicroseconds(200);
    int act_rf  = analogRead(5);
    digitalWrite(15, LOW);

    digitalWrite(16, HIGH); 
    delayMicroseconds(200);
    int act_lf  = analogRead(6);
    digitalWrite(16, LOW);

    digitalWrite(17, HIGH);
    delayMicroseconds(200);
    int act_l90 = analogRead(7);
    //act_l90= act_l90*3.5;
    digitalWrite(17, LOW);

    // 4. Subtract ambient noise and prevent negative values
    ir_R90 = act_r90 - amb_r90; if (ir_R90 < 0) ir_R90 = 0;
    ir_RF  = act_rf  - amb_rf;  if (ir_RF  < 0) ir_RF  = 0;
    ir_LF  = act_lf  - amb_lf;  if (ir_LF  < 0) ir_LF  = 0;
    ir_L90 = act_l90 - amb_l90; if (ir_L90 < 0) ir_L90 = 0;
}

bool Mouse::wallRight() { return (ir_R90 > THRESH_R90 ); }
bool Mouse::wallLeft()  { return (ir_L90 > THRESH_L90 );  }
bool Mouse::wallFront() { return (ir_LF > THRESH_LF) || (ir_RF > THRESH_RF); }

void Mouse::driveOneCell() {
    long startTicks = encoderTicksLeft; 
    
    while (abs(encoderTicksLeft - startTicks) < TICKS_PER_CELL) {
        if (!mazeActive) break; 

        updateIR();
        if (wallFront()) {
            break;
        }

        // Keep both wheels at the same target until gyro polarity is calibrated.
        targetVelocityLeft = 200.0f ;
        targetVelocityRight = 200.0f ;

        runCoreKinematics();
        delay(2);
    }
    
    targetVelocityLeft = 0;
    targetVelocityRight = 0;
    Motors::setSpeeds(0, 0);
    delay(300); 
}

void Mouse::turn(float degreesToTurn) {
    float startAngle = currentAngleZ;
    const float requestedAngle = abs(degreesToTurn);
    const unsigned long turnStartTime = millis();
    const unsigned long turnTimeout = 4000;

    // Set the turn direction once. Do not choose it from the current angle:
    // a reversed gyro sign can otherwise make the robot turn forever.
    if (degreesToTurn < 0.0f) {
        targetVelocityLeft = -120.0f;
        targetVelocityRight = 120.0f;
    } else {
        targetVelocityLeft = 120.0f;
        targetVelocityRight = -120.0f;
    }

    while (abs(currentAngleZ - startAngle) < requestedAngle - 2.0f) {
        if (!mazeActive) break; 
        if (millis() - turnStartTime >= turnTimeout) {
            break;
        }
        runCoreKinematics();
        delay(2);
    }
    
    targetVelocityLeft = 0;
    targetVelocityRight = 0;
    Motors::setSpeeds(0, 0);
    delay(300);
}
