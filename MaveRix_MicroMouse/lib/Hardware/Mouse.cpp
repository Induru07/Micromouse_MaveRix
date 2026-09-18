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
extern volatile long encoderTicksRight;
extern bool mazeActive;
extern float targetVelocityLeft;
extern float targetVelocityRight;
extern void runCoreKinematics(); // Allows us to update the PID during loops!
extern void resetMotionController();
extern float lastSideCorrection;


// --- TUNING CONSTANTS ---
// Individual thresholds for custom hardware!
const int THRESH_L90 = 150;   // (Open: ~0   | Wall: ~580)
const int THRESH_R90 = 1200;  // (Open: ~170 | Wall: ~2300)

// PLACEHOLDERS (We need to calibrate these next!)
const int THRESH_LF = 900; 
const int THRESH_RF = 1500;
const int EMERGENCY_LF = 3400;
const int EMERGENCY_RF = 3500;

const float TICKS_PER_MM = 1.863;  //original 1.863
const float CELL_DISTANCE_MM = 180.0;
const long TICKS_PER_CELL = CELL_DISTANCE_MM * TICKS_PER_MM;

// Side-wall centering is enabled only when both side walls are present.
// These targets come from the measured centered-corridor readings.
const float LEFT_CENTER_TARGET = 480.0f;
const float RIGHT_CENTER_TARGET = 2600.0f;
const float SIDE_KP = 12.0f;
const float TURN_INNER_VELOCITY = 5.0f;
const float TURN_SLOW_INNER_VELOCITY = 0.0f;
const float TURN_BRAKE_ANGLE = 6.0f;
const float TURN_STOP_TOLERANCE = 2.0f;
const float TURN_ANGLE_COMPENSATION = 0.0f;

struct SpeedProfile {
    float straight;
    float turnOuter;
    float turnSlowOuter;
};

const SpeedProfile SPEED_PROFILES[] = {
    {205.0f, 255.0f, 120.0f},
    {225.0f, 270.0f, 130.0f},
    {245.0f, 285.0f, 140.0f},
    {265.0f, 300.0f, 150.0f}
};

uint8_t selectedSpeedLevel = 3;

bool Mouse::setSpeedLevel(uint8_t level) {
    if (level < 1 || level > 4) {
        return false;
    }
    selectedSpeedLevel = level;
    return true;
}

uint8_t Mouse::speedLevel() {
    return selectedSpeedLevel;
}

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

bool Mouse::driveDistanceMm(float distanceMm) {
    long startTicksLeft = encoderTicksLeft;
    long startTicksRight = encoderTicksRight;
    float startHeading = currentAngleZ;
    const long targetTicks = max(1L, static_cast<long>(distanceMm * TICKS_PER_MM));
    bool completed = false;
    resetMotionController();
    
    while (true) {
        const long leftDistance = abs(encoderTicksLeft - startTicksLeft);
        const long rightDistance = abs(encoderTicksRight - startTicksRight);
        const long averageDistance = (leftDistance + rightDistance) / 2;
        if (averageDistance >= targetTicks) {
            completed = true;
            break;
        }

        float headingError = currentAngleZ - startHeading;

        const float GYRO_KP = 1.0f;
        float gyroCorrection = headingError * GYRO_KP;
        gyroCorrection = constrain(gyroCorrection, -30.0f, 30.0f);

        if (!mazeActive) break; 

        updateIR();
        if (ir_LF >= EMERGENCY_LF || ir_RF >= EMERGENCY_RF) {
            break;
        }
        if (wallFront()) {
            break;
        }
        float sideCorrection = 0.0f;
        if (wallLeft() && wallRight()) {
            const float leftError =
                (ir_L90 - LEFT_CENTER_TARGET) / LEFT_CENTER_TARGET;
            const float rightError =
                (ir_R90 - RIGHT_CENTER_TARGET) / RIGHT_CENTER_TARGET;
            const float sideError = rightError - leftError;

            // A positive error means the robot is closer to the right wall.
            // Reduce left-wheel speed and increase right-wheel speed to steer
            // away from that wall.
            sideCorrection = -SIDE_KP * sideError;
            sideCorrection = constrain(sideCorrection, -25.0f, 25.0f);
        } else if (wallLeft()) {
            // With only a left wall, steer away when the robot is too close
            // and toward it when the measured distance is too large.
            const float leftError =
                (ir_L90 - LEFT_CENTER_TARGET) / LEFT_CENTER_TARGET;
            sideCorrection = SIDE_KP * leftError;
            sideCorrection = constrain(sideCorrection, -25.0f, 25.0f);
        } else if (wallRight()) {
            // With only a right wall, use the opposite steering direction.
            const float rightError =
                (ir_R90 - RIGHT_CENTER_TARGET) / RIGHT_CENTER_TARGET;
            sideCorrection = -SIDE_KP * rightError;
            sideCorrection = constrain(sideCorrection, -25.0f, 25.0f);
        }
        lastSideCorrection = sideCorrection;

        const float totalCorrection = gyroCorrection + sideCorrection;
        const SpeedProfile& profile = SPEED_PROFILES[selectedSpeedLevel - 1];
        targetVelocityLeft = profile.straight + totalCorrection;
        targetVelocityRight = profile.straight - totalCorrection;

        runCoreKinematics();
        delay(2);
    }
    
    targetVelocityLeft = 0;
    targetVelocityRight = 0;
    Motors::setSpeeds(0, 0);
    resetMotionController();
    delay(100);
    return completed;
}

bool Mouse::driveOneCell() {
    return driveDistanceMm(CELL_DISTANCE_MM);
}

void Mouse::turn(float degreesToTurn) {
    float startAngle = currentAngleZ;
    const float requestedAngle =
        max(0.0f, abs(degreesToTurn) - TURN_ANGLE_COMPENSATION);
    const float turnDirection = degreesToTurn < 0.0f ? 1.0f : -1.0f;
    const unsigned long turnStartTime = millis();
    const unsigned long turnTimeout = 4000;

    resetMotionController();

    // Use a forward arc turn for the three-wheel chassis. The outer wheel
    // travels faster while the inner wheel continues slowly forward.
    if (degreesToTurn < 0.0f) {
        targetVelocityLeft = TURN_INNER_VELOCITY;
        targetVelocityRight = SPEED_PROFILES[selectedSpeedLevel - 1].turnOuter;
    } else {
        targetVelocityLeft = SPEED_PROFILES[selectedSpeedLevel - 1].turnOuter;
        targetVelocityRight = TURN_INNER_VELOCITY;
    }

    while (true) {
        if (!mazeActive) break; 
        if (millis() - turnStartTime >= turnTimeout) {
            break;
        }

        const float turnedAngle = turnDirection * (currentAngleZ - startAngle);
        const float remainingAngle = requestedAngle - turnedAngle;
        if (remainingAngle <= TURN_STOP_TOLERANCE) {
            break;
        }

        if (remainingAngle <= TURN_BRAKE_ANGLE) {
            if (degreesToTurn < 0.0f) {
                targetVelocityLeft = TURN_SLOW_INNER_VELOCITY;
                targetVelocityRight = SPEED_PROFILES[selectedSpeedLevel - 1].turnSlowOuter;
            } else {
                targetVelocityLeft = SPEED_PROFILES[selectedSpeedLevel - 1].turnSlowOuter;
                targetVelocityRight = TURN_SLOW_INNER_VELOCITY;
            }
        }

        runCoreKinematics();
        delay(2);
    }
    
    targetVelocityLeft = 0;
    targetVelocityRight = 0;

    // Apply the zero target through the velocity controller briefly so the
    // wheels actively brake before the next cell starts.
    const unsigned long brakeStart = millis();
    while (millis() - brakeStart < 120) {
        runCoreKinematics();
        delay(2);
    }
    Motors::setSpeeds(0, 0);
    resetMotionController();
    delay(100);
}
