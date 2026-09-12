#pragma once
#include <Arduino.h>

class Motors {
public:
    static void begin() {
        // Set Motor Pins as Outputs
        pinMode(11, OUTPUT); // Left IN1
        pinMode(10, OUTPUT); // Left IN2
        pinMode(12, OUTPUT); // Right IN1
        pinMode(13, OUTPUT); // Right IN2
        
        // Ensure motors start stopped
        setSpeeds(0, 0);
    }

    static void setSpeeds(int leftSpeed, int rightSpeed) {
        // Constrain speeds for 8-bit PWM safety (-255 to 255)
        leftSpeed = constrain(leftSpeed, -255, 255);
        rightSpeed = constrain(rightSpeed, -255, 255);

        // --- Left Motor (Pins 11, 10) ---
        if (leftSpeed > 0) {
            analogWrite(11, leftSpeed);
            analogWrite(10, 0);
        } else if (leftSpeed < 0) {
            analogWrite(11, 0);
            analogWrite(10, -leftSpeed);
        } else {
            analogWrite(11, 0);
            analogWrite(10, 0);
        }

        // --- Right Motor (Pins 12, 13) ---
        if (rightSpeed > 0) {
            analogWrite(12, rightSpeed);
            analogWrite(13, 0);
        } else if (rightSpeed < 0) {
            analogWrite(12, 0);
            analogWrite(13, -rightSpeed);
        } else {
            analogWrite(12, 0);
            analogWrite(13, 0);
        }
    }
};