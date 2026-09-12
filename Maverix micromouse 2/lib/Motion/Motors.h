// =============================================================================
//  lib/Motion/Motors.h
//  Raw PWM generation, encoder ISR attachment, and velocity measurement.
//  MaveRix Micromouse 2  —  ESP32-S3
// =============================================================================
#ifndef MOTORS_H
#define MOTORS_H

#include <Arduino.h>

// ---------------------------------------------------------------------------
//  Pin Definitions
// ---------------------------------------------------------------------------
// Left Motor
#define L_IN1  11
#define L_IN2  10
#define L_ENC1 48
#define L_ENC2 47

// Right Motor
#define R_IN1  12
#define R_IN2  13
#define R_ENC1 18
#define R_ENC2 21

// ---------------------------------------------------------------------------
//  Encoder & Kinematics
// ---------------------------------------------------------------------------
// *** PLACEHOLDER — set this to (wheel_circumference_mm / encoder_CPR) ***
// Example: 31.4159 mm circumference / 360 CPR = 0.08727 mm per tick
extern const float TICKS_PER_MM;          // ticks required to travel 1 mm

// ---------------------------------------------------------------------------
//  Public API
// ---------------------------------------------------------------------------

/// Initialise motor GPIO and attach encoder interrupts.
void motorsInit();

/// Set raw PWM duty for the left motor.  Positive = forward.
/// @param pwm  –255 … +255
void setLeftMotor(int pwm);

/// Set raw PWM duty for the right motor.  Positive = forward.
/// @param pwm  –255 … +255
void setRightMotor(int pwm);

/// Kill both motors immediately (coast stop).
void motorsStop();

/// Brake both motors (short-brake).
void motorsBrake();

/// Return accumulated encoder ticks since last reset (signed).
long getLeftTicks();
long getRightTicks();

/// Reset the tick counters to zero.
void resetEncoders();

/// Compute instantaneous velocity in mm / s for each side.
/// Call this once per control loop tick (dt in seconds).
float getLeftVelocity(float dt);
float getRightVelocity(float dt);

#endif // MOTORS_H
