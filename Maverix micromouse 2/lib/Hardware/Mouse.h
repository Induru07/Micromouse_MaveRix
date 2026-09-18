// =============================================================================
//  lib/Hardware/Mouse.h
//  Hardware Abstraction Layer — wall sensing, movement primitives.
//  MaveRix Micromouse 2  —  ESP32-S3
// =============================================================================
#ifndef MOUSE_H
#define MOUSE_H

#include <Arduino.h>

// ---------------------------------------------------------------------------
//  IR Sensor Pins
// ---------------------------------------------------------------------------
// Emitters (digital, always HIGH during operation)
#define IR_EMIT_1  14
#define IR_EMIT_2  15
#define IR_EMIT_3  16
#define IR_EMIT_4  17

// Receivers (analog)
#define IR_RIGHT90    4
#define IR_FRONT_R    5
#define IR_FRONT_L    6
#define IR_LEFT90     7

// Wall detection threshold
#define WALL_THRESHOLD 2000

// ---------------------------------------------------------------------------
//  Gyroscope (MPU6050 clone — raw Wire.h)
// ---------------------------------------------------------------------------
#define GYRO_SDA     9
#define GYRO_SCL     8
#define MPU_ADDR     0x68          // I2C device address (clone responds 0x72 to WHO_AM_I)

// ---------------------------------------------------------------------------
//  Tuned Parameters (defaults — overridable via Wi-Fi dashboard)
// ---------------------------------------------------------------------------
extern float Kp_motor;
extern float Ki_motor;
extern float Kd_motor;
extern float Kp_gyro;
extern float targetSpeed;          // mm/s

// ---------------------------------------------------------------------------
//  Movement Cell Size (mm)  — adjust to your maze
// ---------------------------------------------------------------------------
#define CELL_SIZE_MM  180.0f

// ---------------------------------------------------------------------------
//  Public API
// ---------------------------------------------------------------------------

/// Initialise IR emitters, gyroscope (raw I2C), and internal state.
void mouseInit();

/// Read the gyroscope Z-axis angular rate (°/s) using raw register access.
float readGyroZ();

/// Integrate the gyroscope heading.  Call once per control tick.
/// @param dt  loop period in seconds
void updateHeading(float dt);

/// Get the accumulated heading angle (degrees, CW positive).
float getHeading();

/// Reset heading integrator to 0.
void resetHeading();

// --- Wall queries -----------------------------------------------------------
bool wallRight();
bool wallLeft();
bool wallFront();

/// Return raw analog reading for a specific receiver pin.
int  readIR(uint8_t pin);

// --- Movement primitives (blocking but internally non-blocking) -------------

/// Drive forward exactly one cell (CELL_SIZE_MM).
/// Uses PID speed control and gyro heading correction internally.
void driveOneCell();

/// In-place pivot turn by the given signed angle (degrees).
/// Positive = clockwise,  Negative = counter-clockwise.
void turn(float degrees);

#endif // MOUSE_H
