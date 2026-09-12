// =============================================================================
//  lib/Hardware/Mouse.cpp
//  Hardware Abstraction Layer — IR sensing, raw MPU6050 gyro, movement.
//  MaveRix Micromouse 2  —  ESP32-S3
// =============================================================================
#include "Mouse.h"
#include "Motors.h"
#include <Wire.h>

// ---------------------------------------------------------------------------
//  Tuned PID / kinematics defaults (writable — Wi-Fi dashboard can change)
// ---------------------------------------------------------------------------
float Kp_motor    = 0.4f;
float Ki_motor    = 0.09f;
float Kd_motor    = 0.0f;
float Kp_gyro     = 3.0f;
float targetSpeed = 200.0f;          // mm/s

// ---------------------------------------------------------------------------
//  Gyro calibration & heading state
// ---------------------------------------------------------------------------
static float gyroZoffset = 0.0f;     // bias measured at startup
static float heading     = 0.0f;     // accumulated heading (degrees, CW+)

// ---------------------------------------------------------------------------
//  Raw MPU6050 I2C helpers
// ---------------------------------------------------------------------------
static void mpuWriteReg(uint8_t reg, uint8_t val) {
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(reg);
    Wire.write(val);
    Wire.endTransmission();
}

static uint8_t mpuReadReg(uint8_t reg) {
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(reg);
    Wire.endTransmission(false);
    Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)1);
    return Wire.read();
}

static int16_t mpuReadWord(uint8_t regH) {
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(regH);
    Wire.endTransmission(false);
    Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)2);
    int16_t val = (int16_t)(Wire.read() << 8 | Wire.read());
    return val;
}

// ---------------------------------------------------------------------------
//  Gyro calibration — average N samples at rest
// ---------------------------------------------------------------------------
static void calibrateGyro(int samples = 500) {
    long sum = 0;
    for (int i = 0; i < samples; i++) {
        sum += mpuReadWord(0x47);     // GYRO_ZOUT_H
        delay(2);
    }
    gyroZoffset = (float)sum / (float)samples;
    Serial.printf("[Gyro] Z-offset calibrated: %.2f\n", gyroZoffset);
}

// ---------------------------------------------------------------------------
//  mouseInit()
// ---------------------------------------------------------------------------
void mouseInit() {
    // ---- IR emitters: always ON during operation ----
    pinMode(IR_EMIT_1, OUTPUT);  digitalWrite(IR_EMIT_1, HIGH);
    pinMode(IR_EMIT_2, OUTPUT);  digitalWrite(IR_EMIT_2, HIGH);
    pinMode(IR_EMIT_3, OUTPUT);  digitalWrite(IR_EMIT_3, HIGH);
    pinMode(IR_EMIT_4, OUTPUT);  digitalWrite(IR_EMIT_4, HIGH);

    // ---- IR receivers: analog input ----
    pinMode(IR_RIGHT90,  INPUT);
    pinMode(IR_FRONT_R,  INPUT);
    pinMode(IR_FRONT_L,  INPUT);
    pinMode(IR_LEFT90,   INPUT);

    // ---- MPU6050 clone — raw I2C init (bypass WHO_AM_I) ----
    Wire.begin(GYRO_SDA, GYRO_SCL, 400000);   // 400 kHz fast-mode

    // Wake up the chip: clear SLEEP bit in PWR_MGMT_1 (0x6B)
    mpuWriteReg(0x6B, 0x00);
    delay(50);

    // Optionally verify the clone's WHO_AM_I for debug (expect 0x72)
    uint8_t whoami = mpuReadReg(0x75);
    Serial.printf("[Gyro] WHO_AM_I = 0x%02X (clone expects 0x72)\n", whoami);

    // Set gyro full-scale range: ±500 °/s  →  GYRO_CONFIG (0x1B) = 0x08
    mpuWriteReg(0x1B, 0x08);

    // Set DLPF to ~42 Hz bandwidth: CONFIG (0x1A) = 0x03
    mpuWriteReg(0x1A, 0x03);

    // Calibrate at rest
    calibrateGyro();
}

// ---------------------------------------------------------------------------
//  Gyro reading
// ---------------------------------------------------------------------------
float readGyroZ() {
    // Raw value from GYRO_ZOUT_H (0x47) & GYRO_ZOUT_L (0x48)
    int16_t raw = mpuReadWord(0x47);
    // ±500 °/s → sensitivity = 65.5 LSB/(°/s)
    return ((float)raw - gyroZoffset) / 65.5f;
}

void updateHeading(float dt) {
    float rate = readGyroZ();          // °/s
    heading += rate * dt;
}

float getHeading()  { return heading;  }
void  resetHeading(){ heading = 0.0f;  }

// ---------------------------------------------------------------------------
//  Wall detection
// ---------------------------------------------------------------------------
int readIR(uint8_t pin) {
    return analogRead(pin);
}

bool wallRight() {
    return analogRead(IR_RIGHT90) > WALL_THRESHOLD;
}

bool wallLeft() {
    return analogRead(IR_LEFT90) > WALL_THRESHOLD;
}

bool wallFront() {
    int fr = analogRead(IR_FRONT_R);
    int fl = analogRead(IR_FRONT_L);
    return (fr > WALL_THRESHOLD) || (fl > WALL_THRESHOLD);
}

// ---------------------------------------------------------------------------
//  PID controller state (internal to movement primitives)
// ---------------------------------------------------------------------------
static float pidIntL = 0, pidIntR = 0;
static float pidPrevErrL = 0, pidPrevErrR = 0;

static void resetPID() {
    pidIntL = pidIntR = 0;
    pidPrevErrL = pidPrevErrR = 0;
}

static int computePID(float setpoint, float measured, float &integral,
                       float &prevErr, float dt) {
    float err  = setpoint - measured;
    integral  += err * dt;
    float dErr = (dt > 0) ? (err - prevErr) / dt : 0;
    prevErr    = err;
    float out  = Kp_motor * err + Ki_motor * integral + Kd_motor * dErr;
    return (int)constrain(out, -255, 255);
}

// ---------------------------------------------------------------------------
//  driveOneCell()  —  drive forward CELL_SIZE_MM using PID + gyro assist
// ---------------------------------------------------------------------------
void driveOneCell() {
    resetEncoders();
    resetHeading();
    resetPID();

    float ticksTarget = CELL_SIZE_MM * TICKS_PER_MM;

    unsigned long prevUs = micros();

    while (true) {
        unsigned long nowUs = micros();
        float dt = (nowUs - prevUs) / 1e6f;
        if (dt < 0.020f) continue;            // 50 Hz gate
        prevUs = nowUs;

        // --- Distance check ---
        float avgTicks = (getLeftTicks() + getRightTicks()) / 2.0f;
        if (avgTicks >= ticksTarget) break;

        // --- Velocities ---
        float vL = getLeftVelocity(dt);
        float vR = getRightVelocity(dt);

        // --- Gyro correction ---
        updateHeading(dt);
        float gyroCor = Kp_gyro * getHeading();   // steer to keep heading 0

        // --- PID outputs ---
        float spL = targetSpeed + gyroCor;
        float spR = targetSpeed - gyroCor;

        int pwmL = computePID(spL, vL, pidIntL, pidPrevErrL, dt);
        int pwmR = computePID(spR, vR, pidIntR, pidPrevErrR, dt);

        setLeftMotor(pwmL);
        setRightMotor(pwmR);

        // Yield to WiFi / BLE FreeRTOS tasks
        yield();
    }

    motorsBrake();
    delay(50);           // small settle
    motorsStop();
}

// ---------------------------------------------------------------------------
//  turn()  —  in-place pivot by 'degrees' using gyro feedback
// ---------------------------------------------------------------------------
void turn(float degrees) {
    resetHeading();

    // Turn speed PWM — fixed
    const int turnPWM = 120;

    unsigned long prevUs = micros();

    while (true) {
        unsigned long nowUs = micros();
        float dt = (nowUs - prevUs) / 1e6f;
        if (dt < 0.020f) continue;             // 50 Hz gate
        prevUs = nowUs;

        updateHeading(dt);

        float error = degrees - getHeading();

        // Done when within ±1.5°
        if (fabsf(error) < 1.5f) break;

        if (error > 0) {
            // Turn clockwise: left forward, right backward
            setLeftMotor(turnPWM);
            setRightMotor(-turnPWM);
        } else {
            // Turn counter-clockwise
            setLeftMotor(-turnPWM);
            setRightMotor(turnPWM);
        }

        yield();
    }

    motorsBrake();
    delay(50);
    motorsStop();
}
