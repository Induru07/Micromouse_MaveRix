// =============================================================================
//  lib/Motion/Motors.cpp
//  Raw PWM generation, hardware encoder ISR, velocity measurement.
//  MaveRix Micromouse 2  —  ESP32-S3
// =============================================================================
#include "Motors.h"

// ---------------------------------------------------------------------------
//  PLACEHOLDER — replace with your measured value
//  Example: wheel Ø 10 mm → circumference 31.416 mm, 360-CPR encoder
//           TICKS_PER_MM = 360 / 31.416 ≈ 11.459
// ---------------------------------------------------------------------------
const float TICKS_PER_MM = 1.0f;  // <<< SET THIS

// ---------------------------------------------------------------------------
//  LEDC PWM channels  (ESP32-S3 has 8 channels, 0–7)
// ---------------------------------------------------------------------------
static const uint8_t CH_L1 = 0;
static const uint8_t CH_L2 = 1;
static const uint8_t CH_R1 = 2;
static const uint8_t CH_R2 = 3;
static const uint32_t PWM_FREQ = 20000;   // 20 kHz — above audible range
static const uint8_t  PWM_RES  = 8;       // 0–255

// ---------------------------------------------------------------------------
//  Encoder tick counters (volatile — updated inside ISRs)
// ---------------------------------------------------------------------------
static volatile long leftTicks  = 0;
static volatile long rightTicks = 0;

// Snapshot used for velocity calculation
static long prevLeftTicks  = 0;
static long prevRightTicks = 0;

// ---------------------------------------------------------------------------
//  Encoder ISRs  (channel-A rising edge + direction from channel-B)
// ---------------------------------------------------------------------------
static void IRAM_ATTR leftEncoderISR() {
    if (digitalRead(L_ENC2)) {
        leftTicks++;
    } else {
        leftTicks--;
    }
}

static void IRAM_ATTR rightEncoderISR() {
    // Right motor is mirrored; swap direction sense if needed.
    if (digitalRead(R_ENC2)) {
        rightTicks--;
    } else {
        rightTicks++;
    }
}

// ---------------------------------------------------------------------------
//  Initialisation
// ---------------------------------------------------------------------------
void motorsInit() {
    // --- LEDC PWM setup (ESP-IDF ≥ 5.x API via Arduino-ESP32 ≥ 3.x) ---
    ledcAttach(L_IN1, PWM_FREQ, PWM_RES);
    ledcAttach(L_IN2, PWM_FREQ, PWM_RES);
    ledcAttach(R_IN1, PWM_FREQ, PWM_RES);
    ledcAttach(R_IN2, PWM_FREQ, PWM_RES);

    // --- Encoder pins ---
    pinMode(L_ENC1, INPUT_PULLUP);
    pinMode(L_ENC2, INPUT_PULLUP);
    pinMode(R_ENC1, INPUT_PULLUP);
    pinMode(R_ENC2, INPUT_PULLUP);

    attachInterrupt(digitalPinToInterrupt(L_ENC1), leftEncoderISR,  RISING);
    attachInterrupt(digitalPinToInterrupt(R_ENC1), rightEncoderISR, RISING);
}

// ---------------------------------------------------------------------------
//  Motor drive helpers
// ---------------------------------------------------------------------------
void setLeftMotor(int pwm) {
    pwm = constrain(pwm, -255, 255);
    if (pwm >= 0) {
        ledcWrite(L_IN1, pwm);
        ledcWrite(L_IN2, 0);
    } else {
        ledcWrite(L_IN1, 0);
        ledcWrite(L_IN2, -pwm);
    }
}

void setRightMotor(int pwm) {
    pwm = constrain(pwm, -255, 255);
    if (pwm >= 0) {
        ledcWrite(R_IN1, pwm);
        ledcWrite(R_IN2, 0);
    } else {
        ledcWrite(R_IN1, 0);
        ledcWrite(R_IN2, -pwm);
    }
}

void motorsStop() {
    ledcWrite(L_IN1, 0);
    ledcWrite(L_IN2, 0);
    ledcWrite(R_IN1, 0);
    ledcWrite(R_IN2, 0);
}

void motorsBrake() {
    ledcWrite(L_IN1, 255);
    ledcWrite(L_IN2, 255);
    ledcWrite(R_IN1, 255);
    ledcWrite(R_IN2, 255);
}

// ---------------------------------------------------------------------------
//  Encoder access
// ---------------------------------------------------------------------------
long getLeftTicks() {
    noInterrupts();
    long t = leftTicks;
    interrupts();
    return t;
}

long getRightTicks() {
    noInterrupts();
    long t = rightTicks;
    interrupts();
    return t;
}

void resetEncoders() {
    noInterrupts();
    leftTicks  = 0;
    rightTicks = 0;
    interrupts();
    prevLeftTicks  = 0;
    prevRightTicks = 0;
}

// ---------------------------------------------------------------------------
//  Velocity (mm/s)
// ---------------------------------------------------------------------------
float getLeftVelocity(float dt) {
    long cur = getLeftTicks();
    long delta = cur - prevLeftTicks;
    prevLeftTicks = cur;
    if (dt <= 0.0f) return 0.0f;
    return (delta / TICKS_PER_MM) / dt;       // mm/s
}

float getRightVelocity(float dt) {
    long cur = getRightTicks();
    long delta = cur - prevRightTicks;
    prevRightTicks = cur;
    if (dt <= 0.0f) return 0.0f;
    return (delta / TICKS_PER_MM) / dt;       // mm/s
}
