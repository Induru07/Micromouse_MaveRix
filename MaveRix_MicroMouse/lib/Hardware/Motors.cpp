// lib/Hardware/Motors.cpp
#include "Motors.h"

volatile long encoderTicksLeft = 0;
volatile long encoderTicksRight = 0;

void IRAM_ATTR isr_EncoderLeft() {
  if (digitalRead(ENC_LEFT_C2) == HIGH) encoderTicksLeft++;
  else encoderTicksLeft--;
}

void IRAM_ATTR isr_EncoderRight() {
  if (digitalRead(ENC_RIGHT_C2) == HIGH) encoderTicksRight++;
  else encoderTicksRight--;
}

void Motors::begin() {
  pinMode(MOT_LEFT_IN1, OUTPUT); pinMode(MOT_LEFT_IN2, OUTPUT);
  pinMode(MOT_RIGHT_IN1, OUTPUT); pinMode(MOT_RIGHT_IN2, OUTPUT);
  setSpeeds(0, 0);

  pinMode(ENC_LEFT_C1, INPUT_PULLUP); pinMode(ENC_LEFT_C2, INPUT_PULLUP);
  pinMode(ENC_RIGHT_C1, INPUT_PULLUP); pinMode(ENC_RIGHT_C2, INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(ENC_LEFT_C1), isr_EncoderLeft, RISING);
  attachInterrupt(digitalPinToInterrupt(ENC_RIGHT_C1), isr_EncoderRight, RISING);
}

void Motors::setSpeeds(int leftSpeed, int rightSpeed) {
  leftSpeed = constrain(leftSpeed, -255, 255);
  rightSpeed = constrain(rightSpeed, -255, 255);

  // --- Left Motor ---
  if (leftSpeed > 0) {
    analogWrite(MOT_LEFT_IN1, leftSpeed);
    analogWrite(MOT_LEFT_IN2, 0);
  } else if (leftSpeed < 0) {
    analogWrite(MOT_LEFT_IN1, 0);
    analogWrite(MOT_LEFT_IN2, abs(leftSpeed));
  } else {
    analogWrite(MOT_LEFT_IN1, 0);
    analogWrite(MOT_LEFT_IN2, 0);
  }

  // --- Right Motor ---
  if (rightSpeed > 0) {
    analogWrite(MOT_RIGHT_IN1, rightSpeed);
    analogWrite(MOT_RIGHT_IN2, 0);
  } else if (rightSpeed < 0) {
    analogWrite(MOT_RIGHT_IN1, 0);
    analogWrite(MOT_RIGHT_IN2, abs(rightSpeed));
  } else {
    analogWrite(MOT_RIGHT_IN1, 0);
    analogWrite(MOT_RIGHT_IN2, 0);
  }
}

void Motors::resetEncoders() {
  encoderTicksLeft = 0;
  encoderTicksRight = 0;
}