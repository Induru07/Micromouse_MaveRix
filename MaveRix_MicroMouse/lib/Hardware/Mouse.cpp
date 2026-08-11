// lib/Hardware/Mouse.cpp
#include "Mouse.h"

// ==========================================
// 1. HARDWARE MODE (Compiling for ESP32-S3)
// ==========================================
#ifdef ARDUINO
#include <Arduino.h>

bool Mouse::wallFront() {
  // Read your physical IR sensor pin
  return (analogRead(10) > 2000); 
}

bool Mouse::wallRight() {
  return (analogRead(11) > 2000);
}

bool Mouse::wallLeft() {
  return (analogRead(12) > 2000);
}

void Mouse::moveForward() {
  // In the future, this will call your motor PID loop
  // Motors_DriveForward(180.0);
}

void Mouse::turnRight() {
  // Motors_TurnRight90();
}

void Mouse::turnLeft() {
  // Motors_TurnLeft90();
}

// ==========================================
// 2. SIMULATOR MODE (Compiling in MMS)
// ==========================================
#else

#include "API.h" // The Mackorone MMS API file

bool Mouse::wallFront() {
  return API::wallFront(); 
}

bool Mouse::wallRight() {
  return API::wallRight();
}

bool Mouse::wallLeft() {
  return API::wallLeft();
}

void Mouse::moveForward() {
  API::moveForward();
}

void Mouse::turnRight() {
  API::turnRight();
}

void Mouse::turnLeft() {
  API::turnLeft();
}

#endif