// lib/Hardware/Mouse.h
#pragma once

class Mouse {
  public:
    static bool wallFront();
    static bool wallRight();
    static bool wallLeft();
    
    static void moveForward();
    static void turnRight();
    static void turnLeft();
};