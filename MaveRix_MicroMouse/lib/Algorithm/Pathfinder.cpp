// lib/Algorithm/Pathfinder.cpp
#include "Pathfinder.h"
#include <Arduino.h>

void calculateNextMove(MazeTracker* tracker) {
  // We use the arrow operator (->) to access functions through a pointer
  int x = tracker->getX();
  int y = tracker->getY();
  
  Serial.print("Calculating move from X: ");
  Serial.println(x);
  
  // Safe update!
  tracker->turnRight(); 
}