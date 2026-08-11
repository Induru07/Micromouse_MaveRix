// lib/Algorithm/FloodFill.h
#pragma once
#include "MazeMap.h"

class FloodFill {
  private:
    MazeMap* map; // Stores a pointer to the main map

  public:
    // Constructor requires the map pointer
    FloodFill(MazeMap* sharedMap);
    
    void calculateDistances();
};

struct Coordinate {
  int x;
  int y;
};