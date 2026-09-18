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
    bool chooseNextCell(int currentX, int currentY, int& nextX, int& nextY);
};

struct Coordinate {
  int x;
  int y;
};