// lib/Algorithm/MazeMap.h
#pragma once

// 1. Declare the variables using 'extern'
extern int currentMazeX;
extern int currentMazeY;

// Declare a function to use them
void updatePosition(int x, int y);

struct MazeCell {
  bool wallNorth, wallEast, wallSouth, wallWest;
  bool visited;
  int distance;
};

class MazeMap {
  private:
    MazeCell** grid; // The raw PSRAM pointer is locked down as private!
    int size;

  public:
    // Constructor: Allocates memory
    MazeMap(int mazeSize);

    // Destructor: Frees memory to prevent leaks
    ~MazeMap();

    // Safe Accessor: Returns a pointer to a specific cell
    MazeCell* getCell(int x, int y);
};