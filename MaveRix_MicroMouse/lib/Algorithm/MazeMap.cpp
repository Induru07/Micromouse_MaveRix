#include "MazeMap.h"
#include <cstdlib> // Gives the PC compiler the free() and malloc() commands

#ifdef ARDUINO
#include <Arduino.h>
#endif

MazeMap::MazeMap(int mazeSize) {
  size = mazeSize;
  
#ifdef ARDUINO
  // --- 1. ESP32 HARDWARE MODE: Allocate to 8MB PSRAM ---
  grid = (MazeCell**) ps_malloc(size * sizeof(MazeCell*));
  for (int i = 0; i < size; i++) {
    grid[i] = (MazeCell*) ps_malloc(size * sizeof(MazeCell));
  }
#else
  // --- 2. SIMULATOR MODE: Allocate to PC Standard RAM ---
  grid = (MazeCell**) malloc(size * sizeof(MazeCell*));
  for (int i = 0; i < size; i++) {
    grid[i] = (MazeCell*) malloc(size * sizeof(MazeCell));
  }
#endif

  // --- 3. Initialize default values ---
  for (int i = 0; i < size; i++) {
    for (int j = 0; j < size; j++) {
      grid[i][j].wallNorth = false;
      grid[i][j].wallEast  = false;
      grid[i][j].wallSouth = false;
      grid[i][j].wallWest  = false;
      grid[i][j].visited   = false;
      grid[i][j].distance  = 255;
    }
  }
}

MazeMap::~MazeMap() {
  for (int i = 0; i < size; i++) {
    free(grid[i]); // Free each column
  }
  free(grid);      // Free the row pointers
}

MazeCell* MazeMap::getCell(int x, int y) {
  if (x >= 0 && x < size && y >= 0 && y < size) {
    return &grid[x][y];
  }
  return nullptr; 
}