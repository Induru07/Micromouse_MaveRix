#include "MazeMap.h"
#include <cstdlib> // Gives the PC compiler the free() and malloc() commands

#ifdef ARDUINO
#include <Arduino.h>
#endif

MazeMap::MazeMap(int mazeSize) {
  size = mazeSize;

  // Keep heap allocation simple and portable. This board does not have PSRAM,
  // so using ps_malloc() here can produce invalid pointers and a StoreProhibited
  // crash on startup.
  grid = (MazeCell**) malloc(size * sizeof(MazeCell*));
  if (grid == nullptr) {
    size = 0;
    return;
  }

  for (int i = 0; i < size; i++) {
    grid[i] = (MazeCell*) malloc(size * sizeof(MazeCell));
    if (grid[i] == nullptr) {
      for (int j = 0; j < i; j++) {
        free(grid[j]);
      }
      free(grid);
      grid = nullptr;
      size = 0;
      return;
    }
  }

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
  if (grid == nullptr || size <= 0) {
    return;
  }

  for (int i = 0; i < size; i++) {
    free(grid[i]);
  }
  free(grid);
}

MazeCell* MazeMap::getCell(int x, int y) {
  if (grid == nullptr || size <= 0) {
    return nullptr;
  }

  if (x >= 0 && x < size && y >= 0 && y < size) {
    return &grid[x][y];
  }

  return nullptr;
}