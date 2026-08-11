// lib/Algorithm/FloodFill.cpp
#ifdef ARDUINO
#include <Arduino.h>
#endif

#include "FloodFill.h"




#include "FloodFill.h"
FloodFill::FloodFill(MazeMap* sharedMap) {
  map = sharedMap;
}

void FloodFill::calculateDistances() {
  // 1. Reset all cells to 255 (Unreachable)
  for (int x = 0; x < 16; x++) {
    for (int y = 0; y < 16; y++) {
      map->getCell(x, y)->distance = 255;
    }
  }

  // 2. Create the ultra-fast static array Queue
  Coordinate queue[256];
  int head = 0; // Where we are reading from
  int tail = 0; // Where we are writing to

  // 3. Define the center cells (The Goal)
  Coordinate centerCells[4] = {{7, 7}, {7, 8}, {8, 7}, {8, 8}};
  
  // 4. Push the goals into the queue and set their distance to 0
  for (int i = 0; i < 4; i++) {
    map->getCell(centerCells[i].x, centerCells[i].y)->distance = 0;
    queue[tail] = centerCells[i];
    tail++;
  }

  // 5. Run the Flood Fill
  while (head < tail) {
    // Pop the front cell off the queue
    Coordinate current = queue[head];
    head++;

    MazeCell* currentCell = map->getCell(current.x, current.y);
    int currentDist = currentCell->distance;

    // --- CHECK NORTH ---
    // If there is no North wall, and we aren't at the top edge
    if (!currentCell->wallNorth && current.y < 15) {
      MazeCell* neighborN = map->getCell(current.x, current.y + 1);
      // If the neighbor hasn't been evaluated yet
      if (neighborN->distance == 255) {
        neighborN->distance = currentDist + 1; // It is 1 step further away
        queue[tail] = {current.x, current.y + 1}; // Push to queue
        tail++;
      }
    }

    // --- CHECK EAST ---
    if (!currentCell->wallEast && current.x < 15) {
      MazeCell* neighborE = map->getCell(current.x + 1, current.y);
      if (neighborE->distance == 255) {
        neighborE->distance = currentDist + 1;
        queue[tail] = {current.x + 1, current.y};
        tail++;
      }
    }

    // --- CHECK SOUTH ---
    if (!currentCell->wallSouth && current.y > 0) {
      MazeCell* neighborS = map->getCell(current.x, current.y - 1);
      if (neighborS->distance == 255) {
        neighborS->distance = currentDist + 1;
        queue[tail] = {current.x, current.y - 1};
        tail++;
      }
    }

    // --- CHECK WEST ---
    if (!currentCell->wallWest && current.x > 0) {
      MazeCell* neighborW = map->getCell(current.x - 1, current.y);
      if (neighborW->distance == 255) {
        neighborW->distance = currentDist + 1;
        queue[tail] = {current.x - 1, current.y};
        tail++;
      }
    }
  }
}