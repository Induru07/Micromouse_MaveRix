// lib/Algorithm/FloodFill.cpp
#ifdef ARDUINO
#include <Arduino.h>
#endif

#include "FloodFill.h"

FloodFill::FloodFill(MazeMap* sharedMap) {
  map = sharedMap;
}

void FloodFill::calculateDistances() {
  // 1. Reset all cells to 255 (Unreachable)
  for (int x = 0; x < 16; x++) {
    for (int y = 0; y < 16; y++) {
      MazeCell* cell = map->getCell(x, y);
      if (cell != nullptr) {
        cell->distance = 255;
      }
    }
  }

  // 2. Create the ultra-fast static array Queue
  Coordinate queue[256];
  int head = 0;
  int tail = 0;

  // 3. Define the center cells (The Goal)
  Coordinate centerCells[4] = {{7, 7}, {7, 8}, {8, 7}, {8, 8}};

  // 4. Push the goals into the queue and set their distance to 0
  for (int i = 0; i < 4; i++) {
    MazeCell* cell = map->getCell(centerCells[i].x, centerCells[i].y);
    if (cell != nullptr) {
      cell->distance = 0;
      queue[tail] = centerCells[i];
      tail++;
    }
  }

  // 5. Run the Flood Fill
  while (head < tail) {
    Coordinate current = queue[head];
    head++;

    MazeCell* currentCell = map->getCell(current.x, current.y);
    if (currentCell == nullptr) {
      continue;
    }
    int currentDist = currentCell->distance;

    if (!currentCell->wallNorth && current.y < 15) {
      MazeCell* neighborN = map->getCell(current.x, current.y + 1);
      if (neighborN != nullptr && neighborN->distance == 255) {
        neighborN->distance = currentDist + 1;
        queue[tail] = {current.x, current.y + 1};
        tail++;
      }
    }

    if (!currentCell->wallEast && current.x < 15) {
      MazeCell* neighborE = map->getCell(current.x + 1, current.y);
      if (neighborE != nullptr && neighborE->distance == 255) {
        neighborE->distance = currentDist + 1;
        queue[tail] = {current.x + 1, current.y};
        tail++;
      }
    }

    if (!currentCell->wallSouth && current.y > 0) {
      MazeCell* neighborS = map->getCell(current.x, current.y - 1);
      if (neighborS != nullptr && neighborS->distance == 255) {
        neighborS->distance = currentDist + 1;
        queue[tail] = {current.x, current.y - 1};
        tail++;
      }
    }

    if (!currentCell->wallWest && current.x > 0) {
      MazeCell* neighborW = map->getCell(current.x - 1, current.y);
      if (neighborW != nullptr && neighborW->distance == 255) {
        neighborW->distance = currentDist + 1;
        queue[tail] = {current.x - 1, current.y};
        tail++;
      }
    }
  }
}

bool FloodFill::chooseNextCell(int currentX, int currentY, int& nextX, int& nextY) {
  MazeCell* currentCell = map->getCell(currentX, currentY);
  if (currentCell == nullptr) {
    return false;
  }

  calculateDistances();
  const int currentDistance = currentCell->distance;
  int bestDistance = 9999;
  bool foundMove = false;
  nextX = currentX;
  nextY = currentY;

  const int dx[4] = {0, 1, 0, -1};
  const int dy[4] = {1, 0, -1, 0};

  for (int direction = 0; direction < 4; direction++) {
    const int nx = currentX + dx[direction];
    const int ny = currentY + dy[direction];
    if (nx < 0 || nx >= 16 || ny < 0 || ny >= 16) {
      continue;
    }

    MazeCell* neighbor = map->getCell(nx, ny);
    if (neighbor == nullptr) {
      continue;
    }

    bool blocked = false;
    switch (direction) {
      case 0: blocked = currentCell->wallNorth; break;
      case 1: blocked = currentCell->wallEast; break;
      case 2: blocked = currentCell->wallSouth; break;
      case 3: blocked = currentCell->wallWest; break;
    }

    if (blocked) {
      continue;
    }

    if (neighbor->distance < bestDistance ||
        (neighbor->distance == bestDistance && neighbor->distance < currentDistance)) {
      bestDistance = neighbor->distance;
      nextX = nx;
      nextY = ny;
      foundMove = true;
    }
  }

  return foundMove;
}