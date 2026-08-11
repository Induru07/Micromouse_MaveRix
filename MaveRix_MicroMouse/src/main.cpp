#include <iostream>
#include <string>
#include "../lib/Hardware/Mouse.h"
#include "../lib/Algorithm/FloodFill.h"
#include "../lib/Algorithm/MazeMap.h"

int x = 0;
int y = 0;
int heading = 0; // 0 = North, 1 = East, 2 = South, 3 = West

// Helper function to print directions easily
std::string getHeadingName(int h) {
    if (h == 0) return "NORTH";
    if (h == 1) return "EAST";
    if (h == 2) return "SOUTH";
    if (h == 3) return "WEST";
    return "UNKNOWN";
}

// Calculates how bad a turn is (0 = Straight, 1 = Left/Right, 2 = U-Turn)
int getTurnPenalty(int currentHeading, int targetHeading) {
    int turn = (targetHeading - currentHeading + 4) % 4;
    if (turn == 0) return 0; // Going straight is best
    if (turn == 1 || turn == 3) return 1; // Left or Right turns are okay
    return 2; // U-Turns are the absolute worst
}

void updateMapWalls(MazeMap* maze) {
  MazeCell* current = maze->getCell(x, y);
  current->visited = true;

  std::cerr << "====================================" << std::endl;
  std::cerr << "[STATE] Arrived at Cell (" << x << ", " << y << ") facing " << getHeadingName(heading) << std::endl;

  bool front = Mouse::wallFront();
  bool right = Mouse::wallRight();
  bool left  = Mouse::wallLeft();

  std::cerr << "[SENSOR] Hardware Reading -> Front: " << front << " | Right: " << right << " | Left: " << left << std::endl;

  // NEW: A smart helper to draw walls on BOTH sides of the barrier
  auto setWall = [&](int cx, int cy, int dir) {
    if (dir == 0) { // North
        maze->getCell(cx, cy)->wallNorth = true;
        if (cy < 15) maze->getCell(cx, cy + 1)->wallSouth = true;
    } else if (dir == 1) { // East
        maze->getCell(cx, cy)->wallEast = true;
        if (cx < 15) maze->getCell(cx + 1, cy)->wallWest = true;
    } else if (dir == 2) { // South
        maze->getCell(cx, cy)->wallSouth = true;
        if (cy > 0) maze->getCell(cx, cy - 1)->wallNorth = true;
    } else if (dir == 3) { // West
        maze->getCell(cx, cy)->wallWest = true;
        if (cx > 0) maze->getCell(cx - 1, cy)->wallEast = true;
    }
  };

  // Apply the symmetric walls based on our heading
  if (heading == 0) { // Facing North
    if (front) setWall(x, y, 0);
    if (right) setWall(x, y, 1);
    if (left)  setWall(x, y, 3);
  } else if (heading == 1) { // Facing East
    if (front) setWall(x, y, 1);
    if (right) setWall(x, y, 2);
    if (left)  setWall(x, y, 0);
  } else if (heading == 2) { // Facing South
    if (front) setWall(x, y, 2);
    if (right) setWall(x, y, 3);
    if (left)  setWall(x, y, 1);
  } else if (heading == 3) { // Facing West
    if (front) setWall(x, y, 3);
    if (right) setWall(x, y, 0);
    if (left)  setWall(x, y, 2);
  }
  
  std::cerr << "[MEMORY] Saved Map Walls -> N:" << current->wallNorth << " E:" << current->wallEast 
            << " S:" << current->wallSouth << " W:" << current->wallWest << std::endl;
}

void driveToHeading(int targetHeading) {
  std::cerr << "[ACTION] Executing move. Target heading is " << getHeadingName(targetHeading) << std::endl;
  
  int turn = (targetHeading - heading + 4) % 4;

  if (turn == 1) {
    std::cerr << "   -> Turning RIGHT 90 degrees" << std::endl;
    Mouse::turnRight();
  } else if (turn == 2) {
    std::cerr << "   -> Turning RIGHT 180 degrees (U-Turn)" << std::endl;
    Mouse::turnRight();
    Mouse::turnRight(); 
  } else if (turn == 3) {
    std::cerr << "   -> Turning LEFT 90 degrees" << std::endl;
    Mouse::turnLeft();
  } else {
    std::cerr << "   -> No turn needed (Going Straight)" << std::endl;
  }
  
  std::cerr << "   -> Moving FORWARD one cell" << std::endl;
  Mouse::moveForward();
  heading = targetHeading; 

  if (heading == 0) y++;
  else if (heading == 1) x++;
  else if (heading == 2) y--;
  else if (heading == 3) x--;
}

int main() {
  std::cerr << "--- Micromouse AI Booted ---" << std::endl;

  MazeMap* myMaze = new MazeMap(16);
  FloodFill* solver = new FloodFill(myMaze);

  while (true) {
    // 1. Look at walls
    updateMapWalls(myMaze);

    // 2. Flood Fill
    std::cerr << "[CALC] Flooding maze to recalculate distances..." << std::endl;
    solver->calculateDistances();

    MazeCell* current = myMaze->getCell(x, y);
    std::cerr << "[CALC] Current cell distance to center is: " << current->distance << std::endl;

    if (current->distance == 0) {
        std::cerr << "\n[SUCCESS] GOAL REACHED! Waiting for fast run." << std::endl;
        break; 
    }

    // 3. Find lowest neighbor
    int minDistance = 999;
    int bestHeading = heading; 

    std::cerr << "[EVAL] Checking neighbors:" << std::endl;

    // Smart evaluator that breaks ties by avoiding U-Turns
    auto evaluateNeighbor = [&](int testHeading, int d) {
      if (d < minDistance) { 
        minDistance = d; 
        bestHeading = testHeading; 
      } else if (d == minDistance) {
        // Tie-breaker triggered! Check which move requires less turning.
        int currentPenalty = getTurnPenalty(heading, bestHeading);
        int newPenalty = getTurnPenalty(heading, testHeading);
        
        if (newPenalty < currentPenalty) {
           bestHeading = testHeading;
        }
      }
    };

    // Check North
    if (!current->wallNorth && y < 15) {
      int d = myMaze->getCell(x, y + 1)->distance;
      std::cerr << "   -> North distance: " << d << std::endl;
      evaluateNeighbor(0, d);
    }
    // Check East
    if (!current->wallEast && x < 15) {
      int d = myMaze->getCell(x + 1, y)->distance;
      std::cerr << "   -> East distance:  " << d << std::endl;
      evaluateNeighbor(1, d);
    }
    // Check South
    if (!current->wallSouth && y > 0) {
      int d = myMaze->getCell(x, y - 1)->distance;
      std::cerr << "   -> South distance: " << d << std::endl;
      evaluateNeighbor(2, d);
    }
    // Check West
    if (!current->wallWest && x > 0) {
      int d = myMaze->getCell(x - 1, y)->distance;
      std::cerr << "   -> West distance:  " << d << std::endl;
      evaluateNeighbor(3, d);
    }

    std::cerr << "[DECISION] Lowest distance is " << minDistance << ". Choosing heading: " << getHeadingName(bestHeading) << std::endl;
    // 4. Drive
    driveToHeading(bestHeading);
  }

  return 0;
}