// =============================================================================
//  lib/Algorithm/FloodFill.cpp
//  Classic Flood-Fill maze-solving algorithm.
//  Pure maze logic — uses Mouse.h for all physical interaction.
//  MaveRix Micromouse 2
// =============================================================================
#include "FloodFill.h"
#include "Mouse.h"

// ---------------------------------------------------------------------------
//  Maze state
// ---------------------------------------------------------------------------
static uint16_t flood[MAZE_SIZE][MAZE_SIZE];   // flood values
static uint8_t  walls[MAZE_SIZE][MAZE_SIZE];   // wall bit-flags per cell

// Robot state within the maze
static uint8_t   robotRow = 0;
static uint8_t   robotCol = 0;
static Direction robotDir = NORTH;

// ---------------------------------------------------------------------------
//  Goal cells  (centre of 16×16: cells 7,7 / 7,8 / 8,7 / 8,8)
// ---------------------------------------------------------------------------
static bool isGoal(uint8_t r, uint8_t c) {
    return (r == 7 || r == 8) && (c == 7 || c == 8);
}

// ---------------------------------------------------------------------------
//  Flood array initialisation  (Manhattan distance to nearest goal cell)
// ---------------------------------------------------------------------------
static void floodInit() {
    for (uint8_t r = 0; r < MAZE_SIZE; r++) {
        for (uint8_t c = 0; c < MAZE_SIZE; c++) {
            // Manhattan distance to the nearest of the 4 goal cells
            int d1 = abs(r - 7) + abs(c - 7);
            int d2 = abs(r - 7) + abs(c - 8);
            int d3 = abs(r - 8) + abs(c - 7);
            int d4 = abs(r - 8) + abs(c - 8);
            flood[r][c] = min(min(d1, d2), min(d3, d4));
        }
    }
}

// ---------------------------------------------------------------------------
//  Wall helpers
// ---------------------------------------------------------------------------

/// Set wall between (r,c) and its neighbour in the given direction.
static void setWall(uint8_t r, uint8_t c, uint8_t dir) {
    switch (dir) {
        case NORTH:
            walls[r][c] |= WALL_N;
            if (r > 0) walls[r - 1][c] |= WALL_S;
            break;
        case EAST:
            walls[r][c] |= WALL_E;
            if (c < MAZE_SIZE - 1) walls[r][c + 1] |= WALL_W;
            break;
        case SOUTH:
            walls[r][c] |= WALL_S;
            if (r < MAZE_SIZE - 1) walls[r + 1][c] |= WALL_N;
            break;
        case WEST:
            walls[r][c] |= WALL_W;
            if (c > 0) walls[r][c - 1] |= WALL_E;
            break;
    }
}

/// Check whether a wall exists between (r,c) and neighbour in direction d.
static bool hasWall(uint8_t r, uint8_t c, uint8_t d) {
    switch (d) {
        case NORTH: return walls[r][c] & WALL_N;
        case EAST:  return walls[r][c] & WALL_E;
        case SOUTH: return walls[r][c] & WALL_S;
        case WEST:  return walls[r][c] & WALL_W;
    }
    return true;
}

/// Neighbour cell in a given direction.  Returns false if out of bounds.
static bool neighbour(uint8_t r, uint8_t c, uint8_t d, uint8_t &nr, uint8_t &nc) {
    nr = r; nc = c;
    switch (d) {
        case NORTH: if (r == 0)              return false; nr = r - 1; break;
        case SOUTH: if (r >= MAZE_SIZE - 1)  return false; nr = r + 1; break;
        case EAST:  if (c >= MAZE_SIZE - 1)  return false; nc = c + 1; break;
        case WEST:  if (c == 0)              return false; nc = c - 1; break;
    }
    return true;
}

// ---------------------------------------------------------------------------
//  Flood update  (BFS from goal, respecting known walls)
// ---------------------------------------------------------------------------
void floodUpdate() {
    // Simple iterative "push" algorithm — converges quickly in practice.
    bool changed = true;
    while (changed) {
        changed = false;
        for (uint8_t r = 0; r < MAZE_SIZE; r++) {
            for (uint8_t c = 0; c < MAZE_SIZE; c++) {
                if (isGoal(r, c)) {
                    if (flood[r][c] != 0) { flood[r][c] = 0; changed = true; }
                    continue;
                }
                // Find minimum flood value of accessible neighbours
                uint16_t minN = 0xFFFF;
                for (uint8_t d = 0; d < 4; d++) {
                    if (hasWall(r, c, d)) continue;
                    uint8_t nr, nc;
                    if (!neighbour(r, c, d, nr, nc)) continue;
                    if (flood[nr][nc] < minN) minN = flood[nr][nc];
                }
                if (flood[r][c] != minN + 1 && minN != 0xFFFF) {
                    flood[r][c] = minN + 1;
                    changed = true;
                }
            }
        }
    }
}

// ---------------------------------------------------------------------------
//  Map sensor readings to wall flags relative to the robot's heading
// ---------------------------------------------------------------------------
static Direction relToAbs(Direction robot, int relOffset) {
    return (Direction)(((int)robot + relOffset + 4) % 4);
}

static void scanAndSetWalls() {
    if (wallFront()) {
        setWall(robotRow, robotCol, robotDir);
    }
    if (wallRight()) {
        setWall(robotRow, robotCol, relToAbs(robotDir, 1));
    }
    if (wallLeft()) {
        setWall(robotRow, robotCol, relToAbs(robotDir, -1));
    }
}

// ---------------------------------------------------------------------------
//  Movement helpers  (updates internal position/direction state)
// ---------------------------------------------------------------------------
static void moveForward() {
    driveOneCell();
    switch (robotDir) {
        case NORTH: robotRow--; break;
        case SOUTH: robotRow++; break;
        case EAST:  robotCol++; break;
        case WEST:  robotCol--; break;
    }
}

static void turnTo(Direction targetDir) {
    int diff = ((int)targetDir - (int)robotDir + 4) % 4;
    if (diff == 0) return;
    if (diff == 1)       turn(90);
    else if (diff == 3)  turn(-90);
    else                 turn(180);
    robotDir = targetDir;
}

// ---------------------------------------------------------------------------
//  Choose the best neighbouring cell to move into
// ---------------------------------------------------------------------------
static Direction bestDirection() {
    uint16_t bestVal = 0xFFFF;
    Direction bestDir = robotDir;     // default: keep going

    // Prefer forward to minimise turns
    Direction order[4];
    order[0] = robotDir;
    order[1] = relToAbs(robotDir, 1);
    order[2] = relToAbs(robotDir, -1);
    order[3] = relToAbs(robotDir, 2);

    for (int i = 0; i < 4; i++) {
        Direction d = order[i];
        if (hasWall(robotRow, robotCol, d)) continue;
        uint8_t nr, nc;
        if (!neighbour(robotRow, robotCol, d, nr, nc)) continue;
        if (flood[nr][nc] < bestVal) {
            bestVal = flood[nr][nc];
            bestDir = d;
        }
    }
    return bestDir;
}

// ---------------------------------------------------------------------------
//  Public API
// ---------------------------------------------------------------------------
void floodFillInit() {
    memset(walls, 0, sizeof(walls));

    // Set border walls
    for (uint8_t i = 0; i < MAZE_SIZE; i++) {
        walls[0][i]             |= WALL_N;
        walls[MAZE_SIZE - 1][i] |= WALL_S;
        walls[i][0]             |= WALL_W;
        walls[i][MAZE_SIZE - 1] |= WALL_E;
    }

    robotRow = MAZE_SIZE - 1;   // start cell (bottom-left)
    robotCol = 0;
    robotDir = NORTH;

    floodInit();
}

void floodFillSolve() {
    Serial.println("[FloodFill] Starting exploration ...");

    while (!isGoal(robotRow, robotCol)) {
        // 1. Sense walls at current cell
        scanAndSetWalls();

        // 2. Re-flood with updated wall knowledge
        floodUpdate();

        // 3. Choose and execute move
        Direction nextDir = bestDirection();
        turnTo(nextDir);
        moveForward();

        Serial.printf("[FF] pos=(%d,%d)  dir=%d  flood=%d\n",
                      robotRow, robotCol, robotDir,
                      flood[robotRow][robotCol]);

        yield();   // give FreeRTOS tasks a chance
    }

    motorsStop();
    Serial.println("[FloodFill] *** GOAL REACHED ***");
}

void floodPrint() {
    for (uint8_t r = 0; r < MAZE_SIZE; r++) {
        for (uint8_t c = 0; c < MAZE_SIZE; c++) {
            Serial.printf("%3d ", flood[r][c]);
        }
        Serial.println();
    }
}

uint16_t  getFlood(uint8_t r, uint8_t c)  { return flood[r][c]; }
uint8_t   getWalls(uint8_t r, uint8_t c)  { return walls[r][c]; }
uint8_t   getRobotRow()                    { return robotRow;    }
uint8_t   getRobotCol()                    { return robotCol;    }
Direction getRobotDir()                    { return robotDir;    }
