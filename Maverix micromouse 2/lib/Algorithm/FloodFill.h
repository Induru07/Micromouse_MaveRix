// =============================================================================
//  lib/Algorithm/FloodFill.h
//  Classic Flood-Fill maze-solving algorithm.
//  Operates purely on the maze model — calls Mouse.h for movement.
//  MaveRix Micromouse 2
// =============================================================================
#ifndef FLOODFILL_H
#define FLOODFILL_H

#include <Arduino.h>

// ---------------------------------------------------------------------------
//  Maze dimensions (standard half-size = 16×16)
// ---------------------------------------------------------------------------
#define MAZE_SIZE 16

// ---------------------------------------------------------------------------
//  Cardinal directions
// ---------------------------------------------------------------------------
enum Direction : uint8_t {
    NORTH = 0,
    EAST  = 1,
    SOUTH = 2,
    WEST  = 3
};

// ---------------------------------------------------------------------------
//  Wall flags stored per cell  (bit-field)
// ---------------------------------------------------------------------------
#define WALL_N  0x01
#define WALL_E  0x02
#define WALL_S  0x04
#define WALL_W  0x08

// ---------------------------------------------------------------------------
//  Public API
// ---------------------------------------------------------------------------

/// Initialise flood array and wall map.  Robot starts at (0,0) facing NORTH.
void floodFillInit();

/// Run the flood-fill exploration until the centre is reached.
/// This is the main "solve" entry point called from main.cpp.
/// It reads walls via Mouse.h and moves via driveOneCell() / turn().
void floodFillSolve();

/// Recompute the flood array targeting the given goal cells.
/// @param goalRow, goalCol  target cell  (default: centre of 16×16 = 7,7 / 7,8 / 8,7 / 8,8)
void floodUpdate();

/// Print the flood array to Serial for debugging.
void floodPrint();

/// Get the flood value at a cell.
uint16_t getFlood(uint8_t row, uint8_t col);

/// Get the wall flags at a cell.
uint8_t  getWalls(uint8_t row, uint8_t col);

/// Get robot's current position and heading.
uint8_t getRobotRow();
uint8_t getRobotCol();
Direction getRobotDir();

#endif // FLOODFILL_H
