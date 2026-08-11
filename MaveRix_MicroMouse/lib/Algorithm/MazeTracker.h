// lib/Algorithm/MazeTracker.h
#pragma once

class MazeTracker {
  private:
    // This data is locked down! No other file can touch these directly.
    int currentX;
    int currentY;
    int heading; // e.g., 0=North, 1=East, 2=South, 3=West

  public:
    // Constructor: This runs automatically when the object is created
    MazeTracker();

    // Setter (Mutator): The safe way to change the data
    void updatePosition(int newX, int newY);
    void turnRight();

    // Getters (Accessors): The safe way to read the data
    int getX();
    int getY();
    int getHeading();
};