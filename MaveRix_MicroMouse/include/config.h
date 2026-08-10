#pragma once // Prevents the compiler from including this twice

// --- Physical Maze Constants ---
const float CELL_SIZE_MM = 180.0;
const float WALL_THICKNESS_MM = 12.0;
const int MAZE_ROWS = 16;
const int MAZE_COLS = 16;

// --- ESP32-S3 Pin Definitions ---
#define PIN_I2C_SDA 8
#define PIN_I2C_SCL 9
#define PIN_MOTOR_L_PWM 4
#define PIN_MOTOR_R_PWM 5
#define PIN_IR_LEFT_FRONT 10
// ... etc