#include <Arduino.h>
#include <WiFi.h>
#include <ArduinoOTA.h>
#include <WebServer.h>
#include <Wire.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include ".env"

#include "../lib/Motion/Motors.h"
#include "../lib/Motion/Encoders.h"
#include "../lib/Hardware/Mouse.h"
#include "../lib/Algorithm/FloodFill.h"

const int MPU_ADDR = 0x68;

// Define these macros in the ignored local src/.env header.
const char* WIFI_SSID = WIFI_SSID_BODIMA;
const char* WIFI_PASSWORD = WIFI_PASSWORD_BODIMA;
const char* OTA_HOSTNAME = "micromouse-s3";
const char* OTA_PASSWORD = OTA_PASSWORD_LOCAL;

// GLOBALS EXPOSED TO MOUSE.CPP
volatile long encoderTicksLeft = 0;
volatile long encoderTicksRight = 0;
float currentAngleZ = 0.0; 
bool mazeActive = false;
volatile bool gyroTestRequested = false;
volatile bool encoderZeroRequested = false;
float targetVelocityLeft = 0.0, targetVelocityRight = 0.0;

// LOCAL GLOBALS
float Kp = 0.4, Ki = 0.09, Kd = 0.0;
float currentVelocityLeft = 0.0, currentVelocityRight = 0.0;
long prevTicksLeft = 0, prevTicksRight = 0;
unsigned long prevTime = 0, lastIRStreamTime = 0;
float integralLeft = 0, integralRight = 0;
float prevErrorLeft = 0, prevErrorRight = 0;
float gyroZ_offset = 0.0;
int16_t gyroRawZ = 0;
float gyroRateZ = 0.0;
float lastSideCorrection = 0.0;

MazeMap mazeMap(16);
FloodFill floodFill(&mazeMap);

// Logical maze pose used for telemetry. Heading: 0=N, 1=E, 2=S, 3=W.
int cellX = 0;
int cellY = 0;
uint8_t cellHeading = 0;
unsigned long cellStep = 0;

BLECharacteristic* pTxCharacteristic;
BLEServer* bleServer = nullptr;
bool deviceConnected = false;
unsigned long lastBleAdvertiseTime = 0;

void resetCellPose() {
  cellX = 0;
  cellY = 0;
  cellHeading = 0;
  cellStep = 0;
}

void handleSpeedCommand(const String& command) {
  if (command.length() < 2 ||
      (command[0] != 'L' && command[0] != 'l')) {
    return;
  }

  const uint8_t level = static_cast<uint8_t>(command[1] - '0');
  if (mazeActive || !Mouse::setSpeedLevel(level)) {
    Serial.println("SPEED: command rejected (stop maze and use L1-L4)");
    return;
  }

  String response = "SPEED: L" + String(Mouse::speedLevel());
  Serial.println(response);
  if (deviceConnected) {
    response += "\n";
    pTxCharacteristic->setValue(response.c_str());
    pTxCharacteristic->notify();
  }
}

void recordCellTransition(int quarterTurn) {
  cellHeading = static_cast<uint8_t>((cellHeading + quarterTurn + 4) % 4);
  switch (cellHeading) {
    case 0: ++cellY; break;
    case 1: ++cellX; break;
    case 2: --cellY; break;
    case 3: --cellX; break;
  }
  ++cellStep;
}

void setWallAtDirection(int x, int y, uint8_t direction, bool hasWall) {
  MazeCell* current = mazeMap.getCell(x, y);
  if (current == nullptr) {
    return;
  }

  switch (direction) {
    case 0: // North
      current->wallNorth = hasWall;
      if (y < 15) {
        MazeCell* neighbor = mazeMap.getCell(x, y + 1);
        if (neighbor != nullptr) {
          neighbor->wallSouth = hasWall;
        }
      }
      break;
    case 1: // East
      current->wallEast = hasWall;
      if (x < 15) {
        MazeCell* neighbor = mazeMap.getCell(x + 1, y);
        if (neighbor != nullptr) {
          neighbor->wallWest = hasWall;
        }
      }
      break;
    case 2: // South
      current->wallSouth = hasWall;
      if (y > 0) {
        MazeCell* neighbor = mazeMap.getCell(x, y - 1);
        if (neighbor != nullptr) {
          neighbor->wallNorth = hasWall;
        }
      }
      break;
    case 3: // West
      current->wallWest = hasWall;
      if (x > 0) {
        MazeCell* neighbor = mazeMap.getCell(x - 1, y);
        if (neighbor != nullptr) {
          neighbor->wallEast = hasWall;
        }
      }
      break;
  }
}

void updateCurrentCellWallMap() {
  MazeCell* current = mazeMap.getCell(cellX, cellY);
  if (current == nullptr) {
    return;
  }

  current->visited = true;
  setWallAtDirection(cellX, cellY, (cellHeading + 3) % 4, Mouse::wallLeft());
  setWallAtDirection(cellX, cellY, cellHeading, Mouse::wallFront());
  setWallAtDirection(cellX, cellY, (cellHeading + 1) % 4, Mouse::wallRight());
}

void moveToFloodTarget() {
  int nextX = cellX;
  int nextY = cellY;
  if (!floodFill.chooseNextCell(cellX, cellY, nextX, nextY)) {
    return;
  }

  const int deltaX = nextX - cellX;
  const int deltaY = nextY - cellY;
  uint8_t desiredHeading = cellHeading;

  if (deltaY > 0) {
    desiredHeading = 0;
  } else if (deltaX > 0) {
    desiredHeading = 1;
  } else if (deltaY < 0) {
    desiredHeading = 2;
  } else if (deltaX < 0) {
    desiredHeading = 3;
  }

  const int relativeTurn = ((desiredHeading - cellHeading) + 4) % 4;
  if (relativeTurn == 0) {
    if (Mouse::driveOneCell()) {
      recordCellTransition(0);
    }
  } else if (relativeTurn == 1) {
    Mouse::turn(90.0f);
    const bool alignmentComplete = Mouse::driveDistanceMm(80.0f);
    const bool cellComplete = Mouse::driveOneCell();
    if (alignmentComplete && cellComplete) {
      recordCellTransition(1);
    }
  } else if (relativeTurn == 2) {
    Mouse::turn(180.0f);
    if (Mouse::driveOneCell()) {
      recordCellTransition(2);
    }
  } else {
    Mouse::turn(-90.0f);
    const bool alignmentComplete = Mouse::driveDistanceMm(80.0f);
    const bool cellComplete = Mouse::driveOneCell();
    if (alignmentComplete && cellComplete) {
      recordCellTransition(-1);
    }
  }
}

const char* headingName() {
  switch (cellHeading) {
    case 0: return "N";
    case 1: return "E";
    case 2: return "S";
    default: return "W";
  }
}

void startBleAdvertising() {
  if (bleServer == nullptr || deviceConnected) {
    return;
  }

  bleServer->getAdvertising()->start();
  lastBleAdvertiseTime = millis();
  Serial.println("BLE: advertising Micromouse_BLE");
}

void zeroEncoderCounts() {
  noInterrupts();
  encoderTicksLeft = 0;
  encoderTicksRight = 0;
  prevTicksLeft = 0;
  prevTicksRight = 0;
  interrupts();
}

void beginWiFiOTA() {
  WiFi.mode(WIFI_STA);
  WiFi.setHostname(OTA_HOSTNAME);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  const unsigned long startTime = millis();
  while (WiFi.status() != WL_CONNECTED &&
         millis() - startTime < 10000UL) {
    delay(100);
  }

  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("WiFi: connection failed; OTA disabled");
    return;
  }

  Serial.print("WiFi: connected, IP: ");
  Serial.println(WiFi.localIP());
  ArduinoOTA.setHostname(OTA_HOSTNAME);
  ArduinoOTA.setPassword(OTA_PASSWORD);
  ArduinoOTA.onStart([]() {
    // Stop the robot before replacing the running firmware.
    mazeActive = false;
    gyroTestRequested = false;
    targetVelocityLeft = 0.0f;
    targetVelocityRight = 0.0f;
    Motors::setSpeeds(0, 0);
  });
  ArduinoOTA.onProgress([](unsigned int progress, unsigned int total) {
    (void)progress;
    (void)total;
  });
  ArduinoOTA.begin();
  Serial.print("OTA: ready at ");
  Serial.println(OTA_HOSTNAME);
}

bool readGyroZ(int16_t& rawZ) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x47); // MPU6050 GYRO_ZOUT_H
  if (Wire.endTransmission(false) != 0) {
    return false;
  }

  if (Wire.requestFrom((uint8_t)MPU_ADDR, (size_t)2, true) != 2) {
    return false;
  }

  const uint8_t highByte = Wire.read();
  const uint8_t lowByte = Wire.read();
  rawZ = static_cast<int16_t>((static_cast<uint16_t>(highByte) << 8) | lowByte);
  return true;
}

// HARDWARE INTERRUPTS
void IRAM_ATTR leftEncoderISR() {
  if (digitalRead(48) == digitalRead(47)) { encoderTicksLeft++; } else { encoderTicksLeft--; }
}
void IRAM_ATTR rightEncoderISR() {
  if (digitalRead(18) == digitalRead(21)) { encoderTicksRight++; } else { encoderTicksRight--; }
}

// PID KINEMATICS ENGINE
void runCoreKinematics() {
  ArduinoOTA.handle();
  unsigned long currentTime = micros();
  
  if (currentTime - prevTime >= 20000) { 
    float dt = (currentTime - prevTime) / 1000000.0;
    prevTime = currentTime;

    if (readGyroZ(gyroRawZ)) {
      gyroRateZ = (gyroRawZ - gyroZ_offset) / 131.0f;
      currentAngleZ += gyroRateZ * dt;
    }

    long tempTicksLeft = encoderTicksLeft;
    long tempTicksRight = encoderTicksRight;
    currentVelocityLeft = (tempTicksLeft - prevTicksLeft) / dt;
    currentVelocityRight = (tempTicksRight - prevTicksRight) / dt;
    prevTicksLeft = tempTicksLeft;
    prevTicksRight = tempTicksRight;

    float errorLeft = targetVelocityLeft - currentVelocityLeft;
    float errorRight = targetVelocityRight - currentVelocityRight;

    integralLeft = constrain(integralLeft + (errorLeft * dt), -1000, 1000);
    integralRight = constrain(integralRight + (errorRight * dt), -1000, 1000);

    float outputLeft = (Kp * errorLeft) + (Ki * integralLeft) + (Kd * (errorLeft - prevErrorLeft) / dt);
    float outputRight = (Kp * errorRight) + (Ki * integralRight) + (Kd * (errorRight - prevErrorRight) / dt);
    
    prevErrorLeft = errorLeft;
    prevErrorRight = errorRight;

    Motors::setSpeeds((int)outputLeft, (int)outputRight);
  }

  // CONTINUOUS BLE IR STREAM
  if (millis() - lastIRStreamTime >= 500 && deviceConnected) { 
    lastIRStreamTime = millis();
    Mouse::updateIR(); 
    
    String msg = "IR | L90:" + String(Mouse::ir_L90) +
                 " LF:" + String(Mouse::ir_LF) +
                 " RF:" + String(Mouse::ir_RF) +
                 " R90:" + String(Mouse::ir_R90) +
                 " | WALL L:" + String(Mouse::wallLeft() ? 1 : 0) +
                 " F:" + String(Mouse::wallFront() ? 1 : 0) +
                 " R:" + String(Mouse::wallRight() ? 1 : 0) +
                 " | GYRO_ANGLE:" + String(currentAngleZ, 2) +
                 " RATE:" + String(gyroRateZ, 2) +
                 " RAW:" + String(gyroRawZ) +
                 " | ENC L:" + String(encoderTicksLeft) +
                 " R:" + String(encoderTicksRight)  +
                 " SIDE_CORR:" + String(lastSideCorrection, 2) +
                 " | SPEED:L" + String(Mouse::speedLevel()) +
                 " | CELL X:" + String(cellX) +
                 " Y:" + String(cellY) +
                 " H:" + String(headingName()) +
                 " STEP:" + String(cellStep) + "\n";

    pTxCharacteristic->setValue(msg.c_str());
    pTxCharacteristic->notify();
  }
}

void resetMotionController() {
  integralLeft = 0.0f;
  integralRight = 0.0f;
  prevErrorLeft = 0.0f;
  prevErrorRight = 0.0f;
  prevTicksLeft = encoderTicksLeft;
  prevTicksRight = encoderTicksRight;
  currentVelocityLeft = 0.0f;
  currentVelocityRight = 0.0f;
}

// MAZE SOLVER ALGORITHM
void solveMaze() {
  Mouse::updateIR();
  updateCurrentCellWallMap();
  floodFill.calculateDistances();

  MazeCell* currentCell = mazeMap.getCell(cellX, cellY);
  if (currentCell == nullptr) {
    return;
  }

  int nextX = cellX;
  int nextY = cellY;
  const bool hasMove = floodFill.chooseNextCell(cellX, cellY, nextX, nextY);
  if (!hasMove) {
    if (deviceConnected) { pTxCharacteristic->setValue("DECISION: LOCAL SEARCH\n"); pTxCharacteristic->notify(); }
    if (!Mouse::wallLeft()) {
      Mouse::turn(-90.0f);
      const bool alignmentComplete = Mouse::driveDistanceMm(80.0f);
      const bool cellComplete = Mouse::driveOneCell();
      if (alignmentComplete && cellComplete) recordCellTransition(-1);
    } else if (!Mouse::wallFront()) {
      if (Mouse::driveOneCell()) recordCellTransition(0);
    } else if (!Mouse::wallRight()) {
      Mouse::turn(90.0f);
      const bool alignmentComplete = Mouse::driveDistanceMm(80.0f);
      const bool cellComplete = Mouse::driveOneCell();
      if (alignmentComplete && cellComplete) recordCellTransition(1);
    } else {
      Mouse::turn(180.0f);
      if (Mouse::driveOneCell()) recordCellTransition(2);
    }
    return;
  }

  const int deltaX = nextX - cellX;
  const int deltaY = nextY - cellY;
  uint8_t desiredHeading = cellHeading;
  if (deltaY > 0) { desiredHeading = 0; }
  else if (deltaX > 0) { desiredHeading = 1; }
  else if (deltaY < 0) { desiredHeading = 2; }
  else if (deltaX < 0) { desiredHeading = 3; }

  const int relativeTurn = ((desiredHeading - cellHeading) + 4) % 4;
  if (relativeTurn == 0) {
    if (deviceConnected) { pTxCharacteristic->setValue("DECISION: FLOOD-STRAIGHT\n"); pTxCharacteristic->notify(); }
    if (Mouse::driveOneCell()) recordCellTransition(0);
  } else if (relativeTurn == 1) {
    if (deviceConnected) { pTxCharacteristic->setValue("DECISION: FLOOD-RIGHT\n"); pTxCharacteristic->notify(); }
    Mouse::turn(90.0f);
    const bool alignmentComplete = Mouse::driveDistanceMm(80.0f);
    const bool cellComplete = Mouse::driveOneCell();
    if (alignmentComplete && cellComplete) recordCellTransition(1);
  } else if (relativeTurn == 2) {
    if (deviceConnected) { pTxCharacteristic->setValue("DECISION: FLOOD-U-TURN\n"); pTxCharacteristic->notify(); }
    Mouse::turn(180.0f);
    if (Mouse::driveOneCell()) recordCellTransition(2);
  } else {
    if (deviceConnected) { pTxCharacteristic->setValue("DECISION: FLOOD-LEFT\n"); pTxCharacteristic->notify(); }
    Mouse::turn(-90.0f);
    const bool alignmentComplete = Mouse::driveDistanceMm(80.0f);
    const bool cellComplete = Mouse::driveOneCell();
    if (alignmentComplete && cellComplete) recordCellTransition(-1);
  }
}

// BLE CONFIGURATION
class MyServerCallbacks: public BLEServerCallbacks {
  void onConnect(BLEServer* pServer) {
    deviceConnected = true;
    Serial.println("BLE: client connected");
  }
  void onDisconnect(BLEServer* pServer) {
    deviceConnected = false;
    mazeActive = false;
    gyroTestRequested = false;
    encoderZeroRequested = false;
    targetVelocityLeft = 0.0f;
    targetVelocityRight = 0.0f;
    Motors::setSpeeds(0, 0);
    startBleAdvertising();
  }
};

class MyCallbacks: public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *pCharacteristic) {
    String rxValue = pCharacteristic->getValue().c_str();
    if (rxValue.length() > 0) {
      char cmd = rxValue[0];
      if ((cmd == 'L' || cmd == 'l') && rxValue.length() >= 2) {
        handleSpeedCommand(rxValue);
      }
      else if (cmd == 'S' || cmd == 's') {
        resetCellPose();
        mazeActive = true;
      }
      else if (cmd == 'G' || cmd == 'g') {
        gyroTestRequested = true;
        mazeActive = true;
      }
      else if (cmd == 'C' || cmd == 'c') {
        encoderZeroRequested = true;
      }
      else if (cmd == 'H' || cmd == 'h') { 
        mazeActive = false; 
        gyroTestRequested = false;
        targetVelocityLeft = 0; 
        targetVelocityRight = 0; 
      }
    }
  }
};

void setup() {
  Serial.begin(115200);
  delay(1000);

  Mouse::begin();
  Motors::begin();
  Encoders::begin(); 

  // Initialize Raw Gyro (WITH INT16_T CALIBRATION FIX)
  Wire.begin(9, 8); 
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x6B); Wire.write(0x00); Wire.endTransmission();
  
  long totalZ = 0;
  int validSamples = 0;
  for (int i = 0; i < 400; i++) {
    int16_t tempZ = 0;
    if (readGyroZ(tempZ)) {
      totalZ += tempZ;
      validSamples++;
    }
    delay(5);
  }
  if (validSamples > 0) {
    gyroZ_offset = static_cast<float>(totalZ) / validSamples;
  }

  // Initialize BLE
  BLEDevice::init("Micromouse_BLE");
  bleServer = BLEDevice::createServer();
  BLEServer *pServer = bleServer;
  pServer->setCallbacks(new MyServerCallbacks());
  BLEService *pService = pServer->createService("6E400001-B5A3-F393-E0A9-E50E24DCCA9E");
  pTxCharacteristic = pService->createCharacteristic("6E400003-B5A3-F393-E0A9-E50E24DCCA9E", BLECharacteristic::PROPERTY_NOTIFY);
  pTxCharacteristic->addDescriptor(new BLE2902());
  BLECharacteristic * pRxCharacteristic = pService->createCharacteristic("6E400002-B5A3-F393-E0A9-E50E24DCCA9E", BLECharacteristic::PROPERTY_WRITE);
  pRxCharacteristic->setCallbacks(new MyCallbacks());
  pService->start();
  startBleAdvertising();

  beginWiFiOTA();
  prevTime = micros();
}

void loop() {
  ArduinoOTA.handle();

  if (Serial.available()) {
    String command = Serial.readStringUntil('\n');
    command.trim();
    handleSpeedCommand(command);
  }

  if (!deviceConnected && millis() - lastBleAdvertiseTime >= 3000UL) {
    startBleAdvertising();
  }

  if (encoderZeroRequested) {
    encoderZeroRequested = false;
    mazeActive = false;
    gyroTestRequested = false;
    targetVelocityLeft = 0;
    targetVelocityRight = 0;
    Motors::setSpeeds(0, 0);
    zeroEncoderCounts();
    resetCellPose();
    if (deviceConnected) {
      pTxCharacteristic->setValue("ENCODERS: ZEROED\n");
      pTxCharacteristic->notify();
    }
  } else if (gyroTestRequested) {
    gyroTestRequested = false;
    if (deviceConnected) {
      pTxCharacteristic->setValue("TEST: GYRO-ONLY DRIVE\n");
      pTxCharacteristic->notify();
    }
    Mouse::driveOneCell();
    mazeActive = false;
  } else if (mazeActive) {
    solveMaze();
  } else {
    runCoreKinematics(); 
  }
}