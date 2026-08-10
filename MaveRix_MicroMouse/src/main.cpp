#include <Arduino.h>

void setup() {
  Serial.begin(115200);

  // Wait for the Serial Monitor to open, BUT timeout after 5 seconds.
  // This prevents the robot from freezing when powered by a battery.
  unsigned long startWait = millis();
  while (!Serial && (millis() - startWait < 5000)) {
    delay(10);
  }

  // Add a tiny extra 100ms delay just to let the PlatformIO UI catch up
  delay(3000);

  Serial.println("\n=========================================");
  Serial.println("  SERIAL MONITOR CONNECTED - BOOTING...  ");
  Serial.println("=========================================\n");

  // --- The rest of your hardware check code goes here ---
  if (psramInit()) {
    Serial.print("PSRAM Status: UNLOCKED\n");
    
    // ...

  }
}

void loop() {
  // Empty for now
}