#include <Arduino.h>

// Counter for loop iterations
uint32_t loopCount = 0;

void setup() {
    // Initialize serial communication
    Serial.begin(115200);

    // Wait for serial connection (needed for native USB)
    while (!Serial) {
        delay(10);
    }

    delay(1000);  // Give time for serial monitor to connect

    Serial.println();
    Serial.println("==========================================");
    Serial.println("  Seeed Studio XIAO ESP32S3 - Initialized");
    Serial.println("==========================================");
    Serial.println();
}

void loop() {
    loopCount++;

    Serial.print("[Loop ");
    Serial.print(loopCount);
    Serial.print("] XIAO ESP32S3 running - uptime: ");
    Serial.print(millis() / 1000);
    Serial.println(" seconds");

    delay(1000);  // Print every second
}
