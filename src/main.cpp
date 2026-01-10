/**
 * Sphero RVR Controller - ESP32S3 Demo
 *
 * Demonstrates the SpheroRVR library capabilities:
 * - System info (firmware versions)
 * - Battery status
 * - LED control
 * - Motor control
 *
 * Wiring:
 *   ESP32S3 TX (D6/GPIO43) -> RVR RX (UART port)
 *   ESP32S3 RX (D7/GPIO44) -> RVR TX (UART port)
 *   GND -> GND
 */

#include <Arduino.h>
#include <SpheroRVR.h>

// XIAO ESP32S3 UART pins for RVR communication
// D6 (GPIO43) = TX, D7 (GPIO44) = RX
#define RVR_RX_PIN 44
#define RVR_TX_PIN 43

// Demo state machine
enum class DemoState {
    INIT,
    GET_VERSIONS,
    GET_BATTERY,
    LED_DEMO,
    DRIVE_DEMO,
    DONE
};

static DemoState state = DemoState::INIT;
static unsigned long stateTimer = 0;
static int ledStep = 0;
static int driveStep = 0;

// ============================================================================
// Callbacks
// ============================================================================

void onVersionReceived(GetMainApplicationVersionReturn* result) {
    if (result->isSuccessful) {
        Serial.printf("  Firmware: %d.%d.%d\n",
            result->major, result->minor, result->revision);
    } else {
        Serial.println("  Failed to get version");
    }
}

void onBatteryPercentage(GetBatteryPercentageReturn* result) {
    if (result->isSuccessful) {
        Serial.printf("Battery: %d%%\n", result->percentage);
    } else {
        Serial.println("Failed to get battery percentage");
    }
}

void onBatteryState(GetBatteryVoltageStateReturn* result) {
    if (result->isSuccessful) {
        const char* stateStr;
        switch (result->state) {
            case BatteryVoltageStates::ok:       stateStr = "OK"; break;
            case BatteryVoltageStates::low:      stateStr = "LOW"; break;
            case BatteryVoltageStates::critical: stateStr = "CRITICAL"; break;
            default:                             stateStr = "UNKNOWN"; break;
        }
        Serial.printf("Battery State: %s\n", stateStr);
    }
}

// ============================================================================
// LED Helper Functions
// ============================================================================

// Set both headlights to a specific color
void setHeadlights(uint8_t r, uint8_t g, uint8_t b) {
    // Build LED group bitmask for both headlights
    uint32_t ledGroup = 0;
    ledGroup |= (1UL << static_cast<uint8_t>(LEDs::rightHeadlightRed));
    ledGroup |= (1UL << static_cast<uint8_t>(LEDs::rightHeadlightGreen));
    ledGroup |= (1UL << static_cast<uint8_t>(LEDs::rightHeadlightBlue));
    ledGroup |= (1UL << static_cast<uint8_t>(LEDs::leftHeadlightRed));
    ledGroup |= (1UL << static_cast<uint8_t>(LEDs::leftHeadlightGreen));
    ledGroup |= (1UL << static_cast<uint8_t>(LEDs::leftHeadlightBlue));

    // RGB values for right headlight, then left headlight
    uint8_t values[] = {r, g, b, r, g, b};
    rvr.setAllLeds(ledGroup, values, 6);
}

// Set all status LEDs to a color
void setStatusLeds(uint8_t r, uint8_t g, uint8_t b) {
    uint32_t ledGroup = 0;
    ledGroup |= (1UL << static_cast<uint8_t>(LEDs::leftStatusIndicationRed));
    ledGroup |= (1UL << static_cast<uint8_t>(LEDs::leftStatusIndicationGreen));
    ledGroup |= (1UL << static_cast<uint8_t>(LEDs::leftStatusIndicationBlue));
    ledGroup |= (1UL << static_cast<uint8_t>(LEDs::rightStatusIndicationRed));
    ledGroup |= (1UL << static_cast<uint8_t>(LEDs::rightStatusIndicationGreen));
    ledGroup |= (1UL << static_cast<uint8_t>(LEDs::rightStatusIndicationBlue));

    uint8_t values[] = {r, g, b, r, g, b};
    rvr.setAllLeds(ledGroup, values, 6);
}

// ============================================================================
// Setup
// ============================================================================

void setup() {
    Serial.begin(115200);
    delay(3000);  // Wait for USB CDC to initialize

    Serial.println();
    Serial.println("==========================================");
    Serial.println("  XIAO ESP32S3 - Sphero RVR Controller");
    Serial.println("==========================================");
    Serial.println();

    // Configure Serial1 for RVR communication at 115200 baud
    Serial1.begin(115200, SERIAL_8N1, RVR_RX_PIN, RVR_TX_PIN);

    // === LOOPBACK TEST ===
    // Connect GPIO43 (TX) to GPIO44 (RX) with a jumper wire
    // This tests if Serial1 is working correctly
    Serial.println("=== Serial Loopback Test ===");
    Serial.println("(Connect TX pin 43 to RX pin 44 with a jumper)");
    Serial.println();

    Serial1.write("TEST");
    delay(100);

    if (Serial1.available()) {
        Serial.print("Loopback received: ");
        while (Serial1.available()) {
            Serial.write(Serial1.read());
        }
        Serial.println();
        Serial.println("Serial1 is WORKING!");
    } else {
        Serial.println("No loopback data received.");
        Serial.println("This is normal if connected to RVR.");
    }
    Serial.println();
    // === END LOOPBACK TEST ===

    rvr.configUART(&Serial1);

    Serial.println("Connecting to RVR...");
    Serial.printf("TX Pin: GPIO%d, RX Pin: GPIO%d\n", RVR_TX_PIN, RVR_RX_PIN);
    Serial.println();

    // Wake up the RVR (in case it's sleeping)
    rvr.wake();

    state = DemoState::INIT;
    stateTimer = millis();
}

// ============================================================================
// Main Loop - State Machine Demo
// ============================================================================

void loop() {
    // Poll for RVR responses
    rvr.poll();

    // Debug: print any raw bytes received
    // while (Serial1.available()) {
    //     uint8_t b = Serial1.read();
    //     Serial.printf("[RAW RX] 0x%02X\n", b);
    // }

    unsigned long now = millis();

    switch (state) {
        // --------------------------------------------------------------------
        case DemoState::INIT:
            if (now - stateTimer > 2000) {
                Serial.println("=== System Info ===");
                state = DemoState::GET_VERSIONS;
                stateTimer = now;

                Serial.println("Nordic processor:");
                rvr.getMainApplicationVersion(RVR_PROCESSOR_NORDIC, onVersionReceived);
            }
            break;

        // --------------------------------------------------------------------
        case DemoState::GET_VERSIONS:
            if (now - stateTimer > 500) {
                Serial.println("ST processor:");
                rvr.getMainApplicationVersion(RVR_PROCESSOR_ST, onVersionReceived);

                state = DemoState::GET_BATTERY;
                stateTimer = now;
            }
            break;

        // --------------------------------------------------------------------
        case DemoState::GET_BATTERY:
            if (now - stateTimer > 500) {
                Serial.println();
                Serial.println("=== Battery Status ===");
                rvr.getBatteryPercentage(onBatteryPercentage);
                rvr.getBatteryVoltageState(onBatteryState);

                state = DemoState::LED_DEMO;
                stateTimer = now;
                ledStep = 0;
            }
            break;

        // --------------------------------------------------------------------
        case DemoState::LED_DEMO:
            if (now - stateTimer > 1000) {
                if (ledStep == 0) {
                    Serial.println();
                    Serial.println("=== LED Demo ===");
                    Serial.println("Headlights: RED");
                    setHeadlights(255, 0, 0);
                }
                else if (ledStep == 1) {
                    Serial.println("Headlights: GREEN");
                    setHeadlights(0, 255, 0);
                }
                else if (ledStep == 2) {
                    Serial.println("Headlights: BLUE");
                    setHeadlights(0, 0, 255);
                }
                else if (ledStep == 3) {
                    Serial.println("Headlights: WHITE");
                    setHeadlights(255, 255, 255);
                }
                else if (ledStep == 4) {
                    Serial.println("Status LEDs: PURPLE");
                    setStatusLeds(255, 0, 255);
                }
                else {
                    // Release LED control back to RVR
                    rvr.releaseLedRequests();
                    state = DemoState::DRIVE_DEMO;
                    driveStep = 0;
                }

                ledStep++;
                stateTimer = now;
            }
            break;

        // --------------------------------------------------------------------
        case DemoState::DRIVE_DEMO:
            if (now - stateTimer > 1500) {
                if (driveStep == 0) {
                    Serial.println();
                    Serial.println("=== Drive Demo ===");
                    Serial.println("Resetting yaw...");
                    rvr.resetYaw();
                }
                else if (driveStep == 1) {
                    Serial.println("Forward (speed 64)...");
                    rvr.rawMotors(RawMotorModes::forward, 64,
                                  RawMotorModes::forward, 64);
                }
                else if (driveStep == 2) {
                    Serial.println("Stop...");
                    rvr.rawMotors(RawMotorModes::off, 0,
                                  RawMotorModes::off, 0);
                }
                else if (driveStep == 3) {
                    Serial.println("Reverse (speed 32)...");
                    rvr.rawMotors(RawMotorModes::reverse, 32,
                                  RawMotorModes::reverse, 32);
                }
                else if (driveStep == 4) {
                    Serial.println("Spin left...");
                    rvr.rawMotors(RawMotorModes::reverse, 48,
                                  RawMotorModes::forward, 48);
                }
                else if (driveStep == 5) {
                    Serial.println("Stop.");
                    rvr.driveStop();
                    state = DemoState::DONE;
                }

                driveStep++;
                stateTimer = now;
            }
            break;

        // --------------------------------------------------------------------
        case DemoState::DONE:
            if (now - stateTimer > 1000) {
                Serial.println();
                Serial.println("==========================================");
                Serial.println("  Demo Complete!");
                Serial.println("==========================================");
                Serial.println();
                Serial.println("RVR is ready for commands.");
                Serial.println("Use the SpheroRVR library functions:");
                Serial.println("  rvr.rawMotors(mode, speed, mode, speed)");
                Serial.println("  rvr.driveWithHeading(speed, heading, flags)");
                Serial.println("  rvr.setAllLeds(group, values, count)");
                Serial.println("  rvr.getBatteryPercentage(callback)");
                Serial.println();

                // Prevent re-running
                stateTimer = UINT32_MAX;
            }
            break;
    }
}
