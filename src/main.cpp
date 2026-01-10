/**
 * Sphero RVR Controller - ESP32S3 Demo
 *
 * ============================================================================
 * DEMO SEQUENCE
 * ============================================================================
 * 1. System Info    - Nordic & ST firmware versions
 * 2. Battery Status - Percentage & state
 * 3. LED Demo       - Headlights (R/G/B), Brakelights, Status LEDs
 * 4. Drive Demo     - Forward, stop, spin, stop
 * 5. Sensor Streaming - Loops forever displaying:
 *
 *    ----------------------------------------
 *    IMU:   Pitch:    4.71  Roll:   -5.64  Yaw:    0.19
 *    Accel: X:  -0.094g  Y:  -0.075g  Z:   0.947g
 *    Gyro:  X:     0.1   Y:    -0.1   Z:     0.0 deg/s
 *    Color: R:  128  G:   64  B:   32  Conf: 85%
 *    Compass: 45.3 degrees (NE)
 *    Light:   1200 lux
 *    Motors:  L:25.3C(OK) R:24.8C(OK)
 *    Encoders: L:1234  R:1230 ticks
 *    Position: X:0.125  Y:0.340 meters
 *    Velocity: X:0.150  Y:0.020 m/s
 *    Speed:    0.151 m/s
 *    Heading: 0.2 degrees
 *
 * ============================================================================
 *
 * Wiring:
 *   ESP32S3 TX (D6/GPIO43) -> RVR RX (UART port)
 *   ESP32S3 RX (D7/GPIO44) -> RVR TX (UART port)
 *   GND -> GND
 */

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <SpheroRVR.h>
#include "aws_iot.h"

// AWS IoT Manager
AWSIoTManager awsIoT;

#define RVR_RX_PIN 44
#define RVR_TX_PIN 43

// OLED Display on XIAO Expansion Board (128x64 SSD1306)
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET -1
#define OLED_I2C_ADDR 0x3C

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

// Demo state machine
enum class DemoState {
    INIT,
    GET_VERSIONS,
    GET_BATTERY,
    LED_DEMO,
    DRIVE_DEMO,
    START_STREAMING,
    STREAMING_LOOP   // Final state - loops forever
};

static DemoState state = DemoState::INIT;
static unsigned long stateTimer = 0;
static int ledStep = 0;
static int driveStep = 0;
static unsigned long lastPrintTime = 0;

// Sleep detection and keep-alive
static unsigned long lastKeepAlive = 0;
static unsigned long lastDataTimestamp = 0;
static const unsigned long KEEP_ALIVE_INTERVAL = 30000;  // Send keep-alive every 30s
static const unsigned long STALE_DATA_THRESHOLD = 2000;  // Data older than 2s = stale

// Magnetometer polling (one-shot reads from ST processor)
static unsigned long lastMagRead = 0;
static const unsigned long MAG_READ_INTERVAL = 500;  // Read magnetometer every 500ms

// Ambient light polling (one-shot reads from Nordic processor)
static unsigned long lastLightRead = 0;
static const unsigned long LIGHT_READ_INTERVAL = 500;  // Read ambient light every 500ms

// Motor thermal polling (one-shot reads from ST processor)
static unsigned long lastThermalRead = 0;
static const unsigned long THERMAL_READ_INTERVAL = 2000;  // Read temps every 2s (slower)

// Encoder polling (one-shot reads from ST processor)
static unsigned long lastEncoderRead = 0;
static const unsigned long ENCODER_READ_INTERVAL = 250;  // Read encoders every 250ms

// Periodic drive demo
static unsigned long lastDriveDemo = 0;
static const unsigned long DRIVE_DEMO_INTERVAL = 120000;  // Every 2 minutes
static int periodicDriveStep = -1;  // -1 = not running
static unsigned long driveStepTimer = 0;

// Cached battery values (updated via callbacks)
static int cachedBatteryPercent = 0;
static const char* cachedBatteryState = "UNKNOWN";

// ============================================================================
// Sleep Detection & Recovery
// ============================================================================

void restartStreaming() {
    Serial.println(">>> Restarting sensor streaming...");
    rvr.startSensorStreaming(100);
    rvr.startColorStreaming(100);
}

void wakeAndRestart() {
    Serial.println(">>> RVR appears to be asleep - waking up...");
    rvr.wake();
    delay(500);  // Give RVR time to wake
    restartStreaming();
}

void onWillSleep(bool success) {
    // RVR is about to sleep - prevent it!
    Serial.println(">>> RVR wants to sleep - sending wake to prevent...");
    rvr.wake();
}

void onDidSleep(bool success) {
    // RVR went to sleep - wake it up and restart
    Serial.println(">>> RVR went to sleep - waking and restarting...");
    wakeAndRestart();
}

// ============================================================================
// Motor Stall Detection Callback
// ============================================================================

void onMotorStall(MotorStallNotifyReturn* result) {
    if (result->isSuccessful && result->isTriggered) {
        const char* motor = (result->motorIndex == MotorIndexes::leftMotorIndex) ? "LEFT" : "RIGHT";
        Serial.println();
        Serial.println("!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!");
        Serial.printf("!!! MOTOR STALL DETECTED: %s !!!\n", motor);
        Serial.println("!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!");
        Serial.println();

        // Stop motors when stall detected
        rvr.driveStop();
    }
}

// ============================================================================
// Gyro Max (Collision/Tip-over) Detection Callback
// ============================================================================

void onGyroMax(GyroMaxNotifyReturn* result) {
    if (result->isSuccessful) {
        Serial.println();
        Serial.println("!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!");
        Serial.printf("!!! GYRO MAX DETECTED (flags: 0x%02X) !!!\n", result->flags);
        Serial.println("!!! Possible collision or tip-over   !!!");
        Serial.println("!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!");
        Serial.println();
    }
}

// ============================================================================
// Battery State Change Callback
// ============================================================================

void onBatteryStateChange(BatteryVoltageStates newState) {
    const char* stateStr;
    switch (newState) {
        case BatteryVoltageStates::ok:       stateStr = "OK"; break;
        case BatteryVoltageStates::low:      stateStr = "LOW"; break;
        case BatteryVoltageStates::critical: stateStr = "CRITICAL"; break;
        default:                             stateStr = "UNKNOWN"; break;
    }

    Serial.println();
    Serial.println("******************************************");
    Serial.printf("*** BATTERY STATE CHANGED: %s ***\n", stateStr);
    Serial.println("******************************************");
    Serial.println();

    // Flash status LEDs based on battery state
    if (newState == BatteryVoltageStates::critical) {
        rvr.setStatusLEDs(255, 0, 0);  // Red for critical
    } else if (newState == BatteryVoltageStates::low) {
        rvr.setStatusLEDs(255, 165, 0);  // Orange for low
    }
}

// ============================================================================
// OLED Display Update
// ============================================================================

void updateOLED() {
    display.clearDisplay();
    display.setTextSize(1);      // 6x8 pixels per char = 21 chars x 8 lines
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(0, 0);

    char buf[22];  // 21 chars + null

    // Line 0: IMU (Pitch, Roll, Yaw) - abbreviated
    if (rvr.hasIMUData()) {
        IMUData imu = rvr.getIMU();
        snprintf(buf, sizeof(buf), "P%+.0f R%+.0f Y%+.0f",
                 imu.pitch, imu.roll, imu.yaw);
        display.println(buf);
    } else {
        display.println("IMU: waiting...");
    }

    // Line 1: Accelerometer
    if (rvr.hasIMUData()) {
        AccelerometerData a = rvr.getAccelerometer();
        snprintf(buf, sizeof(buf), "A:%+.1f %+.1f %+.1fg",
                 a.x, a.y, a.z);
        display.println(buf);
    } else {
        display.println("");
    }

    // Line 2: Gyroscope
    if (rvr.hasIMUData()) {
        GyroscopeData g = rvr.getGyroscope();
        snprintf(buf, sizeof(buf), "G:%+.0f %+.0f %+.0f d/s",
                 g.x, g.y, g.z);
        display.println(buf);
    } else {
        display.println("");
    }

    // Line 3: Color RGB + confidence
    if (rvr.hasColorData()) {
        ColorData c = rvr.getColor();
        int conf = (c.confidence * 100) / 255;
        snprintf(buf, sizeof(buf), "C:%d,%d,%d %d%%",
                 c.r, c.g, c.b, conf);
        display.println(buf);
    } else {
        display.println("Color: waiting...");
    }

    // Line 4: Compass + Light
    if (rvr.hasMagnetometerData()) {
        float compass = rvr.getCompassHeading();
        const char* dir;
        if (compass >= 337.5 || compass < 22.5)       dir = "N";
        else if (compass >= 22.5 && compass < 67.5)   dir = "NE";
        else if (compass >= 67.5 && compass < 112.5)  dir = "E";
        else if (compass >= 112.5 && compass < 157.5) dir = "SE";
        else if (compass >= 157.5 && compass < 202.5) dir = "S";
        else if (compass >= 202.5 && compass < 247.5) dir = "SW";
        else if (compass >= 247.5 && compass < 292.5) dir = "W";
        else                                          dir = "NW";

        float lux = rvr.hasAmbientLightData() ? rvr.getAmbientLight() : 0;
        snprintf(buf, sizeof(buf), "Cmp:%.0f%s Lux:%.0f",
                 compass, dir, lux);
        display.println(buf);
    } else {
        display.println("Compass: waiting...");
    }

    // Line 5: Motor temps
    if (rvr.hasMotorThermalData()) {
        MotorThermalData t = rvr.getMotorThermal();
        const char* stat = (t.leftStatus == ThermalProtectionStatus::ok &&
                           t.rightStatus == ThermalProtectionStatus::ok) ? "OK" : "!";
        snprintf(buf, sizeof(buf), "Mot:%.0f/%.0fC %s",
                 t.leftMotorTemp, t.rightMotorTemp, stat);
        display.println(buf);
    } else {
        display.println("Motors: waiting...");
    }

    // Line 6: Position (Locator)
    if (rvr.hasLocatorData()) {
        LocatorData loc = rvr.getLocator();
        snprintf(buf, sizeof(buf), "Pos:%.2f,%.2fm",
                 loc.x, loc.y);
        display.println(buf);
    } else {
        display.println("Pos: waiting...");
    }

    // Line 7: Velocity + Speed
    if (rvr.hasVelocityData() && rvr.hasSpeedData()) {
        snprintf(buf, sizeof(buf), "Spd:%.2f m/s", rvr.getSpeed());
        display.println(buf);
    } else {
        display.println("Spd: waiting...");
    }

    display.display();
}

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
        cachedBatteryPercent = result->percentage;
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
        cachedBatteryState = stateStr;
        Serial.printf("Battery State: %s\n", stateStr);
    }
}

// ============================================================================
// MQTT Command Handler
// ============================================================================

void handleMqttMessage(char* topic, byte* payload, unsigned int length) {
    // Null-terminate the payload
    char message[512];
    if (length > sizeof(message) - 1) length = sizeof(message) - 1;
    memcpy(message, payload, length);
    message[length] = '\0';

    Serial.printf("[MQTT] Received on %s: %s\n", topic, message);

    // Parse JSON
    JsonDocument doc;
    DeserializationError error = deserializeJson(doc, message);
    if (error) {
        Serial.printf("[MQTT] JSON parse error: %s\n", error.c_str());
        return;
    }

    const char* command = doc["command"];
    if (!command) {
        Serial.println("[MQTT] No 'command' field in message");
        return;
    }

    // Handle commands
    if (strcmp(command, "drive") == 0) {
        int speed = doc["speed"] | 0;
        int heading = doc["heading"] | 0;
        Serial.printf("[CMD] Drive: speed=%d, heading=%d\n", speed, heading);
        rvr.driveWithHeading(speed, heading);
    }
    else if (strcmp(command, "tank") == 0) {
        int left = doc["left"] | 0;
        int right = doc["right"] | 0;
        Serial.printf("[CMD] Tank: left=%d, right=%d\n", left, right);
        rvr.driveTankNormalized(left, right);
    }
    else if (strcmp(command, "raw") == 0) {
        int leftSpeed = doc["left_speed"] | 0;
        int rightSpeed = doc["right_speed"] | 0;
        const char* leftDir = doc["left_dir"] | "forward";
        const char* rightDir = doc["right_dir"] | "forward";
        RawMotorModes leftMode = (strcmp(leftDir, "reverse") == 0) ? RawMotorModes::reverse : RawMotorModes::forward;
        RawMotorModes rightMode = (strcmp(rightDir, "reverse") == 0) ? RawMotorModes::reverse : RawMotorModes::forward;
        Serial.printf("[CMD] Raw: L=%d(%s) R=%d(%s)\n", leftSpeed, leftDir, rightSpeed, rightDir);
        rvr.rawMotors(leftMode, leftSpeed, rightMode, rightSpeed);
    }
    else if (strcmp(command, "stop") == 0) {
        Serial.println("[CMD] Stop");
        rvr.driveStop();
    }
    else if (strcmp(command, "reset_yaw") == 0) {
        Serial.println("[CMD] Reset yaw");
        rvr.resetYaw();
    }
    else if (strcmp(command, "reset_locator") == 0) {
        Serial.println("[CMD] Reset locator");
        rvr.resetLocator();
    }
    else if (strcmp(command, "headlights") == 0) {
        int r = doc["r"] | 0;
        int g = doc["g"] | 0;
        int b = doc["b"] | 0;
        Serial.printf("[CMD] Headlights: RGB(%d,%d,%d)\n", r, g, b);
        rvr.setHeadlights(r, g, b);
    }
    else if (strcmp(command, "brakelights") == 0) {
        int r = doc["r"] | 0;
        int g = doc["g"] | 0;
        int b = doc["b"] | 0;
        Serial.printf("[CMD] Brakelights: RGB(%d,%d,%d)\n", r, g, b);
        rvr.setBrakelights(r, g, b);
    }
    else if (strcmp(command, "leds") == 0) {
        int r = doc["r"] | 0;
        int g = doc["g"] | 0;
        int b = doc["b"] | 0;
        Serial.printf("[CMD] All LEDs: RGB(%d,%d,%d)\n", r, g, b);
        rvr.setAllLEDsColor(r, g, b);
    }
    else if (strcmp(command, "wake") == 0) {
        Serial.println("[CMD] Wake RVR");
        rvr.wake();
    }
    else if (strcmp(command, "sleep") == 0) {
        Serial.println("[CMD] Sleep RVR");
        rvr.sleep();
    }
    else {
        Serial.printf("[MQTT] Unknown command: %s\n", command);
    }
}

// ============================================================================
// Setup
// ============================================================================

void setup() {
    Serial.begin(115200);
    delay(3000);

    Serial.println();
    Serial.println("==========================================");
    Serial.println("  XIAO ESP32S3 - Sphero RVR Controller");
    Serial.println("==========================================");
    Serial.println();

    // Initialize OLED display
    Wire.begin();  // Uses default I2C pins (SDA=D4/GPIO5, SCL=D5/GPIO6)
    if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_I2C_ADDR)) {
        Serial.println("OLED display not found!");
    } else {
        Serial.println("OLED display initialized");
        display.clearDisplay();
        display.setTextSize(1);
        display.setTextColor(SSD1306_WHITE);
        display.setCursor(0, 0);
        display.println("Sphero RVR");
        display.println("Controller");
        display.println();
        display.println("Connecting...");
        display.display();
    }

    Serial1.begin(115200, SERIAL_8N1, RVR_RX_PIN, RVR_TX_PIN);
    rvr.configUART(&Serial1);

    Serial.println("Connecting to RVR...");
    Serial.printf("TX Pin: GPIO%d, RX Pin: GPIO%d\n", RVR_TX_PIN, RVR_RX_PIN);
    Serial.println();

    // Register sleep callbacks to prevent/recover from auto-sleep
    rvr.setWillSleepNotifyCallback(onWillSleep);
    rvr.setDidSleepNotifyCallback(onDidSleep);

    // Wake RVR - send multiple times to ensure it receives
    Serial.println("Waking RVR...");
    for (int i = 0; i < 5; i++) {
        rvr.wake();
        delay(200);
    }
    Serial.println("RVR ready.");

    state = DemoState::INIT;
    stateTimer = millis();
    lastKeepAlive = millis();

    // Initialize AWS IoT (WiFi + MQTT)
    Serial.println();
    Serial.println("=== AWS IoT Initialization ===");
    if (awsIoT.begin()) {
        Serial.println("SPIFFS and certificates loaded");
        awsIoT.setCallback(handleMqttMessage);  // Register command handler
        if (awsIoT.connectWiFi()) {
            awsIoT.connectMQTT();
        }
    } else {
        Serial.println("AWS IoT init failed - continuing without cloud connectivity");
        Serial.println("To enable: run 'pio run -t uploadfs' to upload certificates");
    }
}

// ============================================================================
// Main Loop
// ============================================================================

// Publish RVR telemetry to AWS IoT
void publishRVRTelemetry() {
    if (!awsIoT.shouldPublish()) return;

    JsonDocument doc;

    // Battery status (from cached values updated via callbacks)
    doc["battery_percent"] = cachedBatteryPercent;
    doc["battery_state"] = cachedBatteryState;

    // IMU data
    if (rvr.hasIMUData()) {
        IMUData imu = rvr.getIMU();
        doc["imu"]["pitch"] = imu.pitch;
        doc["imu"]["roll"] = imu.roll;
        doc["imu"]["yaw"] = imu.yaw;

        AccelerometerData accel = rvr.getAccelerometer();
        doc["accelerometer"]["x"] = accel.x;
        doc["accelerometer"]["y"] = accel.y;
        doc["accelerometer"]["z"] = accel.z;

        GyroscopeData gyro = rvr.getGyroscope();
        doc["gyroscope"]["x"] = gyro.x;
        doc["gyroscope"]["y"] = gyro.y;
        doc["gyroscope"]["z"] = gyro.z;
    }

    // Color sensor
    if (rvr.hasColorData()) {
        ColorData color = rvr.getColor();
        doc["color"]["r"] = color.r;
        doc["color"]["g"] = color.g;
        doc["color"]["b"] = color.b;
        doc["color"]["confidence"] = (color.confidence * 100) / 255;
    }

    // Magnetometer/Compass
    if (rvr.hasMagnetometerData()) {
        doc["compass"]["heading"] = rvr.getCompassHeading();
    }

    // Ambient light
    if (rvr.hasAmbientLightData()) {
        doc["ambient_light_lux"] = rvr.getAmbientLight();
    }

    // Motor thermal
    if (rvr.hasMotorThermalData()) {
        MotorThermalData thermal = rvr.getMotorThermal();
        doc["motors"]["left_temp_c"] = thermal.leftMotorTemp;
        doc["motors"]["right_temp_c"] = thermal.rightMotorTemp;
        doc["motors"]["left_status"] = (thermal.leftStatus == ThermalProtectionStatus::ok) ? "OK" :
                                       (thermal.leftStatus == ThermalProtectionStatus::warn) ? "WARN" : "CRIT";
        doc["motors"]["right_status"] = (thermal.rightStatus == ThermalProtectionStatus::ok) ? "OK" :
                                        (thermal.rightStatus == ThermalProtectionStatus::warn) ? "WARN" : "CRIT";
    }

    // Encoders
    if (rvr.hasEncoderData()) {
        EncoderData enc = rvr.getEncoders();
        doc["encoders"]["left_ticks"] = enc.leftTicks;
        doc["encoders"]["right_ticks"] = enc.rightTicks;
    }

    // Locator (position)
    if (rvr.hasLocatorData()) {
        LocatorData loc = rvr.getLocator();
        doc["position"]["x_m"] = loc.x;
        doc["position"]["y_m"] = loc.y;
    }

    // Velocity
    if (rvr.hasVelocityData()) {
        VelocityData vel = rvr.getVelocity();
        doc["velocity"]["x_mps"] = vel.x;
        doc["velocity"]["y_mps"] = vel.y;
    }

    // Speed
    if (rvr.hasSpeedData()) {
        doc["speed_mps"] = rvr.getSpeed();
    }

    // Heading
    doc["heading_deg"] = rvr.getHeading();

    // Publish to AWS IoT
    awsIoT.publishTelemetry(doc);
}

void loop() {
    rvr.poll();

    // Process AWS IoT (WiFi reconnect, MQTT keepalive)
    awsIoT.loop();

    unsigned long now = millis();

    switch (state) {
        // --------------------------------------------------------------------
        case DemoState::INIT:
            if (now - stateTimer > 2000) {
                Serial.println("=== System Info ===");
                Serial.println("Nordic processor:");
                rvr.getMainApplicationVersion(RVR_PROCESSOR_NORDIC, onVersionReceived);
                state = DemoState::GET_VERSIONS;
                stateTimer = now;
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
            if (now - stateTimer > 800) {
                if (ledStep == 0) {
                    Serial.println();
                    Serial.println("=== LED Demo ===");
                    Serial.println("Headlights: RED");
                    rvr.setHeadlights(255, 0, 0);
                }
                else if (ledStep == 1) {
                    Serial.println("Headlights: GREEN");
                    rvr.setHeadlights(0, 255, 0);
                }
                else if (ledStep == 2) {
                    Serial.println("Headlights: BLUE");
                    rvr.setHeadlights(0, 0, 255);
                }
                else if (ledStep == 3) {
                    Serial.println("Brakelights: YELLOW");
                    rvr.setBrakelights(255, 255, 0);
                }
                else if (ledStep == 4) {
                    Serial.println("Status LEDs: PURPLE");
                    rvr.setStatusLEDs(255, 0, 255);
                }
                else {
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
            if (now - stateTimer > 2000) {
                if (driveStep == 0) {
                    Serial.println();
                    Serial.println("=== Drive Demo ===");
                    Serial.println("Resetting yaw...");
                    rvr.resetYaw();
                }
                else if (driveStep == 1) {
                    Serial.println("Forward (speed 100)...");
                    rvr.rawMotors(RawMotorModes::forward, 100,
                                  RawMotorModes::forward, 100);
                }
                else if (driveStep == 2) {
                    Serial.println("Stop...");
                    rvr.driveStop();
                }
                else if (driveStep == 3) {
                    Serial.println("Spin left...");
                    rvr.rawMotors(RawMotorModes::reverse, 80,
                                  RawMotorModes::forward, 80);
                }
                else if (driveStep == 4) {
                    Serial.println("Stop.");
                    rvr.driveStop();
                    state = DemoState::START_STREAMING;
                }
                driveStep++;
                stateTimer = now;
            }
            break;

        // --------------------------------------------------------------------
        case DemoState::START_STREAMING:
            if (now - stateTimer > 500) {
                Serial.println();
                Serial.println("=== Sensor Streaming (continuous) ===");
                Serial.println("Starting IMU + Accelerometer + Gyroscope + Color + Locator...");
                Serial.println();

                // Reset locator to set current position as origin
                rvr.resetLocator();
                delay(50);

                // Start motion sensors on ST processor (IMU, Accel, Gyro)
                rvr.startSensorStreaming(100);

                // Start locator streaming (Position, Velocity, Speed) on ST processor
                // This will reconfigure streaming to include both slot 1 and slot 2
                rvr.startLocatorStreaming(100);

                // Start color sensor on Nordic processor
                rvr.startColorStreaming(100);

                // Enable motor stall detection
                Serial.println("Enabling motor stall detection...");
                rvr.enableMotorStallNotify(true, onMotorStall);
                delay(50);

                // Enable gyro max detection (collision/tip-over)
                Serial.println("Enabling gyro max detection...");
                rvr.setGyroMaxNotifyCallback(onGyroMax);
                rvr.enableGyroMaxNotify(true);
                delay(50);

                // Enable battery state change notifications
                Serial.println("Enabling battery state notifications...");
                rvr.setBatteryStateChangeCallback(onBatteryStateChange);
                rvr.enableBatteryStateChangeNotify(true);
                delay(50);

                // Magnetometer is polled via getMagnetometerReading() in the loop

                state = DemoState::STREAMING_LOOP;
                lastPrintTime = now;
            }
            break;

        // --------------------------------------------------------------------
        case DemoState::STREAMING_LOOP:
            // Keep-alive: send periodic ping to prevent auto-sleep
            if (now - lastKeepAlive >= KEEP_ALIVE_INTERVAL) {
                lastKeepAlive = now;
                rvr.getBatteryPercentage([](GetBatteryPercentageReturn* r) {
                    if (r->isSuccessful) {
                        cachedBatteryPercent = r->percentage;
                    }
                });
            }

            // Periodically request magnetometer reading (one-shot from ST processor)
            if (now - lastMagRead >= MAG_READ_INTERVAL) {
                lastMagRead = now;
                rvr.getMagnetometerReading([](MagnetometerReadingReturn* r) {});
            }

            // Periodically request ambient light reading (one-shot from Nordic processor)
            if (now - lastLightRead >= LIGHT_READ_INTERVAL) {
                lastLightRead = now;
                rvr.getAmbientLightSensorValue([](AmbientLightReturn* r) {});
            }

            // Periodically request motor thermal status (one-shot from ST processor)
            if (now - lastThermalRead >= THERMAL_READ_INTERVAL) {
                lastThermalRead = now;
                rvr.getMotorThermalProtectionStatus([](MotorThermalProtectionReturn* r) {});
            }

            // Periodically request encoder counts (one-shot from ST processor)
            if (now - lastEncoderRead >= ENCODER_READ_INTERVAL) {
                lastEncoderRead = now;
                rvr.getEncoderCounts([](EncoderCountsReturn* r) {});
            }

            // Periodic drive demo every 2 minutes
            if (periodicDriveStep == -1 && now - lastDriveDemo >= DRIVE_DEMO_INTERVAL) {
                // Start a new drive sequence
                periodicDriveStep = 0;
                driveStepTimer = now;
                Serial.println();
                Serial.println("========================================");
                Serial.println("=== Periodic Drive Demo ===");
                // OLED will continue showing sensor data while driving
            }

            // Execute drive steps if active
            if (periodicDriveStep >= 0) {
                if (now - driveStepTimer >= 2000) {
                    driveStepTimer = now;
                    switch (periodicDriveStep) {
                        case 0:
                            Serial.println("Forward (speed 100)...");
                            rvr.rawMotors(RawMotorModes::forward, 100,
                                          RawMotorModes::forward, 100);
                            break;
                        case 1:
                            Serial.println("Stop...");
                            rvr.driveStop();
                            break;
                        case 2:
                            Serial.println("Spin left...");
                            rvr.rawMotors(RawMotorModes::reverse, 80,
                                          RawMotorModes::forward, 80);
                            break;
                        case 3:
                            Serial.println("Stop.");
                            rvr.driveStop();
                            break;
                        case 4:
                            Serial.println("=== Drive Demo Complete ===");
                            Serial.println("========================================");
                            Serial.println();
                            periodicDriveStep = -1;  // Done
                            lastDriveDemo = now;     // Reset timer for next demo
                            break;
                    }
                    if (periodicDriveStep >= 0) periodicDriveStep++;
                }
                // Continue to sensor display below - don't skip!
            }

            // Continuous sensor display - loops forever
            if (now - lastPrintTime >= 500) {
                lastPrintTime = now;

                Serial.println("----------------------------------------");

                if (rvr.hasIMUData()) {
                    IMUData imu = rvr.getIMU();
                    AccelerometerData accel = rvr.getAccelerometer();
                    GyroscopeData gyro = rvr.getGyroscope();

                    // Check for stale data (RVR may have gone to sleep)
                    if (now - imu.timestamp > STALE_DATA_THRESHOLD) {
                        Serial.println(">>> STALE DATA DETECTED - RVR may be asleep!");
                        wakeAndRestart();
                        lastDataTimestamp = now;  // Reset to avoid repeated triggers
                        break;
                    }
                    lastDataTimestamp = imu.timestamp;

                    Serial.printf("IMU:   Pitch: %7.2f  Roll: %7.2f  Yaw: %7.2f\n",
                                  imu.pitch, imu.roll, imu.yaw);
                    Serial.printf("Accel: X: %7.3fg  Y: %7.3fg  Z: %7.3fg\n",
                                  accel.x, accel.y, accel.z);
                    Serial.printf("Gyro:  X: %7.1f   Y: %7.1f   Z: %7.1f deg/s\n",
                                  gyro.x, gyro.y, gyro.z);
                } else {
                    Serial.println("Waiting for IMU data...");
                }

                if (rvr.hasColorData()) {
                    ColorData color = rvr.getColor();
                    Serial.printf("Color: R: %4d  G: %4d  B: %4d  Conf: %3d%%\n",
                                  color.r, color.g, color.b, (color.confidence * 100) / 255);
                } else {
                    Serial.println("Waiting for color data...");
                }

                if (rvr.hasMagnetometerData()) {
                    float compass = rvr.getCompassHeading();
                    // Convert heading to cardinal direction
                    const char* dir;
                    if (compass >= 337.5 || compass < 22.5)       dir = "N";
                    else if (compass >= 22.5 && compass < 67.5)   dir = "NE";
                    else if (compass >= 67.5 && compass < 112.5)  dir = "E";
                    else if (compass >= 112.5 && compass < 157.5) dir = "SE";
                    else if (compass >= 157.5 && compass < 202.5) dir = "S";
                    else if (compass >= 202.5 && compass < 247.5) dir = "SW";
                    else if (compass >= 247.5 && compass < 292.5) dir = "W";
                    else                                          dir = "NW";
                    Serial.printf("Compass: %.1f degrees (%s)\n", compass, dir);
                } else {
                    Serial.println("Waiting for compass data...");
                }

                if (rvr.hasAmbientLightData()) {
                    float lux = rvr.getAmbientLight();
                    Serial.printf("Light:   %.0f lux\n", lux);
                } else {
                    Serial.println("Waiting for light data...");
                }

                if (rvr.hasMotorThermalData()) {
                    MotorThermalData thermal = rvr.getMotorThermal();
                    const char* leftStat = thermal.leftStatus == ThermalProtectionStatus::ok ? "OK" :
                                          thermal.leftStatus == ThermalProtectionStatus::warn ? "WARN" : "CRIT";
                    const char* rightStat = thermal.rightStatus == ThermalProtectionStatus::ok ? "OK" :
                                           thermal.rightStatus == ThermalProtectionStatus::warn ? "WARN" : "CRIT";
                    Serial.printf("Motors:  L:%.1fC(%s) R:%.1fC(%s)\n",
                                  thermal.leftMotorTemp, leftStat,
                                  thermal.rightMotorTemp, rightStat);
                }

                if (rvr.hasEncoderData()) {
                    EncoderData enc = rvr.getEncoders();
                    Serial.printf("Encoders: L:%ld  R:%ld ticks\n",
                                  (long)enc.leftTicks, (long)enc.rightTicks);
                } else {
                    Serial.println("Waiting for encoder data...");
                }

                // Locator (position tracking)
                if (rvr.hasLocatorData()) {
                    LocatorData loc = rvr.getLocator();
                    Serial.printf("Position: X:%.3f  Y:%.3f meters\n", loc.x, loc.y);
                } else {
                    Serial.println("Waiting for locator data...");
                }

                // Velocity
                if (rvr.hasVelocityData()) {
                    VelocityData vel = rvr.getVelocity();
                    Serial.printf("Velocity: X:%.3f  Y:%.3f m/s\n", vel.x, vel.y);
                } else {
                    Serial.println("Waiting for velocity data...");
                }

                // Speed
                if (rvr.hasSpeedData()) {
                    Serial.printf("Speed:    %.3f m/s\n", rvr.getSpeed());
                } else {
                    Serial.println("Waiting for speed data...");
                }

                Serial.printf("Heading: %.1f degrees\n", rvr.getHeading());

                // Update OLED display
                updateOLED();

                // Publish telemetry to AWS IoT Core
                publishRVRTelemetry();
            }
            break;
    }
}
