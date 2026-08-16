/**
 * SpheroRVR Library for ESP32
 *
 * ESP32-compatible implementation of the Sphero RVR SDK.
 * Based on the official sphero-sdk-arduino-cpp API.
 *
 * Protocol reference: sphero-sdk-raspberrypi-python
 */

#ifndef SPHERO_RVR_H
#define SPHERO_RVR_H

#include <Arduino.h>

// ============================================================================
// Protocol Constants
// ============================================================================

// Packet framing
#define RVR_SOP             0x8D    // Start of packet
#define RVR_EOP             0xD8    // End of packet
#define RVR_ESCAPE          0xAB    // Escape character
#define RVR_ESCAPED_SOP     0x05    // Escaped SOP
#define RVR_ESCAPED_EOP     0x50    // Escaped EOP
#define RVR_ESCAPED_ESCAPE  0x23    // Escaped escape

// Device IDs
#define RVR_DID_API_AND_SHELL   0x10
#define RVR_DID_SYSTEM_INFO     0x11
#define RVR_DID_POWER           0x13
#define RVR_DID_DRIVE           0x16
#define RVR_DID_SENSOR          0x18
#define RVR_DID_CONNECTION      0x19
#define RVR_DID_IO              0x1A

// System Info Commands (0x11)
#define RVR_CMD_GET_MAIN_APP_VERSION    0x00
#define RVR_CMD_GET_BOOTLOADER_VERSION  0x01
#define RVR_CMD_GET_BOARD_REVISION      0x03
#define RVR_CMD_GET_MAC_ADDRESS         0x06
#define RVR_CMD_GET_STATS_ID            0x13
#define RVR_CMD_GET_PROCESSOR_NAME      0x1F
#define RVR_CMD_GET_SKU                 0x38
#define RVR_CMD_GET_CORE_UP_TIME        0x39

// Power Commands (0x13)
#define RVR_CMD_SLEEP                   0x01
#define RVR_CMD_WAKE                    0x0D
#define RVR_CMD_GET_BATTERY_PERCENTAGE  0x10
#define RVR_CMD_GET_BATTERY_VOLTAGE_STATE 0x17
#define RVR_CMD_WILL_SLEEP_NOTIFY       0x19
#define RVR_CMD_DID_SLEEP_NOTIFY        0x1A
#define RVR_CMD_ENABLE_BATTERY_STATE_NOTIFY 0x1B
#define RVR_CMD_BATTERY_STATE_NOTIFY    0x1C
#define RVR_CMD_GET_BATTERY_VOLTAGE     0x25

// Drive Commands (0x16)
#define RVR_CMD_RAW_MOTORS              0x01
#define RVR_CMD_RESET_YAW               0x06
#define RVR_CMD_DRIVE_WITH_HEADING      0x07
#define RVR_CMD_ENABLE_MOTOR_STALL_NOTIFY   0x25
#define RVR_CMD_MOTOR_STALL_NOTIFY      0x26
#define RVR_CMD_ENABLE_MOTOR_FAULT_NOTIFY   0x27
#define RVR_CMD_MOTOR_FAULT_NOTIFY      0x28
#define RVR_CMD_GET_MOTOR_FAULT_STATE   0x29
#define RVR_CMD_DRIVE_TANK_SI           0x32
#define RVR_CMD_DRIVE_TANK_NORMALIZED   0x33
#define RVR_CMD_DRIVE_STOP              0x42

// Sensor Commands (0x18)
#define RVR_CMD_ENABLE_GYRO_MAX_NOTIFY          0x0F
#define RVR_CMD_GYRO_MAX_NOTIFY                 0x10
#define RVR_CMD_RESET_LOCATOR_XY                0x13
#define RVR_CMD_SET_LOCATOR_FLAGS               0x17
#define RVR_CMD_GET_BOT_TO_BOT_IR_READINGS      0x22
#define RVR_CMD_GET_RGBC_SENSOR_VALUES          0x23
#define RVR_CMD_MAGNETOMETER_CALIBRATE          0x25
#define RVR_CMD_MAGNETOMETER_NORTH_YAW_NOTIFY   0x26
#define RVR_CMD_START_IR_BROADCASTING           0x27
#define RVR_CMD_START_IR_FOLLOWING              0x28
#define RVR_CMD_STOP_IR_BROADCASTING            0x29
#define RVR_CMD_IR_MESSAGE_RECEIVED_NOTIFY      0x2C
#define RVR_CMD_GET_AMBIENT_LIGHT               0x30
#define RVR_CMD_STOP_IR_FOLLOWING               0x32
#define RVR_CMD_START_IR_EVADING                0x33
#define RVR_CMD_STOP_IR_EVADING                 0x34
#define RVR_CMD_ENABLE_COLOR_DETECTION_NOTIFY   0x35
#define RVR_CMD_COLOR_DETECTION_NOTIFY          0x36
#define RVR_CMD_GET_CURRENT_COLOR               0x37
#define RVR_CMD_ENABLE_COLOR_DETECTION          0x38
#define RVR_CMD_CONFIGURE_STREAMING             0x39
#define RVR_CMD_START_STREAMING                 0x3A
#define RVR_CMD_STOP_STREAMING                  0x3B
#define RVR_CMD_CLEAR_STREAMING                 0x3C
#define RVR_CMD_STREAMING_DATA_NOTIFY           0x3D
#define RVR_CMD_ENABLE_IR_MESSAGE_NOTIFY        0x3E
#define RVR_CMD_SEND_IR_MESSAGE                 0x3F
#define RVR_CMD_GET_TEMPERATURE                 0x4A
#define RVR_CMD_GET_MOTOR_THERMAL_STATUS        0x4B
#define RVR_CMD_ENABLE_MOTOR_THERMAL_NOTIFY     0x4C
#define RVR_CMD_MOTOR_THERMAL_NOTIFY            0x4D
#define RVR_CMD_MAGNETOMETER_CALIBRATION_DONE   0x51
#define RVR_CMD_GET_MAGNETOMETER                0x52
#define RVR_CMD_GET_ENCODER_COUNTS              0x53

// IO Commands (0x1A) - Color Palette
#define RVR_CMD_GET_ACTIVE_COLOR_PALETTE        0x44
#define RVR_CMD_SET_ACTIVE_COLOR_PALETTE        0x45
#define RVR_CMD_GET_COLOR_IDENTIFICATION        0x46
#define RVR_CMD_LOAD_COLOR_PALETTE              0x47
#define RVR_CMD_SAVE_COLOR_PALETTE              0x48

// Streaming Service IDs (indices in SDK streaming_services dict)
#define RVR_STREAM_QUATERNION       0
#define RVR_STREAM_IMU              1
#define RVR_STREAM_ACCELEROMETER    2
#define RVR_STREAM_COLOR_DETECTION  3
#define RVR_STREAM_GYROSCOPE        4
#define RVR_STREAM_CORE_TIME_LOWER  5
#define RVR_STREAM_LOCATOR          6
#define RVR_STREAM_VELOCITY         7
#define RVR_STREAM_SPEED            8
#define RVR_STREAM_CORE_TIME_UPPER  9
#define RVR_STREAM_AMBIENT_LIGHT    10

// Streaming Slots
#define RVR_SLOT_1  1   // quaternion, imu, accelerometer, gyroscope (ST), color (Nordic)
#define RVR_SLOT_2  2   // locator, velocity, speed (ST), ambient_light (Nordic)
#define RVR_SLOT_3  3   // core_time (ST)

// Streaming Data Sizes
#define RVR_STREAM_SIZE_8BIT   0
#define RVR_STREAM_SIZE_16BIT  1
#define RVR_STREAM_SIZE_32BIT  2

// IO Commands (0x1A)
#define RVR_CMD_SET_ALL_LEDS            0x1A
#define RVR_CMD_RELEASE_LED_REQUESTS    0x4E

// Processor targets
#define RVR_PROCESSOR_NORDIC    0x01
#define RVR_PROCESSOR_ST        0x02

// Flags
#define RVR_FLAGS_IS_RESPONSE           0x01
#define RVR_FLAGS_REQUESTS_RESPONSE     0x02
#define RVR_FLAGS_REQUESTS_ERROR_RESPONSE 0x04
#define RVR_FLAGS_IS_ACTIVITY           0x08
#define RVR_FLAGS_HAS_TARGET            0x10
#define RVR_FLAGS_HAS_SOURCE            0x20

// Buffer sizes
#define RVR_RX_BUFFER_SIZE  256
#define RVR_TX_BUFFER_SIZE  64

// ============================================================================
// Enums (matching official SDK)
// ============================================================================

enum class RawMotorModes : uint8_t {
    off = 0,
    forward = 1,
    reverse = 2
};

enum class MotorIndexes : uint8_t {
    leftMotorIndex = 0,
    rightMotorIndex = 1
};

enum class DriveFlags : uint8_t {
    none = 0,
    driveReverse = 1 << 0,
    boost = 1 << 1,
    fastTurn = 1 << 2,
    leftDirection = 1 << 3,
    rightDirection = 1 << 4,
    enableDrift = 1 << 5
};

enum class BatteryVoltageStates : uint8_t {
    unknown = 0,
    ok = 1,
    low = 2,
    critical = 3
};

enum class LEDs : uint8_t {
    rightHeadlightRed = 0,
    rightHeadlightGreen = 1,
    rightHeadlightBlue = 2,
    leftHeadlightRed = 3,
    leftHeadlightGreen = 4,
    leftHeadlightBlue = 5,
    leftStatusIndicationRed = 6,
    leftStatusIndicationGreen = 7,
    leftStatusIndicationBlue = 8,
    rightStatusIndicationRed = 9,
    rightStatusIndicationGreen = 10,
    rightStatusIndicationBlue = 11,
    batteryDoorRearRed = 12,
    batteryDoorRearGreen = 13,
    batteryDoorRearBlue = 14,
    batteryDoorFrontRed = 15,
    batteryDoorFrontGreen = 16,
    batteryDoorFrontBlue = 17,
    powerButtonFrontRed = 18,
    powerButtonFrontGreen = 19,
    powerButtonFrontBlue = 20,
    powerButtonRearRed = 21,
    powerButtonRearGreen = 22,
    powerButtonRearBlue = 23,
    leftBrakelightRed = 24,
    leftBrakelightGreen = 25,
    leftBrakelightBlue = 26,
    rightBrakelightRed = 27,
    rightBrakelightGreen = 28,
    rightBrakelightBlue = 29
};

enum class Processors : uint8_t {
    nordic = 0x01,
    st = 0x02
};

// ============================================================================
// Callback Return Structures
// ============================================================================

struct GetMainApplicationVersionReturn {
    bool isSuccessful;
    uint16_t major;
    uint16_t minor;
    uint16_t revision;
};

struct GetBatteryPercentageReturn {
    bool isSuccessful;
    uint8_t percentage;
};

struct GetBatteryVoltageStateReturn {
    bool isSuccessful;
    BatteryVoltageStates state;
};

struct MotorStallNotifyReturn {
    bool isSuccessful;
    MotorIndexes motorIndex;
    bool isTriggered;
};

struct GyroMaxNotifyReturn {
    bool isSuccessful;
    uint8_t flags;      // Bit flags indicating which axes exceeded max
};

struct MotorFaultNotifyReturn {
    bool isSuccessful;
    bool isFault;
};

struct GetMotorFaultStateReturn {
    bool isSuccessful;
    bool isFault;
};

struct GetCurrentColorReturn {
    bool isSuccessful;
    uint8_t r;
    uint8_t g;
    uint8_t b;
    uint8_t colorIndex;
    float confidence;  // 0.0 to 1.0
};

struct RGBCSensorValuesReturn {
    bool isSuccessful;
    uint16_t red;
    uint16_t green;
    uint16_t blue;
    uint16_t clear;
};

struct MagnetometerReadingReturn {
    bool isSuccessful;
    float x;            // Magnetic field X (microtesla)
    float y;            // Magnetic field Y (microtesla)
    float z;            // Magnetic field Z (microtesla)
};

struct AmbientLightReturn {
    bool isSuccessful;
    float light;        // Light level in lux (0 to ~120000)
};

// Motor thermal protection status values
enum class ThermalProtectionStatus : uint8_t {
    ok = 0,
    warn = 1,
    critical = 2
};

struct MotorThermalProtectionReturn {
    bool isSuccessful;
    float leftMotorTemp;        // Temperature in Celsius
    float rightMotorTemp;       // Temperature in Celsius
    ThermalProtectionStatus leftStatus;
    ThermalProtectionStatus rightStatus;
};

struct EncoderCountsReturn {
    bool isSuccessful;
    int32_t leftTicks;          // Left wheel encoder ticks
    int32_t rightTicks;         // Right wheel encoder ticks
};

// ============================================================================
// Sensor Data Structures (for streaming)
// ============================================================================

struct IMUData {
    float pitch;    // -180 to 180 degrees
    float roll;     // -90 to 90 degrees
    float yaw;      // -180 to 180 degrees
    uint32_t timestamp;  // Last update time (millis)
};

struct AccelerometerData {
    float x;        // -16 to 16 g
    float y;
    float z;
    uint32_t timestamp;
};

struct GyroscopeData {
    float x;        // -2000 to 2000 deg/s
    float y;
    float z;
    uint32_t timestamp;
};

struct QuaternionData {
    float w;        // -1 to 1
    float x;
    float y;
    float z;
    uint32_t timestamp;
};

struct LocatorData {
    float x;        // Position in meters
    float y;
    uint32_t timestamp;
};

struct VelocityData {
    float x;        // Velocity in m/s
    float y;
    uint32_t timestamp;
};

struct SpeedData {
    float speed;    // Scalar speed in m/s
    uint32_t timestamp;
};

struct ColorData {
    uint8_t r;
    uint8_t g;
    uint8_t b;
    uint8_t index;
    uint8_t confidence;
    uint32_t timestamp;
};

struct AmbientLightData {
    float light;    // 0 to 120000 lux
    uint32_t timestamp;
};

struct MagnetometerData {
    float x;            // Magnetic field X (microtesla)
    float y;            // Magnetic field Y (microtesla)
    float z;            // Magnetic field Z (microtesla)
    float heading;      // Calculated compass heading (0-360 degrees)
    uint32_t timestamp;
};

struct MotorThermalData {
    float leftMotorTemp;        // Temperature in Celsius
    float rightMotorTemp;       // Temperature in Celsius
    ThermalProtectionStatus leftStatus;
    ThermalProtectionStatus rightStatus;
    uint32_t timestamp;
};

struct EncoderData {
    int32_t leftTicks;          // Left wheel encoder ticks (cumulative)
    int32_t rightTicks;         // Right wheel encoder ticks (cumulative)
    uint32_t timestamp;
};

// ============================================================================
// Callback Types
// ============================================================================

typedef void (*GetMainApplicationVersionCallback)(GetMainApplicationVersionReturn* result);
typedef void (*GetBatteryPercentageCallback)(GetBatteryPercentageReturn* result);
typedef void (*GetBatteryVoltageStateCallback)(GetBatteryVoltageStateReturn* result);
typedef void (*BatteryStateChangeCallback)(BatteryVoltageStates newState);
typedef void (*WillSleepNotifyCallback)(bool isSuccessful);
typedef void (*DidSleepNotifyCallback)(bool isSuccessful);
typedef void (*MotorStallNotifyCallback)(MotorStallNotifyReturn* result);
typedef void (*MotorFaultNotifyCallback)(MotorFaultNotifyReturn* result);
typedef void (*GyroMaxNotifyCallback)(GyroMaxNotifyReturn* result);
typedef void (*GetMotorFaultStateCallback)(GetMotorFaultStateReturn* result);
typedef void (*GetCurrentColorCallback)(GetCurrentColorReturn* result);
typedef void (*RGBCSensorValuesCallback)(RGBCSensorValuesReturn* result);
typedef void (*ColorDetectionNotifyCallback)(ColorData* data);
typedef void (*MagnetometerReadingCallback)(MagnetometerReadingReturn* result);
typedef void (*MagnetometerCalibrationCompleteCallback)(bool success);
typedef void (*AmbientLightCallback)(AmbientLightReturn* result);
typedef void (*MotorThermalProtectionCallback)(MotorThermalProtectionReturn* result);
typedef void (*MotorThermalNotifyCallback)(MotorThermalData* data);
typedef void (*EncoderCountsCallback)(EncoderCountsReturn* result);

// Generic response callback
typedef void (*GenericResponseCallback)(bool success, uint8_t errorCode);

// ============================================================================
// SpheroRVR Class
// ============================================================================

class SpheroRVR {
public:
    SpheroRVR();

    // Configuration
    void configUART(HardwareSerial* port);
    void poll();

    // ========================================================================
    // Drive Commands
    // ========================================================================

    /**
     * Control motors directly with mode and speed.
     * @param leftMode Motor mode (off, forward, reverse)
     * @param leftSpeed Speed 0-255
     * @param rightMode Motor mode (off, forward, reverse)
     * @param rightSpeed Speed 0-255
     */
    void rawMotors(RawMotorModes leftMode, uint8_t leftSpeed,
                   RawMotorModes rightMode, uint8_t rightSpeed);

    /**
     * Reset the yaw angle to zero.
     */
    void resetYaw();

    /**
     * Drive with a specific speed and heading.
     * @param speed Speed 0-255
     * @param heading Heading in degrees 0-359
     * @param flags Drive flags (see DriveFlags enum)
     */
    void driveWithHeading(uint8_t speed, uint16_t heading, uint8_t flags = 0);

    /**
     * Drive using tank-style normalized control.
     * @param leftVelocity Left track velocity -128 to 127
     * @param rightVelocity Right track velocity -128 to 127
     */
    void driveTankNormalized(int8_t leftVelocity, int8_t rightVelocity);

    /**
     * Stop driving.
     */
    void driveStop();

    /**
     * Enable/disable motor stall notifications.
     */
    void enableMotorStallNotify(bool isEnabled, MotorStallNotifyCallback callback);

    /**
     * Enable/disable motor fault notifications.
     */
    void enableMotorFaultNotify(bool isEnabled, MotorFaultNotifyCallback callback);

    /**
     * Get current motor fault state.
     */
    void getMotorFaultState(GetMotorFaultStateCallback callback);

    // ========================================================================
    // Gyro Max Notify
    // ========================================================================

    /**
     * Enable/disable gyro max notifications.
     * Notifies when angular velocity exceeds the maximum threshold.
     * Useful for detecting collisions, tip-overs, or sudden rotations.
     * @param isEnabled true to enable, false to disable
     */
    void enableGyroMaxNotify(bool isEnabled);

    /**
     * Set callback for gyro max notifications.
     * @param callback Callback function or nullptr to disable
     */
    void setGyroMaxNotifyCallback(GyroMaxNotifyCallback callback);

    // ========================================================================
    // LED Commands
    // ========================================================================

    /**
     * Set multiple LEDs at once.
     * @param ledGroup Bitmask of which LEDs to control
     * @param ledBrightnessValues Array of brightness values (0-255)
     * @param count Number of values in array
     */
    void setAllLeds(uint32_t ledGroup, uint8_t* ledBrightnessValues, uint8_t count);

    /**
     * Release LED control back to the system.
     */
    void releaseLedRequests();

    // ========================================================================
    // Power Commands
    // ========================================================================

    /**
     * Wake the RVR from sleep.
     */
    void wake();

    /**
     * Put the RVR to sleep.
     */
    void sleep();

    /**
     * Get battery percentage.
     */
    void getBatteryPercentage(GetBatteryPercentageCallback callback);

    /**
     * Get battery voltage state.
     */
    void getBatteryVoltageState(GetBatteryVoltageStateCallback callback);

    /**
     * Set callback for will-sleep notification.
     */
    void setWillSleepNotifyCallback(WillSleepNotifyCallback callback);

    /**
     * Set callback for did-sleep notification.
     */
    void setDidSleepNotifyCallback(DidSleepNotifyCallback callback);

    /**
     * Enable/disable battery state change notifications.
     * Notifies when battery state changes (e.g., from OK to LOW to CRITICAL).
     * @param isEnabled true to enable, false to disable
     */
    void enableBatteryStateChangeNotify(bool isEnabled);

    /**
     * Set callback for battery state change notifications.
     * @param callback Callback function or nullptr to disable
     */
    void setBatteryStateChangeCallback(BatteryStateChangeCallback callback);

    // ========================================================================
    // System Info Commands
    // ========================================================================

    /**
     * Get main application version from a processor.
     * @param target Target processor (RVR_PROCESSOR_NORDIC or RVR_PROCESSOR_ST)
     */
    void getMainApplicationVersion(uint8_t target, GetMainApplicationVersionCallback callback);

    // ========================================================================
    // Sensor Streaming (NEW - cached value pattern)
    // ========================================================================

    /**
     * Start IMU streaming at specified interval.
     * @param intervalMs Streaming interval in milliseconds (min 33ms)
     */
    void startIMUStreaming(uint16_t intervalMs = 50);

    /**
     * Start accelerometer streaming at specified interval.
     * @param intervalMs Streaming interval in milliseconds (min 33ms)
     */
    void startAccelerometerStreaming(uint16_t intervalMs = 50);

    /**
     * Start gyroscope streaming at specified interval.
     * @param intervalMs Streaming interval in milliseconds (min 33ms)
     */
    void startGyroscopeStreaming(uint16_t intervalMs = 50);

    /**
     * Start full sensor streaming (IMU + Accelerometer + Gyroscope).
     * @param intervalMs Streaming interval in milliseconds (min 33ms)
     */
    void startSensorStreaming(uint16_t intervalMs = 50);

    /**
     * Stop all sensor streaming.
     */
    void stopSensorStreaming();

    // ========================================================================
    // Sensor Getters (instant - returns cached values)
    // ========================================================================

    /** Get latest IMU data (pitch, roll, yaw). */
    IMUData getIMU();

    /** Get latest accelerometer data (x, y, z in g). */
    AccelerometerData getAccelerometer();

    /** Get latest gyroscope data (x, y, z in deg/s). */
    GyroscopeData getGyroscope();

    /** Convenience: Get current heading (yaw) in degrees. */
    float getHeading();

    /** Convenience: Get current pitch in degrees. */
    float getPitch();

    /** Convenience: Get current roll in degrees. */
    float getRoll();

    /** Check if IMU data has been received. */
    bool hasIMUData();

    // ========================================================================
    // Color Sensor
    // ========================================================================

    /**
     * Enable or disable the color detection sensor.
     * Must be called before using color streaming or one-shot reads.
     * @param enabled True to enable, false to disable
     */
    void enableColorDetection(bool enabled);

    /**
     * Start color detection streaming at specified interval.
     * Color detection must be enabled first with enableColorDetection(true).
     * Note: Color sensor streams from Nordic processor (separate from IMU/Accel/Gyro on ST).
     * @param intervalMs Streaming interval in milliseconds (min 33ms)
     */
    void startColorStreaming(uint16_t intervalMs = 50);

    /**
     * Stop color streaming.
     */
    void stopColorStreaming();

    /**
     * Get current detected color (one-shot read).
     * Color detection must be enabled first.
     * @param callback Callback function receiving color data
     */
    void getCurrentDetectedColor(GetCurrentColorCallback callback);

    /**
     * Get raw RGBC sensor values (one-shot read).
     * @param callback Callback function receiving raw values
     */
    void getRGBCSensorValues(RGBCSensorValuesCallback callback);

    /**
     * Set callback for continuous color detection notifications.
     * Called when streaming is active and color is detected.
     * @param callback Callback function or nullptr to disable
     */
    void setColorDetectionNotifyCallback(ColorDetectionNotifyCallback callback);

    /** Get latest color data from streaming. */
    ColorData getColor();

    /** Check if color data has been received. */
    bool hasColorData();

    // ========================================================================
    // Magnetometer / Compass
    // ========================================================================

    /**
     * Get magnetometer reading (one-shot).
     * Returns magnetic field vector in microtesla.
     * @param callback Callback function receiving magnetometer data
     */
    void getMagnetometerReading(MagnetometerReadingCallback callback);

    /**
     * Start magnetometer calibration to north.
     * RVR should be placed on a flat surface and rotated 360 degrees slowly.
     * Use setMagnetometerCalibrationCompleteCallback to know when done.
     */
    void magnetometerCalibrateToNorth();

    /**
     * Set callback for magnetometer calibration complete notification.
     * @param callback Callback function or nullptr to disable
     */
    void setMagnetometerCalibrationCompleteCallback(MagnetometerCalibrationCompleteCallback callback);

    /**
     * Get compass heading from last magnetometer reading.
     * Returns heading in degrees (0-360, where 0 = North).
     * Note: Call getMagnetometerReading() first to update the value.
     */
    float getCompassHeading();

    /**
     * Get latest magnetometer data.
     */
    MagnetometerData getMagnetometer();

    /**
     * Check if magnetometer data has been received.
     */
    bool hasMagnetometerData();

    // ========================================================================
    // Ambient Light Sensor
    // ========================================================================

    /**
     * Get ambient light sensor reading (one-shot).
     * Returns light level in lux (0 to ~120000).
     * @param callback Callback function receiving light data
     */
    void getAmbientLightSensorValue(AmbientLightCallback callback);

    /**
     * Get latest ambient light reading in lux.
     * Note: Call getAmbientLightSensorValue() first to update the value.
     */
    float getAmbientLight();

    /**
     * Get latest ambient light data with timestamp.
     */
    AmbientLightData getAmbientLightData();

    /**
     * Check if ambient light data has been received.
     */
    bool hasAmbientLightData();

    // ========================================================================
    // Motor Thermal Protection
    // ========================================================================

    /**
     * Get motor thermal protection status (one-shot).
     * Returns temperatures and protection status for both motors.
     * @param callback Callback function receiving thermal data
     */
    void getMotorThermalProtectionStatus(MotorThermalProtectionCallback callback);

    /**
     * Enable/disable motor thermal protection notifications.
     * When enabled, receives async notifications on thermal status changes.
     * @param enable true to enable, false to disable
     */
    void enableMotorThermalProtectionNotify(bool enable);

    /**
     * Set callback for motor thermal protection notifications.
     * @param callback Callback function or nullptr to disable
     */
    void setMotorThermalNotifyCallback(MotorThermalNotifyCallback callback);

    /**
     * Get latest motor thermal data.
     */
    MotorThermalData getMotorThermal();

    /**
     * Check if motor thermal data has been received.
     */
    bool hasMotorThermalData();

    // ========================================================================
    // Wheel Encoders
    // ========================================================================

    /**
     * Get encoder counts (one-shot).
     * Returns cumulative tick counts for both wheels.
     * @param callback Callback function receiving encoder data
     */
    void getEncoderCounts(EncoderCountsCallback callback);

    /**
     * Get latest encoder data.
     */
    EncoderData getEncoders();

    /**
     * Get left wheel encoder ticks.
     */
    int32_t getLeftEncoder();

    /**
     * Get right wheel encoder ticks.
     */
    int32_t getRightEncoder();

    /**
     * Check if encoder data has been received.
     */
    bool hasEncoderData();

    // ========================================================================
    // Locator (Position Tracking)
    // ========================================================================

    /**
     * Reset the locator X and Y position to zero.
     * Call this to set the current position as the origin.
     */
    void resetLocator();

    /**
     * Set locator flags.
     * @param flags Locator configuration flags (0 = default)
     */
    void setLocatorFlags(uint8_t flags);

    /**
     * Start locator streaming (position + velocity + speed).
     * Streams X/Y position in meters, velocity vector in m/s, and scalar speed.
     * @param intervalMs Streaming interval in milliseconds (min 33ms)
     */
    void startLocatorStreaming(uint16_t intervalMs = 50);

    /**
     * Stop locator streaming.
     */
    void stopLocatorStreaming();

    /**
     * Get latest locator position data.
     */
    LocatorData getLocator();

    /**
     * Get X position in meters.
     */
    float getPositionX();

    /**
     * Get Y position in meters.
     */
    float getPositionY();

    /**
     * Check if locator data has been received.
     */
    bool hasLocatorData();

    // ========================================================================
    // Velocity
    // ========================================================================

    /**
     * Get latest velocity data (X/Y components in m/s).
     */
    VelocityData getVelocity();

    /**
     * Get velocity X component in m/s.
     */
    float getVelocityX();

    /**
     * Get velocity Y component in m/s.
     */
    float getVelocityY();

    /**
     * Check if velocity data has been received.
     */
    bool hasVelocityData();

    // ========================================================================
    // Speed
    // ========================================================================

    /**
     * Get latest speed data (scalar speed in m/s).
     */
    SpeedData getSpeedData();

    /**
     * Get current speed in m/s.
     */
    float getSpeed();

    /**
     * Check if speed data has been received.
     */
    bool hasSpeedData();

    // ========================================================================
    // LED Helper Methods (convenience wrappers)
    // ========================================================================

    /** Set both headlights to specified RGB color. */
    void setHeadlights(uint8_t r, uint8_t g, uint8_t b);

    /** Set both brakelights to specified RGB color. */
    void setBrakelights(uint8_t r, uint8_t g, uint8_t b);

    /** Set left and right status LEDs to specified RGB color. */
    void setStatusLEDs(uint8_t r, uint8_t g, uint8_t b);

    /** Set independently addressable driving lights in one command. */
    void setDriveLEDs(uint8_t leftHeadR, uint8_t leftHeadG, uint8_t leftHeadB,
                      uint8_t rightHeadR, uint8_t rightHeadG, uint8_t rightHeadB,
                      uint8_t leftStatusR, uint8_t leftStatusG, uint8_t leftStatusB,
                      uint8_t rightStatusR, uint8_t rightStatusG, uint8_t rightStatusB,
                      uint8_t leftRearR, uint8_t leftRearG, uint8_t leftRearB,
                      uint8_t rightRearR, uint8_t rightRearG, uint8_t rightRearB);

    /** Set all LEDs to specified RGB color. */
    void setAllLEDsColor(uint8_t r, uint8_t g, uint8_t b);

private:
    HardwareSerial* _serial;
    uint8_t _seq;

    // RX state machine
    uint8_t _rxBuffer[RVR_RX_BUFFER_SIZE];
    uint16_t _rxIndex;
    bool _inPacket;
    bool _escaped;

    // Pending callbacks
    GetMainApplicationVersionCallback _versionCallback;
    GetBatteryPercentageCallback _batteryPercentageCallback;
    GetBatteryVoltageStateCallback _batteryStateCallback;
    GetMotorFaultStateCallback _motorFaultCallback;
    MotorStallNotifyCallback _motorStallNotifyCallback;
    MotorFaultNotifyCallback _motorFaultNotifyCallback;
    GyroMaxNotifyCallback _gyroMaxNotifyCallback;
    WillSleepNotifyCallback _willSleepCallback;
    DidSleepNotifyCallback _didSleepCallback;
    BatteryStateChangeCallback _batteryStateChangeCallback;
    GetCurrentColorCallback _currentColorCallback;
    RGBCSensorValuesCallback _rgbcCallback;
    ColorDetectionNotifyCallback _colorNotifyCallback;
    MagnetometerReadingCallback _magnetometerCallback;
    MagnetometerCalibrationCompleteCallback _magnetometerCalibrationCallback;
    AmbientLightCallback _ambientLightCallback;
    MotorThermalProtectionCallback _motorThermalCallback;
    MotorThermalNotifyCallback _motorThermalNotifyCallback;
    EncoderCountsCallback _encoderCallback;

    uint8_t _pendingProcessor;

    // Cached sensor data (updated by streaming)
    IMUData _imuData;
    AccelerometerData _accelData;
    GyroscopeData _gyroData;
    ColorData _colorData;
    MagnetometerData _magnetometerData;
    AmbientLightData _ambientLightData;
    MotorThermalData _motorThermalData;
    EncoderData _encoderData;
    LocatorData _locatorData;
    VelocityData _velocityData;
    SpeedData _speedData;

    // Streaming state
    bool _imuStreamEnabled;
    bool _accelStreamEnabled;
    bool _gyroStreamEnabled;
    bool _colorStreamEnabled;
    bool _colorDetectionEnabled;
    bool _locatorStreamEnabled;
    bool _velocityStreamEnabled;
    bool _speedStreamEnabled;
    uint16_t _streamInterval;

    // Track which services are enabled in current slot config
    uint8_t _enabledServicesSlot1ST;      // ST processor (IMU, Accel, Gyro)
    uint8_t _enabledServicesSlot1Nordic;  // Nordic processor (Color)
    uint8_t _enabledServicesSlot2ST;      // ST processor (Locator, Velocity, Speed)

    // Internal methods
    void sendCommand(uint8_t targetId, uint8_t did, uint8_t cid,
                     uint8_t* data, uint8_t dataLen, bool requestResponse = false);
    void processPacket();
    uint8_t calculateChecksum(uint8_t* data, uint16_t len);
    void writeEscaped(uint8_t byte);

    // Streaming helpers
    void configureAndStartStreamingST(uint16_t intervalMs);
    void configureAndStartStreamingNordic(uint16_t intervalMs);
    void configureAndStartStreamingSlot2ST(uint16_t intervalMs);
    void processStreamingData(uint8_t* data, uint8_t len, uint8_t processor);
    void processStreamingDataSlot2(uint8_t* data, uint8_t len);
    float normalizeValue(uint32_t raw, float minVal, float maxVal);
};

// Global instance
extern SpheroRVR rvr;

#endif // SPHERO_RVR_H
