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
    rightBrakelightBlue = 29,
    undercarriageWhite = 30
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

struct MotorFaultNotifyReturn {
    bool isSuccessful;
    bool isFault;
};

struct GetMotorFaultStateReturn {
    bool isSuccessful;
    bool isFault;
};

// ============================================================================
// Callback Types
// ============================================================================

typedef void (*GetMainApplicationVersionCallback)(GetMainApplicationVersionReturn* result);
typedef void (*GetBatteryPercentageCallback)(GetBatteryPercentageReturn* result);
typedef void (*GetBatteryVoltageStateCallback)(GetBatteryVoltageStateReturn* result);
typedef void (*WillSleepNotifyCallback)(bool isSuccessful);
typedef void (*DidSleepNotifyCallback)(bool isSuccessful);
typedef void (*MotorStallNotifyCallback)(MotorStallNotifyReturn* result);
typedef void (*MotorFaultNotifyCallback)(MotorFaultNotifyReturn* result);
typedef void (*GetMotorFaultStateCallback)(GetMotorFaultStateReturn* result);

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

    // ========================================================================
    // System Info Commands
    // ========================================================================

    /**
     * Get main application version from a processor.
     * @param target Target processor (RVR_PROCESSOR_NORDIC or RVR_PROCESSOR_ST)
     */
    void getMainApplicationVersion(uint8_t target, GetMainApplicationVersionCallback callback);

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
    WillSleepNotifyCallback _willSleepCallback;
    DidSleepNotifyCallback _didSleepCallback;

    uint8_t _pendingProcessor;

    // Internal methods
    void sendCommand(uint8_t targetId, uint8_t did, uint8_t cid,
                     uint8_t* data, uint8_t dataLen, bool requestResponse = false);
    void processPacket();
    uint8_t calculateChecksum(uint8_t* data, uint16_t len);
    void writeEscaped(uint8_t byte);
};

// Global instance
extern SpheroRVR rvr;

#endif // SPHERO_RVR_H
