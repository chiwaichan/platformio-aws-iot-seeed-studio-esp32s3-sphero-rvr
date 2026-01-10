/**
 * SpheroRVR Library for ESP32
 * Implementation file
 */

#include "SpheroRVR.h"

// Global instance
SpheroRVR rvr;

// ============================================================================
// Constructor
// ============================================================================

SpheroRVR::SpheroRVR() :
    _serial(nullptr),
    _seq(0),
    _rxIndex(0),
    _inPacket(false),
    _escaped(false),
    _versionCallback(nullptr),
    _batteryPercentageCallback(nullptr),
    _batteryStateCallback(nullptr),
    _motorFaultCallback(nullptr),
    _motorStallNotifyCallback(nullptr),
    _motorFaultNotifyCallback(nullptr),
    _willSleepCallback(nullptr),
    _didSleepCallback(nullptr),
    _pendingProcessor(0) {
}

// ============================================================================
// Configuration
// ============================================================================

void SpheroRVR::configUART(HardwareSerial* port) {
    _serial = port;
}

// ============================================================================
// Poll - Process incoming data
// ============================================================================

void SpheroRVR::poll() {
    if (!_serial) return;

    while (_serial->available()) {
        uint8_t byte = _serial->read();

        // Debug: show received bytes
        Serial.printf("[RX] 0x%02X\n", byte);

        if (byte == RVR_SOP) {
            // Start of new packet
            _rxIndex = 0;
            _inPacket = true;
            _escaped = false;
            Serial.println("[RX] SOP - Start of packet");
            continue;
        }

        if (!_inPacket) continue;

        if (byte == RVR_EOP) {
            // End of packet - process it
            _inPacket = false;
            processPacket();
            continue;
        }

        if (byte == RVR_ESCAPE) {
            _escaped = true;
            continue;
        }

        if (_escaped) {
            _escaped = false;
            if (byte == RVR_ESCAPED_SOP) byte = RVR_SOP;
            else if (byte == RVR_ESCAPED_EOP) byte = RVR_EOP;
            else if (byte == RVR_ESCAPED_ESCAPE) byte = RVR_ESCAPE;
        }

        if (_rxIndex < RVR_RX_BUFFER_SIZE) {
            _rxBuffer[_rxIndex++] = byte;
        }
    }
}

// ============================================================================
// Drive Commands
// ============================================================================

void SpheroRVR::rawMotors(RawMotorModes leftMode, uint8_t leftSpeed,
                          RawMotorModes rightMode, uint8_t rightSpeed) {
    uint8_t data[4];
    data[0] = static_cast<uint8_t>(leftMode);
    data[1] = leftSpeed;
    data[2] = static_cast<uint8_t>(rightMode);
    data[3] = rightSpeed;

    sendCommand(RVR_PROCESSOR_ST, RVR_DID_DRIVE, RVR_CMD_RAW_MOTORS, data, 4);
}

void SpheroRVR::resetYaw() {
    sendCommand(RVR_PROCESSOR_ST, RVR_DID_DRIVE, RVR_CMD_RESET_YAW, nullptr, 0);
}

void SpheroRVR::driveWithHeading(uint8_t speed, uint16_t heading, uint8_t flags) {
    uint8_t data[4];
    data[0] = speed;
    data[1] = (heading >> 8) & 0xFF;  // Heading high byte
    data[2] = heading & 0xFF;          // Heading low byte
    data[3] = flags;

    sendCommand(RVR_PROCESSOR_ST, RVR_DID_DRIVE, RVR_CMD_DRIVE_WITH_HEADING, data, 4);
}

void SpheroRVR::driveTankNormalized(int8_t leftVelocity, int8_t rightVelocity) {
    uint8_t data[2];
    data[0] = static_cast<uint8_t>(leftVelocity);
    data[1] = static_cast<uint8_t>(rightVelocity);

    sendCommand(RVR_PROCESSOR_ST, RVR_DID_DRIVE, RVR_CMD_DRIVE_TANK_NORMALIZED, data, 2);
}

void SpheroRVR::driveStop() {
    sendCommand(RVR_PROCESSOR_ST, RVR_DID_DRIVE, RVR_CMD_DRIVE_STOP, nullptr, 0);
}

void SpheroRVR::enableMotorStallNotify(bool isEnabled, MotorStallNotifyCallback callback) {
    _motorStallNotifyCallback = callback;
    uint8_t data[1] = { isEnabled ? (uint8_t)1 : (uint8_t)0 };
    sendCommand(RVR_PROCESSOR_ST, RVR_DID_DRIVE, RVR_CMD_ENABLE_MOTOR_STALL_NOTIFY, data, 1, true);
}

void SpheroRVR::enableMotorFaultNotify(bool isEnabled, MotorFaultNotifyCallback callback) {
    _motorFaultNotifyCallback = callback;
    uint8_t data[1] = { isEnabled ? (uint8_t)1 : (uint8_t)0 };
    sendCommand(RVR_PROCESSOR_ST, RVR_DID_DRIVE, RVR_CMD_ENABLE_MOTOR_FAULT_NOTIFY, data, 1, true);
}

void SpheroRVR::getMotorFaultState(GetMotorFaultStateCallback callback) {
    _motorFaultCallback = callback;
    sendCommand(RVR_PROCESSOR_ST, RVR_DID_DRIVE, RVR_CMD_GET_MOTOR_FAULT_STATE, nullptr, 0, true);
}

// ============================================================================
// LED Commands
// ============================================================================

void SpheroRVR::setAllLeds(uint32_t ledGroup, uint8_t* ledBrightnessValues, uint8_t count) {
    // LED command format: 4 bytes for ledGroup + brightness values
    uint8_t data[36];  // Max: 4 + 32 brightness values
    uint8_t idx = 0;

    // LED group as 32-bit big-endian
    data[idx++] = (ledGroup >> 24) & 0xFF;
    data[idx++] = (ledGroup >> 16) & 0xFF;
    data[idx++] = (ledGroup >> 8) & 0xFF;
    data[idx++] = ledGroup & 0xFF;

    // Add brightness values
    for (uint8_t i = 0; i < count && idx < 36; i++) {
        data[idx++] = ledBrightnessValues[i];
    }

    sendCommand(RVR_PROCESSOR_ST, RVR_DID_IO, RVR_CMD_SET_ALL_LEDS, data, idx);
}

void SpheroRVR::releaseLedRequests() {
    sendCommand(RVR_PROCESSOR_ST, RVR_DID_IO, RVR_CMD_RELEASE_LED_REQUESTS, nullptr, 0);
}

// ============================================================================
// Power Commands
// ============================================================================

void SpheroRVR::wake() {
    sendCommand(RVR_PROCESSOR_NORDIC, RVR_DID_POWER, RVR_CMD_WAKE, nullptr, 0);
}

void SpheroRVR::sleep() {
    sendCommand(RVR_PROCESSOR_NORDIC, RVR_DID_POWER, RVR_CMD_SLEEP, nullptr, 0);
}

void SpheroRVR::getBatteryPercentage(GetBatteryPercentageCallback callback) {
    _batteryPercentageCallback = callback;
    sendCommand(RVR_PROCESSOR_NORDIC, RVR_DID_POWER, RVR_CMD_GET_BATTERY_PERCENTAGE, nullptr, 0, true);
}

void SpheroRVR::getBatteryVoltageState(GetBatteryVoltageStateCallback callback) {
    _batteryStateCallback = callback;
    sendCommand(RVR_PROCESSOR_NORDIC, RVR_DID_POWER, RVR_CMD_GET_BATTERY_VOLTAGE_STATE, nullptr, 0, true);
}

void SpheroRVR::setWillSleepNotifyCallback(WillSleepNotifyCallback callback) {
    _willSleepCallback = callback;
}

void SpheroRVR::setDidSleepNotifyCallback(DidSleepNotifyCallback callback) {
    _didSleepCallback = callback;
}

// ============================================================================
// System Info Commands
// ============================================================================

void SpheroRVR::getMainApplicationVersion(uint8_t target, GetMainApplicationVersionCallback callback) {
    _versionCallback = callback;
    _pendingProcessor = target;
    sendCommand(target, RVR_DID_SYSTEM_INFO, RVR_CMD_GET_MAIN_APP_VERSION, nullptr, 0, true);
}

// ============================================================================
// Internal: Send Command
// ============================================================================

void SpheroRVR::sendCommand(uint8_t targetId, uint8_t did, uint8_t cid,
                            uint8_t* data, uint8_t dataLen, bool requestResponse) {
    if (!_serial) return;

    // Debug: print command being sent
    Serial.printf("[TX] target=0x%02X did=0x%02X cid=0x%02X len=%d flags=0x%02X\n",
                  targetId, did, cid, dataLen,
                  RVR_FLAGS_HAS_TARGET | RVR_FLAGS_IS_ACTIVITY | (requestResponse ? RVR_FLAGS_REQUESTS_RESPONSE : 0));

    // Build packet (without SOP/EOP, those are added during write)
    uint8_t packet[RVR_TX_BUFFER_SIZE];
    uint8_t idx = 0;

    // Flags - match Python SDK: HAS_TARGET + IS_ACTIVITY, NO source
    uint8_t flags = RVR_FLAGS_HAS_TARGET | RVR_FLAGS_IS_ACTIVITY;
    if (requestResponse) {
        flags |= RVR_FLAGS_REQUESTS_RESPONSE;
    }

    packet[idx++] = flags;
    packet[idx++] = targetId;      // Target (Nordic or ST processor)
    // NO source byte - Python SDK doesn't send one
    packet[idx++] = did;           // Device ID
    packet[idx++] = cid;           // Command ID
    packet[idx++] = _seq++;        // Sequence number

    // Add data payload
    for (uint8_t i = 0; i < dataLen && idx < RVR_TX_BUFFER_SIZE - 1; i++) {
        packet[idx++] = data[i];
    }

    // Calculate checksum (sum of all bytes, inverted)
    uint8_t chksum = calculateChecksum(packet, idx);
    packet[idx++] = chksum;

    // Debug: print raw packet bytes
    Serial.print("[TX RAW] ");
    Serial.printf("%02X ", RVR_SOP);
    for (uint8_t i = 0; i < idx; i++) {
        Serial.printf("%02X ", packet[i]);
    }
    Serial.printf("%02X\n", RVR_EOP);

    // Write packet with escaping
    _serial->write(RVR_SOP);
    for (uint8_t i = 0; i < idx; i++) {
        writeEscaped(packet[i]);
    }
    _serial->write(RVR_EOP);
    _serial->flush();
}

// ============================================================================
// Internal: Write with escaping
// ============================================================================

void SpheroRVR::writeEscaped(uint8_t byte) {
    if (byte == RVR_SOP) {
        _serial->write(RVR_ESCAPE);
        _serial->write(RVR_ESCAPED_SOP);
    } else if (byte == RVR_EOP) {
        _serial->write(RVR_ESCAPE);
        _serial->write(RVR_ESCAPED_EOP);
    } else if (byte == RVR_ESCAPE) {
        _serial->write(RVR_ESCAPE);
        _serial->write(RVR_ESCAPED_ESCAPE);
    } else {
        _serial->write(byte);
    }
}

// ============================================================================
// Internal: Calculate checksum
// ============================================================================

uint8_t SpheroRVR::calculateChecksum(uint8_t* data, uint16_t len) {
    uint8_t sum = 0;
    for (uint16_t i = 0; i < len; i++) {
        sum += data[i];
    }
    return ~sum;  // Invert (XOR with 0xFF)
}

// ============================================================================
// Internal: Process received packet
// ============================================================================

void SpheroRVR::processPacket() {
    if (_rxIndex < 6) return;  // Minimum packet size

    // Verify checksum
    uint8_t sum = 0;
    for (uint16_t i = 0; i < _rxIndex; i++) {
        sum += _rxBuffer[i];
    }
    if (sum != 0xFF) {
        return;  // Bad checksum
    }

    // Parse header
    uint8_t flags = _rxBuffer[0];
    uint8_t idx = 1;

    // Skip target if present
    if (flags & RVR_FLAGS_HAS_TARGET) idx++;
    // Skip source if present
    if (flags & RVR_FLAGS_HAS_SOURCE) idx++;

    uint8_t did = _rxBuffer[idx++];
    uint8_t cid = _rxBuffer[idx++];
    uint8_t seq = _rxBuffer[idx++];
    (void)seq;  // Unused for now

    // Check if this is a response
    bool isResponse = (flags & RVR_FLAGS_IS_RESPONSE) != 0;

    // Calculate data length (total - header - checksum)
    uint8_t dataLen = _rxIndex - idx - 1;

    // ========================================================================
    // Handle responses
    // ========================================================================

    if (isResponse) {
        // System Info: Get Main Application Version
        if (did == RVR_DID_SYSTEM_INFO && cid == RVR_CMD_GET_MAIN_APP_VERSION) {
            if (_versionCallback && dataLen >= 6) {
                GetMainApplicationVersionReturn result;
                result.isSuccessful = true;
                result.major = (_rxBuffer[idx] << 8) | _rxBuffer[idx + 1];
                result.minor = (_rxBuffer[idx + 2] << 8) | _rxBuffer[idx + 3];
                result.revision = (_rxBuffer[idx + 4] << 8) | _rxBuffer[idx + 5];
                _versionCallback(&result);
                _versionCallback = nullptr;
            }
        }
        // Power: Get Battery Percentage
        else if (did == RVR_DID_POWER && cid == RVR_CMD_GET_BATTERY_PERCENTAGE) {
            if (_batteryPercentageCallback && dataLen >= 1) {
                GetBatteryPercentageReturn result;
                result.isSuccessful = true;
                result.percentage = _rxBuffer[idx];
                _batteryPercentageCallback(&result);
                _batteryPercentageCallback = nullptr;
            }
        }
        // Power: Get Battery Voltage State
        else if (did == RVR_DID_POWER && cid == RVR_CMD_GET_BATTERY_VOLTAGE_STATE) {
            if (_batteryStateCallback && dataLen >= 1) {
                GetBatteryVoltageStateReturn result;
                result.isSuccessful = true;
                result.state = static_cast<BatteryVoltageStates>(_rxBuffer[idx]);
                _batteryStateCallback(&result);
                _batteryStateCallback = nullptr;
            }
        }
        // Drive: Get Motor Fault State
        else if (did == RVR_DID_DRIVE && cid == RVR_CMD_GET_MOTOR_FAULT_STATE) {
            if (_motorFaultCallback && dataLen >= 1) {
                GetMotorFaultStateReturn result;
                result.isSuccessful = true;
                result.isFault = _rxBuffer[idx] != 0;
                _motorFaultCallback(&result);
                _motorFaultCallback = nullptr;
            }
        }
    }

    // ========================================================================
    // Handle async notifications
    // ========================================================================

    // Power: Will Sleep Notify
    if (did == RVR_DID_POWER && cid == RVR_CMD_WILL_SLEEP_NOTIFY) {
        if (_willSleepCallback) {
            _willSleepCallback(true);
        }
    }
    // Power: Did Sleep Notify
    else if (did == RVR_DID_POWER && cid == RVR_CMD_DID_SLEEP_NOTIFY) {
        if (_didSleepCallback) {
            _didSleepCallback(true);
        }
    }
    // Drive: Motor Stall Notify
    else if (did == RVR_DID_DRIVE && cid == RVR_CMD_MOTOR_STALL_NOTIFY) {
        if (_motorStallNotifyCallback && dataLen >= 2) {
            MotorStallNotifyReturn result;
            result.isSuccessful = true;
            result.motorIndex = static_cast<MotorIndexes>(_rxBuffer[idx]);
            result.isTriggered = _rxBuffer[idx + 1] != 0;
            _motorStallNotifyCallback(&result);
        }
    }
    // Drive: Motor Fault Notify
    else if (did == RVR_DID_DRIVE && cid == RVR_CMD_MOTOR_FAULT_NOTIFY) {
        if (_motorFaultNotifyCallback && dataLen >= 1) {
            MotorFaultNotifyReturn result;
            result.isSuccessful = true;
            result.isFault = _rxBuffer[idx] != 0;
            _motorFaultNotifyCallback(&result);
        }
    }
}
