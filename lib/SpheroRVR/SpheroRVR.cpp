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
    _gyroMaxNotifyCallback(nullptr),
    _willSleepCallback(nullptr),
    _didSleepCallback(nullptr),
    _batteryStateChangeCallback(nullptr),
    _currentColorCallback(nullptr),
    _rgbcCallback(nullptr),
    _colorNotifyCallback(nullptr),
    _magnetometerCallback(nullptr),
    _magnetometerCalibrationCallback(nullptr),
    _ambientLightCallback(nullptr),
    _motorThermalCallback(nullptr),
    _motorThermalNotifyCallback(nullptr),
    _encoderCallback(nullptr),
    _pendingProcessor(0),
    _imuData{0, 0, 0, 0},
    _accelData{0, 0, 0, 0},
    _gyroData{0, 0, 0, 0},
    _colorData{0, 0, 0, 0, 0, 0},
    _magnetometerData{0, 0, 0, 0, 0},
    _ambientLightData{0, 0},
    _motorThermalData{0, 0, ThermalProtectionStatus::ok, ThermalProtectionStatus::ok, 0},
    _encoderData{0, 0, 0},
    _locatorData{0, 0, 0},
    _velocityData{0, 0, 0},
    _speedData{0, 0},
    _imuStreamEnabled(false),
    _accelStreamEnabled(false),
    _gyroStreamEnabled(false),
    _colorStreamEnabled(false),
    _colorDetectionEnabled(false),
    _locatorStreamEnabled(false),
    _velocityStreamEnabled(false),
    _speedStreamEnabled(false),
    _streamInterval(50),
    _enabledServicesSlot1ST(0),
    _enabledServicesSlot1Nordic(0),
    _enabledServicesSlot2ST(0) {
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

        if (byte == RVR_SOP) {
            // Start of new packet
            _rxIndex = 0;
            _inPacket = true;
            _escaped = false;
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
// Gyro Max Notify
// ============================================================================

void SpheroRVR::enableGyroMaxNotify(bool isEnabled) {
    uint8_t data[1] = { isEnabled ? (uint8_t)1 : (uint8_t)0 };
    sendCommand(RVR_PROCESSOR_ST, RVR_DID_SENSOR, RVR_CMD_ENABLE_GYRO_MAX_NOTIFY, data, 1);
}

void SpheroRVR::setGyroMaxNotifyCallback(GyroMaxNotifyCallback callback) {
    _gyroMaxNotifyCallback = callback;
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

    // RVR LED I/O is owned by the Nordic (primary) processor.
    sendCommand(RVR_PROCESSOR_NORDIC, RVR_DID_IO, RVR_CMD_SET_ALL_LEDS, data, idx);
}

void SpheroRVR::releaseLedRequests() {
    sendCommand(RVR_PROCESSOR_NORDIC, RVR_DID_IO, RVR_CMD_RELEASE_LED_REQUESTS, nullptr, 0);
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

void SpheroRVR::enableBatteryStateChangeNotify(bool isEnabled) {
    uint8_t data[1] = { isEnabled ? (uint8_t)1 : (uint8_t)0 };
    sendCommand(RVR_PROCESSOR_NORDIC, RVR_DID_POWER, RVR_CMD_ENABLE_BATTERY_STATE_NOTIFY, data, 1);
}

void SpheroRVR::setBatteryStateChangeCallback(BatteryStateChangeCallback callback) {
    _batteryStateChangeCallback = callback;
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
    uint8_t sourceProcessor = 0;

    // Skip target if present
    if (flags & RVR_FLAGS_HAS_TARGET) idx++;
    // Extract source if present (for streaming data, we need to know which processor)
    if (flags & RVR_FLAGS_HAS_SOURCE) {
        sourceProcessor = _rxBuffer[idx++];
    }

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
        // Response format: [status byte] [percentage byte]
        else if (did == RVR_DID_POWER && cid == RVR_CMD_GET_BATTERY_PERCENTAGE) {
            if (_batteryPercentageCallback && dataLen >= 2) {
                GetBatteryPercentageReturn result;
                result.isSuccessful = (_rxBuffer[idx] == 0);  // First byte is status
                result.percentage = _rxBuffer[idx + 1];        // Second byte is percentage
                _batteryPercentageCallback(&result);
                _batteryPercentageCallback = nullptr;
            }
        }
        // Power: Get Battery Voltage State
        // Response format: [status byte] [state byte]
        else if (did == RVR_DID_POWER && cid == RVR_CMD_GET_BATTERY_VOLTAGE_STATE) {
            if (_batteryStateCallback && dataLen >= 2) {
                GetBatteryVoltageStateReturn result;
                result.isSuccessful = (_rxBuffer[idx] == 0);  // First byte is status
                result.state = static_cast<BatteryVoltageStates>(_rxBuffer[idx + 1]);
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
        // Sensor: Get Current Detected Color
        else if (did == RVR_DID_SENSOR && cid == RVR_CMD_GET_CURRENT_COLOR) {
            if (_currentColorCallback && dataLen >= 5) {
                GetCurrentColorReturn result;
                result.isSuccessful = true;
                result.r = _rxBuffer[idx];
                result.g = _rxBuffer[idx + 1];
                result.b = _rxBuffer[idx + 2];
                result.colorIndex = _rxBuffer[idx + 3];
                result.confidence = _rxBuffer[idx + 4] / 255.0f;
                _currentColorCallback(&result);
                _currentColorCallback = nullptr;
            }
        }
        // Sensor: Get RGBC Sensor Values
        else if (did == RVR_DID_SENSOR && cid == RVR_CMD_GET_RGBC_SENSOR_VALUES) {
            if (_rgbcCallback && dataLen >= 8) {
                RGBCSensorValuesReturn result;
                result.isSuccessful = true;
                result.red = (_rxBuffer[idx] << 8) | _rxBuffer[idx + 1];
                result.green = (_rxBuffer[idx + 2] << 8) | _rxBuffer[idx + 3];
                result.blue = (_rxBuffer[idx + 4] << 8) | _rxBuffer[idx + 5];
                result.clear = (_rxBuffer[idx + 6] << 8) | _rxBuffer[idx + 7];
                _rgbcCallback(&result);
                _rgbcCallback = nullptr;
            }
        }
        // Sensor: Get Magnetometer Reading
        else if (did == RVR_DID_SENSOR && cid == RVR_CMD_GET_MAGNETOMETER) {
            if (_magnetometerCallback && dataLen >= 12) {
                MagnetometerReadingReturn result;
                result.isSuccessful = true;
                // 3 x 32-bit floats (big-endian)
                uint32_t rawX = ((uint32_t)_rxBuffer[idx] << 24) |
                               ((uint32_t)_rxBuffer[idx+1] << 16) |
                               ((uint32_t)_rxBuffer[idx+2] << 8) |
                               _rxBuffer[idx+3];
                uint32_t rawY = ((uint32_t)_rxBuffer[idx+4] << 24) |
                               ((uint32_t)_rxBuffer[idx+5] << 16) |
                               ((uint32_t)_rxBuffer[idx+6] << 8) |
                               _rxBuffer[idx+7];
                uint32_t rawZ = ((uint32_t)_rxBuffer[idx+8] << 24) |
                               ((uint32_t)_rxBuffer[idx+9] << 16) |
                               ((uint32_t)_rxBuffer[idx+10] << 8) |
                               _rxBuffer[idx+11];
                // Convert raw bits to float
                memcpy(&result.x, &rawX, sizeof(float));
                memcpy(&result.y, &rawY, sizeof(float));
                memcpy(&result.z, &rawZ, sizeof(float));

                // Update cached data
                _magnetometerData.x = result.x;
                _magnetometerData.y = result.y;
                _magnetometerData.z = result.z;
                // Calculate heading: atan2(y, x) converted to degrees
                float heading = atan2(result.y, result.x) * 180.0f / M_PI;
                if (heading < 0) heading += 360.0f;
                _magnetometerData.heading = heading;
                _magnetometerData.timestamp = millis();

                _magnetometerCallback(&result);
                _magnetometerCallback = nullptr;
            }
        }
        // Sensor: Get Ambient Light
        else if (did == RVR_DID_SENSOR && cid == RVR_CMD_GET_AMBIENT_LIGHT) {
            // Response format: [status byte] [4-byte float big-endian]
            if (_ambientLightCallback && dataLen >= 5) {
                AmbientLightReturn result;
                result.isSuccessful = (_rxBuffer[idx] == 0);  // First byte is status
                // 32-bit float starts at idx+1 (big-endian)
                uint32_t rawLight = ((uint32_t)_rxBuffer[idx+1] << 24) |
                                   ((uint32_t)_rxBuffer[idx+2] << 16) |
                                   ((uint32_t)_rxBuffer[idx+3] << 8) |
                                   _rxBuffer[idx+4];
                memcpy(&result.light, &rawLight, sizeof(float));

                // Update cached data
                _ambientLightData.light = result.light;
                _ambientLightData.timestamp = millis();

                _ambientLightCallback(&result);
                _ambientLightCallback = nullptr;
            }
        }
        // Sensor: Get Motor Thermal Protection Status
        else if (did == RVR_DID_SENSOR && cid == RVR_CMD_GET_MOTOR_THERMAL_STATUS) {
            // Response format: [status] [left_temp float] [left_status] [right_temp float] [right_status]
            if (_motorThermalCallback && dataLen >= 11) {
                MotorThermalProtectionReturn result;
                result.isSuccessful = (_rxBuffer[idx] == 0);  // First byte is status

                // Left motor temp (4-byte float big-endian, starting at idx+1)
                uint32_t rawLeftTemp = ((uint32_t)_rxBuffer[idx+1] << 24) |
                                      ((uint32_t)_rxBuffer[idx+2] << 16) |
                                      ((uint32_t)_rxBuffer[idx+3] << 8) |
                                      _rxBuffer[idx+4];
                memcpy(&result.leftMotorTemp, &rawLeftTemp, sizeof(float));
                result.leftStatus = static_cast<ThermalProtectionStatus>(_rxBuffer[idx+5]);

                // Right motor temp (4-byte float big-endian)
                uint32_t rawRightTemp = ((uint32_t)_rxBuffer[idx+6] << 24) |
                                       ((uint32_t)_rxBuffer[idx+7] << 16) |
                                       ((uint32_t)_rxBuffer[idx+8] << 8) |
                                       _rxBuffer[idx+9];
                memcpy(&result.rightMotorTemp, &rawRightTemp, sizeof(float));
                result.rightStatus = static_cast<ThermalProtectionStatus>(_rxBuffer[idx+10]);

                // Update cached data
                _motorThermalData.leftMotorTemp = result.leftMotorTemp;
                _motorThermalData.rightMotorTemp = result.rightMotorTemp;
                _motorThermalData.leftStatus = result.leftStatus;
                _motorThermalData.rightStatus = result.rightStatus;
                _motorThermalData.timestamp = millis();

                _motorThermalCallback(&result);
                _motorThermalCallback = nullptr;
            }
        }
        // Sensor: Get Encoder Counts
        else if (did == RVR_DID_SENSOR && cid == RVR_CMD_GET_ENCODER_COUNTS) {
            // Response format: [status] [left_ticks int32] [right_ticks int32]
            // Based on pattern, expect 9 bytes: 1 status + 4 left + 4 right
            if (_encoderCallback && dataLen >= 9) {
                EncoderCountsReturn result;
                result.isSuccessful = (_rxBuffer[idx] == 0);  // First byte is status

                // Left encoder ticks (4-byte signed int, big-endian, starting at idx+1)
                int32_t leftTicks = ((int32_t)_rxBuffer[idx+1] << 24) |
                                   ((int32_t)_rxBuffer[idx+2] << 16) |
                                   ((int32_t)_rxBuffer[idx+3] << 8) |
                                   _rxBuffer[idx+4];
                result.leftTicks = leftTicks;

                // Right encoder ticks (4-byte signed int, big-endian)
                int32_t rightTicks = ((int32_t)_rxBuffer[idx+5] << 24) |
                                    ((int32_t)_rxBuffer[idx+6] << 16) |
                                    ((int32_t)_rxBuffer[idx+7] << 8) |
                                    _rxBuffer[idx+8];
                result.rightTicks = rightTicks;

                // Update cached data
                _encoderData.leftTicks = result.leftTicks;
                _encoderData.rightTicks = result.rightTicks;
                _encoderData.timestamp = millis();

                _encoderCallback(&result);
                _encoderCallback = nullptr;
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
    // Power: Battery State Change Notify
    else if (did == RVR_DID_POWER && cid == RVR_CMD_BATTERY_STATE_NOTIFY) {
        if (_batteryStateChangeCallback && dataLen >= 1) {
            BatteryVoltageStates newState = static_cast<BatteryVoltageStates>(_rxBuffer[idx]);
            _batteryStateChangeCallback(newState);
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
    // Sensor: Gyro Max Notify
    else if (did == RVR_DID_SENSOR && cid == RVR_CMD_GYRO_MAX_NOTIFY) {
        if (_gyroMaxNotifyCallback && dataLen >= 1) {
            GyroMaxNotifyReturn result;
            result.isSuccessful = true;
            result.flags = _rxBuffer[idx];  // Bit flags for which axes exceeded max
            _gyroMaxNotifyCallback(&result);
        }
    }
    // Sensor: Magnetometer North Yaw Notify
    else if (did == RVR_DID_SENSOR && cid == RVR_CMD_MAGNETOMETER_NORTH_YAW_NOTIFY) {
        if (dataLen >= 2) {
            // Yaw angle as 16-bit signed integer (degrees * 10)
            int16_t yawRaw = (_rxBuffer[idx] << 8) | _rxBuffer[idx + 1];
            float heading = yawRaw / 10.0f;
            // Normalize to 0-360
            if (heading < 0) heading += 360.0f;
            _magnetometerData.heading = heading;
            _magnetometerData.timestamp = millis();
        }
    }
    // Sensor: Motor Thermal Protection Notify
    else if (did == RVR_DID_SENSOR && cid == RVR_CMD_MOTOR_THERMAL_NOTIFY) {
        if (dataLen >= 10) {
            // Same format as get response
            uint32_t rawLeftTemp = ((uint32_t)_rxBuffer[idx] << 24) |
                                  ((uint32_t)_rxBuffer[idx+1] << 16) |
                                  ((uint32_t)_rxBuffer[idx+2] << 8) |
                                  _rxBuffer[idx+3];
            memcpy(&_motorThermalData.leftMotorTemp, &rawLeftTemp, sizeof(float));
            _motorThermalData.leftStatus = static_cast<ThermalProtectionStatus>(_rxBuffer[idx+4]);

            uint32_t rawRightTemp = ((uint32_t)_rxBuffer[idx+5] << 24) |
                                   ((uint32_t)_rxBuffer[idx+6] << 16) |
                                   ((uint32_t)_rxBuffer[idx+7] << 8) |
                                   _rxBuffer[idx+8];
            memcpy(&_motorThermalData.rightMotorTemp, &rawRightTemp, sizeof(float));
            _motorThermalData.rightStatus = static_cast<ThermalProtectionStatus>(_rxBuffer[idx+9]);
            _motorThermalData.timestamp = millis();

            if (_motorThermalNotifyCallback) {
                _motorThermalNotifyCallback(&_motorThermalData);
            }
        }
    }
    // Sensor: Streaming Data Notify
    else if (did == RVR_DID_SENSOR && cid == RVR_CMD_STREAMING_DATA_NOTIFY) {
        if (dataLen >= 1) {
            // Use source processor to determine how to parse the data
            // If no source in header, assume ST processor for backwards compatibility
            uint8_t processor = sourceProcessor ? sourceProcessor : RVR_PROCESSOR_ST;
            processStreamingData(&_rxBuffer[idx], dataLen, processor);
        }
    }
    // Sensor: Color Detection Notify (async notification from Nordic)
    else if (did == RVR_DID_SENSOR && cid == RVR_CMD_COLOR_DETECTION_NOTIFY) {
        if (dataLen >= 5) {
            _colorData.r = _rxBuffer[idx];
            _colorData.g = _rxBuffer[idx + 1];
            _colorData.b = _rxBuffer[idx + 2];
            _colorData.index = _rxBuffer[idx + 3];
            _colorData.confidence = _rxBuffer[idx + 4];
            _colorData.timestamp = millis();

            if (_colorNotifyCallback) {
                _colorNotifyCallback(&_colorData);
            }
        }
    }
    // Sensor: Magnetometer Calibration Complete Notify
    else if (did == RVR_DID_SENSOR && cid == RVR_CMD_MAGNETOMETER_CALIBRATION_DONE) {
        if (_magnetometerCalibrationCallback) {
            _magnetometerCalibrationCallback(true);
        }
    }
}

// ============================================================================
// Sensor Streaming
// ============================================================================

void SpheroRVR::startIMUStreaming(uint16_t intervalMs) {
    _imuStreamEnabled = true;
    _streamInterval = intervalMs < 33 ? 33 : intervalMs;  // Min 33ms
    configureAndStartStreamingST(_streamInterval);
}

void SpheroRVR::startAccelerometerStreaming(uint16_t intervalMs) {
    _accelStreamEnabled = true;
    _streamInterval = intervalMs < 33 ? 33 : intervalMs;
    configureAndStartStreamingST(_streamInterval);
}

void SpheroRVR::startGyroscopeStreaming(uint16_t intervalMs) {
    _gyroStreamEnabled = true;
    _streamInterval = intervalMs < 33 ? 33 : intervalMs;
    configureAndStartStreamingST(_streamInterval);
}

void SpheroRVR::startSensorStreaming(uint16_t intervalMs) {
    _imuStreamEnabled = true;
    _accelStreamEnabled = true;
    _gyroStreamEnabled = true;
    _streamInterval = intervalMs < 33 ? 33 : intervalMs;
    configureAndStartStreamingST(_streamInterval);
}

void SpheroRVR::stopSensorStreaming() {
    _imuStreamEnabled = false;
    _accelStreamEnabled = false;
    _gyroStreamEnabled = false;
    _enabledServicesSlot1ST = 0;

    // Stop streaming on ST processor
    sendCommand(RVR_PROCESSOR_ST, RVR_DID_SENSOR, RVR_CMD_STOP_STREAMING, nullptr, 0);
    delay(10);
    sendCommand(RVR_PROCESSOR_ST, RVR_DID_SENSOR, RVR_CMD_CLEAR_STREAMING, nullptr, 0);
}

void SpheroRVR::configureAndStartStreamingST(uint16_t intervalMs) {
    // Stop any existing streaming first on ST processor
    sendCommand(RVR_PROCESSOR_ST, RVR_DID_SENSOR, RVR_CMD_STOP_STREAMING, nullptr, 0);
    delay(10);
    sendCommand(RVR_PROCESSOR_ST, RVR_DID_SENSOR, RVR_CMD_CLEAR_STREAMING, nullptr, 0);
    delay(10);

    // Build configuration for slot 1 (IMU, accelerometer, gyroscope are all on ST processor)
    // Format: [service_index_hi, service_index_lo, data_size, ...]
    uint8_t configData[32];
    uint8_t configLen = 0;

    _enabledServicesSlot1ST = 0;

    if (_imuStreamEnabled) {
        configData[configLen++] = 0x00;  // Service index high byte
        configData[configLen++] = RVR_STREAM_IMU;  // Service index low byte (1)
        configData[configLen++] = RVR_STREAM_SIZE_32BIT;  // Data size
        _enabledServicesSlot1ST |= (1 << RVR_STREAM_IMU);
    }

    if (_accelStreamEnabled) {
        configData[configLen++] = 0x00;
        configData[configLen++] = RVR_STREAM_ACCELEROMETER;  // (2)
        configData[configLen++] = RVR_STREAM_SIZE_32BIT;
        _enabledServicesSlot1ST |= (1 << RVR_STREAM_ACCELEROMETER);
    }

    if (_gyroStreamEnabled) {
        configData[configLen++] = 0x00;
        configData[configLen++] = RVR_STREAM_GYROSCOPE;  // (4)
        configData[configLen++] = RVR_STREAM_SIZE_32BIT;
        _enabledServicesSlot1ST |= (1 << RVR_STREAM_GYROSCOPE);
    }

    if (configLen == 0) return;  // Nothing to configure

    // Configure streaming service for slot 1
    // Command format: [token/slot, config_data...]
    uint8_t cmdData[33];
    cmdData[0] = RVR_SLOT_1;  // Token/slot
    memcpy(&cmdData[1], configData, configLen);

    sendCommand(RVR_PROCESSOR_ST, RVR_DID_SENSOR, RVR_CMD_CONFIGURE_STREAMING,
                cmdData, configLen + 1);
    delay(10);

    // Start streaming with interval
    uint8_t startData[2];
    startData[0] = (intervalMs >> 8) & 0xFF;  // Interval high byte
    startData[1] = intervalMs & 0xFF;          // Interval low byte

    sendCommand(RVR_PROCESSOR_ST, RVR_DID_SENSOR, RVR_CMD_START_STREAMING, startData, 2);
}

void SpheroRVR::configureAndStartStreamingNordic(uint16_t intervalMs) {
    // Stop any existing streaming on Nordic processor
    sendCommand(RVR_PROCESSOR_NORDIC, RVR_DID_SENSOR, RVR_CMD_STOP_STREAMING, nullptr, 0);
    delay(10);
    sendCommand(RVR_PROCESSOR_NORDIC, RVR_DID_SENSOR, RVR_CMD_CLEAR_STREAMING, nullptr, 0);
    delay(10);

    // Build configuration for slot 1 (Color detection is on Nordic processor)
    uint8_t configData[32];
    uint8_t configLen = 0;

    _enabledServicesSlot1Nordic = 0;

    if (_colorStreamEnabled) {
        configData[configLen++] = 0x00;  // Service index high byte
        configData[configLen++] = RVR_STREAM_COLOR_DETECTION;  // Service index (3)
        configData[configLen++] = RVR_STREAM_SIZE_8BIT;  // Color uses 8-bit values
        _enabledServicesSlot1Nordic |= (1 << RVR_STREAM_COLOR_DETECTION);
    }

    if (configLen == 0) return;  // Nothing to configure

    // Configure streaming service for slot 1
    uint8_t cmdData[33];
    cmdData[0] = RVR_SLOT_1;  // Token/slot
    memcpy(&cmdData[1], configData, configLen);

    sendCommand(RVR_PROCESSOR_NORDIC, RVR_DID_SENSOR, RVR_CMD_CONFIGURE_STREAMING,
                cmdData, configLen + 1);
    delay(10);

    // Start streaming with interval
    uint8_t startData[2];
    startData[0] = (intervalMs >> 8) & 0xFF;
    startData[1] = intervalMs & 0xFF;

    sendCommand(RVR_PROCESSOR_NORDIC, RVR_DID_SENSOR, RVR_CMD_START_STREAMING, startData, 2);
}

float SpheroRVR::normalizeValue(uint32_t raw, float minVal, float maxVal) {
    // Normalize 32-bit unsigned int to float range
    // Raw value 0 -> minVal, 0xFFFFFFFF -> maxVal
    double normalized = (double)raw / 4294967295.0;  // 0.0 to 1.0
    return (float)(minVal + normalized * (maxVal - minVal));
}

void SpheroRVR::processStreamingData(uint8_t* data, uint8_t len, uint8_t processor) {
    if (len < 1) return;

    // First byte contains token info
    // Upper nibble = status (0 = valid), lower nibble = slot
    uint8_t tokenByte = data[0];
    uint8_t status = (tokenByte >> 4) & 0x0F;
    uint8_t slot = tokenByte & 0x0F;

    if (status != 0) return;  // Invalid data

    uint8_t offset = 1;
    uint32_t now = millis();

    // Handle slot 2 (Locator, Velocity, Speed) on ST processor
    if (slot == RVR_SLOT_2 && processor == RVR_PROCESSOR_ST) {
        processStreamingDataSlot2(data, len);
        return;
    }

    if (slot != RVR_SLOT_1) return;  // Unknown slot

    if (processor == RVR_PROCESSOR_ST) {
        // Parse ST processor data (IMU, Accelerometer, Gyroscope)
        // Each 32-bit sensor value is 4 bytes, big-endian
        // Data comes in order of service indices (sorted by index)

        // IMU (index 1): pitch, roll, yaw - 3 x 4 bytes = 12 bytes
        if (_imuStreamEnabled && _enabledServicesSlot1ST & (1 << RVR_STREAM_IMU)) {
            if (offset + 12 <= len) {
                uint32_t rawPitch = ((uint32_t)data[offset] << 24) |
                                   ((uint32_t)data[offset+1] << 16) |
                                   ((uint32_t)data[offset+2] << 8) |
                                   data[offset+3];
                uint32_t rawRoll = ((uint32_t)data[offset+4] << 24) |
                                  ((uint32_t)data[offset+5] << 16) |
                                  ((uint32_t)data[offset+6] << 8) |
                                  data[offset+7];
                uint32_t rawYaw = ((uint32_t)data[offset+8] << 24) |
                                 ((uint32_t)data[offset+9] << 16) |
                                 ((uint32_t)data[offset+10] << 8) |
                                 data[offset+11];

                _imuData.pitch = normalizeValue(rawPitch, -180.0f, 180.0f);
                _imuData.roll = normalizeValue(rawRoll, -90.0f, 90.0f);
                _imuData.yaw = normalizeValue(rawYaw, -180.0f, 180.0f);
                _imuData.timestamp = now;

                offset += 12;
            }
        }

        // Accelerometer (index 2): x, y, z - 3 x 4 bytes = 12 bytes
        if (_accelStreamEnabled && _enabledServicesSlot1ST & (1 << RVR_STREAM_ACCELEROMETER)) {
            if (offset + 12 <= len) {
                uint32_t rawX = ((uint32_t)data[offset] << 24) |
                               ((uint32_t)data[offset+1] << 16) |
                               ((uint32_t)data[offset+2] << 8) |
                               data[offset+3];
                uint32_t rawY = ((uint32_t)data[offset+4] << 24) |
                               ((uint32_t)data[offset+5] << 16) |
                               ((uint32_t)data[offset+6] << 8) |
                               data[offset+7];
                uint32_t rawZ = ((uint32_t)data[offset+8] << 24) |
                               ((uint32_t)data[offset+9] << 16) |
                               ((uint32_t)data[offset+10] << 8) |
                               data[offset+11];

                _accelData.x = normalizeValue(rawX, -16.0f, 16.0f);
                _accelData.y = normalizeValue(rawY, -16.0f, 16.0f);
                _accelData.z = normalizeValue(rawZ, -16.0f, 16.0f);
                _accelData.timestamp = now;

                offset += 12;
            }
        }

        // Gyroscope (index 4): x, y, z - 3 x 4 bytes = 12 bytes
        if (_gyroStreamEnabled && _enabledServicesSlot1ST & (1 << RVR_STREAM_GYROSCOPE)) {
            if (offset + 12 <= len) {
                uint32_t rawX = ((uint32_t)data[offset] << 24) |
                               ((uint32_t)data[offset+1] << 16) |
                               ((uint32_t)data[offset+2] << 8) |
                               data[offset+3];
                uint32_t rawY = ((uint32_t)data[offset+4] << 24) |
                               ((uint32_t)data[offset+5] << 16) |
                               ((uint32_t)data[offset+6] << 8) |
                               data[offset+7];
                uint32_t rawZ = ((uint32_t)data[offset+8] << 24) |
                               ((uint32_t)data[offset+9] << 16) |
                               ((uint32_t)data[offset+10] << 8) |
                               data[offset+11];

                _gyroData.x = normalizeValue(rawX, -2000.0f, 2000.0f);
                _gyroData.y = normalizeValue(rawY, -2000.0f, 2000.0f);
                _gyroData.z = normalizeValue(rawZ, -2000.0f, 2000.0f);
                _gyroData.timestamp = now;
            }
        }
    }
    else if (processor == RVR_PROCESSOR_NORDIC) {
        // Parse Nordic processor data (Color detection)
        // Color data: R, G, B, colorIndex, confidence (5 bytes of 8-bit values)
        if (_colorStreamEnabled && _enabledServicesSlot1Nordic & (1 << RVR_STREAM_COLOR_DETECTION)) {
            if (offset + 5 <= len) {
                _colorData.r = data[offset];
                _colorData.g = data[offset + 1];
                _colorData.b = data[offset + 2];
                _colorData.index = data[offset + 3];
                _colorData.confidence = data[offset + 4];
                _colorData.timestamp = now;

                // Call notification callback if set
                if (_colorNotifyCallback) {
                    _colorNotifyCallback(&_colorData);
                }
            }
        }
    }
}

// ============================================================================
// Sensor Getters (instant - returns cached values)
// ============================================================================

IMUData SpheroRVR::getIMU() {
    return _imuData;
}

AccelerometerData SpheroRVR::getAccelerometer() {
    return _accelData;
}

GyroscopeData SpheroRVR::getGyroscope() {
    return _gyroData;
}

float SpheroRVR::getHeading() {
    return _imuData.yaw;
}

float SpheroRVR::getPitch() {
    return _imuData.pitch;
}

float SpheroRVR::getRoll() {
    return _imuData.roll;
}

bool SpheroRVR::hasIMUData() {
    return _imuData.timestamp > 0;
}

// ============================================================================
// LED Helper Methods
// ============================================================================

void SpheroRVR::setHeadlights(uint8_t r, uint8_t g, uint8_t b) {
    uint32_t ledGroup = 0;
    ledGroup |= (1UL << static_cast<uint8_t>(LEDs::rightHeadlightRed));
    ledGroup |= (1UL << static_cast<uint8_t>(LEDs::rightHeadlightGreen));
    ledGroup |= (1UL << static_cast<uint8_t>(LEDs::rightHeadlightBlue));
    ledGroup |= (1UL << static_cast<uint8_t>(LEDs::leftHeadlightRed));
    ledGroup |= (1UL << static_cast<uint8_t>(LEDs::leftHeadlightGreen));
    ledGroup |= (1UL << static_cast<uint8_t>(LEDs::leftHeadlightBlue));

    uint8_t values[] = {r, g, b, r, g, b};
    setAllLeds(ledGroup, values, 6);
}

void SpheroRVR::setBrakelights(uint8_t r, uint8_t g, uint8_t b) {
    uint32_t ledGroup = 0;
    ledGroup |= (1UL << static_cast<uint8_t>(LEDs::leftBrakelightRed));
    ledGroup |= (1UL << static_cast<uint8_t>(LEDs::leftBrakelightGreen));
    ledGroup |= (1UL << static_cast<uint8_t>(LEDs::leftBrakelightBlue));
    ledGroup |= (1UL << static_cast<uint8_t>(LEDs::rightBrakelightRed));
    ledGroup |= (1UL << static_cast<uint8_t>(LEDs::rightBrakelightGreen));
    ledGroup |= (1UL << static_cast<uint8_t>(LEDs::rightBrakelightBlue));

    uint8_t values[] = {r, g, b, r, g, b};
    setAllLeds(ledGroup, values, 6);
}

void SpheroRVR::setStatusLEDs(uint8_t r, uint8_t g, uint8_t b) {
    uint32_t ledGroup = 0;
    ledGroup |= (1UL << static_cast<uint8_t>(LEDs::leftStatusIndicationRed));
    ledGroup |= (1UL << static_cast<uint8_t>(LEDs::leftStatusIndicationGreen));
    ledGroup |= (1UL << static_cast<uint8_t>(LEDs::leftStatusIndicationBlue));
    ledGroup |= (1UL << static_cast<uint8_t>(LEDs::rightStatusIndicationRed));
    ledGroup |= (1UL << static_cast<uint8_t>(LEDs::rightStatusIndicationGreen));
    ledGroup |= (1UL << static_cast<uint8_t>(LEDs::rightStatusIndicationBlue));

    uint8_t values[] = {r, g, b, r, g, b};
    setAllLeds(ledGroup, values, 6);
}

void SpheroRVR::setDriveLEDs(
    uint8_t leftHeadR, uint8_t leftHeadG, uint8_t leftHeadB,
    uint8_t rightHeadR, uint8_t rightHeadG, uint8_t rightHeadB,
    uint8_t leftStatusR, uint8_t leftStatusG, uint8_t leftStatusB,
    uint8_t rightStatusR, uint8_t rightStatusG, uint8_t rightStatusB,
    uint8_t leftRearR, uint8_t leftRearG, uint8_t leftRearB,
    uint8_t rightRearR, uint8_t rightRearG, uint8_t rightRearB) {
    uint8_t values[30] = {0};

    values[static_cast<uint8_t>(LEDs::rightHeadlightRed)] = rightHeadR;
    values[static_cast<uint8_t>(LEDs::rightHeadlightGreen)] = rightHeadG;
    values[static_cast<uint8_t>(LEDs::rightHeadlightBlue)] = rightHeadB;
    values[static_cast<uint8_t>(LEDs::leftHeadlightRed)] = leftHeadR;
    values[static_cast<uint8_t>(LEDs::leftHeadlightGreen)] = leftHeadG;
    values[static_cast<uint8_t>(LEDs::leftHeadlightBlue)] = leftHeadB;

    values[static_cast<uint8_t>(LEDs::leftStatusIndicationRed)] = leftStatusR;
    values[static_cast<uint8_t>(LEDs::leftStatusIndicationGreen)] = leftStatusG;
    values[static_cast<uint8_t>(LEDs::leftStatusIndicationBlue)] = leftStatusB;
    values[static_cast<uint8_t>(LEDs::rightStatusIndicationRed)] = rightStatusR;
    values[static_cast<uint8_t>(LEDs::rightStatusIndicationGreen)] = rightStatusG;
    values[static_cast<uint8_t>(LEDs::rightStatusIndicationBlue)] = rightStatusB;

    values[static_cast<uint8_t>(LEDs::leftBrakelightRed)] = leftRearR;
    values[static_cast<uint8_t>(LEDs::leftBrakelightGreen)] = leftRearG;
    values[static_cast<uint8_t>(LEDs::leftBrakelightBlue)] = leftRearB;
    values[static_cast<uint8_t>(LEDs::rightBrakelightRed)] = rightRearR;
    values[static_cast<uint8_t>(LEDs::rightBrakelightGreen)] = rightRearG;
    values[static_cast<uint8_t>(LEDs::rightBrakelightBlue)] = rightRearB;

    setAllLeds(0x3FFFFFFF, values, 30);
}

void SpheroRVR::setAllLEDsColor(uint8_t r, uint8_t g, uint8_t b) {
    // Set all RGB LEDs (headlights, status, battery door, power button, brakelights)
    uint32_t ledGroup = 0x3FFFFFFF;  // All 30 supported LED channels

    // Build brightness array for all LEDs in order
    uint8_t values[30];
    for (int i = 0; i < 30; i += 3) {
        values[i] = r;
        values[i + 1] = g;
        values[i + 2] = b;
    }

    setAllLeds(ledGroup, values, 30);
}

// ============================================================================
// Color Sensor
// ============================================================================

void SpheroRVR::enableColorDetection(bool enabled) {
    _colorDetectionEnabled = enabled;
    uint8_t data[1] = { enabled ? (uint8_t)1 : (uint8_t)0 };
    sendCommand(RVR_PROCESSOR_NORDIC, RVR_DID_SENSOR, RVR_CMD_ENABLE_COLOR_DETECTION, data, 1);
}

void SpheroRVR::startColorStreaming(uint16_t intervalMs) {
    if (!_colorDetectionEnabled) {
        // Auto-enable color detection if not already enabled
        enableColorDetection(true);
        delay(50);  // Give sensor time to initialize
    }
    _colorStreamEnabled = true;
    _streamInterval = intervalMs < 33 ? 33 : intervalMs;
    configureAndStartStreamingNordic(_streamInterval);
}

void SpheroRVR::stopColorStreaming() {
    _colorStreamEnabled = false;
    _enabledServicesSlot1Nordic = 0;

    // Stop streaming on Nordic processor
    sendCommand(RVR_PROCESSOR_NORDIC, RVR_DID_SENSOR, RVR_CMD_STOP_STREAMING, nullptr, 0);
    delay(10);
    sendCommand(RVR_PROCESSOR_NORDIC, RVR_DID_SENSOR, RVR_CMD_CLEAR_STREAMING, nullptr, 0);
}

void SpheroRVR::getCurrentDetectedColor(GetCurrentColorCallback callback) {
    _currentColorCallback = callback;
    sendCommand(RVR_PROCESSOR_NORDIC, RVR_DID_SENSOR, RVR_CMD_GET_CURRENT_COLOR, nullptr, 0, true);
}

void SpheroRVR::getRGBCSensorValues(RGBCSensorValuesCallback callback) {
    _rgbcCallback = callback;
    sendCommand(RVR_PROCESSOR_NORDIC, RVR_DID_SENSOR, RVR_CMD_GET_RGBC_SENSOR_VALUES, nullptr, 0, true);
}

void SpheroRVR::setColorDetectionNotifyCallback(ColorDetectionNotifyCallback callback) {
    _colorNotifyCallback = callback;
}

ColorData SpheroRVR::getColor() {
    return _colorData;
}

bool SpheroRVR::hasColorData() {
    return _colorData.timestamp > 0;
}

// ============================================================================
// Magnetometer / Compass
// ============================================================================

void SpheroRVR::getMagnetometerReading(MagnetometerReadingCallback callback) {
    _magnetometerCallback = callback;
    sendCommand(RVR_PROCESSOR_ST, RVR_DID_SENSOR, RVR_CMD_GET_MAGNETOMETER, nullptr, 0, true);
}

void SpheroRVR::magnetometerCalibrateToNorth() {
    sendCommand(RVR_PROCESSOR_ST, RVR_DID_SENSOR, RVR_CMD_MAGNETOMETER_CALIBRATE, nullptr, 0);
}

void SpheroRVR::setMagnetometerCalibrationCompleteCallback(MagnetometerCalibrationCompleteCallback callback) {
    _magnetometerCalibrationCallback = callback;
}

float SpheroRVR::getCompassHeading() {
    return _magnetometerData.heading;
}

MagnetometerData SpheroRVR::getMagnetometer() {
    return _magnetometerData;
}

bool SpheroRVR::hasMagnetometerData() {
    return _magnetometerData.timestamp > 0;
}

// ============================================================================
// Ambient Light Sensor
// ============================================================================

void SpheroRVR::getAmbientLightSensorValue(AmbientLightCallback callback) {
    _ambientLightCallback = callback;
    sendCommand(RVR_PROCESSOR_NORDIC, RVR_DID_SENSOR, RVR_CMD_GET_AMBIENT_LIGHT, nullptr, 0, true);
}

float SpheroRVR::getAmbientLight() {
    return _ambientLightData.light;
}

AmbientLightData SpheroRVR::getAmbientLightData() {
    return _ambientLightData;
}

bool SpheroRVR::hasAmbientLightData() {
    return _ambientLightData.timestamp > 0;
}

// ============================================================================
// Motor Thermal Protection
// ============================================================================

void SpheroRVR::getMotorThermalProtectionStatus(MotorThermalProtectionCallback callback) {
    _motorThermalCallback = callback;
    sendCommand(RVR_PROCESSOR_ST, RVR_DID_SENSOR, RVR_CMD_GET_MOTOR_THERMAL_STATUS, nullptr, 0, true);
}

void SpheroRVR::enableMotorThermalProtectionNotify(bool enable) {
    uint8_t data = enable ? 1 : 0;
    sendCommand(RVR_PROCESSOR_ST, RVR_DID_SENSOR, RVR_CMD_ENABLE_MOTOR_THERMAL_NOTIFY, &data, 1);
}

void SpheroRVR::setMotorThermalNotifyCallback(MotorThermalNotifyCallback callback) {
    _motorThermalNotifyCallback = callback;
}

MotorThermalData SpheroRVR::getMotorThermal() {
    return _motorThermalData;
}

bool SpheroRVR::hasMotorThermalData() {
    return _motorThermalData.timestamp > 0;
}

// ============================================================================
// Wheel Encoders
// ============================================================================

void SpheroRVR::getEncoderCounts(EncoderCountsCallback callback) {
    _encoderCallback = callback;
    sendCommand(RVR_PROCESSOR_ST, RVR_DID_SENSOR, RVR_CMD_GET_ENCODER_COUNTS, nullptr, 0, true);
}

EncoderData SpheroRVR::getEncoders() {
    return _encoderData;
}

int32_t SpheroRVR::getLeftEncoder() {
    return _encoderData.leftTicks;
}

int32_t SpheroRVR::getRightEncoder() {
    return _encoderData.rightTicks;
}

bool SpheroRVR::hasEncoderData() {
    return _encoderData.timestamp > 0;
}

// ============================================================================
// Locator (Position Tracking)
// ============================================================================

void SpheroRVR::resetLocator() {
    sendCommand(RVR_PROCESSOR_ST, RVR_DID_SENSOR, RVR_CMD_RESET_LOCATOR_XY, nullptr, 0);
    // Clear cached position data
    _locatorData.x = 0;
    _locatorData.y = 0;
    _locatorData.timestamp = millis();
}

void SpheroRVR::setLocatorFlags(uint8_t flags) {
    uint8_t data[1] = { flags };
    sendCommand(RVR_PROCESSOR_ST, RVR_DID_SENSOR, RVR_CMD_SET_LOCATOR_FLAGS, data, 1);
}

void SpheroRVR::startLocatorStreaming(uint16_t intervalMs) {
    _locatorStreamEnabled = true;
    _velocityStreamEnabled = true;
    _speedStreamEnabled = true;
    _streamInterval = intervalMs < 33 ? 33 : intervalMs;
    configureAndStartStreamingSlot2ST(_streamInterval);
}

void SpheroRVR::stopLocatorStreaming() {
    _locatorStreamEnabled = false;
    _velocityStreamEnabled = false;
    _speedStreamEnabled = false;
    _enabledServicesSlot2ST = 0;

    // We need to reconfigure ST streaming to remove slot 2
    // For now, just stop and restart slot 1 if it was active
    sendCommand(RVR_PROCESSOR_ST, RVR_DID_SENSOR, RVR_CMD_STOP_STREAMING, nullptr, 0);
    delay(10);
    sendCommand(RVR_PROCESSOR_ST, RVR_DID_SENSOR, RVR_CMD_CLEAR_STREAMING, nullptr, 0);
    delay(10);

    // Restart slot 1 if it was active
    if (_imuStreamEnabled || _accelStreamEnabled || _gyroStreamEnabled) {
        configureAndStartStreamingST(_streamInterval);
    }
}

void SpheroRVR::configureAndStartStreamingSlot2ST(uint16_t intervalMs) {
    // Stop any existing streaming first on ST processor
    sendCommand(RVR_PROCESSOR_ST, RVR_DID_SENSOR, RVR_CMD_STOP_STREAMING, nullptr, 0);
    delay(10);
    sendCommand(RVR_PROCESSOR_ST, RVR_DID_SENSOR, RVR_CMD_CLEAR_STREAMING, nullptr, 0);
    delay(10);

    // First, configure slot 1 if any services are enabled there
    if (_imuStreamEnabled || _accelStreamEnabled || _gyroStreamEnabled) {
        uint8_t configData1[32];
        uint8_t configLen1 = 0;

        _enabledServicesSlot1ST = 0;

        if (_imuStreamEnabled) {
            configData1[configLen1++] = 0x00;
            configData1[configLen1++] = RVR_STREAM_IMU;
            configData1[configLen1++] = RVR_STREAM_SIZE_32BIT;
            _enabledServicesSlot1ST |= (1 << RVR_STREAM_IMU);
        }

        if (_accelStreamEnabled) {
            configData1[configLen1++] = 0x00;
            configData1[configLen1++] = RVR_STREAM_ACCELEROMETER;
            configData1[configLen1++] = RVR_STREAM_SIZE_32BIT;
            _enabledServicesSlot1ST |= (1 << RVR_STREAM_ACCELEROMETER);
        }

        if (_gyroStreamEnabled) {
            configData1[configLen1++] = 0x00;
            configData1[configLen1++] = RVR_STREAM_GYROSCOPE;
            configData1[configLen1++] = RVR_STREAM_SIZE_32BIT;
            _enabledServicesSlot1ST |= (1 << RVR_STREAM_GYROSCOPE);
        }

        if (configLen1 > 0) {
            uint8_t cmdData1[33];
            cmdData1[0] = RVR_SLOT_1;
            memcpy(&cmdData1[1], configData1, configLen1);
            sendCommand(RVR_PROCESSOR_ST, RVR_DID_SENSOR, RVR_CMD_CONFIGURE_STREAMING,
                        cmdData1, configLen1 + 1);
            delay(10);
        }
    }

    // Now configure slot 2 for locator, velocity, speed
    uint8_t configData2[32];
    uint8_t configLen2 = 0;

    _enabledServicesSlot2ST = 0;

    if (_locatorStreamEnabled) {
        configData2[configLen2++] = 0x00;
        configData2[configLen2++] = RVR_STREAM_LOCATOR;  // Service index 6
        configData2[configLen2++] = RVR_STREAM_SIZE_32BIT;
        _enabledServicesSlot2ST |= (1 << RVR_STREAM_LOCATOR);
    }

    if (_velocityStreamEnabled) {
        configData2[configLen2++] = 0x00;
        configData2[configLen2++] = RVR_STREAM_VELOCITY;  // Service index 7
        configData2[configLen2++] = RVR_STREAM_SIZE_32BIT;
        _enabledServicesSlot2ST |= (1 << RVR_STREAM_VELOCITY);
    }

    if (_speedStreamEnabled) {
        configData2[configLen2++] = 0x00;
        configData2[configLen2++] = RVR_STREAM_SPEED;  // Service index 8
        configData2[configLen2++] = RVR_STREAM_SIZE_32BIT;
        _enabledServicesSlot2ST |= (1 << RVR_STREAM_SPEED);
    }

    if (configLen2 > 0) {
        uint8_t cmdData2[33];
        cmdData2[0] = RVR_SLOT_2;
        memcpy(&cmdData2[1], configData2, configLen2);
        sendCommand(RVR_PROCESSOR_ST, RVR_DID_SENSOR, RVR_CMD_CONFIGURE_STREAMING,
                    cmdData2, configLen2 + 1);
        delay(10);
    }

    // Start streaming with interval
    uint8_t startData[2];
    startData[0] = (intervalMs >> 8) & 0xFF;
    startData[1] = intervalMs & 0xFF;
    sendCommand(RVR_PROCESSOR_ST, RVR_DID_SENSOR, RVR_CMD_START_STREAMING, startData, 2);
}

void SpheroRVR::processStreamingDataSlot2(uint8_t* data, uint8_t len) {
    if (len < 1) return;

    uint8_t offset = 1;  // Skip token byte
    uint32_t now = millis();

    // Locator (index 6): x, y - 2 x 4 bytes = 8 bytes
    if (_locatorStreamEnabled && (_enabledServicesSlot2ST & (1 << RVR_STREAM_LOCATOR))) {
        if (offset + 8 <= len) {
            uint32_t rawX = ((uint32_t)data[offset] << 24) |
                           ((uint32_t)data[offset+1] << 16) |
                           ((uint32_t)data[offset+2] << 8) |
                           data[offset+3];
            uint32_t rawY = ((uint32_t)data[offset+4] << 24) |
                           ((uint32_t)data[offset+5] << 16) |
                           ((uint32_t)data[offset+6] << 8) |
                           data[offset+7];

            // Locator range: approx -16000 to 16000 meters (though practical range is smaller)
            _locatorData.x = normalizeValue(rawX, -16000.0f, 16000.0f);
            _locatorData.y = normalizeValue(rawY, -16000.0f, 16000.0f);
            _locatorData.timestamp = now;

            offset += 8;
        }
    }

    // Velocity (index 7): x, y - 2 x 4 bytes = 8 bytes
    if (_velocityStreamEnabled && (_enabledServicesSlot2ST & (1 << RVR_STREAM_VELOCITY))) {
        if (offset + 8 <= len) {
            uint32_t rawX = ((uint32_t)data[offset] << 24) |
                           ((uint32_t)data[offset+1] << 16) |
                           ((uint32_t)data[offset+2] << 8) |
                           data[offset+3];
            uint32_t rawY = ((uint32_t)data[offset+4] << 24) |
                           ((uint32_t)data[offset+5] << 16) |
                           ((uint32_t)data[offset+6] << 8) |
                           data[offset+7];

            // Velocity range: -5 to 5 m/s (RVR max speed ~2 m/s)
            _velocityData.x = normalizeValue(rawX, -5.0f, 5.0f);
            _velocityData.y = normalizeValue(rawY, -5.0f, 5.0f);
            _velocityData.timestamp = now;

            offset += 8;
        }
    }

    // Speed (index 8): scalar - 1 x 4 bytes = 4 bytes
    if (_speedStreamEnabled && (_enabledServicesSlot2ST & (1 << RVR_STREAM_SPEED))) {
        if (offset + 4 <= len) {
            uint32_t rawSpeed = ((uint32_t)data[offset] << 24) |
                               ((uint32_t)data[offset+1] << 16) |
                               ((uint32_t)data[offset+2] << 8) |
                               data[offset+3];

            // Speed range: 0 to 5 m/s
            _speedData.speed = normalizeValue(rawSpeed, 0.0f, 5.0f);
            _speedData.timestamp = now;
        }
    }
}

LocatorData SpheroRVR::getLocator() {
    return _locatorData;
}

float SpheroRVR::getPositionX() {
    return _locatorData.x;
}

float SpheroRVR::getPositionY() {
    return _locatorData.y;
}

bool SpheroRVR::hasLocatorData() {
    return _locatorData.timestamp > 0;
}

// ============================================================================
// Velocity
// ============================================================================

VelocityData SpheroRVR::getVelocity() {
    return _velocityData;
}

float SpheroRVR::getVelocityX() {
    return _velocityData.x;
}

float SpheroRVR::getVelocityY() {
    return _velocityData.y;
}

bool SpheroRVR::hasVelocityData() {
    return _velocityData.timestamp > 0;
}

// ============================================================================
// Speed
// ============================================================================

SpeedData SpheroRVR::getSpeedData() {
    return _speedData;
}

float SpheroRVR::getSpeed() {
    return _speedData.speed;
}

bool SpheroRVR::hasSpeedData() {
    return _speedData.timestamp > 0;
}
