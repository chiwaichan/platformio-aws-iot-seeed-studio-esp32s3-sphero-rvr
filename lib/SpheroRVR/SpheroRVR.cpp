#include "SpheroRVR.h"

// Global instance
SpheroRVR rvr;

SpheroRVR::SpheroRVR() :
    _serial(nullptr),
    _seq(0),
    _rxIndex(0),
    _inPacket(false),
    _escaped(false),
    _versionCallback(nullptr),
    _pendingProcessor(0) {
}

void SpheroRVR::begin(HardwareSerial* serial) {
    _serial = serial;
}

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

void SpheroRVR::getMainApplicationVersion(uint8_t processor, RvrVersionCallback callback) {
    _versionCallback = callback;
    _pendingProcessor = processor;

    uint8_t data[1] = { processor };
    sendCommand(processor, RVR_DID_SYSTEM_INFO, RVR_CMD_GET_MAIN_APP_VERSION, data, 0);
}

void SpheroRVR::sendCommand(uint8_t targetId, uint8_t did, uint8_t cid, uint8_t* data, uint8_t dataLen) {
    if (!_serial) return;

    // Build packet (without SOP/EOP, those are added during write)
    uint8_t packet[32];
    uint8_t idx = 0;

    uint8_t flags = RVR_FLAGS_REQUESTS_RESPONSE | RVR_FLAGS_HAS_TARGET | RVR_FLAGS_HAS_SOURCE;
    packet[idx++] = flags;
    packet[idx++] = targetId;      // Target (Nordic or ST processor)
    packet[idx++] = 0x01;          // Source (external device)
    packet[idx++] = did;           // Device ID
    packet[idx++] = cid;           // Command ID
    packet[idx++] = _seq++;        // Sequence number

    // Add data payload
    for (uint8_t i = 0; i < dataLen; i++) {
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

uint8_t SpheroRVR::calculateChecksum(uint8_t* data, uint16_t len) {
    uint8_t sum = 0;
    for (uint16_t i = 0; i < len; i++) {
        sum += data[i];
    }
    return ~sum;  // Invert (XOR with 0xFF)
}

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

    // Check if this is a response
    if (!(flags & RVR_FLAGS_IS_RESPONSE)) return;

    // Handle system info responses
    if (did == RVR_DID_SYSTEM_INFO && cid == RVR_CMD_GET_MAIN_APP_VERSION) {
        if (_versionCallback && (_rxIndex - idx) >= 7) {  // 6 bytes version + 1 checksum
            RvrVersion ver;
            ver.valid = true;
            ver.major = (_rxBuffer[idx] << 8) | _rxBuffer[idx + 1];
            ver.minor = (_rxBuffer[idx + 2] << 8) | _rxBuffer[idx + 3];
            ver.revision = (_rxBuffer[idx + 4] << 8) | _rxBuffer[idx + 5];
            _versionCallback(_pendingProcessor, ver);
            _versionCallback = nullptr;
        }
    }
}
