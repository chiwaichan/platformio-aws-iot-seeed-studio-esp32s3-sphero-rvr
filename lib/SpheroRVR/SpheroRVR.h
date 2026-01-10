#ifndef SPHERO_RVR_H
#define SPHERO_RVR_H

#include <Arduino.h>

// Protocol constants
#define RVR_SOP 0x8D
#define RVR_EOP 0xD8
#define RVR_ESCAPE 0xAB
#define RVR_ESCAPED_SOP 0x05
#define RVR_ESCAPED_EOP 0x50
#define RVR_ESCAPED_ESCAPE 0x23

// Device IDs
#define RVR_DID_API_AND_SHELL 0x10
#define RVR_DID_SYSTEM_INFO 0x11
#define RVR_DID_POWER 0x13
#define RVR_DID_DRIVE 0x16
#define RVR_DID_SENSOR 0x18
#define RVR_DID_CONNECTION 0x19
#define RVR_DID_IO 0x1A

// System Info Command IDs
#define RVR_CMD_GET_MAIN_APP_VERSION 0x00
#define RVR_CMD_GET_BOOTLOADER_VERSION 0x01
#define RVR_CMD_GET_BOARD_REVISION 0x03
#define RVR_CMD_GET_MAC_ADDRESS 0x06

// Processor targets
#define RVR_PROCESSOR_NORDIC 0x01
#define RVR_PROCESSOR_ST 0x02

// Flags
#define RVR_FLAGS_IS_RESPONSE 0x01
#define RVR_FLAGS_REQUESTS_RESPONSE 0x02
#define RVR_FLAGS_REQUESTS_ERROR_RESPONSE 0x04
#define RVR_FLAGS_IS_ACTIVITY 0x08
#define RVR_FLAGS_HAS_TARGET 0x10
#define RVR_FLAGS_HAS_SOURCE 0x20

// Default flags for commands: request response, has target, has source
#define RVR_FLAGS_DEFAULT_CMD (RVR_FLAGS_REQUESTS_RESPONSE | RVR_FLAGS_HAS_TARGET | RVR_FLAGS_HAS_SOURCE)

// Buffer sizes
#define RVR_RX_BUFFER_SIZE 256

// Version response struct
struct RvrVersion {
    bool valid;
    uint16_t major;
    uint16_t minor;
    uint16_t revision;
};

// Callback types
typedef void (*RvrVersionCallback)(uint8_t processor, RvrVersion version);

class SpheroRVR {
public:
    SpheroRVR();

    void begin(HardwareSerial* serial);
    void poll();

    // System info commands
    void getMainApplicationVersion(uint8_t processor, RvrVersionCallback callback);

private:
    HardwareSerial* _serial;
    uint8_t _seq;

    // RX state machine
    uint8_t _rxBuffer[RVR_RX_BUFFER_SIZE];
    uint16_t _rxIndex;
    bool _inPacket;
    bool _escaped;

    // Pending callbacks
    RvrVersionCallback _versionCallback;
    uint8_t _pendingProcessor;

    void sendCommand(uint8_t targetId, uint8_t did, uint8_t cid, uint8_t* data, uint8_t dataLen);
    void processPacket();
    uint8_t calculateChecksum(uint8_t* data, uint16_t len);
    void writeEscaped(uint8_t byte);
};

extern SpheroRVR rvr;

#endif
