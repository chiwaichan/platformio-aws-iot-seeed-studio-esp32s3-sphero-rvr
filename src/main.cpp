#include <Arduino.h>
#include <SpheroRVR.h>

// XIAO ESP32S3 UART pins for RVR communication
// Connect: ESP32S3 TX (D6/GPIO43) -> RVR RX
//          ESP32S3 RX (D7/GPIO44) -> RVR TX
//          GND -> GND
#define RVR_RX_PIN 44
#define RVR_TX_PIN 43

static bool nordicVersionReceived = false;
static bool stVersionReceived = false;

void onVersionReceived(uint8_t processor, RvrVersion version) {
    const char* name = (processor == RVR_PROCESSOR_NORDIC) ? "Nordic" : "ST";

    if (version.valid) {
        Serial.printf("[%s] Firmware: %d.%d.%d\n",
            name, version.major, version.minor, version.revision);
    } else {
        Serial.printf("[%s] Failed to get version\n", name);
    }

    if (processor == RVR_PROCESSOR_NORDIC) nordicVersionReceived = true;
    if (processor == RVR_PROCESSOR_ST) stVersionReceived = true;
}

void setup() {
    Serial.begin(115200);
    delay(3000);  // Wait for USB CDC to initialize

    Serial.println();
    Serial.println("==========================================");
    Serial.println("  XIAO ESP32S3 - Sphero RVR Controller");
    Serial.println("==========================================");
    Serial.println();

    // Configure Serial1 for RVR communication
    Serial1.begin(115200, SERIAL_8N1, RVR_RX_PIN, RVR_TX_PIN);
    rvr.begin(&Serial1);

    Serial.println("Waiting for RVR...");
    delay(2000);

    Serial.println("Requesting firmware versions...\n");

    rvr.getMainApplicationVersion(RVR_PROCESSOR_NORDIC, onVersionReceived);
    delay(100);
    rvr.getMainApplicationVersion(RVR_PROCESSOR_ST, onVersionReceived);
}

void loop() {
    rvr.poll();

    static bool done = false;
    if (nordicVersionReceived && stVersionReceived && !done) {
        Serial.println("\nRVR connection established!");
        done = true;
    }
}
