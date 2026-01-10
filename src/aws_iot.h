/**
 * aws_iot.h - AWS IoT Core Connection Manager
 *
 * Handles WiFi connection, certificate loading from SPIFFS,
 * and MQTT connection to AWS IoT Core.
 */

#ifndef AWS_IOT_H
#define AWS_IOT_H

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <PubSubClient.h>
#include <SPIFFS.h>
#include <ArduinoJson.h>
#include "esp_task_wdt.h"
#include "secrets.h"

// AWS IoT MQTT port
#define AWS_IOT_PORT 8883

// Timing configuration
#define WIFI_CONNECT_TIMEOUT 20000
#define MQTT_RECONNECT_DELAY 5000
#define TELEMETRY_PUBLISH_INTERVAL 5000  // Publish every 5 seconds

// Certificate paths in SPIFFS
#define CA_CERT_PATH "/certs/dev/ca.crt"
#define DEVICE_CERT_PATH "/certs/dev/device.crt"
#define DEVICE_KEY_PATH "/certs/dev/device.key"

class AWSIoTManager {
private:
    WiFiClientSecure wifiClient;
    PubSubClient mqttClient;

    String caCert;
    String deviceCert;
    String deviceKey;

    bool wifiConnected = false;
    bool mqttConnected = false;
    unsigned long lastReconnectAttempt = 0;
    unsigned long lastPublishTime = 0;

    // Read file from SPIFFS
    String readFile(const char* path) {
        File file = SPIFFS.open(path, FILE_READ);
        if (!file) {
            Serial.printf("[AWS] Failed to open file: %s\n", path);
            return "";
        }
        String content = file.readString();
        file.close();
        return content;
    }

public:
    AWSIoTManager() : mqttClient(wifiClient) {}

    // Initialize SPIFFS and load certificates
    bool begin() {
        Serial.println("[AWS] Initializing SPIFFS...");
        if (!SPIFFS.begin(true)) {
            Serial.println("[AWS] SPIFFS mount failed!");
            return false;
        }

        // List files for debugging
        Serial.println("[AWS] SPIFFS files:");
        File root = SPIFFS.open("/");
        File file = root.openNextFile();
        while (file) {
            Serial.printf("  %s (%d bytes)\n", file.path(), file.size());
            file = root.openNextFile();
        }

        // Load certificates
        Serial.println("[AWS] Loading certificates...");
        caCert = readFile(CA_CERT_PATH);
        deviceCert = readFile(DEVICE_CERT_PATH);
        deviceKey = readFile(DEVICE_KEY_PATH);

        if (caCert.isEmpty() || deviceCert.isEmpty() || deviceKey.isEmpty()) {
            Serial.println("[AWS] ERROR: Missing certificates!");
            Serial.println("[AWS] Run 'pio run -t uploadfs' to upload certificates to SPIFFS");
            return false;
        }

        Serial.printf("[AWS] CA Cert: %d bytes\n", caCert.length());
        Serial.printf("[AWS] Device Cert: %d bytes\n", deviceCert.length());
        Serial.printf("[AWS] Device Key: %d bytes\n", deviceKey.length());

        return true;
    }

    // Connect to WiFi
    bool connectWiFi() {
        if (WiFi.status() == WL_CONNECTED) {
            wifiConnected = true;
            return true;
        }

        Serial.printf("[AWS] Connecting to WiFi: %s\n", WIFI_SSID);

        // Disable WiFi persistence to avoid NVS issues
        WiFi.persistent(false);

        // Full reset sequence
        WiFi.disconnect(true, true);  // disconnect and erase AP config
        delay(100);
        WiFi.mode(WIFI_OFF);
        delay(500);  // longer delay for radio to fully stop
        WiFi.mode(WIFI_STA);
        delay(500);  // longer delay for radio to initialize

        Serial.println("[AWS] Starting connection...");

        // Start connection
        WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

        unsigned long startTime = millis();
        int lastStatus = -1;
        while (WiFi.status() != WL_CONNECTED) {
            wl_status_t status = WiFi.status();

            // Print status changes for debugging
            if (status != lastStatus) {
                Serial.printf(" [status:%d]", status);
                lastStatus = status;
            }

            if (millis() - startTime > WIFI_CONNECT_TIMEOUT) {
                Serial.printf("\n[AWS] WiFi timeout! Final status: %d\n", status);
                wifiConnected = false;
                return false;
            }

            // Check for auth failure
            if (status == WL_CONNECT_FAILED) {
                Serial.println("\n[AWS] WiFi auth failed!");
                wifiConnected = false;
                return false;
            }

            if (status == WL_NO_SSID_AVAIL) {
                Serial.println("\n[AWS] SSID not found!");
                wifiConnected = false;
                return false;
            }

            delay(500);
            Serial.print(".");
        }

        Serial.println();
        Serial.printf("[AWS] WiFi connected! IP: %s\n", WiFi.localIP().toString().c_str());
        Serial.printf("[AWS] RSSI: %d dBm\n", WiFi.RSSI());
        wifiConnected = true;
        return true;
    }

    // Connect to AWS IoT Core
    bool connectMQTT() {
        if (!wifiConnected) {
            Serial.println("[AWS] Cannot connect MQTT: WiFi not connected");
            return false;
        }

        if (mqttClient.connected()) {
            mqttConnected = true;
            return true;
        }

        // Check reconnect delay
        if (millis() - lastReconnectAttempt < MQTT_RECONNECT_DELAY) {
            return false;
        }
        lastReconnectAttempt = millis();

        Serial.printf("[AWS] Connecting to AWS IoT: %s\n", AWS_IOT_ENDPOINT);

        // Configure TLS
        wifiClient.setCACert(caCert.c_str());
        wifiClient.setCertificate(deviceCert.c_str());
        wifiClient.setPrivateKey(deviceKey.c_str());
        wifiClient.setTimeout(15);  // 15 second timeout for TLS handshake

        // Configure MQTT
        mqttClient.setServer(AWS_IOT_ENDPOINT, AWS_IOT_PORT);
        mqttClient.setKeepAlive(60);
        mqttClient.setSocketTimeout(15);  // Socket timeout

        // TLS handshake can take a while - temporarily deinit watchdog for this task
        // to prevent spurious errors (the connection still has its own timeout)
        esp_task_wdt_deinit();

        // Connect with Thing Name as client ID
        bool connected = mqttClient.connect(AWS_IOT_THING_NAME);

        // Re-init watchdog after connection attempt
        esp_task_wdt_config_t wdt_config = {
            .timeout_ms = 30000,
            .idle_core_mask = 0,
            .trigger_panic = false
        };
        esp_task_wdt_init(&wdt_config);

        if (connected) {
            Serial.println("[AWS] Connected to AWS IoT Core!");
            mqttConnected = true;

            // Subscribe to action topic
            if (mqttClient.subscribe(AWS_IOT_SUB_TOPIC)) {
                Serial.printf("[AWS] Subscribed to: %s\n", AWS_IOT_SUB_TOPIC);
            }

            return true;
        } else {
            Serial.printf("[AWS] MQTT connection failed, rc=%d\n", mqttClient.state());
            mqttConnected = false;
            return false;
        }
    }

    // Set MQTT callback for incoming messages
    void setCallback(MQTT_CALLBACK_SIGNATURE) {
        mqttClient.setCallback(callback);
    }

    // Publish telemetry JSON to AWS IoT
    bool publishTelemetry(JsonDocument& doc) {
        if (!mqttConnected) {
            return false;
        }

        // Add standard fields
        doc["device_name"] = AWS_IOT_THING_NAME;
        doc["timestamp"] = millis();
        doc["uptime"] = millis() / 1000;
        doc["freeHeap"] = ESP.getFreeHeap();
        doc["rssi"] = WiFi.RSSI();

        // Serialize and publish
        char buffer[1536];
        size_t len = serializeJson(doc, buffer, sizeof(buffer));

        if (mqttClient.publish(AWS_IOT_PUB_TOPIC, buffer)) {
            Serial.printf("[AWS] Published %d bytes to %s\n", len, AWS_IOT_PUB_TOPIC);
            return true;
        } else {
            Serial.println("[AWS] Publish failed!");
            return false;
        }
    }

    // Publish raw string message
    bool publish(const char* topic, const char* payload) {
        if (!mqttConnected) return false;
        return mqttClient.publish(topic, payload);
    }

    // Poll MQTT client (call in loop)
    void loop() {
        // Check WiFi - only retry every 30 seconds
        if (WiFi.status() != WL_CONNECTED) {
            wifiConnected = false;
            mqttConnected = false;

            // Rate limit reconnection attempts to every 30 seconds
            if (millis() - lastReconnectAttempt >= 30000) {
                lastReconnectAttempt = millis();
                connectWiFi();
            }
            return;
        }

        wifiConnected = true;

        // Check MQTT - connectMQTT has its own rate limiting
        if (!mqttClient.connected()) {
            mqttConnected = false;
            connectMQTT();
            return;
        }

        // Process MQTT messages
        mqttClient.loop();
    }

    // Check if ready to publish
    bool shouldPublish() {
        if (!mqttConnected) return false;
        if (millis() - lastPublishTime < TELEMETRY_PUBLISH_INTERVAL) return false;
        lastPublishTime = millis();
        return true;
    }

    // Status getters
    bool isWiFiConnected() const { return wifiConnected; }
    bool isMQTTConnected() const { return mqttConnected; }
    int getRSSI() const { return WiFi.RSSI(); }
    String getIPAddress() const { return WiFi.localIP().toString(); }
};

#endif // AWS_IOT_H
