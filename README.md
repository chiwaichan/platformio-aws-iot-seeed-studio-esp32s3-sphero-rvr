# Sphero RVR IoT Controller

A cloud-connected robotics controller that bridges a Sphero RVR robot with AWS IoT Core, enabling remote telemetry monitoring and command execution from anywhere in the world.

## Demo

<p align="center">
  <a href="https://youtube.com/shorts/WM8tDXyR6oo"><img src="seeed-studio.jpg" alt="Seeed Studio XIAO ESP32S3" width="400"/></a>
  <a href="https://youtube.com/shorts/WM8tDXyR6oo"><img src="rvr.jpg" alt="Sphero RVR" width="400"/></a>
</p>

**[Watch the demo on YouTube](https://youtube.com/shorts/WM8tDXyR6oo)**

📝 **[Read the full blog post](https://www.chiwaichan.co.nz/blog/2026-01-19-sphero-rvr-aws-iot-esp32s3)**

## Overview

This project uses a Seeed Studio XIAO ESP32S3 microcontroller to communicate with a Sphero RVR robot via UART, while simultaneously connecting to AWS IoT Core over WiFi. The system publishes real-time sensor telemetry and accepts remote drive commands through MQTT.

## Hardware Components

| Component | Description |
|-----------|-------------|
| [Seeed Studio XIAO ESP32S3](https://www.seeedstudio.com/XIAO-ESP32S3-p-5627.html) | Compact ESP32-S3 microcontroller with WiFi, 8MB flash |
| [Sphero RVR](https://www.amazon.com/Sphero-RVR-All-Terrain-Programmable-Customizable/dp/B07RBBRQW3) | Programmable robot with motors, IMU, color sensor, encoders |
| [XIAO Expansion Board](https://www.seeedstudio.com/Seeeduino-XIAO-Expansion-board-p-4746.html) | Provides OLED display (128x64 SSD1306) for status info |
| USB-C Cable | For programming and power |

### Wiring

The Sphero RVR UART port has 4 pins (left to right when looking at the port):

```
XIAO ESP32S3          Sphero RVR (UART Port)
─────────────         ─────────────────────
GND            ───►   Pin 1 (GND)
GPIO44 (RX)    ◄───   Pin 2 (TX)
GPIO43 (TX)    ───►   Pin 3 (RX)
5V             ◄───   Pin 4 (5V)
```

The XIAO is powered directly from the RVR's 5V output.

## Software Requirements

- [PlatformIO](https://platformio.org/) (VS Code extension or CLI)
- AWS Account with IoT Core access
- Python 3.x (for PlatformIO)

## AWS IoT Setup

### 1. Create a Thing

1. Go to **AWS IoT Console** → **Manage** → **Things**
2. Click **Create things** → **Create single thing**
3. Name it `XIAOSpheroRVR`
4. Skip the certificate for now, click **Create thing**

### 2. Create Certificates

1. Go to **Security** → **Certificates**
2. Click **Add certificate** → **Create certificate**
3. Download all three files:
   - `*-certificate.pem.crt` → rename to `device.crt`
   - `*-private.pem.key` → rename to `device.key`
   - `AmazonRootCA1.pem` → rename to `ca.crt`
4. Click **Activate** then **Done**

### 3. Create and Attach Policy

1. Go to **Security** → **Policies** → **Create policy**
2. Name it `SpheroRVRPolicy`
3. Add the following policy document:

```json
{
  "Version": "2012-10-17",
  "Statement": [
    {
      "Effect": "Allow",
      "Action": "iot:*",
      "Resource": "*"
    }
  ]
}
```

4. Attach the policy to your certificate:
   - Go to **Certificates** → select your certificate
   - **Actions** → **Attach policy** → select `SpheroRVRPolicy`

5. Attach the certificate to your Thing:
   - **Actions** → **Attach to thing** → select `XIAOSpheroRVR`

### 4. Get Your Endpoint

1. Go to **Settings** (bottom left)
2. Copy the **Device data endpoint** (e.g., `xxxxxx-ats.iot.ap-southeast-2.amazonaws.com`)

## Project Configuration

### 1. Clone and Setup

```bash
git clone https://github.com/chiwaichan/platformio-aws-iot-seeed-studio-esp32s3-sphero-rvr.git
cd platformio-aws-iot-seeed-studio-esp32s3-sphero-rvr
```

### 2. Add Certificates

Place your AWS certificates in the `data/certs/dev/` directory:

```
data/
└── certs/
    └── dev/
        ├── ca.crt        # Amazon Root CA
        ├── device.crt    # Device certificate
        └── device.key    # Private key
```

### 3. Configure WiFi and Endpoint

Copy the secrets template and edit with your credentials:

```bash
cp src/secrets.h.example src/secrets.h
```

Edit `src/secrets.h`:

```cpp
#define WIFI_SSID     "your-wifi-ssid"
#define WIFI_PASSWORD "your-wifi-password"
#define AWS_IOT_ENDPOINT "your-endpoint.iot.region.amazonaws.com"
```

### 4. Build and Deploy

```bash
./deploy.sh
```

This will:
1. Build the firmware
2. Upload certificates to SPIFFS
3. Flash the firmware
4. Open serial monitor

## MQTT Topics

| Topic | Direction | Purpose |
|-------|-----------|---------|
| `the-project/sphero-rvr/XIAOSpheroRVR/state` | Publish | Telemetry data |
| `the-project/sphero-rvr/XIAOSpheroRVR/action` | Subscribe | Commands |

## Telemetry (State)

Published every 60 seconds with sensor data:

```json
{
  "device_name": "XIAOSpheroRVR",
  "timestamp": 123456,
  "uptime": 1234,
  "freeHeap": 200000,
  "rssi": -60,
  "battery_percent": 85,
  "battery_state": "OK",
  "imu": {"pitch": 0.5, "roll": -0.3, "yaw": 45.2},
  "accelerometer": {"x": 0.01, "y": -0.02, "z": 0.98},
  "gyroscope": {"x": 0.1, "y": -0.1, "z": 0.0},
  "color": {"r": 128, "g": 64, "b": 32, "confidence": 85},
  "compass": {"heading": 45.1},
  "ambient_light_lux": 500,
  "motors": {
    "left_temp_c": 32.5,
    "right_temp_c": 32.3,
    "left_status": "OK",
    "right_status": "OK"
  },
  "encoders": {"left_ticks": 1234, "right_ticks": 1230},
  "position": {"x_m": 0.5, "y_m": 0.3},
  "velocity": {"x_mps": 0.1, "y_mps": 0.05},
  "speed_mps": 0.11,
  "heading_deg": 45.2
}
```

## Commands (Actions)

Send JSON commands to the action topic to control the RVR.

### Drive Commands

| Command | Payload | Description |
|---------|---------|-------------|
| `drive` | `{"command": "drive", "speed": 100, "heading": 0}` | Drive at speed (0-255) with heading (0-360°) |
| `tank` | `{"command": "tank", "left": 50, "right": 50}` | Tank drive with normalized values (-128 to 127) |
| `raw` | `{"command": "raw", "left_speed": 100, "right_speed": 100, "left_dir": "forward", "right_dir": "forward"}` | Raw motor control |
| `stop` | `{"command": "stop"}` | Stop all motors |

### Navigation Commands

| Command | Payload | Description |
|---------|---------|-------------|
| `reset_yaw` | `{"command": "reset_yaw"}` | Reset heading reference |
| `reset_locator` | `{"command": "reset_locator"}` | Reset position to (0,0) |

### LED Commands

| Command | Payload | Description |
|---------|---------|-------------|
| `headlights` | `{"command": "headlights", "r": 255, "g": 0, "b": 0}` | Set front lights |
| `brakelights` | `{"command": "brakelights", "r": 255, "g": 255, "b": 0}` | Set rear lights |
| `leds` | `{"command": "leds", "r": 0, "g": 255, "b": 0}` | Set all LEDs |

### Power Commands

| Command | Payload | Description |
|---------|---------|-------------|
| `wake` | `{"command": "wake"}` | Wake from sleep |
| `sleep` | `{"command": "sleep"}` | Enter sleep mode |

## Testing with AWS IoT Console

1. Go to **AWS IoT Console** → **Test** → **MQTT test client**
2. Subscribe to `the-project/sphero-rvr/XIAOSpheroRVR/state` to view telemetry
3. Publish to `the-project/sphero-rvr/XIAOSpheroRVR/action` to send commands

Example - drive forward:
```json
{"command": "drive", "speed": 100, "heading": 0}
```

Example - stop:
```json
{"command": "stop"}
```

## Troubleshooting

### WiFi Connection Issues
- Ensure your network is 2.4GHz (ESP32 doesn't support 5GHz)
- Check SSID and password in `secrets.h`
- Verify the ESP32 is within range of your router

### MQTT Connection Issues
- Verify certificates are in `data/certs/dev/`
- Check the AWS endpoint in `secrets.h`
- Ensure the certificate is activated and attached to the Thing
- Verify the policy allows IoT actions

### RVR Communication Issues
- Check wiring (TX→RX, RX→TX, GND→GND)
- Ensure RVR is powered on and charged
- The RVR auto-sleeps after inactivity; the controller will auto-wake it

## Project Structure

```
├── src/
│   ├── main.cpp          # Main application
│   ├── aws_iot.h         # AWS IoT connection manager
│   ├── secrets.h         # WiFi/AWS credentials (gitignored)
│   └── secrets.h.example # Credentials template
├── lib/
│   └── SpheroRVR/        # Sphero RVR library
├── data/
│   └── certs/dev/        # AWS certificates (gitignored)
├── platformio.ini        # PlatformIO configuration
├── deploy.sh             # Build and deploy script
├── COMMANDS.md           # Detailed command reference
└── README.md             # This file
```

## License

MIT License
