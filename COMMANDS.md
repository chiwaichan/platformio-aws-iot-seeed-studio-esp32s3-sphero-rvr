# Sphero RVR MQTT Commands

## Topics

- **Publish (telemetry):** `the-project/sphero-rvr/XIAOSpheroRVR/state`
- **Subscribe (commands):** `the-project/sphero-rvr/XIAOSpheroRVR/action`

## Drive Commands

### Drive with Heading
Drive at a speed in a direction (0-360 degrees).
```json
{"command": "drive", "speed": 100, "heading": 0}
```
- `speed`: 0-255
- `heading`: 0-360 degrees (0 = forward)

### Tank Drive
Control left and right wheels independently with normalized values.
```json
{"command": "tank", "left": 50, "right": 50}
```
- `left`: -128 to 127 (negative = reverse)
- `right`: -128 to 127 (negative = reverse)

### Raw Motors
Direct motor control with direction and speed.
```json
{"command": "raw", "left_speed": 100, "right_speed": 100, "left_dir": "forward", "right_dir": "forward"}
```
- `left_speed` / `right_speed`: 0-255
- `left_dir` / `right_dir`: `"forward"` or `"reverse"`

### Stop
Stop all motors immediately.
```json
{"command": "stop"}
```

### Reset Yaw
Reset the heading reference to current orientation.
```json
{"command": "reset_yaw"}
```

### Reset Locator
Reset position tracking to origin (0, 0).
```json
{"command": "reset_locator"}
```

## LED Commands

### Headlights
Set front headlight color.
```json
{"command": "headlights", "r": 255, "g": 0, "b": 0}
```

### Brakelights
Set rear brakelight color.
```json
{"command": "brakelights", "r": 255, "g": 255, "b": 0}
```

### All LEDs
Set all LEDs to the same color.
```json
{"command": "leds", "r": 0, "g": 255, "b": 0}
```

## Power Commands

### Wake
Wake the RVR from sleep.
```json
{"command": "wake"}
```

### Sleep
Put the RVR to sleep.
```json
{"command": "sleep"}
```

## Telemetry Output

The device publishes telemetry every 60 seconds to the state topic:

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
  "motors": {"left_temp_c": 32.5, "right_temp_c": 32.3, "left_status": "OK", "right_status": "OK"},
  "encoders": {"left_ticks": 1234, "right_ticks": 1230},
  "position": {"x_m": 0.5, "y_m": 0.3},
  "velocity": {"x_mps": 0.1, "y_mps": 0.05},
  "speed_mps": 0.11,
  "heading_deg": 45.2
}
```

## AWS IoT Testing

Use the AWS IoT Console MQTT test client to send commands:

1. Go to AWS IoT Console > Test > MQTT test client
2. Subscribe to `the-project/sphero-rvr/XIAOSpheroRVR/state` to see telemetry
3. Publish to `the-project/sphero-rvr/XIAOSpheroRVR/action` to send commands
