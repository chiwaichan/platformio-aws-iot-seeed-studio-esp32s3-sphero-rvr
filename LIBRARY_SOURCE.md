# Bundled SpheroRVR ESP32 driver

The bundled `SpheroRVR.cpp` and `SpheroRVR.h` are based on the ESP32 UART
driver from:

https://github.com/chiwaichan/platformio-aws-iot-seeed-studio-esp32s3-sphero-rvr

This package adds `SpheroRVR::setDriveLEDs()` so the sketch can request
headlight, independent left/right status indicator, and brake/reverse colors
without containing RVR LED indices, bitmasks, or packet formatting. Its LED
helpers send the RVR-supported 30-channel frame (`0x3FFFFFFF` with 30 values),
matching Sphero's Arduino examples. LED I/O commands are routed to the Nordic
(primary) processor; drive commands remain routed to the ST (secondary)
processor, matching Sphero's RVR command routing.

This package extends `setDriveLEDs()` with independent left/right headlight and
rear-light colors so turn signals can overlay the corresponding large lamp.
