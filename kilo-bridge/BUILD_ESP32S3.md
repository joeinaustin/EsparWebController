# Kilo-Bridge Build Notes — ESP32-S3 SuperMini

## Arduino IDE Board Settings

| Setting | Value |
|---------|-------|
| Tools → Board | esp32 → ESP32S3 Dev Module |
| USB CDC On Boot | Enabled |
| USB Mode | Hardware CDC and JTAG |
| Upload Mode | UART0 / Hardware CDC |
| Flash Size | 4MB |
| PSRAM | QSPI PSRAM |

## Library

- `autowp/autowp-mcp2515@1.3.1` (MCP2515 SPI CAN controller)

## Board-Specific Notes

- The ESP32-S3 has native USB; the `ARDUINO_USB_CDC_ON_BOOT` flag behaves differently than on the ESP32-C3. If you use PlatformIO instead of Arduino IDE, omit or adjust the build flag `-DARDUINO_USB_CDC_ON_BOOT=1`.
- GPIO pins: verify SCK/MISO/MOSI/CS (MCP2515) and TX/RX (TWAI heater bus via SN65HVD230) map to your actual S3 SuperMini wiring. The current sketch assumes:
  - MCP2515: CS=10, INT=1, SCK=4, MISO=5, MOSI=6
  - TWAI heater: TX=7, RX=3
- No logic changes are required between ESP32-C3 and ESP32-S3 — TWAI driver, MCP2515 library, NVS, and WebServer all work identically.

## Compile

No ESP32 toolchain is installed in this environment, so the sketch has not been compiled locally. Build externally with the Arduino IDE or PlatformIO using the settings above.
