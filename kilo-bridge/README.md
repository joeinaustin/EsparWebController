# Kilo-Bridge

ESP32-C3 + MCP2515 (250k Firefly, listen-only) + TWAI (500k heater, normal mode via SN65HVD230) bridge controller.

## Directory Convention

**All Kilo/Arduino projects live in `C:\Users\temp\Documents\Arduino\`** — never outside this directory.  
Kilo-Bridge path: `C:\Users\temp\Documents\Arduino\EsparWebController\kilo-bridge\`

Arduino IDE standard layout: `Kilo-Bridge.ino` at project root, HTML pages alongside, static mockups in `mockups/` (ignored by Arduino IDE).

## Architecture

| Bus | Controller | Mode | Pins | Purpose |
|-----|-----------|------|------|---------|
| 250k | MCP2515 (SPI) | Listen-only | CS=10, INT=1, SCK=4, MISO=5, MOSI=6 | Firefly extended frames (ambient, mode, setpoint, cooling) |
| 500k | TWAI (internal) | Normal | TX=7, RX=3 via SN65HVD230 | Heater standard frames (0x2C4 status, 0x625 alive, 0x54/0x60D TX) |

## Build

- Board: `esp32-c3-devkitm-1` (or ESP32S3 Dev Module — see `BUILD_ESP32S3.md`)
- Library: `autowp/autowp-mcp2515@1.3.1`
- No ESP32 toolchain installed in this environment — sketch not compiled locally

## Web Pages

- `/` — Home: status grid + nav to all sub-pages
- `/bridge` — Bridge UI: heater status, firefly status, telemetry, commissioning steps, recent frames; GO LIVE / STOP LIVE only
- `/test-250k` — 250k Firefly test (listen-only, no TX)
- `/test-500k` — 500k heater test: heartbeat, OFF probe, test heat, **temp-only-bridge**, listen 250k
- `/settings` — AP SSID/password (saved to NVS)
- `/debug` — Serial debug placeholder

## Serial Commands

`HELLO`, `HEAT`, `OFF`, `STOP`, `STATUS`, `FRAMES 250K`, `GO LIVE`, `PAUSE`, `DEBUG ON/OFF`, `hb500`, `wake500`, `test_off`, `test_heat`, `temp-only-bridge`, `listen250k`, `next`, `prev`, `clear`, `reset`, `help`

Debug mode defaults to OFF — serial commands blocked until `DEBUG ON`.

## temp-only-bridge

Forwards 250k Firefly ambient temp (from MCP2515) to 500k heater room bytes in a 0x54 OFF frame via TWAI. Does **not** start heat. Blocked if ambient stale/not fresh.

## RX Overflow Fix

- `pollFireflyMcp2515()` drains both MCP2515 RX buffers via `checkReceive()` while-loop
- `checkErrorFlags()` runs every loop iteration, clears overflow immediately
- Extra `receiveHeaterFrames()` call after `server.handleClient()` to drain TWAI frames during web processing

## Git

Committed to `EsparWebController/kilo-bridge/` at GitHub `joeinaustin/EsparWebController`, branch `main`.
Standalone copy also at `C:\Users\temp\Documents\Arduino\Kilo-Bridge\`.
