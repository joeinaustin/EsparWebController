# MCP2515 Failure Diagnosis Notes

## Date: 2026-12-18/19
## Project: EsparWebController (ESP32-C3 + MCP2515 at 500 kbit/s)

## Symptoms

1. **RX0 overflow flag `0x40` (EFLG_RX0OVR)** appears repeatedly on the MCP2515 during all heater CAN traffic.
   - This means the MCP2515 receive buffer RXB0 is overflowing — incoming frames arrive faster than the ESP32 drains them.
   - Frames are being silently dropped; capture is not lossless.
   - Observed in: read-only capture 2026-12-14 session-2 (9 overflows), web-controller bench test 2026-12-15 (every run), heat-start-80F-success capture (multiple overflows).

2. **OFF handshake deadlock**: After OFF is sent, `off_transmitted` stays `false`, heater core stays in `Stopping/OFF` phase, `heaterCoreBusy()` returns true, blocking HEAT.
   - Root cause: MCP2515 RX0 overflow (0x40) blocked CAN TX → OFF confirmation frame never received → OFF handshake incomplete → core stuck Stopping.

3. **Heater did not come on** when HEAT was requested. `roomFresh=0` (Firefly ambient temp not fresh on 250k bus) blocked HEAT separately.

## Hardware

- **ESP32-C3 SuperMini** (or DevKitM-1)
- **MCP2515 CAN controller** over SPI, 8 MHz crystal
- SPI pins: SCK=GPIO4, MISO=GPIO5, MOSI=GPIO6, CS=GPIO10, INT=GPIO1
- MCP2515 module on **5 V**; level shifted via **SN74AHCT125N** (3.3V→5V buffer)
- Bitrate: **500 kbit/s** (`CAN_500KBPS`, `MCP_8MHZ`)
- SPI clock: **10 MHz** (production), tested OK at 1 MHz and 10 MHz via standalone `mcp2515_spi_test`

## Root Cause: RX Buffer Overflow

The autowp-mcp2515 1.3.1 library `readMessage()` reads one RX buffer per call. If the loop does not drain RXB0 and RXB1 every iteration, frames pile up and RX0 overflows.

Key library API (from `mcp2515.h`):
- `checkReceive()` — returns true if RX0IF or RX1IF set
- `readMessage(RXBn, frame)` / `readMessage(frame)` — read one frame
- `getErrorFlags()` — returns EFLG register (RX0OVR=0x40, RX1OVR=0x80, etc.)
- `clearRXnOVR()` — clear RX overflow flags
- `clearERRIF()` / `clearMERR()` — clear error interrupts
- `errorCountTX()` / `errorCountRX()` — TEC/REC registers
- `sendMessage(frame)` — transmit one frame (returns ERROR_OK on accept by MCP2515, NOT proof of CAN ACK)

MCP2515 has only **2 RX buffers** (RXB0, RXB1) and **3 TX buffers**. At 500 kbit/s with active heater traffic (0x2C4 ~ every 1s, 0x625 ~ every 1s, 0x2C5/0x2C6 ~ every 1s), the ESP32 loop must drain RX buffers faster than ~3 frames/sec. Any blocking work (web server, serial, delays) causes overflow.

## Fixes Applied (software level)

1. **`CLEAR` serial command**: calls `clearERRIF()`, `clearMERR()`, `clearRXnOVR()` to reset error flags. After CLEAR: `errTotal=0`, `txFailed=0`, `bussesOk=1`.
2. **`GOLIVE`** (no space) activated the Firefly bridge.
3. **OFF timeout** (`STOP_TIMEOUT_MS=420000ms` = 7 min) fired → phase transitioned to `Idle/OFF`.
4. MCP2515 errors cleared: `txFailed=0`, bus confirmed OK.

## What Still Needs Fixing (not yet done)

1. **Drain both RX buffers every loop**: call `readMessage()` in a loop until `checkReceive()` returns false, on every `loop()` iteration. Avoid blocking delays.
2. **Check EFLG every loop**: detect overflow immediately and clear it.
3. **Use INT pin (GPIO1)**: configure MCP2515 interrupt (`CANINTE` register) and service it via GPIO interrupt, setting a flag for the main loop to drain RX. Currently INT is not serviced by an interrupt handler.
4. **Reduce SPI clock if needed**: 10 MHz works for register access but may be marginal for sustained CAN traffic at 500 kbit/s. Consider 4-8 MHz if errors persist.
5. **External room-temperature sensor**: required before web-controller heat tests. Currently the sketch derives room from UDS intake − 3 °C, which does not track real room temperature → heater regulates on wrong value → no throttling at setpoint.

## Raw CAN Sketch Created

A minimal raw-CAN MCP2515 sketch was created at `C:\Users\temp.11E\Documents\Arduino\raw_can_project\`:

- `raw_can.ino` — direct MCP2515 control via serial commands:
  - `SEND <hexID> <dlc> <hex bytes...>` — send arbitrary CAN frame
  - `READ` — read one pending RX frame
  - `STATUS` — print EFLG/CANSTAT/interrupt/error-count registers
  - `CLEAR` — clear MCP2515 error flags
  - `RESET` — reset MCP2515, set 500kbps, normal one-shot mode
  - `MODE NORMAL|ONESHOT|LISTENONLY` — set MCP2515 mode
  - `HELP`
- `platformio.ini` — PlatformIO build for esp32-c3-devkitm-1, autowp-mcp2515@1.3.1
- `hardware_config.h` — copied from EsparWebController (SCK=4, MISO=5, MOSI=6, CS=10, MCP_8MHZ)

**Status: BUILT successfully.** Flash to COM17 was in progress when the user left for another computer. PlatformIO upload was running but slow (recompiling framework on each invocation). The built binary is at:
`C:\Users\temp.11E\Documents\Arduino\raw_can_project\.pio\build\esp32_raw_can\firmware.bin`

To flash manually with esptool (when esptool module is available):
```
python -m esptool --chip esp32c3 --port COM17 --baud 460800 write_flash 0x0 bootloader.bin 0x8000 partitions.bin 0x10000 firmware.bin
```

## Known MCP2515 Registers (from mcp2515.h)

| Register | Address | Purpose |
|----------|---------|---------|
| CANSTAT | 0x0E | Operation mode status |
| CANCTRL | 0x0F | Operation mode control |
| CNF1 | 0x2A | Bitrate config 1 |
| CNF2 | 0x29 | Bitrate config 2 |
| CNF3 | 0x28 | Bitrate config 3 |
| CANINTE | 0x2B | Interrupt enable |
| CANINTF | 0x2C | Interrupt flags |
| EFLG | 0x2D | Error flags (RX0OVR=0x40, RX1OVR=0x80) |
| TEC | 0x1C | TX error counter |
| REC | 0x1D | RX error counter |

CANCTRL modes: NORMAL=0x00, ONESHOT=0x08, SLEEP=0x20, LOOPBACK=0x40, LISTENONLY=0x60, CONFIG=0x80

EFLG: RX1OVR=0x80, RX0OVR=0x40, TXBO=0x20, TXEP=0x10, RXEP=0x08, TXWAR=0x04, RXWAR=0x02, EWARN=0x01

## Git

Repo: `https://github.com/joeinaustin/EsparWebController`
Branch: `main`
Commit identity: `Joe <0415joeinaustin@austinlakes.com>`

Do not commit `secrets.h` (excluded by .gitignore, never paste credentials).
