# Firefly heater bridge

This is a separate Arduino project for an eventual software gateway between
Firefly's 250 kbit/s RV-C bus and the heater's 500 kbit/s CAN bus. It uses
one ESP32-C3 with:

- **1x MCP2515 (500 kbit/s, SPI)** for Airtronic heater read/write
- **1x ESP32-C3 internal TWAI (250 kbit/s, listen-only)** via SN65HVD230
  transceiver for Firefly RV-C

The CANH/CANL pairs must never be connected together.

## Active Sketch

`fireflybridge/fireflybridge_twai_web/fireflybridge_twai_web.ino` (~1331 lines)
with companion files `hardware_config.h` and `heater_control_core.h` in the same
folder (copied unmodified from `EsparWebController/fireflybridge/`).

## Zero TX Until User Action

Nothing transmits on boot. Transmission starts only when:

- **GO LIVE** button is clicked (continuous bridge TX), or
- A **test button** is clicked (single frame, one-shot)

Transmission stops when:

- **STOP LIVE BRIDGE** button is clicked, or
- A test completes (single frame sent, then idle)

**Test Controls card** (always visible below telemetry): 5 buttons, all always
enabled:

1. Ping 1x 0x60D Heartbeat (500k CAN) — `act('hb500')`
2. Send 1x Safe OFF Probe (500k CAN) — `act('wake500')`
3. Test OFF (500k CAN) — `act('test_off')` (cancels running sim cooling test)
4. Test Live HEAT (N F) (500k CAN) — `act('test_heat')`
5. Listen 250k (TWAI CAN - RX Only) — `act('listen250k')`

Test buttons call `serviceTransmit(now)` directly after enqueueing — they do
not require `g_liveMode` to be true. Automatic bridge TX in `loop()` still
requires `g_liveMode` AND `can_ready`.

### Serial Command Interface

GO LIVE and all test commands are also available via USB serial (115200 baud,
newline-terminated, case-insensitive):

| Command | Action |
|---------|--------|
| `DEBUG ON/OFF` | Toggle serial debug mode (default ON until final release) |
| `HELP` | Print available commands |
| `STATUS` | Print bridge status (phase, live mode, counts, errors) |
| `GO LIVE` / `GOLIVE` | Activate continuous bridge TX (skip tests) |
| `PAUSE` / `STOP` | Return to passive listen, issue OFF if heater running |
| `HB500` | Send 1x 0x60D heartbeat on 500k CAN |
| `WAKE500` | Send 1x safe OFF probe on 500k CAN |
| `TEST OFF` | Send heater OFF command, cancels all tests |
| `TEST HEAT [F]` | Send HEAT command at current Firefly setpoint |
| `TEST COOL ON` | Enable simulated AC cooling (forces heater OFF) |
| `TEST COOL OFF` | Disable simulated AC cooling |
| `LISTEN250K` | Report latest 250k TWAI frames |
| `NEXT` | Advance one commissioning step |
| `PREV` | Move back one commissioning step |
| `DUMP` | Print full state dump |
| `SIM COOL ON` / `SIM COOL OFF` | Toggle simulated cooling override |

Each command prints `[SERIAL] ...` confirmation and `ok=1/0` result. Web UI
(`/api/action?cmd=...`) uses the same command handler. Debug mode defaults to ON
until final release; serial commands require debug mode ON (except `DEBUG` and
`HELP` which always work). A hidden `/debug` page (orphan, not in nav) reflects
debug state but commands are sent via USB Serial Monitor.

## SoftAP Web Commissioning UI

All pages link back to Home (`/`). The only orphan page is `/debug` (hidden,
documented in notes only). All other pages are linked from nav rows.

- **Home (`/`)** — Landing page with single-row overall status (Phase, Bridge TX,
  250k RX/TX, 500k RX/TX, Errors) and large buttons to open Bridge UI, Settings,
  500k Test Page, and 250k Test Page.
- **Bridge UI (`/bridge`)** — Main control page with Heater Status (500k
  MCP2515) and Firefly Status (250k TWAI) boxes, GO LIVE / STOP LIVE,
  telemetry, recent frames, commissioning steps. No test buttons here —
  test buttons live only on /test-500k and /test-250k.
- **Settings (`/settings`)** — Change Wi-Fi AP name (SSID) and password
  (saved in ESP32 NVS via `Preferences`). Home link at top.
- **500k Test Page (`/test-500k`)** — All 500k test buttons with last test
  result indicator (OK/FAILED), sent frames window, GO LIVE / STOP LIVE toggle.
  Buttons disabled when bridge is LIVE.
- **250k Test Page (`/test-250k`)** — Listen-only page showing primary Firefly
  frame status: heater mode (OFF/COOL/HEAT/AUTO/FAN_ONLY/AUX_HEAT), ambient
  temp, setpoint, last updated times for each, recent 250k frames window.
  GO LIVE / STOP LIVE toggle.

- **SoftAP:** `EsparFireflyBridge` / `abcdefgh` at `http://192.168.4.1/`
- **Serial error rate limiting:** duplicate error messages are deduplicated;
  counts exposed in `/api/status` (`errTotal`, `errRep`)
- **Status log throttling:** prints every 5s when CAN active, once per minute
  when idle (no RX for 30s)
- **LIVE mode buffer error suppression:** buffer errors counted but not printed
  to Serial while in LIVE mode

It does not transmit, ACK, forward, or control the heater until you advance
through the commissioning steps and click GO LIVE. Setpoints in this bridge
are held in RAM only; reboot does not start heating. No incoming Firefly frame
currently calls the heater control functions until the bridge reaches LIVE
mode and the decoder maps Firefly thermostat commands to heater commands.

## API Endpoints

| Endpoint | Method | Description |
|----------|--------|-------------|
| `/` | GET | Home landing page |
| `/bridge` | GET | Bridge commissioning UI |
| `/test-500k` | GET | 500k CAN test page |
| `/test-250k` | GET | 250k CAN test page |
| `/api/status` | GET | JSON telemetry (phase, counts, frames, errors, liveMode, test result, frame timestamps) |
| `/api/settings` | GET | AP SSID/password JSON |
| `/settings` | GET | Settings page HTML |
| `/settings/save` | POST | Save AP SSID/password to NVS |
| `/settings/reset` | POST | Reset AP settings to compile-time defaults |
| `/api/action` | POST | `?cmd=golive|pause|hb500|wake500|test_off|test_heat|test_cool_on|test_cool_off|listen250k|next|prev` |


## Hardware and Bring-Up Checklist

Before any hardware initialization, confirm:

1. SN65HVD230 `3V3` → 3.3V (never 5V), `GND` → GND, `CTX` → GPIO 7,
   `CRX` → GPIO 3
2. **Remove R2 (120Ω)** from the transceiver board before connecting to a live,
   already-terminated Firefly bus
3. MCP2515 `CS` → GPIO 10, `INT` → GPIO 1, `SCK` → GPIO 4, `MISO` → GPIO 5,
   `MOSI` → GPIO 6
4. Flash `fireflybridge_twai_web.ino` (with `hardware_config.h` and
   `heater_control_core.h` in `fireflybridge_twai_web/`).

Check each `RequestResult`: an accepted request is not proof of delivery or
heater response.

## Future Implementation

Identify Firefly demand, setpoint, and a reliable room temperature from
captures; define explicit allowed messages and freshness/failure handling;
then implement and simulate the decoder that calls the heater control
functions above. The shared core includes OFF-before-changed-setpoint ordering,
transmit aborts, and timing; heater-side behavior is not yet hardware-validated
or proven OEM-equivalent. Do not forward arbitrary traffic between buses or use
the heater's yellow wire.

## Compilation

Open `fireflybridge_twai_web/fireflybridge_twai_web.ino` in Arduino IDE,
select the ESP32-C3 board and enable USB CDC on boot. The sketch uses the
autowp MCP2515 library and the ESP32 TWAI driver. Uploading it replaces the
firmware on that ESP32; it does not modify the other projects.
It has not been uploaded or tested on hardware.

Run the host-side mocked integration tests with
`.\tests\run-sim.ps1 -Compiler <path-to-g++.exe>`. These tests do not emulate
electrical CAN behavior or replace a hardware test.
