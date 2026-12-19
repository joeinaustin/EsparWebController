# Firefly 250k -> Espar Airtronic 500k Bridge — Project Handoff & Restart Notes

**Last updated:** 2026-12-17  
**Repository:** `https://github.com/joeinaustin/EsparWebController`  
**Target MCU:** ESP32-C3 SuperMini  

---

## 1. Current Hardware Architecture (Active Design)

We moved away from dual MCP2515 SPI modules to **1x MCP2515 (500k)** + **1x ESP32-C3 internal TWAI w/ SN65HVD230 (250k)**.

### Why this split
- **500k Airtronic (Read/Write) -> MCP2515 (SPI):** Preserves `heater_control_core.h` untouched (including `CANCTRL` `ABAT` transmit-abort, `0x54`–`0x57` command sequencing, `0x65`/`0x2C4`/`0x60D` status/fault/heartbeat handling, and `SETPOINT_OFF_GAP_MS = 7001`). Leaves only one device on SPI (no dual-CS bus contention).
- **250k Firefly RV-C (Read-Only / Listen-Only) -> ESP32-C3 TWAI + SN65HVD230:** Uses `driver/twai.h` in `TWAI_MODE_LISTEN_ONLY` with a 32-frame FreeRTOS RX queue (`rx_queue_len = 32`), eliminating SPI polling overhead and the MCP2515 `RX0` overflow (`0x40`) issue under bursty RV-C traffic.

### Wiring Table

#### A. 500k Airtronic Bus — `MCP2515` (unchanged from `fireflybridge/hardware_config.h`)
| MCP2515 Pin | ESP32-C3 GPIO | Notes |
|---|---|---|
| `SCK` | `GPIO 4` | Shared SPI config (`CAN_SCK_PIN`) |
| `SO` (`MISO`) | `GPIO 5` | Via TXS0108E level shifter if 5V MCP2515 (`CAN_MISO_PIN`) |
| `SI` (`MOSI`) | `GPIO 6` | `CAN_MOSI_PIN` |
| `CS` | `GPIO 10` | `HEATER_CAN_CS_PIN` & `CAN_CS_PIN` |
| `INT` | `GPIO 1` | `HEATER_CAN_INT_PIN` |
| `VCC` / `GND` | Existing | `MCP_8MHZ`, `CAN_500KBPS`, Normal mode |
| `CANH` / `CANL` | Espar 500k bus | — |

#### B. 250k Firefly Bus — `SN65HVD230` (`VP230`) 3.3V CAN Transceiver
- **Module:** Amazon ASIN `B0HFRVGFV4` — Blue 6-pin TI `VP230` (`SN65HVD230`) breakout (`3V3`, `GND`, `CTX`, `CRX`, `CANH`, `CANL`).

| `SN65HVD230` Pin | ESP32-C3 GPIO / Bus | Notes |
|---|---|---|
| `3V3` | `3V3` | **Native 3.3V only — never connect to 5V** |
| `GND` | `GND` | Common ground with ESP32-C3 |
| `CTX` | `GPIO 7` | `FIREFLY_TWAI_TX_PIN` — straight-through (`TX -> CTX`) |
| `CRX` | `GPIO 3` | `FIREFLY_TWAI_RX_PIN` — straight-through (`RX -> CRX`); avoids `GPIO 2` strapping pin |
| `CANH` | Coach Firefly 250k `CAN_H` | — |
| `CANL` | Coach Firefly 250k `CAN_L` | — |

#### C. Critical Board Modification (`R2` Termination Resistor)
- On this `SN65HVD230` PCB, **`R2` (`121` = `120 Ω`)** is permanently soldered across `CANH` and `CANL` (no jumper).
- **Action required before connecting to coach:** **Desolder/remove `R2` (`121`)** when tapping the live 250k Firefly RV-C bus (which is already terminated at ~60 Ω) so bus impedance is not pulled down to ~40 Ω. Only keep `R2` if bench-testing an unterminated 2-node cable.
- Leave **`R1`** in place (handles `SN65HVD230` `Rs` slope-control/enable internally; no extra GPIO needed).

---

## 2. Active Sketch Files & Web Commissioning UI

### Primary Sketch (`fireflybridge_twai_web/`)
Place these 3 files in `fireflybridge_twai_web/`:
1. `fireflybridge_twai_web.ino` — Active, compile-verified sketch combining TWAI + MCP2515 bridge with an interactive SoftAP Web Commissioning UI (`ESP32 WebServer` on port `80`).
2. `hardware_config.h` — Copied from `EsparWebController/fireflybridge/hardware_config.h`.
3. `heater_control_core.h` — Copied unmodified from `EsparWebController/fireflybridge/heater_control_core.h`.

### Zero TX Until User Action
Nothing transmits on boot. Transmission starts only when:
- **GO LIVE** button is clicked (continuous bridge TX), or
- A **test button** is clicked (single frame, one-shot)

Transmission stops when:
- **STOP LIVE BRIDGE** button is clicked, or
- A test completes (single frame sent, then idle)

- `clearPendingTransmits()` aborts the MCP2515 transmit buffer and flushes the software queue on boot, on GO LIVE, and on pause.
- No auto-heartbeat, no auto-advance, no auto-OFF fallback.
- **GO LIVE / STOP LIVE** toggle button at top right: shows "GO LIVE (Skip Tests)" (green) when idle, "STOP LIVE BRIDGE" (red) when in `BridgePhase::LIVE`. Clicking STOP calls `pause()` which stops bridge TX, clears pending transmits, and issues OFF if heater is running.
- **Test Controls card** (visible below telemetry): buttons for Ping Heartbeat, Send Safe OFF Probe, Test OFF, Test Live HEAT. All buttons disabled when bridge is LIVE.
- Status badge shows "LIVE BRIDGE" or "IDLE" in the top bar.

### Serial Command Interface
GO LIVE and all test commands are also available via USB serial (115200 baud,
newline-terminated, case-insensitive). Debug mode defaults to ON until final
release; serial commands are accepted when debug mode is ON. Toggle with `DEBUG
ON/OFF` or visit the hidden `/debug` page.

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
(`/api/action?cmd=...`) uses the same command handler.

**Debug page (hidden orphan — documented in notes only):** `/debug` is the only
page not linked from any nav. It is a placeholder UI that reflects serial debug
state; actual serial commands must be sent via USB Serial Monitor. Not listed in
the Web UI Layout section because it is intentionally unlinked.

### Web UI Layout
All pages link back to Home (`/`). The only orphan page is `/debug` (hidden,
documented above). All other pages are linked from nav rows.

1. **Home (`/`)** — Landing page with single-row overall status (Phase, Bridge TX,
   250k RX/TX, 500k RX/TX, Errors) and large buttons to open Bridge UI, Settings,
   500k Test Page, and 250k Test Page.
2. **Bridge UI (`/bridge`)** — Main control page:
   - Sticky top bar — Phase badge, 250k/500k RX counts, GO LIVE / STOP LIVE
     toggle, Home link, Back link
   - **Heater Status (500k MCP2515) box** — Phase, Mode, Setpoint, State,
     Fault, Cooling Active, Sim Cooling, Settle Remaining, 500k RX/TX,
     Failed TX, Last 500k ID, TWAI Miss/Err
   - **Firefly Status (250k TWAI Listen-Only) box** — Mode, Setpoint,
     Ambient Temp, Ambient Fresh, Mode/Setpoint/Ambient Last Updated,
     Last 250k Frame, 250k RX Count, TWAI Miss/Err
   - Live Telemetry card — 250k Firefly RX, 500k Heater RX/TX, Firefly command,
     ambient temp, heater core state, settle/cool status
   - Commissioning Step card — Current step title and description (informational only)
   - Recent 250k Firefly Frames card — TWAI listen-only frames decoded with DGN
   - Sent Test / Control Frames card — TX frames sent via MCP2515 (heartbeats, OFF, HEAT probes)
   - Status badge shows "LIVE BRIDGE" or "IDLE" in the top bar.
   - No test buttons on this page — test buttons live only on /test-500k and /test-250k.
3. **Settings (`/settings`)** — Change Wi-Fi AP name (SSID) and password.
   Saved in ESP32 NVS (`Preferences`) so they persist across reboots.
   Home link at top. Changing AP disconnects the page; reconnect to the new SSID
   and reload.
4. **500k Test Page (`/test-500k`)** — All 500k test buttons (Ping Heartbeat,
   Safe OFF Probe, Test OFF, Test Live HEAT, Listen 250k) with last test result
   indicator (OK/FAILED), sent frames window, GO LIVE / STOP LIVE toggle.
   Buttons disabled when bridge is LIVE.
5. **250k Test Page (`/test-250k`)** — Listen-only page showing primary Firefly
   frame status: heater mode (OFF/COOL/HEAT/AUTO/FAN_ONLY/AUX_HEAT), ambient
   temp, setpoint, last updated times for each, recent 250k frames window.
   GO LIVE / STOP LIVE toggle.


### Verified `heater_control_core.h` Interface Notes
- `sendHeartbeat()` exists in `heater_control_core.h` and sends `0x60D` (`8` zero bytes). `serviceControl()` only sends automatically when `g_liveMode` is true (GO LIVE active).
- Busy check must use `(g_heaterState.txPhase != TxPhase::IDLE) || g_heaterState.stopInProgress || g_heaterState.pendingHeatRestart` (there is no `txPending` field).
- `0x2C4` updates `g_heaterState.heaterActive`, `g_heaterState.heaterTempC`, and `g_heaterState.faultCode` (displayed in the web UI).

### Web Server Access
- **SoftAP SSID:** `EsparFireflyBridge` | **Password:** `abcdefgh` | **URL:** `http://192.168.4.1`
- **Settings page:** `http://192.168.4.1/settings` — change AP SSID and password;
  saved to ESP32 NVS (`Preferences`) so they persist across reboots. Changing AP
  disconnects the page; reconnect to the new SSID and reload.
- Optional STA Wi-Fi credentials can be set via `BRIDGE_STA_SSID` / `BRIDGE_STA_PASS`.
- TX power capped at `WIFI_POWER_15dBm` for ESP32-C3 SuperMini power stability.

### Serial Logging Throttling
- Status line (`[STATUS] ...`) prints every 5s when CAN frames are being received on either bus.
- When no CAN RX is seen for 30s, status prints once per minute instead.
- `addError()` deduplicates identical consecutive Serial messages (prints once, then silently counts repeats; reports "(previous error repeated N times)" on a new error).
- Error counts exposed in `/api/status` JSON (`errTotal`, `errRep`) and shown in the web UI "Rules / Errors" telemetry box.
- **LIVE mode buffer error suppression:** When `BridgePhase::LIVE` (GO LIVE), `addError()` suppresses Serial output for buffer-related errors ("queue full", "transmit failed", "transmit abort failed", "buffer"). These are still counted in `errTotal`/`errRep` but not printed to Serial, keeping the log clean. Only unexpected errors print in LIVE mode.


### Interactive Commissioning Sequence (`BridgePhase`)
- **Always-Available Sticky Override:** `GO LIVE (Skip Tests)` button is visible on every step (`POST /api/action?cmd=golive`) and immediately forces `BridgePhase::LIVE`, skipping any remaining tests. `Pause to Test` returns safely to test mode and issues `OFF`.
- **Step 1 (`PASSIVE_LISTEN`):** Pure passive RX on both 250k TWAI and 500k MCP2515 (`serviceControl`/`serviceTransmit` suppressed; zero TX). TX is locked until you click Approve TX.
- **Step 2 (`WAKE_VERIFY`):** After TX approved (`POST /api/action?cmd=approve_tx` or `approve_tx_hb`), manual probe buttons become active: `Ping 0x60D Heartbeat` and `Send Safe OFF Probe`. Advances early if `500k RX > 0`. Confirms `250k RX > 0 && 500k RX > 0` (`g_bussesConfirmed = true`). Includes `Ping 0x60D Heartbeat` and `Send Safe OFF Fallback` buttons. No HEAT/FAN transmissions allowed before `g_bussesConfirmed` (unless `GO LIVE` is pressed).
- **Step 3 (`STEP_DECODE`):** Live view of decoded Firefly mode, setpoint, ambient temp, cooling flags, and recent 250k raw frames.
- **Step 4 (`STEP_SAFE_OFF`):** Manual safe `OFF` test on 500k.
- **Step 5 (`STEP_RULES`):** Live `30 s` setpoint settle countdown + simulated AC cooling override toggle (`test_cool_on` / `test_cool_off`).
- **Step 6 (`STEP_LIVE_TEST`):** Optional single live `HEAT` / `OFF` test (requires `bussesOk && roomFresh && !cool`).
- **Step 7 (`LIVE`):** Full automatic bridge active.

**Superseded / Reference-Only Files:**
- `fireflybridge_twai.ino` (earlier headless TWAI draft before verifying `txPhase` in `heater_control_core.h`; if ever used, replace `g_heaterState.txPending` with `g_heaterState.txPhase != TxPhase::IDLE || g_heaterState.stopInProgress`)
- `fireflybridge.ino`, `firefly_bridge_test.ino` (legacy dual-MCP2515 setup)

---

## 3. Decoded Firefly 250k RV-C Protocol

Verified from repo captures (`captures/firefly_250k_analysis.md`, `firefly_1726_1729_summary.md`, `firefly_250k_decoded.txt`):
- Extended 29-bit CAN IDs: `dgn = (canId >> 8) & 0x3FFFF`, `sa = canId & 0xFF`.
- Temperature encoding: `uint16_t raw = data[lsb] | (data[msb] << 8)` (valid `7000..11500`; `0xFFFF` = N/A).  
  `tempC = (raw * 0.03125f) - 273.0f` (confirmed `-273.0`, e.g. `0x24DE` = `21.9°C / 71.5°F`, `0x24E7` = `22.2°C / 72.0°F`).

| DGN | Typical ID / SA | Period | Bytes Used | Meaning in Coach |
|---|---|---|---|---|
| `0x1FFE0` (`THERMOSTAT_AMBIENT_STATUS`) | `19FFE098` (`SA=0x98`) | ~5 s | `data[0]`=inst (`0`), `data[1..2]`=ambient temp | Room temp -> Airtronic `(C + 50) * 10` |
| `0x1FFE2` (`THERMOSTAT_COMMAND_1`) | `19FFE29E` (`SA=0x9E` HMI), echoed by `19FFE298` | On button press | `data[0]`=inst, `data[1] & 0x0F`=opMode, `data[3..4]`=heat SP, `data[5..6]`=cool SP | Instant user tap |
| `0x1FF9C` (`THERMOSTAT_STATUS_1`) | `19FF9C98` (`SA=0x98`) | ~5 s & on change | Same layout as `1FFE2` | Periodic truth sync (suppressed 500 ms after `1FFE2`) |

### Mode Mapping (`opMode = data[1] & 0x0F`, Instance `0` = Furnace/Main Zone)
- `0` (`OFF`) -> Espar `OFF`
- `1` (`COOL`) -> **Cooling active** across zones `0..2` -> Force Espar `OFF`
- `2` (`HEAT`) -> **Espar `HEAT`** (uses `data[3..4]` heat setpoint, clamped `45..95°F`)
- `3` (`AUTO`) -> Espar `OFF`
- `4` (`FAN_ONLY`) -> Coach roof A/C fan -> Espar `OFF` (`BRIDGE_FIREFLY_FAN_TO_HEATER_FAN = false`)
- `5` (`AUX_HEAT`) -> Coach Heat Pump -> Espar `OFF`

---

## 4. Control Rules & Timing Enforced in `LIVE` Mode

1. **Rule 1 — 30 s Setpoint Settle (`SETPOINT_SETTLE_MS = 30000UL`):** Any change to `g_fireflySetpointF` resets `g_setpointLastChangedMs`. No setpoint reset starts until settled >= 30 s.
2. **Rule 2 — Always Issue `OFF` Before Setpoint Reset:** Explicitly calls `requestHeaterOff`, sets `g_pendingSetpointRestart = true`, waits `MIN_OFF_DWELL_MS` (`12000 ms`), then calls `requestHeaterMode(HEAT, targetF, 0)`, which also enforces `SETPOINT_OFF_GAP_MS` (`7001 ms`) in `heater_control_core.h` (~19 s total).
3. **Rule 4 — AC Cooling Override (`isCoolingActive()`):** Monitors `RVC_MODE_COOL` (`1`) on zones `0..2` plus `decodeCoolingFrame()` hook (`EXTERNAL_COOLING_HOLD_MS = 15000UL`). Immediately forces `OFF` and blocks `HEAT`.
4. **Rule 5 — Rate Limiting & Heater Shutdown Timing:** `MIN_OFF_DWELL_MS = 12000UL`, `MIN_CONTROL_INTERVAL_MS = 15000UL`, rolling `RATE_WINDOW_MS = 60000UL`, `MAX_CONTROL_CHANGES_PER_MIN = 2`. Safety/user `OFF` always bypasses rate limit.
5. **Staleness Failsafes:** `ROOM_STALE_MS = 20000UL`, `THERMOSTAT_STALE_MS = 30000UL` -> fail-safe `OFF`.

---

## 5. Pending Tasks for Next Session

1. **Hardware prep:** Desolder `R2` (`121`) from `SN65HVD230` and wire `3V3`, `GND`, `CTX->GPIO7`, `CRX->GPIO3`, `CANH`, `CANL`.
2. **Live commissioning test:** Flash `fireflybridge_twai_web.ino` (updated 2026-12-17), connect to `EsparFireflyBridge` (`http://192.168.4.1`), verify Step 1 (`PASSIVE_LISTEN` -> `0x60D` heartbeat wake -> `250k RX` + `500k RX` confirmed) and Steps 2–6.
   - AP password is now `abcdefgh`; use `/settings` to change SSID/password and save to NVS.
   - Serial error messages are deduplicated; watch `errTotal`/`errRep` in `/api/status`.
3. **Capture AC cooling frames (Rule 4):** Use the "Recent 250k Firefly Frames" box or a CAN capture while turning on Front/Rear Roof A/C to check if separate AC/compressor DGNs (`0x1FFF9`, `0x1FFE3`, etc.) appear beyond thermostat `mode=1`, then implement `decodeCoolingFrame()`.

---

## 6. How to Resume Quickly in a New Chat

Paste:
1. This `HANDOFF_FIREFLY_TWAI.md` file
2. Your current `fireflybridge_twai_web.ino` (if edited)
3. Any new AC cooling capture logs + `https://raw.githubusercontent.com/joeinaustin/EsparWebController/main/fireflybridge/heater_control_core.h` if core changes are needed.