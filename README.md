# Espar Web Controller

This Arduino-ESP32 sketch hosts a CAN monitor and manually stepped packet test
on the ESP32's Wi-Fi access point. It boots in normal one-shot mode, which can
ACK received traffic but disables automatic retransmission. It sends no CAN
data frames at boot. The web page sends a fixed legacy startup sequence one
frame at a time; each packet pauses for review and explicit approval before
the next. The USB serial console also offers one allowlisted, guarded,
60-second fan-only test; it does not offer heat/start commands or arbitrary
CAN writes.

**Heater:** Espar Airtronic S3 B2L gasoline 12 V (same model as the original
project, TrooperDuper/espar-airtronic-esphome). See
[HANDOFF.md](./HANDOFF.md) for details.

## Experimental web controller

The separate [heater_web sketch](./heater_web/heater_web.ino) is a proposed
replacement controller; it does not change the root packet-test firmware.
Its web page adapts to phone and desktop screens and offers HEAT, FAN, OFF,
a saved 45–99 °F setpoint (default: 70 °F), and an optional heating timer (default: no limit;
adjustable in 10-minute steps). Press **Heat / update settings** to apply a
setpoint or time-limit change. Updating only the setpoint leaves the timer
unchanged; changing the time limit restarts its elapsed counter.
Changing a setpoint during HEAT requests OFF, then waits at least 7 seconds
after an MCP2515-confirmed OFF transmission before requesting HEAT again.
The timer continues during this wait unless its limit was changed. A subsequent
OFF, unsafe or stale heater/temperature data, a transmit failure, bus-off,
or timer expiry cancels the automatic restart. Starting HEAT from idle also
requires an OFF transmission and the same delay. A CAN transmission
confirmation does not prove that the heater applied the command.
The settings page selects Fahrenheit or Celsius for every displayed temperature
and configures the ESP32's Wi-Fi access point. Temperature units, network name,
password, and setpoint are saved in ESP32 nonvolatile storage. Setpoints are
stored in whole degrees Fahrenheit; Celsius entries are rounded to the nearest
degree Fahrenheit. The default access point is `Heater` with password
`abcdefgh`; change this publicly known default before use. Wi-Fi changes require
the controller to be idle and disconnect the browser; reconnect to the new
network after saving. Leave the password field blank to keep the current one.
It also provides separate pages for the latest 100 CAN frames and 12 errors.
Both logs are RAM-only. A TX entry means accepted by the MCP2515, not proof
that the heater received it.
The control page separately shows browser-to-ESP32 connectivity, heater
message freshness, and shutdown status. An OFF request is shown as pending
until the heater reports cooldown or idle. If communication is lost, the
heater state is shown as unknown; a reported idle is not independent proof
that the heater physically stopped.

The **CAN capture** page offers two session modes:

- **Browser / PC:** the ESP32 keeps a rolling 2,048-frame buffer while the
  page collects the full session in browser memory. Keep the page open and
  connected; a stream gap is shown if the browser falls behind. Leaving or
  reloading loses browser-held frames, and browser memory is finite.
- **ESP32 memory:** capture stops when the 2,048-frame buffer fills. It can
  be viewed again from the page until cleared or the ESP32 resets.

Start and stop the capture from that page, then download the displayed
session as CSV. Clear an old session explicitly before starting another.
CSV rows include elapsed time, RX or TX queued, identifier, frame type, DLC,
data, and a best-effort interpretation based on the
[upstream protocol reference](https://github.com/TrooperDuper/espar-airtronic-esphome/blob/main/docs/protocol-reference.md).
The export also records capture state, detected stream gaps, and MCP2515
receive-overflow indications. An overflow indicates missing bus traffic, but
does not reveal how many frames were lost. Frames lost before the MCP2515
reports them, transmit delivery failures, browser crashes, reset, and other
failures may not be detected; this is not a guaranteed lossless bus trace.
Capturing or downloading alongside heater control has not been validated on
hardware.

The sketch uses experimental UDS `FD01` intake readings as the source for the
temperature sent during HEAT, applying the independently observed 3 °C intake
correction. It waits for a valid reading before starting heat and attempts
OFF if readings become stale, communications are lost, or a fault occurs.
The control page shows the setpoint and room value in the most recent heat
command accepted by the MCP2515, for up to five seconds. This is not proof of
delivery; the room value is intake-derived, not the OEM controller's sensor.
OFF delivery and shutdown cannot be guaranteed after a bus or power failure.
The OFF path clears the software queue and requests cancellation of pending
MCP2515 transmissions before sending OFF. A frame already on the bus cannot
be recalled. An abort failure disables CAN control and is reported as an
unconfirmed shutdown. This behavior has not been validated on hardware.
The `0x2C4` value shown during HEATING is an echo of the controller's value,
not an independent room reading. No verified high/low burner state is
available from `0x2C4`; the page shows HEATING without inferring power level.
Fault descriptions are best-effort categories from the original project's
reverse-engineered protocol; unidentified bits are shown as `unk`.

**Not validated on this heater:** do not rely on the sketch for unattended
operation. Install and validate an external room-temperature sensor before the
next web-controller test. Validate UDS decoding, CAN timing, OFF behavior, and
failure handling on hardware before conducting an attended heater test with
safe exhaust ventilation and an independent emergency stop. Keep the OEM controller
disconnected when this sketch transmits. The ESP32 timer and browser are not
independent safety devices; a browser disconnect does not stop heating.

The host-side mocked controller tests can be run with
`.\tests\run-heater-web-sim.ps1 -Compiler <path-to-g++.exe>`. They do not
emulate electrical CAN behavior or replace hardware testing.

Open `heater_web/heater_web.ino` in Arduino IDE, or build from its directory
using `pio run`. It uses the parent folder's `hardware_config.h`; unlike the
root sketch, it does not use `secrets.h`. Its heater control is shared in
`heater_control_core.h` with the separate [Firefly bridge project](./fireflybridge/);
the web interface still uses its existing intake-derived room value. It does not start
heat automatically after a reset.

## Firefly Bridge (separate project)

The `fireflybridge/` directory holds a separate ESP32-C3 sketch that bridges
Firefly's 250 kbit/s RV-C bus to the heater's 500 kbit/s CAN bus:

- **Active sketch:** `fireflybridge/fireflybridge_twai_web/fireflybridge_twai_web.ino` (~1331 lines)
  with a SoftAP web commissioning UI (`EsparFireflyBridge` / `abcdefgh`,
  `http://192.168.4.1/`) and a settings page (`/settings`) to change AP SSID and
  password (saved in ESP32 NVS via `Preferences`, persists across reboots).
- **Companion files** (same folder): `hardware_config.h` and `heater_control_core.h`
  (copied unmodified from `EsparWebController/fireflybridge/`).
- **Serial error rate limiting:** `addError()` deduplicates identical consecutive
  Serial messages; error counts exposed in `/api/status` JSON (`errTotal`, `errRep`).
- **Status log throttling:** prints every 5s when CAN frames are active, once per
  minute when idle (no CAN RX for 30s).
- **Commissioning steps:** passive listen → manual probe → decode verify → safe OFF
  test → 30s settle / cooling override → live test → LIVE automatic bridge.
- **Safety rules:** 30s setpoint settle before any reset, OFF issued before a
  setpoint change, AC cooling forces heater OFF, max 2 control changes per
  minute, room/thermostat staleness failsafes.
- **Status:** compiles but has **not** been flashed or tested on either bus.
  See `fireflybridge/HANDOFF_FIREFLY_TWAI.md` and
  `fireflybridge/WIRING_ESP32C3_TWAI_MCP2515.md` for bring-up and wiring.

### Zero TX Until User Action (Firefly Bridge)

The Firefly bridge sketch sends **zero CAN frames on boot**. Transmission starts
only when:

1. **A test button is clicked** — sends a single frame on its CAN bus, then stops:
   - `Ping 1x 0x60D Heartbeat (500k CAN)` — `POST /api/action?cmd=hb500`
   - `Send 1x Safe OFF Probe (500k CAN)` — `POST /api/action?cmd=wake500`
   - `Test OFF (500k CAN)` — `POST /api/action?cmd=test_off` (also cancels any
     running simulated cooling test)
   - `Test Live HEAT (N F) (500k CAN)` — `POST /api/action?cmd=test_heat`
   - `Listen 250k (TWAI CAN - RX Only)` — `POST /api/action?cmd=listen250k`
     (listen-only; reads latest frames from the Recent 250k card)
2. **GO LIVE is clicked** — `POST /api/action?cmd=golive` starts continuous
   automatic bridge TX with all safety rules enforced.

Transmission stops when:

- **STOP LIVE BRIDGE** is clicked — `POST /api/action?cmd=pause` returns to
  passive listen, clears pending transmits, issues OFF if heater is running.
- A test completes (single frame sent, then idle).

Test buttons call `serviceTransmit(now)` directly after enqueueing, so they do
not require `g_liveMode` to be true. Automatic bridge TX in `loop()` still
requires `g_liveMode` AND `can_ready`.

### Pinout Summary (ESP32-C3 SuperMini)

| Bus | Controller | GPIO | Pin | Notes |
|-----|-----------|------|-----|-------|
| 250k Firefly | ESP32-C3 internal TWAI | 7 | TX (CTX) | `FIREFLY_TWAI_TX_PIN`, listen-only via SN65HVD230 |
| 250k Firefly | ESP32-C3 internal TWAI | 3 | RX (CRX) | `FIREFLY_TWAI_RX_PIN`, avoids GPIO 2 strapping pin |
| 500k Heater | MCP2515 (SPI) | 4 | SCK | `CAN_SCK_PIN` |
| 500k Heater | MCP2515 (SPI) | 5 | MISO | `CAN_MISO_PIN` (via level shifter if 5V module) |
| 500k Heater | MCP2515 (SPI) | 6 | MOSI | `CAN_MOSI_PIN` |
| 500k Heater | MCP2515 (SPI) | 10 | CS | `HEATER_CAN_CS_PIN` / `CAN_CS_PIN` |
| 500k Heater | MCP2515 (SPI) | 1 | INT | `HEATER_CAN_INT_PIN` (`INPUT_PULLUP`) |

### Web UI Layout

All pages link back to Home (`/`). The only orphan page is `/debug` (hidden,
documented in notes only). All other pages are linked from nav rows.

1. **Home (`/`)** — Landing page with single-row overall status (Phase, Bridge TX,
   250k RX/TX, 500k RX/TX, Errors) and large buttons to open Bridge UI, Settings,
   500k Test Page, and 250k Test Page.
2. **Bridge UI (`/bridge`)** — Main control page:
   - Sticky top bar — Phase badge, 250k/500k RX counts, GO LIVE / STOP LIVE
     toggle, Home link, Settings link
   - Live Telemetry card — 250k Firefly RX, 500k Heater RX/TX, Firefly command,
     ambient temp, heater core state, settle/cool status
   - Test Controls card — Test buttons disabled when bridge is LIVE
   - Commissioning Step card — Current step title and description
   - Recent 250k Firefly Frames card — TWAI listen-only frames decoded with DGN
   - Sent Test / Control Frames card — TX frames sent via MCP2515
   - Status badge shows "LIVE BRIDGE" or "IDLE" in the top bar.
3. **Settings (`/settings`)** — Change Wi-Fi AP name (SSID) and password.
   Saved in ESP32 NVS and persists across reboots.
4. **500k Test Page (`/test-500k`)** — All 500k test buttons with last test
   result indicator (OK/FAILED), sent frames window, GO LIVE / STOP LIVE toggle.
   Buttons disabled when bridge is LIVE.
5. **250k Test Page (`/test-250k`)** — Listen-only page showing primary Firefly
   frame status: heater mode (OFF/COOL/HEAT/AUTO/FAN_ONLY/AUX_HEAT), ambient
   temp, setpoint, last updated times for each, recent 250k frames window.
   GO LIVE / STOP LIVE toggle.




## Hardware

This sketch expects an **MCP2515 CAN controller** connected over SPI. A board
containing only a TJA1050 transceiver is not an MCP2515 board and will not work
with this firmware. Default SPI pins in `hardware_config.h` are for a typical
ESP32-C3 SuperMini:

| ESP32-C3 SuperMini | Direction | MCP2515 module |
| --- | --- | --- |
| GPIO 4 (SCK) | ESP32 to module | SCK |
| GPIO 5 (MISO) | Module to ESP32 | SO |
| GPIO 6 (MOSI) | ESP32 to module | SI |
| GPIO 10 (CS) | ESP32 to module | CS |
| GPIO 1 (INT) | Module to ESP32 | INT |
| GND | Common reference | GND |
| CANH / CANL | CAN bus | Heater CANH / CANL |

Change the pin constants in `hardware_config.h` to match your ESP32 board and
wiring. The firmware configures the MCP2515 for **500 kbit/s** (`CAN_500KBPS`);
the heater and every other node on this bus must use the same bitrate. Changing
`CAN_CRYSTAL` changes only the MCP2515 oscillator setting, not the bus bitrate.
Set `CAN_CRYSTAL` in that file to
`MCP_8MHZ` or `MCP_16MHZ` to match the oscillator marking on the MCP2515 board;
the current default is 8 MHz. The module oscillator frequency cannot be
detected automatically, and the wrong setting prevents reliable CAN
communication.

### SPI voltage levels and level shifting

ESP32 GPIOs are **not 5 V tolerant**. First check the module schematic or its
manufacturer's specifications: module supply voltage, MCP2515 logic voltage,
and whether SPI pins already include level conversion. A module advertised as
"5 V" does not by itself establish that its SPI is safe for an ESP32.

If the module has **3.3 V-compatible SPI logic**, connect the four SPI signals
directly as shown above; do not add a divider that would unnecessarily reduce
the signal voltage.

For a module whose MCP2515/SPI logic is powered at **5 V** and has no built-in
conversion:

* **MISO (module SO to ESP32 GPIO 5):** this is the one SPI signal driven by
  the module toward the ESP32. If SO is a 5 V output, use a divider at the
  ESP32 end: connect SO through a **1 kOhm series resistor** to the GPIO 5
  node, and connect a **1.5 kOhm resistor** from that node to GND. Connect
  GPIO 5 to the resistor junction. With a 5 V SO high level this gives about
  3.0 V at the ESP32; with a 5.25 V high level it gives about 3.15 V. The
  module and ESP32 must share GND. Use this divider only when the module's SO
  high level is confirmed to be 5 V; a divider on a 3.3 V SO signal can make
  the ESP32's high level too low.
* **SCK (GPIO 4 to module SCK), MOSI (GPIO 6 to module SI), and CS
  (GPIO 10 to module CS):** these are ESP32 outputs. A resistor divider cannot
  raise their 3.3 V highs to a valid 5 V logic high, and a pull-up to 5 V can
  feed unsafe voltage back into the ESP32. For a 5 V MCP2515, use a
  3.3-to-5 V buffer such as a **74AHCT125** (three channels, powered from the
  module's regulated 5 V rail, with common GND); connect each ESP32 pin to a
  buffer input and its corresponding output to SCK, SI, or CS. AHCT inputs
  accept 3.3 V logic and provide 5 V outputs. Follow the buffer's datasheet for
  active-low output-enable wiring and decoupling. Do not connect a 5 V pull-up
  directly to an ESP32 pin.

If you cannot confirm the module's SPI voltage or add the appropriate
conversion, do not connect it to the ESP32. Check the actual board schematic
and IC markings rather than inferring compatibility from a product title or
reviews. Do not add CAN termination unless the existing heater bus requires it;
avoid adding a second terminator to an already terminated bus.

## What to expect in the web interface

Connect to the configured ESP32 access point and open the URL printed in the
Serial Monitor (normally `http://192.168.4.1/`). The page refreshes its status
about once per second.

* **Controller / CAN mode:** shows whether MCP2515 setup failed and whether it
  is in normal one-shot ACK mode or listen-only after the test is stopped.
* **Heater:** shows the decoded state (`UNKNOWN`, `STARTUP`, `IDLE`, `HEATING`,
  `FAN`, `STOPPING`, `FAULT`, or `COOLDOWN`), its hexadecimal state byte, and
  `offline` when no heater frame has arrived recently.
* **Flame / heat state:** reports whether the received state is `HEATING`; it
  is a protocol status, not an independent flame sensor.
* **Fault byte:** shows the fault byte from CAN ID `0x2C4`, data byte 3.
  `0x00` is no reported fault. Nonzero values are displayed for diagnosis;
  the firmware does not send heater controls or clear heater faults.
* **Last status:** displays the raw bytes of the most recently received
  `0x2C4` status frame. `--` means no such frame has been received yet.
* **CAN monitor:** records incoming frames from startup and displays the total
  count and newest 16 frames with timestamp, ID, DLC, and data.
* **Manual packet test:** with the OEM controller disconnected, click
  **Send next packet** or send `NEXT` over USB serial to attempt one standard
  CAN frame. The sequence follows the legacy startup order: heartbeat `0x60D`,
  OFF command `0x54`, configuration frames `0x55`–`0x57`, then four `0x65`
  status frames. After each attempt the next packet is blocked until the
  previous result is reviewed and **Allow next packet** is clicked or
  `CONTINUE` is sent over serial. `CONTINUE` only unlocks the following step;
  it does not transmit. Serial commands are uppercase and newline-terminated:
  `HELP`, `STATUS`, `READ`, `HEARTBEAT`, `FAN`, `FANOFF`, `NEXT`, `CONTINUE`,
  and `STOP`. `READ` prints the newest received CAN frames. `HEARTBEAT` sends
  only the allowlisted `0x60D` frame. `FAN` starts the separately guarded
  fan-only test, and `FANOFF` stops it; the web **Stop and return to
  listen-only** button and serial `STOP` also stop active transmissions.
  One-shot mode disables automatic retransmission; a send result is not proof
  of a CAN ACK or heater response. The fixed packet sequence itself contains
  no fan, heat, or fallback initialization packets.
* **Fan-only test:** send serial `FAN` only after `STATUS` reports
  `connected=true`, `idleReady=true`, IDLE state, and fault `0x00`. The test
  also checks for communication loss, unexpected heater states, faults, and
  cooldown while running. It sends only the allowlisted heartbeat, fan command
  group (`0x54`–`0x57`), and periodic `0x65` status frames. It stops after
  60 seconds, sends an OFF group for up to 2 seconds, then returns the MCP2515
  to listen-only. `FANOFF` or `STOP` starts that same bounded OFF phase
  immediately. A TX error triggers one final OFF attempt and listen-only
  cleanup; inspect the reported error rather than assuming the OFF was
  acknowledged. After returning to listen-only, reset the ESP32 before another
  test. No heat/start command or arbitrary CAN ID/payload is available.
* **Diagnostic / failure log:** use the link below the monitor to open the
  separate `/log` page. It shows a plain-text, copyable event log; use **Copy
  log** or select the text and copy it manually. **Refresh log** fetches the
  latest entries.

The log is kept in RAM and is cleared by reset or power loss. It retains the
newest 64 events; if it fills, it drops the oldest entries and marks the log as
truncated. Timestamps are seconds since boot, not wall-clock time. It does not
include Wi-Fi credentials. Captured raw CAN frames are kept separately in a
16-frame RAM buffer and are cleared when the ESP32 resets.

## Failure reporting and limitations

Open the Arduino Serial Monitor at **115200 baud** while testing. The firmware
reports:

* Invalid AP credentials or AP startup failure. These stop setup; correct
  `secrets.h` and restart.
* MCP2515 reset, bitrate configuration, or normal one-shot mode failures. The AP
  and page may still run, but the page reports `CAN unavailable`.
* Successful MCP2515 startup in normal one-shot mode. Incoming valid frames
  can be acknowledged; no data frames are sent automatically.
* Changed, nonzero MCP2515 CAN error flags, including receive overruns.
* Heater status changes and manual packet-test events. The monitor
  page keeps the newest 16 raw frames for inspection; the diagnostic log keeps
  the newest 64 events.
* Any `/api/control` heater-control request is rejected with HTTP 409. CAN
  transmission is limited to the fixed manual sequence and the guarded
  fan-test allowlist.

The browser shows `Connection lost` if it cannot fetch status. If AP startup
fails, the web log cannot be reached; use Serial Monitor for that failure.

## Test plan

The firmware boots in **normal one-shot mode** and sends no data frames until a
manual button press. The OEM controller must be disconnected for the packet
sequence. Each frame is attempted once, then the UI blocks the next frame until
the result is reviewed and explicitly allowed. The stop button returns the
MCP2515 to listen-only mode. The fixed sequence is limited to the legacy
startup heartbeat, OFF/configuration frames, and the first status burst;
heater-start commands and fallback initialization packets are excluded.
The separate serial `FAN` command is a guarded, 60-second fan-only test; it is
not part of that packet sequence and cannot request heat/start.
The ESP32 currently hosts its own Wi-Fi AP (`Espar-Heater`); it is not
configured to join a private Wi-Fi network. A read-only capture with the OEM
controller attached on 2026-12-14 confirmed receipt of `0x2C4` startup then
idle status frames with a zero fault byte. The capture also reported RX0
receive-buffer overflows, so the saved serial transcript may omit frames and
is not a complete lossless bus trace; see
[the capture report](./captures/read-only-can-oem-startup-2026-12-14-session-2.txt).
This historical capture is not a reason to run another listen-only test.
For any eventual heater operation, follow the heater manufacturer's safety
instructions, use safe outdoor exhaust routing and ventilation, remain in
attendance, and have an independent means of stopping/cutting heater power.

1. **Identify and inspect the hardware**
   * Confirm the board contains an MCP2515 controller, not only a TJA1050
     transceiver. Confirm its oscillator marking and whether the SPI signals
     are 3.3 V-compatible or 5 V.
   * Set `CAN_CRYSTAL` to the marked oscillator frequency. Confirm the
     configured GPIOs and module supply requirements.
   * With power off, wire SCK/MISO/MOSI/CS and common GND. Install the MISO
     divider and/or 3.3-to-5 V buffer only as appropriate for the verified
     logic levels. Check for shorts and incorrect power connections before
     powering the ESP32.
   * Verify that the heater, MCP2515 controller, and any analyzer/simulator
     are all configured for **500 kbit/s**. Check the bus wiring for the
     specific heater and preserve its required termination; do not add a
     duplicate terminator.
2. **Build and upload**
   * Install the Arduino library listed above, or build the
     `esp32_mcp2515` PlatformIO environment.
   * Set a unique AP SSID and WPA2 password in the existing `secrets.h`.
     Select the correct ESP32 board and upload.
   * Keep heater power off during firmware upload. Open Serial Monitor at
     115200 baud. Confirm `AP started`, the printed URL, and that the MCP2515
     reports normal one-shot mode at the expected bitrate and oscillator.
     No data frame should be sent at startup.
3. **Prepare the manual test**
   * Keep the OEM controller disconnected. Join a phone to the ESP32 AP and
     load the printed URL, or use the USB serial commands from the PC. The PC
     can remain on its internet-connected Wi-Fi while controlling the test
     through USB serial.
   * Confirm the page reports one-shot ACK mode, CAN ready, and the initial
     heartbeat as the next packet. The monitor captures incoming traffic from
     boot.
   * Power the heater only after firmware, AP, and CAN readiness are confirmed.
4. **Step through the fixed packet sequence**
   * Send `NEXT` once in Serial Monitor (115200 baud, newline line ending), or
     click **Send next packet** once. Inspect the serial output and web monitor
     for the TX attempt, incoming frames, status changes, and CAN error flags.
     An MCP2515 send result is not proof of a CAN ACK or heater response.
   * Evaluate the response before sending `CONTINUE` or clicking **Allow next
     packet**. This only unlocks the following step; it sends nothing. Then
     send `NEXT` or click **Send next packet** once. Repeat only when the
     observed result supports continuing. `STATUS` prints the current state;
     `STOP` returns the MCP2515 to listen-only mode.
   * The ordered frames are one heartbeat (`0x60D`), one OFF command
     (`0x54`), configuration A/B/C (`0x55`, `0x56`, `0x57`), and four
     manually spaced copies of the first `0x65` status-burst frame. The room
     word is taken from a valid received `0x2C4` frame, or defaults to
     `0xFFFE`.
   * If a send error, heater fault, unexpected state, or unexplained bus error
     occurs, do not allow the next step. Use **Stop and return to listen-only**
     and inspect the log and captured frames. The sequence has no automatic
     retries or progression.
5. **Run the fan-only test only when specifically intended**
   * Confirm safe exhaust ventilation, remain in attendance, and keep an
     independent way to cut heater power. Keep the OEM controller
     disconnected.
   * Send `STATUS`. If status traffic needs waking, send `HEARTBEAT` once,
     then wait for `connected=true`, `idleReady=true`, IDLE, and fault `0x00`.
     If those conditions are not met, do not send `FAN`.
   * Send `FAN` once. Watch `STATUS`, the CAN monitor, and error flags. Send
     `FANOFF` or `STOP` to end early; otherwise the test stops at 60 seconds.
     The controller sends OFF for up to 2 seconds and returns to listen-only.
     A missing status response, unexpected state, fault, or TX error also
     aborts the test. Do not interpret an MCP2515 send result as CAN ACK or
     proof that the heater acted on the command.
6. **Finish and preserve results**
   * Ensure the fan test is inactive and the MCP2515 is in listen-only mode.
   * Copy the diagnostic log and record the raw frame output before reset;
     the buffers are cleared on reboot. Record the module, oscillator,
     wiring/level-shifting, and observed TX/RX IDs and data.

## Arduino IDE

1. Install the **autowp-mcp2515** library (version 1.3.1) using Library Manager.
2. Open `EsparWebController.ino`.
3. If this is a fresh clone, copy `secrets.example.h` to `secrets.h`, then set
   your own AP name and WPA2 password in `secrets.h`. The real `secrets.h` is
   intentionally excluded from Git; never commit Wi-Fi credentials.
4. Select **ESP32C3 Dev Module** (or the closest ESP32-C3 board entry), enable
   **USB CDC On Boot**, and upload the sketch. For a PlatformIO build, USB CDC
   on boot is enabled by `platformio.ini`.
5. Open the Serial Monitor at **115200 baud** using the board's USB serial
   port, then press reset to see startup messages. The firmware waits up to
   three seconds for the monitor before continuing startup. Connect a phone or
   computer to the configured AP and browse to the address
   printed in the Serial Monitor (normally `http://192.168.4.1/`).
   Set the monitor line ending to **Newline** to send `HELP`, `STATUS`, `NEXT`,
   `CONTINUE`, or `STOP`. `NEXT` sends at most one packet and requires a
   separate `CONTINUE` before another packet can be attempted.

## PlatformIO

The `esp32_mcp2515` environment in `platformio.ini` declares the MCP2515 library
dependency. Build from this directory with `pio run`.

The firmware starts the MCP2515 in normal one-shot mode and only sends frames
when the fixed manual packet sequence is advanced through the web page.

## Sharing and syncing between computers

The private GitHub repository is
`https://github.com/joeinaustin/EsparWebController`. On each computer:
See [SETUP_ON_ANOTHER_PC.md](SETUP_ON_ANOTHER_PC.md) for step-by-step Windows
clone, local credentials, and VS Code instructions.

1. Install Git for Windows and sign in to the same GitHub account from VS Code
   (Accounts menu). Do not put a password or access token in the repository or
   remote URL.
2. In VS Code, run **Git: Clone** from the Command Palette, paste the repository
   URL, choose a local folder, then open the cloned project.
3. Copy `secrets.example.h` to `secrets.h` and set that computer's local AP
   credentials. `secrets.h` is ignored by Git and is not synchronized.

When switching computers, use this routine:

* **Before leaving a computer:** save your changes, stage and commit them in
  VS Code Source Control, then choose **Sync Changes** (or push). Confirm the
  push completes.
* **On the next computer, before editing:** choose **Sync Changes** or run
  `git pull --ff-only origin main`. Check that the pull succeeds before making
  changes.
* **Before switching back:** commit and push on the current computer, then pull
  on the other one before continuing.

Only edit the same checkout on one computer at a time. If a pull or sync reports
a conflict, do not force-push; resolve the conflict in VS Code or ask for help.
Commits that have not been pushed are local to that computer and are not backed
up to GitHub.
