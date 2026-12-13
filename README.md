# Espar Web Controller

This Arduino-ESP32 sketch hosts a heater control page on the ESP32's Wi-Fi
access point and communicates with the heater through an MCP2515 CAN module.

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

* **Controller:** starts at `Listening`, then normally shows `Waiting for
  heater`, `Waiting for stable IDLE`, and finally `Ready`. Other useful states
  include `CAN unavailable`, `Heater starting`, `Heater fault`, cooldown, and
  the 30-second fallback status.
* **Heater:** shows the decoded state (`UNKNOWN`, `STARTUP`, `IDLE`, `HEATING`,
  `FAN`, `STOPPING`, `FAULT`, or `COOLDOWN`), its hexadecimal state byte, and
  `offline` when no heater frame has arrived recently.
* **Flame / heat state:** reports whether the received state is `HEATING`; it
  is a protocol status, not an independent flame sensor.
* **Fault byte:** shows the fault byte from CAN ID `0x2C4`, data byte 3.
  `0x00` is no reported fault; nonzero values block FAN/HEAT. The firmware does
  not automatically clear heater faults or power-up locks.
* **Last status:** displays the raw bytes of the most recently received
  `0x2C4` status frame. `--` means no such frame has been received yet.
* **CAN TX errors:** counts transmit/queue errors. A nonzero count is a reason
  to inspect Serial output, module voltage/wiring, oscillator frequency, bus
  wiring, bitrate, and whether another CAN node is acknowledging frames.
* **Controls:** OFF is always available. FAN and HEAT unlock only after three
  consecutive valid IDLE frames and are disabled during startup, faults,
  cooldown, or lost communications. The setpoint range is 50–95 °F (default
  72 °F). A rejected control request displays its error beneath the buttons.
* **Diagnostic / failure log:** use the link below the controls to open the
  separate `/log` page. It shows a plain-text, copyable event log; use **Copy
  log** or select the text and copy it manually. **Refresh log** fetches the
  latest entries.

The log is kept in RAM and is cleared by reset or power loss. It retains the
newest 64 events; if it fills, it drops the oldest entries and marks the log as
truncated. Timestamps are seconds since boot, not wall-clock time. It does not
include Wi-Fi credentials.

## Failure reporting and limitations

Open the Arduino Serial Monitor at **115200 baud** while testing. The firmware
reports:

* Invalid AP credentials or AP startup failure. These stop setup; correct
  `secrets.h` and restart.
* MCP2515 reset, bitrate configuration, or normal-mode initialization
  failures. The AP and page may still run, but the page reports `CAN
  unavailable`; FAN/HEAT stay disabled.
* Successful MCP2515 startup, the startup probe, and the fallback
  initialization burst if no IDLE frame was seen within 30 seconds.
* Changed, nonzero MCP2515 CAN error flags (including receive overruns), and
  transmit failures. Transmit errors also increment the page's counter and
  update `lastCanTxError`; the web log records transmit failures at the same
  rate limit as Serial (at most one per second).
* Heater communication loss after more than 5 seconds without a recognized
  heater frame. The requested mode is set to OFF and the firmware reports that
  controls were disabled.
* Heater status changes, including decoded state, substate, fault byte and raw
  status bytes; the transition to controls-ready or back to locked; web control
  requests and rejections; and a current state snapshot each time the log page
  is fetched.

The browser shows `Connection lost` if it cannot fetch status and shows
`Could not reach the controller` if a button request fails. It keeps OFF
enabled in the page, but a disconnected browser cannot deliver that request.
The firmware does **not** automatically change the requested mode just because
the browser disconnects; use an independent way to stop/cut heater power.
The RAM log is not persistent and is not a full CAN frame trace: it records
recognized heater status changes and important controller events, not every
bus frame. If AP startup fails, the web log cannot be reached; use Serial
Monitor for that failure.

## Test plan

Use this checklist in order. The heater is a combustion appliance: test only
with the exhaust routed safely outdoors, adequate ventilation, correct fusing
and wiring, continuous attendance, and an independent means of stopping/cutting
heater power. Follow the heater manufacturer's safety instructions. Never use
an indoor or occupied-space setup for combustion testing. Do not induce a
heater fault or defeat a safety interlock as a test.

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
   * Open Serial Monitor at 115200 baud. Confirm `AP started` and the printed
     URL. Confirm the MCP2515 reports ready with the expected bitrate and
     oscillator. If credentials are invalid or the AP fails, expect a clear
     Serial error and correct the cause before continuing.
3. **Check the AP and page without operating the heater**
   * Join the ESP32 AP and load the printed URL. Confirm the page loads and
     refreshes; the phase and values should update about once per second.
   * Open **View diagnostic / failure log**. Confirm it shows the boot
     configuration, startup events and a current-state snapshot. Test
     **Refresh log**, then **Copy log** and paste into a plain-text field to
     verify that the contents are readable and complete.
   * With CAN unavailable or no heater attached, expect `CAN unavailable` or
     `Waiting for heater`, state `UNKNOWN`, raw status `--`, and FAN/HEAT
     disabled. OFF should remain enabled. This checks the UI and does not
     establish that the CAN bus or heater works.
   * Try an invalid route or malformed control request only if desired; the
     API should return a JSON error. A rejected request must not be mistaken
     for a successful heater command.
4. **Verify CAN reception and startup on a safe, compatible bench setup**
   * Before connecting to a heater, verify wiring, grounds, bus voltage, and
     bitrate. A CAN analyzer or suitable simulator can help distinguish
     receive wiring problems from heater/controller problems.
   * Be aware that the sketch listens for about 2 seconds after MCP2515
     startup, then automatically begins sending controller traffic. If no
     IDLE status has been seen by 30 seconds after power-up, it sends one
     fallback initialization burst. Connecting CAN is therefore not a
     receive-only test.
   * On a responding heater, expect status frames (CAN ID `0x2C4`) to populate
     the state, fault byte, and raw status. FAN/HEAT should remain disabled
     until three consecutive IDLE frames arrive, then the controller should
     show `Ready`.
   * If no IDLE is seen, expect the fallback message in Serial at about
     30 seconds and the page to remain unready. Do not use the fallback as a
     way to experiment on an unverified heater or live vehicle bus.
5. **Exercise controls only after readiness**
   * Keep the heater supervised and its exhaust safely routed. Select FAN,
     verify the accepted mode and corresponding heater response, then select
     OFF and verify shutdown/cooldown behavior.
   * Select HEAT at a conservative, supported setpoint, verify the displayed
     setpoint and heater response, then select OFF and confirm the heater
     follows its normal shutdown/cooldown procedure. Do not interrupt heater
     power during its normal cooldown unless an emergency requires it.
   * Confirm the slider accepts 50–95 °F. If testing API validation, an
     out-of-range or non-integer setpoint should return HTTP 400; FAN/HEAT
     requested before readiness or during a fault/cooldown should be rejected
     with HTTP 409. Do not deliberately create a heater fault.
6. **Check fault and communication-loss handling safely**
   * On a simulator or isolated bench setup, verify that a reported nonzero
     fault byte or cooldown keeps FAN/HEAT disabled and that a rejected
     request explains why. Do not create real faults to perform this check.
   * In a safe simulator setup, stop heater status traffic and verify that
     after more than 5 seconds Serial reports communication loss and the
     requested mode changes to OFF. Do not disconnect CAN from a running
     heater as a substitute for this test: the OFF command cannot reach it
     once the bus is disconnected.
   * Disconnect only the browser from the AP to confirm it displays
     `Connection lost`; reconnect and verify status refresh resumes. A browser
     disconnect alone does not stop the firmware's current requested mode.
7. **Final acceptance**
   * Confirm stable AP access, no unexpected resets, correct decoded heater
     states, `0x00` fault byte when the heater reports no fault, zero or
     understood CAN TX errors, and repeatable OFF behavior.
   * If anything is unexpected, copy the diagnostic log before resetting or
     powering down; the log is cleared on reboot.
   * Record the module type, oscillator setting, wiring/level-shifting used,
     Serial errors, and observed page states. Do not leave the heater
     unattended after testing.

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

## PlatformIO

The `esp32_mcp2515` environment in `platformio.ini` declares the MCP2515 library
dependency. Build from this directory with `pio run`.

The firmware waits two seconds before sending controller traffic. FAN and HEAT
remain disabled until three stable heater IDLE status frames arrive. If no IDLE
state is seen within 30 seconds, it sends one fallback initialization burst.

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

121126 246p test github change to this file 
