# Espar Web Controller

This Arduino-ESP32 sketch hosts a read-only heater CAN monitor on the ESP32's
Wi-Fi access point. The current firmware keeps the MCP2515 in listen-only mode
and does not transmit or acknowledge CAN frames.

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

* **Controller:** shows whether MCP2515 setup failed or the interface is
  listening. `Read-only capture` means the frame capture is active; starting
  or stopping capture never changes the MCP2515 listen-only mode.
* **Heater:** shows the decoded state (`UNKNOWN`, `STARTUP`, `IDLE`, `HEATING`,
  `FAN`, `STOPPING`, `FAULT`, or `COOLDOWN`), its hexadecimal state byte, and
  `offline` when no heater frame has arrived recently.
* **Flame / heat state:** reports whether the received state is `HEATING`; it
  is a protocol status, not an independent flame sensor.
* **Fault byte:** shows the fault byte from CAN ID `0x2C4`, data byte 3.
  `0x00` is no reported fault. Nonzero values are displayed for diagnosis;
  this read-only firmware does not send controls or clear heater faults.
* **Last status:** displays the raw bytes of the most recently received
  `0x2C4` status frame. `--` means no such frame has been received yet.
* **Read-only CAN monitor:** click **Start / clear read-only capture** to
  record incoming frames. It shows the cumulative frame count and newest 16
  frames with timestamp, ID, DLC, and data. **Stop capture** stops recording;
  the MCP2515 remains in listen-only mode. The OEM controller may remain
  attached during this read-only test.
* **Transmit testing:** not enabled in the current firmware. There are no
  heater-control buttons or automatic startup/fallback messages.
* **Diagnostic / failure log:** use the link below the monitor to open the
  separate `/log` page. It shows a plain-text, copyable event log; use **Copy
  log** or select the text and copy it manually. **Refresh log** fetches the
  latest entries.

The log is kept in RAM and is cleared by reset or power loss. It retains the
newest 64 events; if it fills, it drops the oldest entries and marks the log as
truncated. Timestamps are seconds since boot, not wall-clock time. It does not
include Wi-Fi credentials. Captured raw CAN frames are kept separately in a
16-frame RAM buffer and are cleared when capture restarts or the ESP32 resets.

## Failure reporting and limitations

Open the Arduino Serial Monitor at **115200 baud** while testing. The firmware
reports:

* Invalid AP credentials or AP startup failure. These stop setup; correct
  `secrets.h` and restart.
* MCP2515 reset, bitrate configuration, or listen-only mode failures. The AP
  and page may still run, but the page reports `CAN unavailable`.
* Successful MCP2515 startup in listen-only mode. No CAN frames are
  transmitted or acknowledged by the ESP32.
* Changed, nonzero MCP2515 CAN error flags, including receive overruns.
* Heater status changes and read-only capture start/stop events. The monitor
  page keeps the newest 16 raw frames for inspection; the diagnostic log keeps
  the newest 64 events.
* Any legacy `/api/control` request is rejected with HTTP 409 because
  transmission is disabled.

The browser shows `Connection lost` if it cannot fetch status. If AP startup
fails, the web log cannot be reached; use Serial Monitor for that failure.

## Test plan

This firmware is a **read-only CAN monitor**. It does not send heater commands
or acknowledge frames. During this read-only test, the OEM controller may stay
connected. Any later transmit test must be separately implemented and manually
authorized; disconnect the OEM controller before enabling ESP32 transmission.
The ESP32 currently hosts its own Wi-Fi AP (`Espar-Heater`); it is not
configured to join a private Wi-Fi network. A read-only capture with the OEM
controller attached on 2026-12-14 confirmed receipt of `0x2C4` startup then
idle status frames with a zero fault byte. The capture also reported RX0
receive-buffer overflows, so the saved serial transcript may omit frames and
is not a complete lossless bus trace; see
[the capture report](./captures/read-only-can-oem-startup-2026-12-14-session-2.txt).
Review the overrun before treating this as a complete traffic baseline or
proceeding to any future transmit test.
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
   * Open Serial Monitor at 115200 baud. Confirm `AP started` and the printed
     URL. Confirm the MCP2515 reports ready in listen-only mode at the
     expected bitrate and oscillator. If credentials are invalid or AP/CAN
     initialization fails, use the Serial error to correct the cause.
3. **Run the read-only capture**
   * Do not change wiring, switch the PC's Wi-Fi, or start capture until the
     user confirms the CANH/CANL connection and says the setup is ready.
   * After that confirmation, join the PC to the ESP32 AP and load the printed
     URL. The user can enter the local AP password if Windows prompts. This
     temporarily disconnects the PC from its current Wi-Fi network; check the
     signal and page connectivity before proceeding.
   * Confirm the page loads and refreshes; the status should update about once
     per second.
   * Confirm the page says listen-only and that transmit controls are absent.
     The OEM controller may remain connected.
   * Click **Start / clear read-only capture**. Watch the cumulative frame
     count and latest raw frames (ID, DLC, bytes, timestamp). Click **Stop
     capture** to stop recording; the MCP2515 remains in listen-only mode.
   * Open **View diagnostic / failure log**. Confirm it shows the boot
     configuration and read-only mode. Test **Refresh log**, then **Copy log**.
   * If a frame arrives, `0x2C4` populates the decoded heater state and fault
     byte. The raw monitor also shows all other received standard, extended,
     and remote frames. `--` and an empty frame list mean no frame was captured
     during the session, not that transmission works.
4. **Interpret the capture**
   * If no frames arrive, check CANH/CANL polarity, common ground, module
     power, bitrate, oscillator setting, and bus termination. The ESP32's
     listen-only mode does not acknowledge frames; other active CAN nodes
     must be present for normal bus traffic.
   * Do not use the monitor to operate the heater. Fan, heat, startup-probe,
     periodic control, and fallback-init transmissions are not present in
     this firmware. A staged transmit workflow is not enabled yet.
5. **Final acceptance**
   * Confirm stable AP access, MCP2515 listen-only startup, captured frames
     when bus traffic is present, and no unexpected resets.
   * If anything is unexpected, copy the diagnostic log and raw frames before
     resetting or powering down. Both buffers are cleared on reboot; starting
     a new capture clears its frame buffer.
   * Record the module type, oscillator setting, wiring/level-shifting used,
     Serial errors, and observed frame IDs/data.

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

The firmware starts the MCP2515 in listen-only mode and never sends or
acknowledges CAN frames. The web page's read-only capture can be started and
stopped manually. Staged transmit testing is not currently enabled.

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
