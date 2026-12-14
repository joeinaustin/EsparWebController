# Ongoing project handoff

**Purpose:** Keep this as the shared, current handoff for moving work between
computers. Read it before starting, update it before switching computers, and
push the update to `main`.

- Last updated: 2026-12-13
- Repository: `joeinaustin/EsparWebController`
- Branch: `main`

## Current status

- The ESP32-C3 SuperMini is wired to the 5 V MCP2515/TJA1050 module through an
  SN74AHCT125N. See [SN74AHCT125_Wiring.txt](./SN74AHCT125_Wiring.txt) for
  the complete pinout and connections.
- Firmware configuration: MCP2515 SCK GPIO4, MISO GPIO5, MOSI GPIO6, CS GPIO10,
  INT GPIO1, and an 8 MHz MCP2515 crystal.
- The standalone ATtiny88 test previously showed its SPI-OK LED pattern when
  connected to the MCP2515. Its sketch was created outside this repository.
- The ESP32-C3 firmware built and uploaded successfully on the original
  computer. Its serial port there was COM10; port numbers vary between
  computers.
- Earlier serial output on COM17 reported MCP2515 initialization at 500 kbit/s
  with an 8 MHz oscillator. Later, the web log reported
  `MCP2515 reset failed: ERROR_FAIL`, so the observations conflicted.
- On 2026-12-13, the standalone SPI test was uploaded to COM17 and repeatedly
  passed at both 1 MHz and 10 MHz. It reported CANSTAT `0x80`, CANCTRL `0x87`,
  and successful CNF1 register write/read patterns. This confirms SPI reset
  and register access at the production firmware's 10 MHz SPI clock.
- The production firmware was then uploaded to COM17 and reset with CANH/CANL
  disconnected. Serial confirmed `MCP2515 ready at 500 kbps with 8 MHz
  oscillator` and `Web server ready; startup complete`.
- The reset capture also showed `ERROR_FAILTX`, CAN error flags `0x0B`, and
  `tx_queue_full`. With CANH/CANL disconnected, no CAN node can acknowledge
  transmissions; these errors do not indicate an SPI failure.
- The production firmware has now been replaced with a read-only monitor.
  Serial on COM17 confirmed MCP2515 listen-only mode at 500 kbit/s / 8 MHz
  and `Web server ready; startup complete`. It explicitly reports that no
  CAN frames will be transmitted or acknowledged.
- The read-only monitor UI captures the newest 16 raw frames and logs received
  frames to USB Serial only while capture is active. The ESP32 CANH/CANL were
  disconnected during flashing; the OEM controller may remain attached when
  the ESP is connected for listen-only capture.
- On 2026-12-14, the user connected the ESP32 CANH/CANL to the existing bus
  with the OEM controller attached and started the web capture from a phone.
  The phone reached the `Espar-Heater` AP at `http://192.168.4.1/`; this PC
  stayed on Wi-Fi `private` so it retained internet access and read COM17 at
  115200 baud.
- The second saved serial session contains 1,796 CAN RX lines spanning ESP32
  millis +496307 to +543260 and 28 standard CAN IDs. ID `0x2C4` showed state
  `0x02` (STARTUP) eight times, then `0x03` (IDLE) 103 times; the decoded
  fault byte was `0x00`. No `0x09` (HEATING) state was observed.
- Nine `MCP2515 CAN error flags: 0x40` reports occurred. This is RX0 receive
  buffer overflow, so some frames may have been lost. The second serial
  listener ran from the web capture start message through its stop message;
  this is the complete available serial transcript, not a guaranteed
  lossless bus trace. See
  `captures/read-only-can-oem-startup-2026-12-14-session-2.txt`. The first,
  shorter attempt is preserved separately as `session-1-partial`.
- The ESP32 hosts its own `Espar-Heater` AP and is not configured to join the
  private Wi-Fi network. The PC can remain on its private Wi-Fi if a phone or
  second device connects to the ESP32 AP and starts capture.
- The web page and diagnostic log were reached after installing the AHCT125;
  the log reported the MCP2515 reset failure above.
- The dual-CAN bridge is a future, separate project. Until then, keep testing
  the existing single-MCP2515 hardware and firmware. A TXS0108E breakout is
  planned for the future bridge; it has not been purchased or tested.

## Next test

The read-only OEM-attached test confirmed that the ESP32 receives and decodes
heater status traffic, but the RX0 overflow flags mean the saved trace may be
incomplete. Review or address receive-buffer overrun before treating this as a
complete expected-traffic baseline.

No transmit tests are implemented in the current firmware. Before any future
transmit series, define and approve each manual step separately, disconnect
the OEM controller before enabling transmission, and stop after each step to
inspect the response. Do not infer transmit readiness from this read-only test.

No transmit stages or heater controls are enabled in this firmware. The ESP32
currently hosts its own AP; joining the user's private Wi-Fi network is not
implemented.

The Wi-Fi access-point settings are local in `secrets.h`. On a new computer,
copy `secrets.example.h` to `secrets.h` and configure a unique SSID and WPA2
password. `secrets.h` is intentionally excluded from Git; never commit or
paste credentials into this file.

## Git commit identity

Use **Joe <0415joeinaustin@austinlakes.com>** as the author identity for commits
in this repository. This is commit attribution only; authenticate GitHub pushes
through VS Code or the configured Git credential manager. Never store passwords
or access tokens in the repository.

## Future CAN bridge

This is a design note for a separate future project, not a change to the
current heater controller. The intended bridge uses one ESP32-C3 and two
MCP2515/TJA1050 modules, one attached to a 500 kbit/s CAN bus and the other to
a 250 kbit/s CAN bus. The two CANH/CANL pairs must remain separate; this is a
software store-and-forward gateway, not an electrical connection between the
buses.

### Proposed level shifting

The planned breakout appears to use a **TXS0108E**. Its printed ranges support
VA/VCCA at 3.3 V and VB/VCCB at 5 V. Confirm the actual chip marking when it
arrives; do not substitute a TXB0108 without reevaluating the design. The
TXS0108E's automatic direction sensing means no MISO or INT resistor dividers
are planned.

With one shared SPI bus, use seven of the eight TXS channels:

| TXS channel | ESP32 / A side (3.3 V) | MCP2515 / B side (5 V) |
| --- | --- | --- |
| 1 | SCK | Both MCP SCK pins |
| 2 | MOSI | Both MCP SI pins |
| 3 | CS1 | MCP1 CS |
| 4 | CS2 | MCP2 CS |
| 5 | MISO | Both MCP SO pins, if the unselected SO is high-impedance |
| 6 | INT1 | MCP1 INT |
| 7 | INT2 | MCP2 INT |
| 8 | Unused | Unused |

Use the breakout's VA pin for 3.3 V, VB for 5 V, and common GND. Keep both CS
signals and both INT signals separate. The MCP modules' SO pins may share MISO
only when their separate CS signals ensure only one SO output is active at a
time.

The breakout exposes OE and no OE bias resistor is apparent in the available
photos. Plan a 10 kOhm OE-to-GND pull-down and an ESP32 GPIO connection: hold
OE low during startup, then enable it after both supplies are stable. OE is
referenced to VCCA; never drive it with 5 V. The photos show small capacitors,
but their values and rail connections are unknown. Verify there is local
0.1 uF decoupling from VA to GND and VB to GND; add it if missing. The TXS
datasheet recommends short traces and careful attention to capacitive loading.
Keep signal wiring short, begin SPI bring-up at a lower clock, and validate
reliability before using the current 10 MHz SPI setting.

The MCP module schematic shows a 10 kOhm CS pull-up to 5 V (R4); do not add
more signal pull-ups initially. Check CS operation with the TXS board and
review/remove R4 only if testing shows a problem. The same module schematic
shows a 120 Ohm CANH-to-CANL terminator (R5). Each bus must have termination
only at its two physical ends; keep a module's R5 only when that module is at
an end that requires termination. The two modules are not galvanically
isolated by the TXS level shifter.

### Firmware work still required

- Current firmware is single-controller, configures only 500 kbit/s, and
  polls one MCP2515. The configured INT pin is not currently serviced by an
  interrupt handler. No TXS-specific direction-control code is needed.
- Add one controller instance and CS pin per MCP2515. Configure each bitrate
  and oscillator independently; the 500/250 kbit/s CAN rates do not require
  separate SPI buses.
- Add separate INT GPIOs. Interrupt handlers should only set pending flags;
  perform SPI reads and forwarding in the main loop. Drain both controllers
  fairly and track receive overruns independently.
- Current software checks selected CAN IDs after reading frames; no MCP2515
  hardware acceptance filters are configured. Define the bridge's allowed
  traffic first, then configure filters so irrelevant frames do not consume
  receive buffers.
- Implement bounded forwarding queues and an explicit allowlist, priority,
  and overflow/drop policy. The 500 kbit/s side can produce traffic faster
  than the 250 kbit/s side can transmit; interrupts and filters cannot remove
  that throughput limit.
- Test each MCP and bitrate separately on a safe bench setup, then test both
  together under expected peak traffic. Record per-bus receive overruns,
  transmit errors, queue drops, and CAN error flags.

## Build, upload, and serial

Install PlatformIO Core or the PlatformIO VS Code extension on each computer.
From the repository root:

```powershell
python -m platformio run
python -m platformio run -t upload --upload-port COMx
python -m platformio device monitor -p COMx -b 115200
```

Replace `COMx` with the port shown by that computer's Device Manager. Open the
serial monitor before pressing Reset to capture startup. Successful MCP2515
initialization in the current read-only firmware should print:

```text
MCP2515 ready in listen-only mode at 500 kbps with 8 MHz oscillator; no frames will be transmitted or acknowledged
Web server ready; startup complete
```

## Computer-to-computer workflow

### Before starting on a computer

1. Finish or safely pause work on the previous computer.
2. If this computer has never had the repository, clone it once:

   ```powershell
   git clone https://github.com/joeinaustin/EsparWebController.git
   ```

   Open the cloned folder in VS Code.
3. For each update, say **"update from GitHub"** to Copilot or run this from
   the repository:

   ```powershell
   powershell -NoProfile -ExecutionPolicy Bypass -File .\scripts\update-from-github.ps1
   ```

   The updater checks that this is the correct repository and that there are
   no uncommitted changes, fetches from `origin`, switches to `main`, and
   fast-forwards it. If it refuses, resolve the reported local-work issue
   without discarding changes.
4. Read this `HANDOFF.md` and the relevant project notes before changing
   hardware or code.
5. Recreate local `secrets.h` if needed. Do not copy it into Git.
6. Check the actual USB serial port; do not assume it is COM10.

   Manual equivalent if the updater script is unavailable:

   ```powershell
   git status --short --branch
   # Continue only if the working tree is clean.
   git fetch origin
   git switch main
   git pull --ff-only origin main
   ```

### Before switching away

1. Record the latest hardware configuration, test actions, observed output,
   unresolved problems, and the next concrete step in **Current status** or
   **Next test** above.
2. Add a short dated entry to **Update history** below. Keep the current-status
   sections concise rather than copying the whole conversation.
3. Build and test as appropriate. Record any test that could not be completed.
4. Review `git status` and ensure secrets and generated build files are not
   staged.
5. Commit and push all intended project changes:

   ```powershell
   git add HANDOFF.md
   git add README.md controller.cpp platformio.ini SN74AHCT125_Wiring.txt can-heater-test.txt
   git commit -m "Describe the completed work"
   git push origin main
   ```

   Add any other intended changed file paths to the `git add` commands.
6. On the next computer, pull `main` before continuing. Avoid making
   uncommitted changes on two computers at the same time.

## Project references

- [CAN heater test notes](./can-heater-test.txt)
- [SN74AHCT125N wiring guide](./SN74AHCT125_Wiring.txt)
- [README setup and safety guidance](./README.md)
- [Copilot repository instructions](./.github/copilot-instructions.md)
- [Safe GitHub updater](./scripts/update-from-github.ps1)

## Update history

- **2026-12-13:** Recorded Joe's preferred Git commit email in this handoff
  and configured it locally for this checkout.
- **2026-12-13:** Recorded the future two-MCP 500/250 kbit/s CAN bridge plan,
  TXS0108E breakout wiring and caveats, termination requirements, and firmware
  work. The immediate task remains testing the existing single-MCP design.
- **2026-12-13:** Added this ongoing handoff. ESP32-C3 firmware built and
  uploaded after the SN74AHCT125N was wired. Serial showed repeated
  `tx_queue_full` while CANH/CANL were disconnected; web-page confirmation is
  still pending.
- **2026-12-13:** Added the shared "update from GitHub" Copilot workflow and a
  safe updater script for clean, fast-forward-only computer handoffs.
