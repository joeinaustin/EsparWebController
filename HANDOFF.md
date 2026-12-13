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
- After the AHCT125 was installed, the serial capture showed repeated
  `CAN transmit failed: tx_queue_full` messages. A fresh boot banner was not
  captured, so verify startup from the web page or by opening the serial
  monitor and resetting the ESP32-C3.
- CANH/CANL were disconnected during that serial capture. With no CAN node to
  acknowledge transmissions, transmit buffers can remain busy and the
  software queue can fill. This message by itself does not indicate an SPI
  failure.
- The web page has not yet been checked after installing the AHCT125. This is
  the next recommended test.

## Next test

1. Connect the phone or computer to the ESP32-C3 access point and open
   `http://192.168.4.1/`.
2. The **Controller** row may briefly say `Listening`. `Waiting for heater`
   means MCP2515 initialization succeeded, but no heater status has arrived.
   `CAN unavailable` means MCP2515 initialization failed; open the diagnostic
   log and look for reset, bitrate, or normal-mode errors.
3. If CANH/CANL remain disconnected, the heater may show offline, the last
   status may remain `--`, and CAN TX errors may increase. That is expected
   when no CAN node can acknowledge frames.
4. With the heater CAN bus connected and communicating, the offline label
   should disappear and the last-status bytes should appear. `Ready` means the
   controller received three consecutive valid IDLE status frames. Check the
   fault byte before attempting heater controls.

The Wi-Fi access-point settings are local in `secrets.h`. On a new computer,
copy `secrets.example.h` to `secrets.h` and configure a unique SSID and WPA2
password. `secrets.h` is intentionally excluded from Git; never commit or
paste credentials into this file.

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
initialization should print a message similar to:

```text
MCP2515 ready at 500 kbps with 8 MHz oscillator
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

- **2026-12-13:** Added this ongoing handoff. ESP32-C3 firmware built and
  uploaded after the SN74AHCT125N was wired. Serial showed repeated
  `tx_queue_full` while CANH/CANL were disconnected; web-page confirmation is
  still pending.
- **2026-12-13:** Added the shared "update from GitHub" Copilot workflow and a
  safe updater script for clean, fast-forward-only computer handoffs.
