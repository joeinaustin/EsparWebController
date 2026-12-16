# RV-C receive-only monitor

This separate ESP32-C3 sketch captures raw 250 kbit/s CAN traffic from one
MCP2515. It does not control the heater, bridge buses, transmit frames, or
acknowledge CAN traffic. Listen-only mode requires other active bus devices
to acknowledge each other's messages. No hardware testing has been performed.

Use the existing ESP32-to-MCP2515 wiring and check the module oscillator:
`CAN_CRYSTAL` in `RVC250Kfireflytest.ino` must match the module's 8 or 16 MHz
crystal; the pin assignments are also in that sketch. Use the correct
3.3 V/5 V level shifting described in the existing heater project's
[hardware instructions](../README.md#hardware).
Connect the CAN transceiver to the **250 kbit/s RV-C bus only**;
do not connect it to the heater's 500 kbit/s bus or join the buses. Verify
the bus reference/ground and isolation requirements before connecting.
Do not add a terminator to an already-terminated bus. A typical MCP2515
module is not isolated; wiring, termination, or transceiver faults can still
disturb a bus even though the controller is in listen-only mode.

Open `RVC250Kfireflytest.ino` in Arduino IDE, select the ESP32-C3 board, enable
USB CDC on boot, and use the installed autowp MCP2515 library. Uploading
replaces the firmware currently on the ESP32; it does not change the other
sketches. Open Serial Monitor at 115200 baud. If the startup text was missed,
send `?` for the commands.

## Capture procedure

1. Send `s` to start. Record a short baseline with no changes, then send `x`
   to stop. If it fills first, capture stops automatically.
2. Send `p` to show candidate thermostat, furnace, and heat-pump messages.
   Wait for `END CANDIDATES` and save the complete output to a text file.
   This is a quick view only: it does not include manufacturer-specific or
   other messages that may also be relevant.
3. Send `d`; wait for `END CAPTURE`, then copy **everything** from
   `BEGIN CAPTURE` through `END CAPTURE` into a text file. Save it as
   `baseline.txt`. Serial output is generated after capture, not during it.
   The ESP32 does not save these files; copy them on the computer before
   clearing or resetting it.
4. Send `c` to clear. Repeat, beginning each capture shortly before a single
   Firefly action: heat on, change the set temperature from 68 to 72 F, change
   it back to 68 F, and heat off. Save each full dump separately and note the
   exact action and temperatures. Repeat each action if possible. Avoid
   making unrelated changes during capture.
5. Look for the Firefly room-temperature sensor and record the displayed room
   temperature alongside an independent thermometer. Capture as room
   temperature changes while keeping the mode and setpoint constant. Save
   each full dump and its corresponding readings. Check the raw traffic for a
   sensor value; whether Firefly broadcasts it and how it is encoded are not
   yet known. If identified and reliable, the future bridge should use this
   reading for the heater's room-temperature value, with validation and
   stale/missing-reading handling.
6. Provide the saved full dumps for comparison. These may contain unrelated RV
   bus traffic; review before sharing. A changed frame is a candidate, not
   proof of a heater command or its meaning.

The candidate names come from the
[RV-C DGN table](https://www.rvia.org/rv-c/rv-c-dgn-table). They identify
message types, not the sender or a confirmed request to the heater. A
thermostat status may describe selected settings without indicating an active
heat demand. Zero candidates does not prove that no usable control message
was sent: the buffer may fill, frames may be lost, or Firefly may use other
message types. Compare the complete raw captures as well.

The RAM buffer holds 4,096 frames, so busy buses may fill it within seconds.
The dump includes standard and extended IDs, frame type, DLC, and data. Times
are approximate milliseconds since capture start, recorded on receipt by the
ESP32, not exact bus timestamps. `buffer_full=1` means capture ended early;
`overflow_events` counts observed MCP2515 overflow indications, not the
number of frames lost. `read_failed=1` indicates a CAN read failure.
Losses can occur without an overflow indication; no capture is guaranteed
complete. Zero frames can mean an idle bus, wiring/oscillator/bitrate
problems, or a disconnected bus; it does not prove Firefly sends no commands.
The buffer is erased by reset or power loss.
