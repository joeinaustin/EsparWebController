# Firefly heater bridge

This is a separate Arduino project for an eventual software gateway between
Firefly's 250 kbit/s RV-C bus and the heater's 500 kbit/s CAN bus. It uses
one ESP32-C3 and two MCP2515 CAN controllers/transceivers on separate buses.
The CANH/CANL pairs must never be connected together.

## Current state

This project uses the same
[heater-control core](../heater_control_core.h) as the web
controller, but has no web server or Wi-Fi interface. By default, both
MCP2515s are listen-only and the sketch displays separate received-frame and
overflow-event counts. It does not transmit, ACK, forward, control the heater,
or save raw traces in this configuration. Counters do not prove complete
reception. The shared core is in the parent repository; keep it with this
project when building the sketch.
Before any hardware initialization, the sketch requires the second chip-select
pin, level-shifter OE pin, and second module's oscillator frequency to be
explicitly configured. Its default configuration leaves CAN inactive.
`ENABLE_HEATER_CONTROL` and `FIREFLY_MAPPING_VERIFIED` are also false. Do not
enable control until the Firefly decoder, command freshness and loss handling,
room sensor, and complete heater behavior have been verified.

The future decoder can call:

- `updateFireflyRoomTemperature(celsius_tenths)` with a verified room value
  from -20.0 to 60.0 C. Values expire after 15 seconds; missing, invalid or
  stale room data prevents heat or attempts OFF. No heater-intake substitute
  or UDS temperature polling is used by this project.
- `requestFireflyHeat(setpoint_fahrenheit, limit_minutes)` and
  `requestFireflyFan(setpoint_fahrenheit, limit_minutes)`. Setpoints are
  45-99 F; the time limit is zero for no limit or a multiple of 10 minutes.
- `requestFireflyOff()` for an explicit OFF and `fireflyInputLost()` when
  verified Firefly control input becomes stale or unavailable. The decoder
  must establish and enforce the appropriate input timeout from evidence.

Check each `RequestResult`: an accepted request is not proof of delivery or
heater response. Setpoints in this bridge are held in RAM only; reboot does
not start heating. No incoming Firefly frame currently calls these functions.

The existing [Firefly capture project](../RVC250Kfireflytest/README.md)
records raw traffic for discovering commands; it has not yet been tested on
the Firefly bus. Its complete dumps are needed to identify and validate heat
on/off, setpoint, and Firefly room-temperature messages. A selected thermostat
mode alone does not necessarily mean an active heat request. Do not invent
command mappings or assume a temperature sensor is broadcast.

## Hardware and bring-up

- The existing heater interface uses SCK GPIO 4, MISO GPIO 5, MOSI GPIO 6,
  CS GPIO 10, and an 8 MHz MCP2515 crystal. Confirm the actual wiring and
  oscillator before use.
- Add a second MCP2515/transceiver with its own CS; it shares SPI SCK, MOSI,
  and MISO only if each unselected module releases MISO. Select its crystal
  frequency independently. Confirm safe, unused ESP32-C3 pins, including boot
  strapping and USB considerations, before changing the sketch defaults.
- The prior plan uses a TXS0108E level shifter with a separate OE GPIO and
  10 kOhm OE-to-ground pull-down. Verify the actual devices, voltage levels,
  supplies, common reference and decoupling before wiring. Do not assume a
  TXS/TXB part or a 5 V MCP2515 module is directly safe for 3.3 V GPIO.
  Leave OE disabled until both power rails are stable. The sketch cannot
  detect rail stability. Validate shared MISO, OE, and signal integrity;
  the initial SPI clock is 1 MHz.
- Check isolation and each bus's existing termination independently. These
  modules are not necessarily galvanically isolated. Listen-only mode avoids
  intentional CAN transmission and ACK, but bad wiring or a faulty transceiver
  can still disturb a live bus.
- Do not operate the OEM and custom heater controllers simultaneously.
  Before any later active heater test, use safe exhaust ventilation and an
  independent emergency stop. The existing web controller's external room
  sensor requirement and unresolved OEM differences remain separate issues.

The previous dual-CAN hardware plan and remaining design questions are in
[the heater project's handoff](../HANDOFF.md#future-can-bridge).
First test each interface separately on a safe bench, then together. The
current polling diagnostic is not a lossless capture or proof that the final
gateway can handle peak bus traffic.

For compilation, open `fireflybridge.ino` in Arduino IDE, select the ESP32-C3
board and enable USB CDC on boot. The sketch uses the autowp MCP2515 library.
Uploading it replaces the firmware on that ESP32; it does not modify the other
projects. It has not been uploaded or tested on hardware.

## Future implementation

Identify Firefly demand, setpoint, and a reliable room temperature from
captures; define explicit allowed messages and freshness/failure handling;
then implement and simulate the decoder that calls the functions above. The
shared core includes OFF-before-changed-setpoint ordering, transmit aborts,
and timing; heater-side behavior is not yet hardware-validated or proven
OEM-equivalent. Do not forward arbitrary traffic between buses or use the
heater's yellow wire.

Run the host-side mocked integration tests with
`.\tests\run-sim.ps1 -Compiler <path-to-g++.exe>`. These tests do not emulate
electrical CAN behavior or replace a hardware test.
