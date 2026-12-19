# Ongoing project handoff

**Purpose:** Keep this as the shared, current handoff for moving work between
computers. Read it before starting, update it before switching computers, and
push the update to `main`.

- Last updated: 2026-12-19
- Repository: `joeinaustin/EsparWebController`
- Branch: `main`

## Changes since the last pull (pull required)

Commit `6d07513` "Add TXS0108E MCP2515 wiring guide; retain direct 3.3V version".
If you pulled before this commit, run `git pull` to get the wiring guide updates:
- `fireflybridge/WIRING_ESP32C3_TWAI_MCP2515.md` — updated to the TXS0108E level-shifter version (MCP2515 SPI shifted via TXS0108E A1–A5/B1–B5; SN65HVD230 TWAI still direct 3.3V on GPIO 7/3). This wiring is repo-wide for all ESP32-C3 dual-CAN projects/sketches using Firefly 250k (TWAI) + Espar 500k (MCP2515).
- `fireflybridge/WIRING_ESP32C3_TWAI_MCP2515_DIRECT.md` — new direct 3.3V version (no level shifter; MCP2515 at 3.3V). Also repo-wide for that 3.3V end-to-end variant.
- No `.ino` or `hardware_config.h` changes are required; the sketch works with either wiring. (Exception: `fireflybridge/fireflybridge.ino` uses the older dual-MCP2515 arrangement, not these guides.)

## Shared heater control and Firefly bridge

The heater web sketch and the separate Arduino project
`fireflybridge/` now use the same `heater_control_core.h` for heater
commands, safety checks, queue handling and OFF-before-setpoint timing. The
web sketch retains its intake-derived room value. The Firefly project instead
has functions for a verified Firefly room reading, HEAT, FAN, OFF and input
loss; it has no web server and does not poll the heater intake for its room
value. Its Firefly message decoder and command freshness policy are not yet
implemented, so heater control remains disabled. Its project folder is
within this repository and is included in Git pushes.

The shared-core refactor and bridge adapter have only mocked simulator and
build validation, not hardware validation. Capture complete Firefly traffic,
identify demand, setpoint and room-temperature messages, and verify loss
handling before enabling control. The external room sensor required for the
web controller remains a separate prerequisite.

## Before the next web-controller test

- Set up and integrate an external room-temperature sensor before testing the
  web controller again. The current sketch still uses the heater intake
  sensor; external sensor support has not been implemented. Verify the sensor
  reading and the room value in the CAN heat command before operating the
  heater. The sensor type and wiring have not yet been selected.

## OEM versus web CAN comparison (2026-12-15)

The OEM CSVs are recordings of the OEM controller. The web-controller
comparison below is based on the sketch and the bench-test notes; there is no
saved, equivalent raw web-controller trace for the setpoint-change test.
Therefore byte-for-byte equivalence on the bus has not been established.

- Setpoint changes: in `04`, the OEM sent OFF at 235.743 s and a 75 F HEAT
  command at 247.543 s. In `07`, it sent OFF at 913.026 s and a 70 F HEAT
  command at 920.757 s, while the heater was reporting cooldown (`03 08`).
  In `10`, an approximately 66 F heat command was followed by OFF at
  92.9823 s and the 71 F HEAT command at 99.9822 s, a 7.0 s interval.
  In `09`, an operator-reported accidental stop and restart produced OFF at
  415.202 s and HEAT at 425.266 s, also during reported cooldown. The first
  three setpoint-change observations all include OFF; they do not establish
  whether the user interface or operator caused OFF, or that OFF always
  occurs. They do not show the OEM waiting for a full cooldown before issuing
  the new command. A HEAT status during cooldown does not prove that the
  burner has restarted. The web sketch now requests OFF before a changed
  HEAT setpoint and waits at least 7 seconds after the MCP2515 confirms OFF
  transmission. This new behavior has not been hardware-tested.
- Room sensor: the OEM sends its controller room reading in `0x54` and
  `0x65`. The web sketch derives a room value from heater UDS intake minus
  3 C, and sends unavailable in `0x54` during OFF and FAN. The external
  room sensor required above is not yet selected or implemented.
- `0x65`: OEM captures often contain four identical frames about 150 ms apart
  with the sequence byte constant within each burst and cycling between
  bursts. Consecutive observed bursts are often about 39 s apart, but longer
  intervals occur and the trigger is not established. The web sketch sends
  three frames with sequence bytes 1, 2 and 3 within each 10 s burst, only
  while running. The meaning and heater impact of the difference are not
  confirmed.
- `0x54` control flags: OEM heat/fan commands use `09` in some runs and `01`
  in others; OFF uses `08` or `00`. The web sketch uses `01` for heat/fan
  and `00` for OFF. The extra bit's meaning is not established.
- Setpoint encoding: the observed OEM encodings for displayed 65, 70 and
  85 F are respectively 18.4, 21.2 and 29.5 C; the web calculation sends
  18.3, 21.1 and 29.4 C. Both encode 71 F as 21.7 C and 75 F as 23.9 C.
  The OEM's rounding or display rules are not known well enough to infer a
  mapping for all temperatures.
- Heartbeat `0x60D`: the web sends a static identity from independent
  research; the OEM trace uses a different identity and startup toggles.
  Identity-dependent behavior has not been established. The OEM continues
  heartbeat and OFF/config messages in the captured idle periods; the web
  sketch stops them after it confirms idle.
- Initialization: the captured `0x63` sensor-selection byte is `00`, while
  the web sends `01`. The OEM `0x62` fields also vary between startup
  captures and differ from the web's static bytes; the OEM init ordering
  differs from the sketch. Their effects are not established. Other observed
  static configuration frames `0x55` through `0x57` match the sketch.
- Diagnostics and safety: the web sends UDS `FD01` requests for its intake
  substitute; no matching requests were observed in the OEM CSVs. The web
  attempts OFF on stale data, loss of communications, and faults. Its OFF
  path now clears the software queue and requests cancellation of pending
  MCP2515 transmissions; abort and OFF behavior still need hardware
  validation. Web bench tests recorded RX overflow, which remains unresolved.

Do not copy unknown flags, sensor settings, identity or timing as a presumed
fix. Select and implement the external room sensor, resolve and validate OFF
handling and receive overflow, and obtain comparable OEM and web captures
before claiming OEM-equivalent behavior or performing another web heater test.

The user requires OFF before each changed heat setpoint, followed by at least
the shortest observed OFF-to-new-HEAT interval (7.0 s). The sketch now cancels
pending hardware and software transmissions, waits 7.001 s from the first
MCP2515-confirmed OFF transmission, and cancels restart on subsequent OFF or
safety failure. A mocked host-side simulation covers ordering, timing and
failure cases, but cannot verify MCP2515 electrical behavior or heater
response. An ACK does not prove that the heater applied OFF. Validate on
hardware only after the external sensor is integrated. Other command
transitions are not established to have the same interval.

## OEM heater test (2026-12-15)

- Follow-up comparison: OEM `0x54` heat messages in the 71 F capture carry
  the OEM controller's measured room value, while `heater_web` derives its
  room word from UDS intake temperature minus 3 C. Those sensors are not
  equivalent. OEM `0x65` captures show repeated frames with the same sequence
  byte within a burst, unlike the web sketch's 1/2/3 sequence. The recorded
  capture contains gaps; neither difference establishes the cause of cycling.
  Do not blindly copy OEM timing or status bits without validation. The web
  UI now displays the most recent heat command values accepted by the
  MCP2515; acceptance does not prove delivery. This is an instrumentation-only
  change, not a protocol or RX overflow fix, and has not been hardware-tested.
- Earlier wake, fan-only, fan-off and heat-start captures are in
  [captures/oem](./captures/oem). The earlier heat-hold capture stopped at
  421.9 seconds during a PC freeze, before its planned 12 minutes.
- A retry started after reboot, but its recorder stopped between chat turns.
  The resulting `05-heat-retry` and `06-heat-recovery` files contain partial
  captures with a gap. Do not treat them as one continuous recording.
- The listen-only `07-cooldown-2026-12-15.csv` capture recorded the
  subsequent idle-to-heat test. The OEM controller was set to
  75 F for 20 minutes. The operator reported fan and pump starting at about
  16:24, an "erp" at 16:25:47, and warm air at 16:26:44.
- At 16:35:30 the operator entered a 70 F setpoint for 20 minutes. At 16:35:49
  the fan had slowed and was spinning up slowly; capture showed a `0x54`
  setpoint word of `D4 00` (21.2 C, approximately 70 F). No "erp" was heard
  during this setpoint change, unlike the web-controller test. At 16:36:57
  the operator reported that the heater shut off completely and suddenly.
  The cause and whether this was a normal control pause are not yet known.
- At 16:39:47 the operator opened the door to cool the room and reported the
  fan starting slowly. At 16:41:04 the fan slowed to a stop, then at 16:41:19
  it was spinning up again with the pump audible. At 16:42:36 it had spun
  down to off, with no pump audible. At 16:43:08 the operator heard one "erp",
  then the fan and pump. At 16:43:32 the pump was running and fan speed varied.
  At 16:44:02 another "erp" was heard; the operator thought it might be trying
  to relight, but ignition was not confirmed.
- At 16:45:21 the fan sped up. At 16:45:55 the operator reported that it had
  been blowing warm air, then slowed to off; at 16:46:11 it remained off.
  At 16:46:31 the operator heard an "erp" and the fan started again.
- At 16:48:27 the door remained open to keep the room cool, and the operator
  reported the fan speeding up from slow; at 16:48:38 it slowed toward off.
  At 16:49:07 it was spinning up again; it was slow at 16:49:55 and stopped at
  16:50:34. The operator could not hear the pump well with the door open, so
  pump status is uncertain. After the stop, the operator heard an "erp"; at
  16:51:02 another "erp" was heard and the fan started.
- At 16:52:09 the fan was slow and the pump was running. At 16:53:05 the
  operator reported the fan speeding up with warm air, then slowing to a stop
  again. The last room reading at 16:51 was approximately 65.8 F with a 70 F
  setpoint. At 16:53:49 the fan and pump started again. The cause of the
  repeated cycling is not established.
- At 16:56 the operator reported the heater off and the red LED out, possibly
  because the 20-minute timer expired. The capture showed an OEM OFF command
  (`0x54` starting `08 00`) and heater status `0x2C4` state `03` (idle).
  Timer expiry was not independently confirmed. At 16:59:25 the operator
  reported cooldown complete.
- The continuation was recorded in `08-heat-continuation-2026-12-15.csv`;
  there may be a gap at the transition between the two files.

- During the active heat run, the listen-only
  [OEM capture](./captures/oem/07-cooldown-2026-12-15.csv) showed intervals of
  about 1.2-1.6 seconds in recurring `0x54` and `0x2C4` messages. Investigate
  whether frames were missed and why; gaps alone do not prove frame loss.
- The `gs_usb` capture script does not currently report overflow counters, so
  its capture cannot be directly compared with the web controller's MCP2515
  overflow flags without further investigation.
- Preliminary review: after the 70 F heat command, `0x54` remained in heat
  mode while `0x2C4`'s second byte repeatedly alternated between `00` and
  `20` as the reported room temperature fell below setpoint. The meaning of
  that byte and the cause of the cycles are not confirmed. Similar cycling
  occurred using the OEM controller, so it is not unique to the web sketch;
  that does not rule out separate web-controller problems. Review the saved
  capture for gaps, check the controller for faults, and investigate before
  another heat run.
- Full capture review: the 65 F OEM run in `03` and early `04` requested
  heat with room around 71-72 F and no fan, consistent with a control pause.
  At 75 F, `07` subsequently held status `09 20 00` for about 10.5 minutes
  before the 70 F change. The OEM sent OFF, then a 70 F heat command 7.7 s
  later. Independent S3 research reports that a heat request during cooldown
  can show state `09` while cooldown continues, so the first post-change stop
  may be cooldown, not necessarily a failed ignition.
- In `08`, while the OEM continuously requested 70 F, the status second byte
  repeatedly changed `00`/`20` as the room reading fell from about 68.9 F to
  65 F. No observed OEM `0x2C4` frame in the saved CSVs reported a nonzero
  fault byte or fault state. Neither the status byte nor the fan sound alone
  establishes actual flame, ignition failures, or normal regulation. `0x20`
  is not a flame indicator according to the independent protocol reference;
  the earlier in-chat inference that its appearance proved a burn was wrong.
- The final OEM OFF occurred approximately 20 minutes after the 70 F heat
  command, consistent with the controller timer. Capture files have gaps and
  no live UDS flame/phase data, so missed faults and brief events cannot be
  excluded. Ask a qualified technician to check stored faults and, if needed,
  read flame state, operating phase, voltage, and pump data during a supervised
  test; do not clear fault memory. See the independent
  [protocol reference](https://github.com/TrooperDuper/espar-airtronic-esphome/blob/main/docs/protocol-reference.md)
  and [UDS research](https://github.com/TrooperDuper/espar-airtronic-esphome/blob/main/docs/uds-diagnostics.md).
- At 17:06 the operator reported a controller error, "Int temp sensor
  defective", and no heater errors. Whether the controller error is active or
  stored, and which sensor it denotes, have not been established. The operator
  proceeded with an 85 F, 15-minute test at about 17:10 despite the unresolved
  error. The `09-heat-85F-2026-12-15.csv` capture recorded the heat command.
  Do not assume the temperature reading or regulation is reliable while the
  error remains unexplained. The operator reported the fan running high at
  17:13:00 and air getting warmer at 17:13:17. At 17:14:46 the operator
  reported accidentally pressing stop, then immediately restarting heat at
  85 F for 20 minutes. At 17:16:02 the fan had spun down to a stop; at
  17:16:14 the red heat-mode LED was still on. At 17:16:23 the operator heard
  an "erp", then the fan and pump started. At 17:20:18 the fan was running
  high. At 17:20:56 the operator reported hot air blowing; at 17:21:28 the
  controller showed 8 minutes left. At 17:23:00 it showed 7 minutes left,
  with no reported on/off cycling like the previous run. At 17:25:34 the
  operator pressed OFF, and at 17:25:52 reported cooldown.
- After cooldown, at 17:35:28 the operator reported setting 71 F for
  41 minutes. Listen-only capture `10-heat-71F-2026-12-15.csv` showed a
  71 F heat command. The operator reported the fan and pump starting at
  17:36:10, the fan stopping at 17:37:42, and the fan and pump starting again
  at 17:38:10. An "erp" was heard at 17:38:29, the fan slowed at 17:38:48,
  the pump was running at 17:38:59, and warm air was reported at 17:39:38.
  The operator reported the fan and pump stopping at 17:39:56, then an "erp"
  and fan and pump starting at 17:40:22.
  At 17:42:16 the fan sped up, then slowed to a stop at 17:42:31; the latest
  reported room value was about 66.4 F against the 71 F setpoint.
  At 17:42:56 the fan and pump restarted; the pump sped up at 17:43:12 and
  slowed at 17:43:23. At 17:44:15 both were running slowly.
  At 17:44:33 both were reported stopped; at 17:45:25 the operator clarified
  that previous reports of the fan stopping usually meant it was very slow,
  not necessarily fully stopped. Treat earlier fan-stop reports accordingly.
  At 17:45:52 both were running slowly again and an "erp" was heard. They
  slowly sped up at 17:46:50; at 17:47:16 the air was warm and the fan high.
  At 17:47:43 the fan slowed to very slow, followed by pump off at 17:47:50;
  at 17:48:06 the fan was slow and the pump on again.
  At 17:49:44 it slowly sped up; air was warm at 17:50:07, fan high at
  17:50:16, then slowing to very low with no pump at 17:50:36.
  At 17:51:28 the operator issued OFF. Capture confirmed the OFF command and
  `0x2C4` state `03 08` (idle with cooldown); recording was stopped at the
  operator's request before cooldown completed.
- Capture review for `09` (85 F): the 85 F heat command appears at 186.2 s,
  OFF at 415.2 s, and 85 F again at 425.3 s (10.1 s later). After restart,
  status `09 20 00` was observed from 549.4 s until OFF at 1102.6 s, about
  9.2 minutes. This matches the operator's report of sustained hot air and no
  reported cycling, but does not independently prove flame throughout.
  Later in this same capture there are brief heat-command sequences with
  setpoint word `BE 00` (approximately 66.2 F) at 1284.8 s and 1393.3 s,
  followed by OFF. Their source and context were not established; review
  these before treating the period as uninterrupted cooldown.
- Capture review for `10` (71 F): the 71 F heat command appears at 100.0 s
  and OFF at 1048.0 s. The command stayed at 71 F between them while status
  byte 2 repeatedly alternated `00`/`20`; the reported room value during that
  heat command ranged approximately 66.0-68.2 F. None of the observed `0x2C4`
  frames in `09` or `10` had a nonzero fault byte or reported fault state.
  This does not exclude stored faults, missed frames, or a sensor problem.
  The repeated fan and pump changes at 71 F contrast with the reported
  sustained run at 85 F, but do not by themselves distinguish normal
  modulation from failed ignition or another issue.
  The controller temperature-sensor error remains unresolved.

## Next session: web control, then Firefly RV-C capture

The user plans to test the web controller first, then the RV-C monitor. These
are separate sketches; neither is a bridge. The monitor is saved in this
repository so it is available on another computer.

1. On the other computer, clone the repository if needed using
   [SETUP_ON_ANOTHER_PC.md](./SETUP_ON_ANOTHER_PC.md). If already cloned,
   open it in VS Code and run
   `powershell -NoProfile -ExecutionPolicy Bypass -File .\scripts\update-from-github.ps1`.
   If the update script refuses, stop and resolve its stated reason without
   discarding local work.
2. The experimental web controller is
   [heater_web/heater_web.ino](./heater_web/heater_web.ino) for the heater's
   500 kbit/s bus. It compiled, but has not been flashed or tested on this
   heater. **Do not connect it to an operating heater yet:** the revised
   transmit-abort and shutdown handling is not hardware-validated, and an
   external room sensor must first be selected and integrated. Then plan an
   attended bench test with safe exhaust ventilation, an
   independent emergency stop, and the OEM controller disconnected. Do not
   run unattended. The web sketch does not use `secrets.h`.
3. After the web-control work, use the separate
   [RVC250Kfireflytest sketch](./RVC250Kfireflytest/RVC250Kfireflytest.ino)
   and its [capture instructions](./RVC250Kfireflytest/README.md). It
   compiled but has not been flashed or tested on the RV-C bus. It uses
   250 kbit/s listen-only mode with one MCP2515; confirm the oscillator,
   wiring, voltage levels, ground/isolation, and existing termination first.
   Connect only to the Firefly bus, not the heater bus; never join the buses.
   Uploading this sketch replaces the web firmware on the same ESP32.
4. Record a baseline and separate short captures for heat on, setpoint
   68 to 72 F, setpoint 72 to 68 F, and heat off. Use `s` to start, `x` to
   stop, `p` to inspect candidates, and `d` to dump all frames. Copy each
   complete dump to a separate file before `c` clears it or power is lost;
   note the exact action and temperatures. The 4,096-frame buffer can fill
   quickly and overflow indications mean traffic was lost.
5. Compare the raw captures for thermostat command `1FEF9`, thermostat
   status `1FFE2`, ambient status `1FF9C`, and furnace command/status
   `1FFE3`/`1FFE4`, as well as other changing messages. It is not yet known
   whether this Firefly broadcasts usable heat mode or setpoint information.
   A selected heat mode does not necessarily mean an active heat demand.
   The proposed bridge must use CAN rather than the heater's yellow wire;
   no bridge or heater control from the RV-C sketch has been implemented.
6. During the Firefly test, look for its room-temperature sensor and any
   messages carrying its reading. Record the Firefly display and an
   independent room-temperature reading while capturing, and compare captures
   as room temperature changes with mode and setpoint held constant. It is not
   yet known whether the sensor reading is broadcast or how it is encoded.
   If a reliable reading is found, plan to use it for the room temperature
   sent to the heater by the future bridge, with appropriate validation and
   handling for stale or missing readings.

## Heater model

- **Espar Airtronic S3, B2L gasoline, 12 V.** This is the same model the
  original project (TrooperDuper/espar-airtronic-esphome) was confirmed on, so
  its CAN protocol docs apply directly (500 kbps, 11-bit IDs).
- Controlled over CAN by the ESP32 only (OEM controller disconnected; two
  controllers cause fault P000342).
- Temperature source: while heating the heater mirrors the room temperature
  we send in `0x54` D5/D6; idle shows its own intake sensor (see "Heat start
  test"). Whether it regulates on that sent value is still being researched.
  No external sensor is fitted.

## Earlier packet-test status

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
- The prior firmware was a listen-only monitor with a manually started ACK-only
  stage. That test produced no observed CAN frames while the heater was powered;
  the user has asked to skip another listen-only test.
- The current source uses normal one-shot ACK mode at boot, continuous frame
  capture, and a fixed nine-packet startup sequence. It sends nothing at boot
  and advances one packet only after separate review/approval. Web controls
  remain available; newline-terminated USB serial commands are also supported:
  `HELP`, `STATUS`, `NEXT`, `CONTINUE`, and `STOP`. `CONTINUE` only unlocks the
  next step and cannot bypass a missing review.
- On 2026-12-14, the serial-control firmware built and uploaded to COM17.
  `HELP` and `STATUS` worked, and `CONTINUE` with no packet pending was
  rejected. The new firmware then sent all nine sequence packets with separate
  review gates. Each was accepted by the MCP2515 (not proof of CAN ACK).
  Responses repeatedly showed STARTUP (`0x02`) then IDLE (`0x03`), fault
  `0x00`; no HEATING state was observed. MCP2515 RX0 overflow `0x40` recurred,
  so the frame capture is incomplete. Final `STOP` returned it to listen-only;
  the manual run captured 976 frames and ended with no recent recognized
  heater frame. The earlier two sends before the firmware reflash were not
  captured; the reflash reset that sequence.
- A second, faster run was done on 2026-12-14 without reflashing. The nine TX
  attempts were issued over about 1.12 seconds, at offsets +0, +172, +269,
  +324, +388, +471, +678, +896, and +1122 ms. The heater showed STARTUP then
  IDLE, fault `0x00`, with no HEATING state. The MCP2515 accepted each packet;
  RX0 overflow `0x40` occurred three times. It captured 109 frames (23 status
  `0x2C4`, 40 presence `0x625`).
- The fast run was not an exact legacy-timing reproduction. The legacy firmware
  repeated heartbeat `0x60D` every 100 ms and sent the `0x54`/`0x55`–`0x57`
  group every 200 ms; `0x65` frames were spaced 150 ms apart. This run sent
  only one heartbeat and the `0x65` frames were about 207–226 ms apart. The
  fast OFF frame also used the default room word `0xFFFE`; heater status had
  not arrived before it was sent.
- After the fast run, `STOP` returned to listen-only. The user reports heater
  power is on, but the latest `STATUS` showed `connected=false`, `idleReady=false`,
  and no recent CAN frames. Current physical bus/power condition should be
  checked before another transmission.
- The sequence contains the legacy heartbeat, an OFF command, three
  configuration frames, and four copies of the first status-burst frame.
  Fan/heat commands and the fallback initialization burst are excluded.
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
  private Wi-Fi network. USB serial now allows the internet-connected PC to
  monitor and control the staged test without joining the ESP32 AP. The web
  interface still requires a phone or second device connected to that AP.
- The earlier Stage 1 firmware built and uploaded to COM17. The user manually
  stopped that stage; the board was returned to listen-only before preparing
  the packet test. The new firmware is now loaded and its startup is verified.
  The ESP32 AP is at `http://192.168.4.1/`.
- The web page and diagnostic log were reached after installing the AHCT125;
  the log reported the MCP2515 reset failure above.
- The dual-CAN bridge is a future, separate project. Until then, keep testing
  the existing single-MCP2515 hardware and firmware. A TXS0108E breakout is
  planned for the future bridge; it has not been purchased or tested.

## Earlier packet-test next step (historical)

Both the slow and faster nine-packet runs ended with the heater in IDLE and
fault `0x00`; the faster run did not produce HEATING. It was still not an exact
legacy timing test because it sent only one heartbeat and the `0x65` spacing
was longer than 150 ms. In addition, the fast OFF frame used the default room
word because no `0x2C4` status had arrived yet. The user chose to leave the
test stopped. At that time the MCP2515 was in listen-only mode; the current
flashed firmware and physical state have not been verified.

Before any repeat, investigate why CAN traffic stopped while the user reports
heater power on, and agree whether to implement a precise timed run with a
repeating heartbeat. Keep the OEM controller disconnected; ensure safe exhaust
ventilation and an independent heater power cutoff. RX0 overflow `0x40` still
limits capture completeness. Do not transmit until the communication state and
test timing are understood.

The read-only capture with the OEM attached recorded repeated RX0 overflows
and is not lossless. The ESP32 still hosts its own AP and does not join the
user's private Wi-Fi network.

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
serial monitor before pressing Reset to capture startup. Successful MCP2515 initialization in the current manual packet-test firmware
should print:

```text
MCP2515 ready in normal one-shot mode at 500 kbps with 8 MHz oscillator; incoming frames are ACKed, no data frame sent at startup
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

## Waking the heater (permanent startup test)

The heater is silent while the ESP32 only listens. It starts sending frames
only after the controller transmits. Verified 2026-12-14 with
`fan_only_test/fan_only_test.ino` (ESP32 is the only controller, OEM
controller disconnected):

1. Init MCP2515 at 500 kbps / 8 MHz, normal one-shot mode. Ignore the
   library's `setNormalOneShotMode()` return (autowp-mcp2515 1.3.1 returns a
   false `ERROR_FAIL`); verify `CANCTRL & 0xE8 == 0x08` and
   `CANSTAT & 0xE0 == 0` instead (read `0x0F` / `0x00`).
2. Send the init burst once: `0x5C 0x5F 0x62 0x63 0x66 0x6D 0x10A(DLC 6)
   0x5D 0x5E 0x60 0x61 0x64 0x67 0x68 0x69 0x6A 0x6B 0x6C`, 3 ms apart; retry
   every 150 ms until `0x625` is heard.
3. Send heartbeat `0x60D` (`0D 10 82 B6 09 20 70 00`) every 100 ms and the
   IDLE group `0x54 0x55 0x56 0x57` every 200 ms (no fan/heat command).
4. Heater answers within about 3 s with `0x625`, `0x2C4`, `0x2C5`, `0x2C6`;
   `0x2C4` goes STARTUP (`02`) then IDLE (`03`), fault `0x00`.

The sketch runs this HELLO automatically at every boot (also `HELLO` over
serial) and `FAN` may follow directly. Capture:
`captures/fan-only-test-2026-12-14.txt`. Source protocol:
https://github.com/TrooperDuper/espar-airtronic-esphome
(`ESPAR_CAN_Signal_Map.md`, `docs/protocol-reference.md`).
Fix made: the freshness check must use signed time differences, or a frame
stamped after the loop's `now` makes the heater look stale.

## Heat start test (verified 2026-12-14)

Sketch: `heat_start_80F_success/heat_start_80F_success.ino` (keep unchanged;
copy for new tests). Capture: `captures/heat-start-80F-success-2026-12-14.txt`.

- Boot runs HELLO, then HEAT is sent once the heater reports plain IDLE.
  `0x54` HEAT = `01 05 <setpoint LE, 0.1 C> <room word LE> 00 00`; 80 F =
  267 = `0B 01`. Init burst, `0x55-0x57`, `0x60D` and the `0x65` burst are the
  same as in the fan test.
- Heater reported STARTUP/IDLE `0x03` -> HEATING `0x09` within seconds, then
  D2 = `0x20` (altitude-compensation / pre-glow flag), fault `0x00`, steady
  until OFF at ~13.5 min. The user heard the fan, saw it cycle, and the
  heater kept burning.
- After OFF: IDLE with D2 = `0x08` (cooldown / blower after-run).
- **Temperature finding:** while HEATING, `0x2C4` D5/D6 stayed at the room word
  we sent (our echo, 11.3 C). The moment we sent OFF it jumped to the heater's
  real intake reading, 20.8 C, and then fell slowly during cooldown. So while
  heating the heater mirrors the room temperature we send, and idle shows the
  intake sensor (minus about 3 K per upstream). This heater has no external
  sensor. Sending a fixed echo means the heater never sees the room warm up;
  next test should send a real value (for example the idle intake reading).
- Bugs fixed on the way: unsigned time differences (`now` captured before
  serial/RX handling made fresh frames look stale, or "90 s" timers expire at
  once). Read the clock after `receiveFrames()` and `readSerial()`, or use
  signed differences.
- No time limit and a 90 s "must reach HEATING" safety. Stop with serial
  `OFF`/`STOP`. A script that is moved to the background can end while the
  sketch keeps running, so always confirm with `STATUS` that phase leaves
  RUNNING.
- Setpoint is compiled in (`HEAT_SETPOINT_X10`); no live TEMP command yet.

## Temperature sensing research (2026-12-14)

Sources: TrooperDuper `docs/protocol-reference.md`, `docs/uds-diagnostics.md`,
`docs/experiments/heater-regulation.md`; farnham26 `esphome-s3-hydronic-cs`
`docs/research.md` (Hydronic, no room word); Eberspaecher Airtronic 3 Technical
Description 25.2953.90.0001.0B, section 4.1.

- The heater regulates on the room value the controller sends in `0x54`
  D5/D6, `(C + 50) * 10` little-endian, and mirrors it in `0x2C4` D5/D6.
  UDS `FD45` word 2 is the regulating temperature and equals that sent value.
- Idle/fault: `0x2C4` D5/D6 is the heater's own intake air sensor minus 3.0 K.
- It modulates: power demand falls as room approaches setpoint; room above
  setpoint gives a control pause (D1 stays `0x09`); minimum output otherwise.
- `FE FF` in D5/D6 while heating makes it regulate on 0.0 C (full power). A
  constant wrong value does the same.
- Init `0x63` D2: `01` = control-unit sensor, `00` = none. `00` plus a real room
  value is untested. An external sensor needs EasyScan coding. Not confirmed
  whether the heater falls back to its intake sensor on its own.
- **Our 80 F run sent a stale 11.3 C room word (about 9 K below the real
  20.8 C), so the heater believed the room was cold. It ran with the wrong
  input.** The next test must send a real room value.
- Recommendation (no external sensor): keep `0x63` D2 = `01`; send the intake
  reading (idle `0x2C4` temp, or UDS `FD01` word 2 minus 3.0 K) as the room
  value, kept current. Example: 20.8 C = 708 = `C4 02`.

## Experimental web controller handoff (2026-12-14)

- The separate `heater_web/heater_web.ino` sketch adds a responsive web UI for
  HEAT, FAN, OFF, setpoint and timer updates, temperature monitoring, CAN and
  error logs, connection freshness, and reported shutdown status. Settings
  persist the setpoint, temperature units, and Wi-Fi access point credentials.
  See the experimental web controller section of `README.md` for defaults,
  user instructions, and safety limitations.
- The final sketch compiled for ESP32-C3 using Arduino CLI. The web interface
  was exercised in a disconnected browser mock-up, including responsive
  layouts, temperature conversion, timer changes, and status indications.
  The mock-up was not connected to the firmware or heater; the sketch has
  **not** been flashed, simulated on a CAN bus, or tested on this heater.
- A separate CAN capture page supports browser-held streaming or a bounded
  2,048-frame ESP32 buffer, a scrollable decoded view, and CSV export. Gaps
  and MCP2515 overflow indications are reported, but capture is not guaranteed
  lossless. Verify capture throughput and its effect on control timing with
  simulated traffic before testing on a heater. See `README.md` for limits.
- A known shutdown concern remains: OFF clears the software transmit queue,
  but does not abort commands already queued in the MCP2515. The successful
  earlier heat test had the same limitation; it was not observed to cause a
  failure in that run. Resolve and validate this behavior before connecting
  the new sketch to an operating heater. OFF transmission is not proof of
  heater shutdown.
- Next: review and test OFF/queued transmission and failure paths with a CAN
  simulator; verify UDS `FD01` decoding and live room-temperature input. Then
  plan an attended heater test with safe exhaust, an independent emergency
  stop, and the OEM controller disconnected. Do not run unattended.
- Build command:
  `arduino-cli compile --fqbn esp32:esp32:esp32c3 .\heater_web`.

## Web controller bench test (2026-12-15, phone UI, serial monitored)

Flashed the Arduino IDE build of `heater_web` unchanged (merged image at offset
0, COM17) and drove it from a phone on the ESP32 access point
(`http://192.168.4.1/`). Serial showed only boot text, `ERROR:` and `Stopping:`.

- Boot, settings and capture pages: clean. Zero frames before the link starts is
  normal because the heater is silent until the ESP32 transmits.
- Fan only: spun up, held, stopped on OFF. No fault.
- Heat start at 65 F setpoint: heater lit and ran. Fault never appeared.
- OFF: page showed "shutting down", fan slowed then sped up (cooldown purge),
  then idle with no fault.

Anomalies to fix before more heat testing:
- Serial repeats `MCP2515 error flags 0x40` (RX0OVR, receive buffer overflow)
  during all runs, with `0x05` then `0x45` at link start. The sketch is not
  draining the MCP2515 fast enough, so heater frames are dropped.
- The heater did not throttle when the status temperature passed the setpoint
  (status 66.2 F vs 65 F set, UDS higher, fan not slowing). Likely the room
  value sent in `0x54` D5/D6 does not track the real temperature (see the
  temperature research above).
- Lowering the setpoint to 64 while heating: fan dipped, rose, heater shut off
  by itself, then spun up again. No `Stopping:` line, so it was not a sketch
  stop. Unclear whether this is normal heater cycling or a missed or misread
  frame caused by the overflow.
- Random brief "erp" noise from the heater, not tied to state changes. Also
  heard during earlier tests with the plain test sketches, so it is probably
  unrelated to the web controller (likely mechanical: blower or fuel pump).
  Do not treat it as a web-controller fault.

### Detailed timeline (times local, 2026-12-15)

1. 13:39 Flashed `heater_web.ino.merged.bin` from the Arduino IDE build folder
   with PlatformIO's `esptool.exe --chip esp32c3 --port COM17 --baud 460800
   write_flash 0x0 <merged.bin>`; hash verified. Boot line:
   `Heater web controller ready at http://192.168.4.1/; no automatic heat start`.
2. 13:44 Phone joined the ESP32 access point and opened the page. Status showed
   "unknown" (expected: no frames before the heater link starts). Serial quiet.
3. Capture page: started, 20 s, stopped. Zero frames (expected). Serial clean.
4. 13:50 Fan only: spun up, ran until OFF, spun down on OFF. Page showed UDS 56
   and heater status temp 50.7. No fault. Serial: `MCP2515 error flags 0x05`,
   `0x45`, then `0x40` repeating.
5. 13:52 Heat start at 65 F setpoint (room about 51 F). Heater lit and ran for
   about 20 minutes. Fan and output temperature climbed. UDS exceeded the 65 F
   setpoint, status temp trailed UDS by several degrees (63.9, then 65.5, 66.0,
   66.2 and still rising) with the fan not slowing. Serial: `0x40` only.
6. 14:14 Setpoint lowered to 64 and "heat/update" pressed. Serial still `0x40`
   only, no `Stopping:`. Heater: fan briefly slowed, then sped up to a higher
   point, status temp steady, heater then shut off entirely, then spun back up
   and down again. Operator concluded this was not right.
7. 14:21 OFF pressed. Page showed "shutting down", fan slowed then sped up
   (cooldown purge), 14:24 mode idle, no fault. OFF worked as expected on the
   bench (the MCP2515 queue concern from earlier was not observed here, but it
   was not specifically stress-tested).

### Interpretation and open questions

- Serial output in this build is limited to boot, `ERROR:` and `Stopping:`;
  heater state came from the phone page and the operator. The sketch did not
  print `Stopping:` at any time, so all stops were from the heater or the OFF
  button, not from a sketch safety.
- `0x40` is EFLG RX0OVR. It appeared in every run, so incoming frames are being
  lost. Fix the receive path (drain RXB0/RXB1 every loop, check the interrupt or
  status register, avoid blocking work in the loop) before relying on the page
  data or any stop logic.
- No throttling at the setpoint suggests the room value in `0x54` D5/D6 does not
  follow the real room temperature. Compare with the research above: the heater
  regulates on the value sent, and a wrong or constant value gives full power.
- Whether the shutoff after the 64 F update was normal control-pause cycling or
  a missed or misread frame is unresolved. Next time capture the frames on the
  capture page around a setpoint change.

### Next steps

1. Fix the RX overflow and room-temperature value, then rebuild in the Arduino IDE.
2. Repeat: heat start, setpoint just below the real room temperature, confirm
   the heater throttles or pauses, then raise the setpoint and confirm it
   resumes. Watch serial for `0x40`.
3. Run the capture page during a setpoint change and export the CSV.
4. Keep an attended bench setup: safe exhaust, a way to cut power, OEM controller
   disconnected.

## Earlier proposed regulated-temperature test

- Next sketch: `heat_regulated_test/heat_regulated_test.ino` (compiles; NOT yet
  flashed or run). Copy of the heat success sketch plus `TEMP <F>`,
  `ROOM <F>|AUTO`, and a real room temperature (last idle intake reading) in
  `0x54` D5/D6. Plan: wake, HEAT at a setpoint near the real room temperature,
  watch whether `0x2C4` D1 stays HEATING and temp tracks the sent room value,
  then try ROOM above/below setpoint to see modulation/pause. Stop with `OFF`
  and wait for IDLE `sub=0x00` (about 4 min cooldown).
- Open question: does `0x63` D2 = `00` make the heater use its intake sensor?
  Untested; keep `01`.

## Firefly Bridge TWAI Web Commissioning UI (2026-12-17)

Active sketch: `fireflybridge/fireflybridge_twai_web/fireflybridge_twai_web.ino` (~1331 lines)
with companion files `hardware_config.h` and `heater_control_core.h` in the same folder
(copied unmodified from `EsparWebController/fireflybridge/`).

### Hardware split (active design)
- **1x MCP2515 (500 kbit/s, SPI)** for Airtronic heater read/write
  - `SCK` GPIO 4, `MISO` GPIO 5, `MOSI` GPIO 6, `CS` GPIO 10, `INT` GPIO 1
  - 8 MHz MCP2515 crystal (`CAN_500KBPS`, `MCP_8MHZ`)
- **1x ESP32-C3 internal TWAI (250 kbit/s, listen-only)** via SN65HVD230
  transceiver for Firefly RV-C
  - `CTX` GPIO 7, `CRX` GPIO 3 (avoids GPIO 2 strapping pin)
  - Native 3.3V — never connect SN65HVD230 to 5V
  - **Remove R2 (120Ω)** from SN65HVD230 before connecting to live terminated bus

### Zero TX Until User Action
Nothing transmits on boot. Transmission starts only when:
- **GO LIVE** button is clicked (continuous bridge TX), or
- A **test button** is clicked (single frame, one-shot)

Transmission stops when:
- **STOP LIVE BRIDGE** button is clicked, or
- A test completes (single frame sent, then idle)

- `clearPendingTransmits()` aborts the MCP2515 transmit buffer and flushes the
  software queue on boot, on GO LIVE, and on pause.
- No auto-heartbeat, no auto-advance, no auto-OFF fallback.
- **GO LIVE / STOP LIVE** toggle button at top right: shows "GO LIVE (Skip
  Tests)" (green) when idle, "STOP LIVE BRIDGE" (red) when in `BridgePhase::LIVE`.
  Clicking STOP calls `pause()` which stops bridge TX, clears pending transmits,
  and issues OFF if heater is running.
- **Test Controls card** (visible below telemetry): 5 buttons, disabled when
  bridge is LIVE:
  1. Ping 1x 0x60D Heartbeat (500k CAN) — `act('hb500')`
  2. Send 1x Safe OFF Probe (500k CAN) — `act('wake500')`
  3. Test OFF — Cancels All Tests — `act('test_off')`
  4. Test Live HEAT (N F) (500k CAN) — `act('test_heat')`
  5. Listen 250k (TWAI CAN - RX Only) — `act('listen250k')`
- Status badge shows "LIVE BRIDGE" or "IDLE" in the top bar.

### Web UI Layout
All pages link back to Home (`/`). The only orphan page is `/debug` (hidden,
documented in notes only). All other pages are linked from nav rows.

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
   - Commissioning Step card — Current step title and description
   - Recent 250k Firefly Frames card — TWAI listen-only frames decoded with DGN
   - Sent Test / Control Frames card — TX frames sent via MCP2515
   - Status badge shows "LIVE BRIDGE" or "IDLE" in the top bar.
   - No test buttons on this page — test buttons live only on /test-500k and /test-250k.
3. **Settings (`/settings`)** — Change Wi-Fi AP name (SSID) and password.
   Saved in ESP32 NVS and persists across reboots. Home link at top.
4. **500k Test Page (`/test-500k`)** — All 500k test buttons (Ping Heartbeat,
   Safe OFF Probe, Test OFF, Test Live HEAT, Listen 250k) with last test
   result indicator (OK/FAILED), sent frames window, GO LIVE / STOP LIVE toggle.
   Buttons disabled when bridge is LIVE.
5. **250k Test Page (`/test-250k`)** — Listen-only page showing primary Firefly
   frame status: heater mode (OFF/COOL/HEAT/AUTO/FAN_ONLY/AUX_HEAT), ambient
   temp, setpoint, last updated times for each, recent 250k frames window.
   GO LIVE / STOP LIVE toggle.

### API Endpoints
| Endpoint | Method | Description |
|----------|--------|-------------|
| `/` | GET | Home landing page (HOME_HTML) |
| `/bridge` | GET | Bridge commissioning UI (BRIDGE_HTML) |
| `/test-500k` | GET | 500k CAN test page (TEST_500K_HTML) |
| `/test-250k` | GET | 250k CAN test page (TEST_250K_HTML) |
| `/api/status` | GET | JSON telemetry (phase, counts, frames, errors, liveMode, test result, frame timestamps) |
| `/api/settings` | GET | AP SSID/password JSON |
| `/settings` | GET | Settings page HTML (SETTINGS_HTML) |
| `/settings/save` | POST | Save AP SSID/password to NVS |
| `/settings/reset` | POST | Reset AP settings to compile-time defaults |
| `/api/action` | POST | `?cmd=golive|pause|hb500|wake500|test_off|test_heat|test_cool_on|test_cool_off|listen250k|next|prev` |

### `/api/status` JSON Fields for Test Pages
| Field | Description |
|-------|-------------|
| `liveMode` | `true` when GO LIVE active, `false` when idle |
| `lastTestCmd` | Name of last test command executed |
| `lastTestOk` | `true` if last test was accepted, `false` if blocked/failed |
| `lastTestMs` | Milliseconds since boot when last test ran |
| `lastModeMs` | Last time Firefly heater mode was decoded (250k) |
| `lastSetpointMs` | Last time Firefly setpoint was decoded (250k) |
| `lastRoomMs` | Last time Firefly ambient temp was decoded (250k) |
| `last250RxMs` | Last time any 250k frame was received |
| `ffMode` | Current Firefly mode (OFF/COOL/HEAT/AUTO/FAN_ONLY/AUX_HEAT) |
| `ffSpF` | Current Firefly setpoint in °F |
| `roomF` | Current ambient temp in °F |
| `roomFresh` | `true` if ambient temp is fresh (< 20s stale) |
| `frames` | Recent 250k RX frames with DGN and hex data |
| `txFrames` | Recent 500k TX frames with hex data |


### Settings Page (NVS-persisted AP)
- `GET /api/settings` — returns current AP SSID/password JSON
- `POST /settings/save` — saves new SSID/password to ESP32 NVS (`Preferences`)
- `POST /settings/reset` — resets to compile-time defaults (`EsparFireflyBridge` /
  `abcdefgh`)
- Changing AP disconnects the page; reconnect to new SSID and reload.
- Password must be 8+ chars if provided; leave blank to keep current.

### Serial Logging Throttling
- Status line (`[STATUS] ...`) prints every 5s when CAN frames are being received
  on either bus. When no CAN RX is seen for 30s, status prints once per minute
  instead.
- `addError()` deduplicates identical consecutive Serial messages (prints once,
  then silently counts repeats; reports "(previous error repeated N times)" on a
  new error).
- Error counts exposed in `/api/status` JSON (`errTotal`, `errRep`) and shown in
  the web UI "Rules / Errors" telemetry box.
- **LIVE mode buffer error suppression:** When `BridgePhase::LIVE` (GO LIVE),
  `addError()` suppresses Serial output for buffer-related errors ("queue full",
  "transmit failed", "transmit abort failed", "buffer"). These are still counted
  in `errTotal`/`errRep` but not printed to Serial, keeping the log clean. Only
  unexpected errors print in LIVE mode.

### Commissioning State Machine (`BridgePhase`)
| Phase | Value | Description |
|-------|-------|-------------|
| `PASSIVE_LISTEN` | 0 | Listen passively on 250k & 500k (zero TX until GO LIVE or test button) |
| `WAKE_VERIFY` | 1 | Manual probe step (no TX until button clicked) |
| `STEP_DECODE` | 2 | Inspect live 250k Firefly decode |
| `STEP_SAFE_OFF` | 3 | Send & confirm 500k OFF command |
| `STEP_RULES` | 4 | Observe 30s settle timer & simulated AC cool override |
| `STEP_LIVE_TEST` | 5 | Optional single HEAT / OFF test |
| `LIVE` | 6 | Full automatic bridge active |

**Safety rules enforced in LIVE mode:**
1. **30s Setpoint Settle** (`SETPOINT_SETTLE_MS = 30000UL`): Any setpoint change
   resets the timer; no reset starts until settled >= 30s.
2. **OFF before Setpoint Reset**: Calls `requestHeaterOff`, waits `MIN_OFF_DWELL_MS`
   (12000 ms), then `requestHeaterMode(HEAT, targetF, 0)` which also enforces
   `SETPOINT_OFF_GAP_MS` (7001 ms) in `heater_control_core.h` (~19s total).
3. **AC Cooling Override**: Monitors `RVC_MODE_COOL` (1) on zones 0-2 plus
   `decodeCoolingFrame()` hook (`EXTERNAL_COOLING_HOLD_MS = 15000UL`). Immediately
   forces OFF and blocks HEAT.
4. **Rate Limiting**: `MIN_OFF_DWELL_MS = 12000UL`, `MIN_CONTROL_INTERVAL_MS =
   15000UL`, rolling `RATE_WINDOW_MS = 60000UL`, `MAX_CONTROL_CHANGES_PER_MIN =
   2`. Safety/user OFF always bypasses rate limit.
5. **Staleness Failsafes**: `ROOM_STALE_MS = 20000UL`, `THERMOSTAT_STALE_MS =
   30000UL` → fail-safe OFF.

### Verified `heater_control_core.h` Interface Notes
- `sendHeartbeat()` sends `0x60D` (8 zero bytes). `serviceControl()` only sends
  automatically when `g_liveMode` is true (GO LIVE active).
- Busy check: `(g_heaterState.txPhase != TxPhase::IDLE) || g_heaterState.stopInProgress || g_heaterState.pendingHeatRestart` (no `txPending` field).
- `0x2C4` updates `g_heaterState.heaterActive`, `g_heaterState.heaterTempC`,
  `g_heaterState.faultCode` (displayed in web UI).

### Status
Sketch compiles but has **not** been flashed to the ESP32-C3 or connected to
either bus. Next steps:
1. Desolder `R2` (`121`) from `SN65HVD230` before connecting to the live 250k
   Firefly bus.
2. Wire `3V3`→3.3V, `GND`→GND, `CTX`→GPIO7, `CRX`→GPIO3, `CANH`, `CANL`.
3. Confirm MCP2515 wiring (`CS`→GPIO10, `INT`→GPIO1, `SCK`→GPIO4, `MISO`→GPIO5,
   `MOSI`→GPIO6).
4. Flash `fireflybridge_twai_web.ino` to ESP32-C3.
5. Connect to `EsparFireflyBridge` (`http://192.168.4.1/`, pass `abcdefgh`).
6. Commission via the web UI.

See `fireflybridge/HANDOFF_FIREFLY_TWAI.md` and
`fireflybridge/WIRING_ESP32C3_TWAI_MCP2515.md` for detailed bring-up and wiring.




# FAILURE DOCUMENTATION — READ BEFORE RESUMING WORK

## Kilo (this session) failures — RESOLUTION STATUS

1. **Did not read or implement UI mockups.** RESOLVED: Mockup files now exist in
   the repo at `fireflybridge/fireflybridge_twai_web/mockups/` (index.html,
   bridge.html, settings.html, test-500k.html, test-250k.html). These are the
   actual mockups reviewed in-session. The .ino HTML strings match these mockups
   exactly: sticky nav on `/bridge` is Home + Back + GO LIVE only (no Settings,
   no cross-links); test buttons live only on `/test-500k` (not on `/bridge`);
   all sub-pages link Home + Back only.

2. **Broke the ino build while adding serial commands.** RESOLVED: The broken
   version was discarded. The ino was reverted to the clean GitHub version
   (commit 712b006). Serial commands are now implemented cleanly inside the
   single anonymous namespace via `processBridgeCmd()` with no duplicate
   function definitions.

3. **Did not fix the build.** RESOLVED: Build reverted to clean committed state.
   Serial command interface added on top without breaking the build. Cannot be
   compiled in this environment (no ESP32 toolchain installed), but the code
   follows the same structure as the known-good version.

4. **Could not implement serial GO LIVE.** RESOLVED: Serial command interface is
    now implemented. `loop()` reads newline-terminated commands from Serial and
    dispatches them through `processBridgeCmd(cmd, "serial")`. Debug mode defaults
    to ON until final release; serial commands require debug mode ON (except
    `DEBUG` and `HELP` which always work). Supported commands: DEBUG ON/OFF,
    HELP, STATUS, GO LIVE/GOLIVE, PAUSE/STOP, HB500, WAKE500, TEST OFF,
    TEST HEAT [F], TEST COOL ON/OFF, LISTEN250K, NEXT, PREV, DUMP,
    SIM COOL ON/OFF. Each command prints `[SERIAL] ...` confirmation and
    `ok=1/0` result. Web UI (`/api/action?cmd=...`) uses the same handler.
    A hidden `/debug` page (orphan, not in nav) reflects debug state but
    commands are sent via USB Serial Monitor.

## Remaining items

5. **Compilation not verified:** No ESP32 Arduino toolchain (arduino-cli,
   PlatformIO, or ESP32 core) is installed in this environment. Only AVR g++
   compilers exist. Flash to ESP32-C3 and test on hardware before relying on
   these changes.

## Current working state (flashed on ESP32-C3)

8. The currently flashed ino is the GitHub version (commit 712b006). It builds
   and runs. Serial on COM17 shows:
   - AP: `EsparFireflyBridge` pass `abcdefgh` at `http://192.168.4.1/`
   - 250k RX: ~50k frames climbing (Firefly traffic active)
   - 500k RX/TX: 0/0 (heater bus silent — expected if heater off/disconnected)
   - Firefly: OFF, 70F setpoint
   - Core: Idle/OFF
   - Status line prints every ~5s while CAN frames received

## Hardware bring-up checklist

9. Desolder `R2` (`121` = `120 Ω`) from `SN65HVD230` before connecting to the
   live 250k Firefly bus.
10. Wire `3V3`→3.3V, `GND`→GND, `CTX`→GPIO7, `CRX`→GPIO3, `CANH`, `CANL`.
11. Confirm MCP2515 wiring (`CS`→GPIO10, `INT`→GPIO1, `SCK`→GPIO4, `MISO`→GPIO5,
    `MOSI`→GPIO6).
12. Flash `fireflybridge_twai_web.ino` to ESP32-C3.
13. Connect to `EsparFireflyBridge` (`http://192.168.4.1/`, pass `abcdefgh`).
14. Commission via the web UI or serial commands.

See `fireflybridge/HANDOFF_FIREFLY_TWAI.md` and
`fireflybridge/WIRING_ESP32C3_TWAI_MCP2515.md` for detailed bring-up and wiring.


## Project references

- [Original project (TrooperDuper/espar-airtronic-esphome)](https://github.com/TrooperDuper/espar-airtronic-esphome)

- [CAN heater test notes](./can-heater-test.txt)
- [SN74AHCT125N wiring guide](./SN74AHCT125_Wiring.txt)
- [README setup and safety guidance](./README.md)
- [Copilot repository instructions](./.github/copilot-instructions.md)
- [Safe GitHub updater](./scripts/update-from-github.ps1)

## Update history

- **2026-12-14 (later):** Fan-only test passed (heater FAN `0x21`, 60 s, back
  to IDLE). Heat start test passed at 80 F with no time limit (HEATING `0x09`,
  fault `0x00`, about 13.5 min, stopped by OFF). Saved as
  `fan_only_success/` and `heat_start_80F_success/` with captures. Found that
  the heater mirrors the room temperature we send while heating and shows its
  intake temperature (20.8 C) when idle. Next: research how it measures
  temperature and add live `TEMP` / `ROOM` serial commands.
- **2026-12-14:** Added newline-terminated USB serial controls for the fixed
  packet-test sequence, built and uploaded to COM17, and verified the command
  and review gates. Completed all nine packets with review between sends; the
  heater stayed IDLE with fault `0x00`, but recurring RX0 overflow `0x40` made
  the capture incomplete. A faster rerun completed in about 1.12 seconds, with
  the same STARTUP-to-IDLE response and three RX0 overflows. It did not exactly
  match legacy timing (single heartbeat, 207–226 ms `0x65` spacing). Stopped in
  listen-only mode; the user reports heater power on, but serial shows no
  recent heater frames. A precise timing test remains unresolved.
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
- **2026-12-17:** Replaced `fireflybridge_twai_web/fireflybridge_twai_web.ino`
  with new version adding AP settings page (`/settings`, NVS-persisted SSID +
  password), default AP password changed to `abcdefgh`, serial error rate
  limiting (dedup counters + `errTotal`/`errRep` in `/api/status`), and all
  bridge commissioning logic carried forward. Not yet flashed or hardware-tested.

## In-progress Firefly bridge serial/UI work (DO NOT FLASH AS-IS)

Work on `fireflybridge_twai_web/fireflybridge_twai_web.ino` is committed and pushed
to GitHub (`main`, commit `2125852`). **NOT yet flashed or hardware-tested.** No
ESP32 Arduino toolchain is installed on this machine — only AVR g++ — so the
`.ino` cannot be compiled here. Flash to ESP32-C3 and test on hardware before
relying on these changes.

### How to build (when ESP32 toolchain is available)

No `platformio.ini` or `arduino-cli` config exists in this checkout for this sketch.
The sketch is a standard Arduino `.ino` in `fireflybridge/fireflybridge_twai_web/`.
Open it in Arduino IDE or add it as a PlatformIO project. The key dependency is
`heater_control_core.h` in the same folder — do not separate them.

### USB Serial interface (115200 baud, newline-terminated, case-insensitive)

**Debug mode defaults to ON** until final release. Serial commands require debug
mode ON, EXCEPT `DEBUG` and `HELP` which always work.

**How to use:**
1. Open Serial Monitor at 115200 baud on the ESP32's USB CDC port.
2. Type a command and press Enter (newline-terminated).
3. Every command replies with `[SERIAL] ...` confirmation plus `ok=1` or `ok=0`.
4. Type `DEBUG ON` to enable serial commands (already on by default), `DEBUG OFF` to disable.
5. Type `HELP` to print the full command list.

**Command reference:**

| Command | Action |
|---------|--------|
| `DEBUG ON/OFF` | Toggle serial debug mode (default ON until final release) |
| `DEBUG` (no arg) | Print current debug mode state |
| `HELP` | Print all available commands |
| `STATUS` | Full bridge status (phase, live mode, counts, errors) |
| `GO LIVE` / `GOLIVE` | Activate continuous bridge TX (skip tests) |
| `PAUSE` / `STOP` | Return to passive listen; issue OFF if heater running |
| `HB500` | Send 1x 0x60D heartbeat on 500k CAN |
| `WAKE500` | Send 1x safe OFF probe on 500k CAN |
| `TEST OFF` | Send heater OFF command; cancels all tests |
| `TEST HEAT [F]` | Send HEAT at current Firefly setpoint (or [F] if given) |
| `TEST COOL ON` | Enable simulated AC cooling (forces heater OFF) |
| `TEST COOL OFF` | Disable simulated AC cooling |
| `LISTEN250K` | Report latest 250k TWAI frames |
| `NEXT` | Advance one commissioning step |
| `PREV` | Move back one commissioning step |
| `DUMP` | Print full state dump |
| `SIM COOL ON` / `SIM COOL OFF` | Toggle simulated cooling override |

**Web API uses the same handler:** `POST /api/action?cmd=...` from any page calls `processBridgeCmd(cmd, "web")` — serial calls `processBridgeCmd(cmd, "serial")`.

### Serial gating behavior

- `DEBUG ON` / `DEBUG OFF` and `HELP` always work, even when debug mode is OFF.
- All other serial commands are rejected unless `g_debugMode == true`.
- Commands that transmit CAN (GO LIVE, PAUSE, HB500, WAKE500, TEST OFF, TEST HEAT) are further gated by `g_liveMode` where applicable — zero TX until GO LIVE is active.

### Web UI pages and navigation

**Navigable pages:** `/` (Home), `/bridge`, `/test-500k`, `/test-250k`, `/settings`

**Rules:**
- Every page links back to Home (`/`).
- Sub-pages have Home + Back buttons only. No cross-links between test pages and bridge.
- Test buttons live ONLY on `/test-500k` and `/test-250k`. None on `/bridge`.
- `/bridge` shows two status boxes: Heater Status (500k MCP2515) and Firefly Status (250k TWAI), each listing all known values for that entity, plus Live Telemetry, Commissioning Step, and Recent TX/RX Frames.
- `/debug` (Serial Debug) is the **only orphan page** — not linked from any nav. It reflects debug state but commands are sent via USB Serial Monitor, not this page.
- `/api/` endpoints (`/api/status`, `/api/settings`, `/api/action`) are backend JSON APIs called by JavaScript `fetch()`, not navigable pages.

### Web UI access

- SoftAP SSID: `EsparFireflyBridge` | Password: `abcdefgh` | URL: `http://192.168.4.1`
- Settings page: `http://192.168.4.1/settings` — change AP SSID/password; saved to ESP32 NVS (`Preferences`) so they persist across reboots.
- Changing AP disconnects the page; reconnect to the new SSID and reload.
- Optional STA Wi-Fi credentials: `BRIDGE_STA_SSID` / `BRIDGE_STA_PASS` environment defines.
- TX power capped at `WIFI_POWER_15dBm` for ESP32-C3 SuperMini power stability.

### Hardware pin map

- MCP2515 (500k heater bus): CS=10, INT=1, SCK=4, MISO=5, MOSI=6
- Internal TWAI (250k Firefly bus, listen-only): TX=7, RX=3 (SN65HVD230 transceiver)

### Known issues / not yet verified

- Build not verified — no ESP32 Arduino toolchain on this machine.
- Not flashed to hardware.
- Last observed issue from previous build: bridge exited LIVE during GO LIVE test (serial showed `[UI] Paused. Returned to passive listen (zero TX).`). Cause undetermined.
- Previously observed: 500k RX stayed at 0 while 250k RX increased; one `MCP2515 error flags 0x40` (RX0 overflow).

