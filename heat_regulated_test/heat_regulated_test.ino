// Espar Airtronic S3 REGULATED heat test for ESP32-C3 SuperMini + MCP2515.
// Copy of heat_start_80F_success with a real room temperature in 0x54 D5/D6
// (last idle intake reading, or ROOM <F>) and live TEMP <F> / ROOM <F>|AUTO.
//
// Protocol source (CAN frames and timings only; no ESPHome code is used):
//   https://github.com/TrooperDuper/espar-airtronic-esphome
//   ESPAR_CAN_Signal_Map.md, docs/protocol-reference.md, docs/fault-codes.md
//
// The ESP32 is the only controller on the bus. This sketch wakes the heater at
// boot (HELLO), then waits for the serial command HEAT. HEAT starts combustion:
// make sure the exhaust and fuel are connected and the area is ventilated.
// Serial commands (newline-terminated):
//   HELP, STATUS, HELLO, HEAT (no time limit), OFF (stop), TEMP <F>, ROOM <F>|AUTO
#include <Arduino.h>
#include <SPI.h>
#include <mcp2515.h>

namespace {

constexpr uint8_t CAN_CS_PIN = 10;
constexpr uint8_t CAN_INT_PIN = 1;
constexpr uint8_t CAN_SCK_PIN = 4;
constexpr uint8_t CAN_MISO_PIN = 5;
constexpr uint8_t CAN_MOSI_PIN = 6;
constexpr CAN_CLOCK CAN_CRYSTAL = MCP_8MHZ;

constexpr uint32_t ID_HEATER_STATUS = 0x2C4;
constexpr uint32_t ID_HEATER_ALIVE = 0x625;

constexpr uint8_t STATE_STANDBY_TRANSITION = 0x01;
constexpr uint8_t STATE_STARTUP = 0x02;
constexpr uint8_t STATE_IDLE = 0x03;
constexpr uint8_t STATE_INIT = 0x08;
constexpr uint8_t STATE_HEATING = 0x09;
constexpr uint8_t STATE_FAULT = 0x0B;
constexpr uint8_t STATE_FAN = 0x21;

constexpr uint32_t FAN_RUN_MS = 0;  // 0 = run until the operator sends OFF/STOP
constexpr uint32_t FAN_CONFIRM_TIMEOUT_MS = 90000;  // time allowed to reach HEATING
constexpr uint32_t OFF_WAIT_MAX_MS = 420000;  // cooldown after heating is about 4 min
constexpr uint16_t HEAT_SETPOINT_DEFAULT_X10 = 267;  // 80 F = 26.7 C
constexpr uint32_t HEATER_STALE_MS = 5000;
constexpr uint32_t HEARTBEAT_MS = 100;
constexpr uint32_t COMMAND_MS = 200;
constexpr uint32_t STATUS_BURST_MS = 10000;
constexpr uint32_t STATUS_FRAME_GAP_MS = 150;
constexpr uint32_t TX_GAP_MS = 3;
constexpr uint8_t MAX_TX_FAILURES = 20;
constexpr size_t TX_QUEUE_SIZE = 40;
constexpr size_t SEEN_IDS = 24;
constexpr uint32_t REPEAT_LOG_MS = 5000;

enum class Phase : uint8_t { Monitor, Hello, Running, Stopping };

struct QueuedFrame {
  can_frame frame;
  const char* label;
};

struct SeenId {
  uint16_t id;
  uint8_t dlc;
  uint8_t data[8];
  uint32_t last_logged_ms;
};

MCP2515 can(CAN_CS_PIN, 10000000, &SPI);
Phase phase = Phase::Monitor;

QueuedFrame tx_queue[TX_QUEUE_SIZE];
size_t tx_head = 0;
size_t tx_count = 0;
uint32_t last_tx_ms = 0;
uint8_t tx_failures = 0;

SeenId seen[SEEN_IDS];
size_t seen_count = 0;

uint32_t boot_ms = 0;
uint32_t run_started_ms = 0;
uint32_t stop_started_ms = 0;
uint32_t last_heartbeat_ms = 0;
uint32_t last_command_ms = 0;
uint32_t last_burst_ms = 0;
uint32_t last_burst_frame_ms = 0;
uint32_t last_flag_check_ms = 0;
uint32_t rx_total = 0;
uint32_t rx_overflows = 0;
uint8_t burst_index = 0;  // 0 = idle, 1..3 = next frame of burst
uint16_t status_counter = 0x0269;

bool have_status = false;
uint32_t last_status_ms = 0;
uint32_t last_alive_ms = 0;
uint8_t heater_state = 0;
uint8_t heater_substate = 0;
uint8_t heater_fault = 0;
uint16_t heater_temp_raw = 0;
uint16_t setpoint_x10 = HEAT_SETPOINT_DEFAULT_X10;
uint16_t room_override_raw = 0;  // 0 = AUTO
uint16_t idle_temp_raw = 0;      // last intake-based reading seen while IDLE
bool fan_confirmed = false;
String serial_line;

const char* errorName(MCP2515::ERROR e) {
  switch (e) {
    case MCP2515::ERROR_OK: return "ERROR_OK";
    case MCP2515::ERROR_FAIL: return "ERROR_FAIL";
    case MCP2515::ERROR_ALLTXBUSY: return "ERROR_ALLTXBUSY";
    case MCP2515::ERROR_FAILINIT: return "ERROR_FAILINIT";
    case MCP2515::ERROR_FAILTX: return "ERROR_FAILTX";
    case MCP2515::ERROR_NOMSG: return "ERROR_NOMSG";
  }
  return "ERROR_UNKNOWN";
}

const char* stateName(uint8_t s) {
  switch (s) {
    case STATE_STANDBY_TRANSITION: return "STOPPING";
    case STATE_STARTUP: return "STARTUP";
    case STATE_IDLE: return "IDLE";
    case STATE_INIT: return "INIT";
    case STATE_HEATING: return "HEATING";
    case STATE_FAULT: return "FAULT";
    case STATE_FAN: return "FAN";
  }
  return "UNKNOWN";
}

const char* phaseName() {
  switch (phase) {
    case Phase::Monitor: return "MONITOR";
    case Phase::Hello: return "HELLO";
    case Phase::Running: return "RUNNING";
    case Phase::Stopping: return "STOPPING";
  }
  return "?";
}

uint8_t readMcp2515Register(uint8_t address) {
  SPI.beginTransaction(SPISettings(10000000, MSBFIRST, SPI_MODE0));
  digitalWrite(CAN_CS_PIN, LOW);
  SPI.transfer(0x03);
  SPI.transfer(address);
  uint8_t value = SPI.transfer(0x00);
  digitalWrite(CAN_CS_PIN, HIGH);
  SPI.endTransaction();
  return value;
}

void printData(const uint8_t* data, uint8_t dlc) {
  for (uint8_t i = 0; i < dlc && i < 8; i++) {
    Serial.printf("%s%02X", i == 0 ? "" : " ", data[i]);
  }
}

bool heaterFresh(uint32_t now) {
  // Signed differences: a frame stamped after `now` was captured must not underflow.
  return have_status && static_cast<int32_t>(now - last_status_ms) < static_cast<int32_t>(HEATER_STALE_MS) &&
         static_cast<int32_t>(now - last_alive_ms) < static_cast<int32_t>(HEATER_STALE_MS);
}

// --- TX queue: non-blocking so RX polling is never starved -----------------

bool enqueue(uint16_t id, const uint8_t* data, uint8_t dlc, const char* label) {
  if (tx_count >= TX_QUEUE_SIZE) return false;
  QueuedFrame& q = tx_queue[(tx_head + tx_count) % TX_QUEUE_SIZE];
  q.frame = {};
  q.frame.can_id = id;
  q.frame.can_dlc = dlc;
  memcpy(q.frame.data, data, dlc);
  q.label = label;
  tx_count++;
  return true;
}

void clearTxQueue() {
  tx_head = 0;
  tx_count = 0;
}

void queueCommandGroup(bool fan) {
  // "fan" here means an active HEAT command. The heater regulates on the room
  // temperature in D5/D6 and mirrors it back in 0x2C4, so send a real value:
  // the operator's ROOM override, else the last idle intake reading.
  uint16_t room = room_override_raw != 0 ? room_override_raw
                  : idle_temp_raw != 0   ? idle_temp_raw
                                         : 0x02C4;
  const uint8_t cmd[8] = {
      static_cast<uint8_t>(fan ? 0x01 : 0x00), static_cast<uint8_t>(fan ? 0x05 : 0x00),
      static_cast<uint8_t>(fan ? (setpoint_x10 & 0xFF) : 0xFE),
      static_cast<uint8_t>(fan ? (setpoint_x10 >> 8) : 0xFF),
      static_cast<uint8_t>(fan ? (room & 0xFF) : 0xFE),
      static_cast<uint8_t>(fan ? (room >> 8) : 0xFF), 0x00, 0x00};
  static const uint8_t cfg_a[8] = {0x10, 0x27, 0, 0, 0, 0, 0, 0};
  static const uint8_t cfg_c[8] = {0x00, 0x00, 0xFE, 0xFF, 0xFE, 0xFF, 0, 0};
  enqueue(0x54, cmd, 8, fan ? "0x54 HEAT" : "0x54 OFF");
  enqueue(0x55, cfg_a, 8, "0x55");
  enqueue(0x56, cfg_a, 8, "0x56");
  enqueue(0x57, cfg_c, 8, "0x57");
}

void queueHeartbeat() {
  static const uint8_t hb[8] = {0x0D, 0x10, 0x82, 0xB6, 0x09, 0x20, 0x70, 0x00};
  enqueue(0x60D, hb, 8, "0x60D");
}

void queueInitBurst() {
  struct Init {
    uint16_t id;
    uint8_t dlc;
    uint8_t d[8];
  };
  static const Init burst[] = {
      {0x5C, 8, {0x1E, 0, 0x1E, 0, 0, 0, 0, 0}},
      {0x5F, 8, {0x1E, 0, 0x1E, 0, 0, 0, 0, 0}},
      {0x62, 8, {0x12, 0, 0, 0, 0, 0, 0, 0xF1}},
      {0x63, 8, {0x32, 0x01, 0x01, 0, 0, 0, 0, 0}},
      {0x66, 8, {0, 0, 0, 0, 0, 0, 0, 0}},
      {0x6D, 8, {0x12, 0, 0, 0, 0, 0, 0, 0xF0}},
      {0x10A, 6, {0x10, 0x00, 0x01, 0x20, 0x10, 0x01, 0, 0}},
      {0x5D, 8, {0, 0, 0, 0, 0, 0, 0xFE, 0xFF}},
      {0x5E, 8, {0, 0, 0, 0, 0, 0, 0, 0}},
      {0x60, 8, {0, 0, 0, 0, 0, 0, 0xFE, 0xFF}},
      {0x61, 8, {0, 0, 0, 0, 0, 0, 0, 0}},
      {0x64, 8, {0x3C, 0x00, 0x05, 0x00, 0xC8, 0x00, 0xFF, 0x03}},
      {0x67, 8, {0xBE, 0x3E, 0x27, 0x00, 0x01, 0x1E, 0, 0}},
      {0x68, 8, {0xBE, 0x3E, 0x27, 0x00, 0x01, 0x1E, 0, 0}},
      {0x69, 8, {0xBE, 0x3E, 0x27, 0x00, 0x01, 0x1E, 0, 0}},
      {0x6A, 8, {0xBE, 0x3E, 0x27, 0x00, 0x01, 0x1E, 0, 0}},
      {0x6B, 8, {0xBE, 0x3E, 0x27, 0x00, 0x01, 0x1E, 0, 0}},
      {0x6C, 8, {0xBE, 0x3E, 0x27, 0x00, 0x01, 0x1E, 0, 0}},
  };
  for (const Init& i : burst) enqueue(i.id, i.d, i.dlc, "init");
}

void abortTransmitting(const char* reason) {
  Serial.printf("ABORT: %s. Clearing TX queue and returning to monitor.\n", reason);
  clearTxQueue();
  phase = Phase::Monitor;
}

void pumpTx(uint32_t now) {
  if (tx_count == 0 || now - last_tx_ms < TX_GAP_MS) return;
  last_tx_ms = now;
  QueuedFrame& q = tx_queue[tx_head];
  MCP2515::ERROR r = can.sendMessage(&q.frame);
  if (r == MCP2515::ERROR_OK) {
    tx_failures = 0;
    tx_head = (tx_head + 1) % TX_QUEUE_SIZE;
    tx_count--;
    return;
  }
  Serial.printf("TX %s id=0x%03lX failed: %s\n", q.label,
                static_cast<unsigned long>(q.frame.can_id), errorName(r));
  if (++tx_failures >= MAX_TX_FAILURES) {
    tx_failures = 0;
    abortTransmitting("repeated TX failures (no ACK? check CANH/CANL and heater power)");
  }
}

// --- RX and logging ---------------------------------------------------------

void decodeStatus(const can_frame& f) {
  if (f.can_dlc < 6) return;
  heater_state = f.data[0];
  heater_substate = f.data[1];
  heater_fault = f.data[2];
  heater_temp_raw = f.data[4] | (static_cast<uint16_t>(f.data[5]) << 8);
  if (heater_state == STATE_IDLE && phase != Phase::Running) idle_temp_raw = heater_temp_raw;
  have_status = true;
  last_status_ms = millis();
  if (heater_state == STATE_HEATING && !fan_confirmed && phase == Phase::Running) {
    fan_confirmed = true;
    Serial.println("*** Heater reports HEATING (0x09): heat confirmed ***");
  }
}

void logFrame(const can_frame& f, uint32_t id, uint32_t now) {
  SeenId* s = nullptr;
  for (size_t i = 0; i < seen_count; i++) {
    if (seen[i].id == id) { s = &seen[i]; break; }
  }
  bool changed = false;
  if (s == nullptr) {
    if (seen_count < SEEN_IDS) {
      s = &seen[seen_count++];
      s->id = id;
      changed = true;
    }
  } else {
    changed = s->dlc != f.can_dlc || memcmp(s->data, f.data, f.can_dlc) != 0;
  }
  uint32_t repeat = id == ID_HEATER_STATUS ? 1000 : REPEAT_LOG_MS;
  if (s != nullptr) {
    if (!changed && now - s->last_logged_ms < repeat) return;
    s->dlc = f.can_dlc;
    memcpy(s->data, f.data, f.can_dlc);
    s->last_logged_ms = now;
  }

  Serial.printf("+%lu RX 0x%03lX [%u] ", static_cast<unsigned long>(now - boot_ms),
                static_cast<unsigned long>(id), f.can_dlc);
  printData(f.data, f.can_dlc);
  if (id == ID_HEATER_STATUS && f.can_dlc >= 6) {
    Serial.printf("  -> %s sub=0x%02X fault=0x%02X temp=%.1fC%s", stateName(f.data[0]),
                  f.data[1], f.data[2], heater_temp_raw / 10.0 - 50.0,
                  (f.data[0] == STATE_IDLE && (f.data[2] & 0x04)) ? "  POWER-UP LOCK" : "");
  }
  Serial.println();
}

void receiveFrames() {
  can_frame f = {};
  while (can.readMessage(&f) == MCP2515::ERROR_OK) {
    rx_total++;
    if ((f.can_id & (CAN_RTR_FLAG | CAN_EFF_FLAG)) != 0) continue;
    uint32_t id = f.can_id & CAN_SFF_MASK;
    uint32_t now = millis();
    if (id == ID_HEATER_ALIVE) last_alive_ms = now;
    if (id == ID_HEATER_STATUS) decodeStatus(f);
    logFrame(f, id, now);
  }
}

void checkErrorFlags(uint32_t now) {
  if (now - last_flag_check_ms < 500) return;
  last_flag_check_ms = now;
  uint8_t flags = can.getErrorFlags();
  if (flags & (MCP2515::EFLG_RX0OVR | MCP2515::EFLG_RX1OVR)) {
    rx_overflows++;
    can.clearRXnOVRFlags();
    Serial.printf("WARN: MCP2515 RX overflow (flags=0x%02X); frames were lost.\n", flags);
  } else if (flags & MCP2515::EFLG_TXBO) {
    Serial.printf("WARN: MCP2515 bus-off (flags=0x%02X).\n", flags);
  } else if (flags != 0) {
    Serial.printf("WARN: MCP2515 error flags=0x%02X\n", flags);
  }
}

// --- Test control -----------------------------------------------------------

void printStatus() {
  uint32_t now = millis();
  Serial.printf("STATUS phase=%s heater=%s state=0x%02X sub=0x%02X fault=0x%02X "
                "fresh=%s fanConfirmed=%s rx=%lu overflows=%lu txQueued=%u\n",
                phaseName(), have_status ? stateName(heater_state) : "none",
                heater_state, heater_substate, heater_fault,
                heaterFresh(now) ? "yes" : "no", fan_confirmed ? "yes" : "no",
                static_cast<unsigned long>(rx_total),
                static_cast<unsigned long>(rx_overflows),
                static_cast<unsigned>(tx_count));
}

void startHello() {
  uint32_t now = millis();
  if (phase != Phase::Monitor) {
    Serial.println("REFUSED: a run is already in progress.");
    return;
  }
  Serial.println("HELLO: init burst + heartbeat + IDLE command for 20 s; no fan command.");
  clearTxQueue();
  run_started_ms = now;
  last_heartbeat_ms = now - HEARTBEAT_MS;
  last_command_ms = now - COMMAND_MS;
  queueInitBurst();
  phase = Phase::Hello;
}

void startFan() {
  uint32_t now = millis();
  if (phase != Phase::Monitor && phase != Phase::Hello) {
    Serial.println("REFUSED: a run is already in progress.");
    return;
  }
  if (!heaterFresh(now)) {
    Serial.println("REFUSED: no fresh 0x2C4 status and 0x625 heartbeat from the heater.");
    return;
  }
  if (heater_state != STATE_IDLE || heater_fault != 0 || (heater_substate & 0x08)) {
    Serial.printf("REFUSED: heater must be plain IDLE with no fault or cooldown "
                  "(state=0x%02X sub=0x%02X fault=0x%02X).\n",
                  heater_state, heater_substate, heater_fault);
    return;
  }
  Serial.printf("Starting HEAT run at setpoint raw %u until OFF/STOP (safety stops still apply).\n",
                setpoint_x10);
  clearTxQueue();
  fan_confirmed = false;
  status_counter = 0x0269;
  burst_index = 0;
  run_started_ms = now;
  last_heartbeat_ms = now - HEARTBEAT_MS;
  last_command_ms = now - COMMAND_MS;
  last_burst_ms = now - STATUS_BURST_MS + 1000;
  queueInitBurst();
  phase = Phase::Running;
}

void beginStopping(const char* reason) {
  if (phase != Phase::Running) return;
  Serial.printf("Stopping: %s. Sending OFF until heater reports IDLE (up to 120 s).\n",
                reason);
  clearTxQueue();
  burst_index = 0;
  stop_started_ms = millis();
  last_command_ms = stop_started_ms - COMMAND_MS;
  phase = Phase::Stopping;
}

void servicePeriodic(uint32_t now) {
  if (phase == Phase::Monitor) return;

  if (now - last_heartbeat_ms >= HEARTBEAT_MS) {
    last_heartbeat_ms = now;
    queueHeartbeat();
  }
  if (now - last_command_ms >= COMMAND_MS) {
    last_command_ms = now;
    queueCommandGroup(phase == Phase::Running);
  }
  if (phase == Phase::Running) {
    if (burst_index == 0 && now - last_burst_ms >= STATUS_BURST_MS) {
      last_burst_ms = now;
      last_burst_frame_ms = now - STATUS_FRAME_GAP_MS;
      burst_index = 1;
    }
    if (burst_index > 0 && now - last_burst_frame_ms >= STATUS_FRAME_GAP_MS) {
      last_burst_frame_ms = now;
      const uint8_t d[8] = {static_cast<uint8_t>(status_counter & 0xFF),
                            static_cast<uint8_t>(status_counter >> 8), burst_index,
                            0, 0, 0, 0, 0};
      enqueue(0x65, d, 8, "0x65");
      if (++burst_index > 3) {
        burst_index = 0;
        status_counter++;
      }
    }
  }
}

void serviceSafety(uint32_t now) {
  if (phase == Phase::Hello && now - run_started_ms >= 20000) {
    Serial.println("HELLO finished; monitoring only.");
    clearTxQueue();
    phase = Phase::Monitor;
  } else if (phase == Phase::Running) {
    const char* reason = nullptr;
    if (FAN_RUN_MS != 0 && now - run_started_ms >= FAN_RUN_MS) {
      reason = "10-minute limit reached";
    } else if (!heaterFresh(now)) {
      reason = "heater status/heartbeat lost";
    } else if (heater_state == STATE_FAULT || heater_fault != 0) {
      reason = "heater reported a fault";
    } else if (!fan_confirmed && now - run_started_ms >= FAN_CONFIRM_TIMEOUT_MS) {
      reason = "heater did not report HEATING within 90 s";
    }
    if (reason != nullptr) beginStopping(reason);
  } else if (phase == Phase::Stopping) {
    bool idle = heater_state == STATE_IDLE && (heater_substate & 0x08) == 0;
    if (heaterFresh(now) && idle && now - stop_started_ms > 1000) {
      Serial.printf("Heater is IDLE again after %lu ms. Test complete; monitoring only.\n",
                    static_cast<unsigned long>(now - stop_started_ms));
      clearTxQueue();
      phase = Phase::Monitor;
    } else if (now - stop_started_ms >= OFF_WAIT_MAX_MS) {
      Serial.println("WARN: heater did not return to IDLE in 120 s; monitoring only. "
                     "Check the heater and power-cycle it if needed.");
      clearTxQueue();
      phase = Phase::Monitor;
    }
  }
}

void handleCommand(String cmd) {
  cmd.trim();
  cmd.toUpperCase();
  if (cmd.length() == 0) return;
  if (cmd == "HEAT") {
    startFan();
  } else if (cmd == "HELLO") {
    startHello();
  } else if (cmd == "OFF" || cmd == "STOP") {
    if (phase == Phase::Hello) {
      clearTxQueue();
      phase = Phase::Monitor;
      Serial.println("HELLO stopped.");
    } else if (phase == Phase::Running) {
      beginStopping("operator request");
    } else {
      Serial.println("No run in progress.");
    }
  } else if (cmd == "STATUS") {
    printStatus();
  } else if (cmd.startsWith("TEMP ")) {
    float f = cmd.substring(5).toFloat();
    if (f < 50.0f || f > 90.0f) {
      Serial.println("REFUSED: TEMP must be 50..90 F.");
    } else {
      setpoint_x10 = static_cast<uint16_t>(lroundf((f - 32.0f) * 50.0f / 9.0f));
      Serial.printf("Setpoint = %.1f F (%.1f C, raw %u)\n", f, setpoint_x10 / 10.0, setpoint_x10);
    }
  } else if (cmd.startsWith("ROOM ")) {
    String a = cmd.substring(5);
    if (a == "AUTO") {
      room_override_raw = 0;
      Serial.println("Room temperature = AUTO (last idle intake reading).");
    } else {
      float f = a.toFloat();
      if (f < 20.0f || f > 110.0f) {
        Serial.println("REFUSED: ROOM must be 20..110 F or AUTO.");
      } else {
        float c = (f - 32.0f) * 5.0f / 9.0f;
        room_override_raw = static_cast<uint16_t>(lroundf((c + 50.0f) * 10.0f));
        Serial.printf("Room temperature = %.1f F (%.1f C, raw %u)\n", f, c, room_override_raw);
      }
    }
  } else {
    Serial.println("Commands: HELP, STATUS, HELLO, HEAT, OFF, TEMP <F> (setpoint), "
                   "ROOM <F>|AUTO (room temperature sent to heater)");
  }
}

void readSerial() {
  while (Serial.available()) {
    char c = static_cast<char>(Serial.read());
    if (c == '\n' || c == '\r') {
      handleCommand(serial_line);
      serial_line = "";
    } else if (serial_line.length() < 32) {
      serial_line += c;
    }
  }
}

}  // namespace

void setup() {
  Serial.begin(115200);
  delay(1000);
  boot_ms = millis();
  Serial.println("Espar fan-only test: ESP32-C3 is the only controller. "
                 "Nothing is sent until FAN is typed.");
  Serial.printf("SPI SCK=%u MISO=%u MOSI=%u CS=%u INT=%u, MCP2515 8 MHz, 500 kbps\n",
                CAN_SCK_PIN, CAN_MISO_PIN, CAN_MOSI_PIN, CAN_CS_PIN, CAN_INT_PIN);

  pinMode(CAN_CS_PIN, OUTPUT);
  digitalWrite(CAN_CS_PIN, HIGH);
  pinMode(CAN_INT_PIN, INPUT_PULLUP);
  SPI.begin(CAN_SCK_PIN, CAN_MISO_PIN, CAN_MOSI_PIN, CAN_CS_PIN);

  MCP2515::ERROR r = MCP2515::ERROR_FAIL;
  for (int attempt = 1; attempt <= 10 && r != MCP2515::ERROR_OK; attempt++) {
    const char* step = "reset";
    r = can.reset();
    if (r == MCP2515::ERROR_OK) { step = "setBitrate"; r = can.setBitrate(CAN_500KBPS, CAN_CRYSTAL); }
    // One-shot normal mode ACKs heater traffic but never retransmits on error.
    // The library can return ERROR_FAIL even when the mode was entered, so
    // verify CANCTRL/CANSTAT directly (same check as controller.cpp).
    if (r == MCP2515::ERROR_OK) {
      step = "setNormalOneShotMode";
      MCP2515::ERROR lib = can.setNormalOneShotMode();
      uint8_t canctrl = readMcp2515Register(0x0F);
      uint8_t canstat = readMcp2515Register(0x0E);
      Serial.printf("MCP2515 mode registers CANCTRL=0x%02X CANSTAT=0x%02X (library=%s)\n",
                    canctrl, canstat, errorName(lib));
      if ((canctrl & 0xE8) != 0x08 || (canstat & 0xE0) != 0) r = MCP2515::ERROR_FAIL;
    }
    if (r != MCP2515::ERROR_OK) {
      Serial.printf("CAN init attempt %d failed at %s: %s\n", attempt, step, errorName(r));
      delay(300);
    }
  }
  if (r != MCP2515::ERROR_OK) {
    Serial.println("CAN init failed after 10 attempts. Halting.");
    while (true) delay(1000);
  }
  Serial.println("MCP2515 ready. Monitoring heater frames; type HELP for commands.");
    startHello();
}

void loop() {
  receiveFrames();
  readSerial();
  uint32_t now = millis();
  serviceSafety(now);
  servicePeriodic(now);
  pumpTx(now);
  checkErrorFlags(now);
}
