// Shared heater controller implementation. The including sketch supplies CAN, room and logging hooks.

constexpr uint32_t HEATER_STALE_MS = 5000;
constexpr uint32_t TEMP_STALE_MS = 15000;
constexpr uint32_t DIAG_INTERVAL_MS = 5000;
constexpr uint32_t DIAG_TIMEOUT_MS = 1000;
constexpr uint32_t WAKE_TIMEOUT_MS = 30000;
constexpr uint32_t STOP_TIMEOUT_MS = 420000;
constexpr uint32_t HEARTBEAT_MS = 100;
constexpr uint32_t COMMAND_MS = 200;
constexpr uint32_t TX_GAP_MS = 3;
constexpr uint32_t TX_TIMEOUT_MS = 500;
// Account for millisecond clock quantization when enforcing a 7-second gap.
constexpr uint32_t SETPOINT_OFF_GAP_MS = 7001;
constexpr uint32_t CONFIRM_TIMEOUT_MS = 90000;
constexpr uint16_t DEFAULT_SETPOINT_F = 70;
constexpr uint16_t MIN_SETPOINT_F = 45;
constexpr uint16_t MAX_SETPOINT_F = 99;
constexpr size_t TX_CAPACITY = 48;
enum class Mode : uint8_t { Off, Fan, Heat };
enum class Phase : uint8_t { Idle, Waking, Running, Stopping };
enum class Diag : uint8_t { Idle, First, Consecutive };
bool can_ready = false;
Phase phase = Phase::Idle;
Mode requested = Mode::Off;
Mode pending = Mode::Off;
uint16_t setpoint_f = DEFAULT_SETPOINT_F;
uint16_t timer_minutes = 0;
uint32_t run_started = 0;
uint32_t timer_started = 0;
uint32_t phase_started = 0;
uint32_t last_heartbeat = 0;
uint32_t last_command = 0;
uint32_t last_wake = 0;
uint32_t last_burst = 0;
uint32_t last_burst_frame = 0;
uint8_t burst_index = 0;
bool run_confirmed = false;
bool run_command_transmitted = false;
uint32_t run_command_transmitted_at = 0;
bool off_transmitted = false;
uint32_t off_transmitted_at = 0;
bool restart_heat = false;
uint32_t last_tx = 0;
bool tx_inflight = false;
uint32_t tx_inflight_at = 0;
can_frame tx_inflight_frame = {};
bool last_command_sent = false;
can_frame last_sent_command = {};
uint32_t last_command_sent_at = 0;
uint8_t state = 0;
uint8_t substate = 0;
uint8_t fault = 0;
bool status_seen = false;
bool alive_seen = false;
uint32_t last_status = 0;
uint32_t last_alive = 0;
uint16_t status_temp = 0;
uint16_t intake_hundredths = 0;
bool intake_valid = false;
uint32_t last_intake = 0;
uint32_t last_diag = 0;
uint32_t diag_started = 0;
Diag diag = Diag::Idle;
uint8_t diag_payload[11] = {};
bool diag_failed_logged = false;
can_frame tx_queue[TX_CAPACITY] = {};
size_t tx_head = 0;
size_t tx_count = 0;
bool fresh(uint32_t now, uint32_t then, uint32_t limit) {
  return static_cast<uint32_t>(now - then) < limit;
}

bool heaterFresh(uint32_t now) {
  return status_seen && alive_seen && fresh(now, last_status, HEATER_STALE_MS) &&
         fresh(now, last_alive, HEATER_STALE_MS);
}

bool plainIdle(uint32_t now) {
  return heaterFresh(now) && state == 0x03 && substate == 0 && fault == 0;
}

void clearQueue() {
  tx_head = 0;
  tx_count = 0;
}

bool abortPendingTransmit() {
  constexpr uint8_t CANCTRL = 0x0F;
  constexpr uint8_t ABAT = 0x10;
  constexpr uint8_t TXREQ = 0x08;
  modifyRegister(CANCTRL, ABAT, ABAT);
  if ((readRegister(CANCTRL) & 0xF8) != 0x18) return false;
  const uint32_t started = millis();
  while ((readRegister(0x30) | readRegister(0x40) | readRegister(0x50)) & TXREQ) {
    if (millis() - started >= TX_TIMEOUT_MS) return false;
    delay(1);
  }
  modifyRegister(CANCTRL, ABAT, 0);
  if ((readRegister(CANCTRL) & 0xF8) != 0x08) return false;
  tx_inflight = false;
  return true;
}

bool enqueue(uint16_t id, const uint8_t* data, uint8_t length) {
  if (tx_count == TX_CAPACITY || length > 8) return false;
  can_frame& frame = tx_queue[(tx_head + tx_count) % TX_CAPACITY];
  frame = {};
  frame.can_id = id;
  frame.can_dlc = length;
  memcpy(frame.data, data, length);
  ++tx_count;
  return true;
}

void beginStop(const char* reason) {
  if (phase == Phase::Stopping) {
    restart_heat = false;
    pending = Mode::Off;
    return;
  }
  Serial.printf("Stopping: %s\n", reason);
  requested = Mode::Off;
  pending = Mode::Off;
  diag = Diag::Idle;
  clearQueue();
  phase = Phase::Stopping;
  restart_heat = false;
  off_transmitted = false;
  burst_index = 0;
  phase_started = millis();
  last_heartbeat = phase_started - HEARTBEAT_MS;
  last_command = phase_started - COMMAND_MS;
  if (can_ready && !abortPendingTransmit()) {
    can_ready = false;
    addError("MCP2515 transmit abort failed; OFF delivery cannot be confirmed");
  }
}

void failAndStop(const char* message) {
  addError(message);
  beginStop(message);
}

bool enqueueCommand(Mode mode) {
  if (tx_count + 4 > TX_CAPACITY) return false;
  uint8_t payload[8] = {};
  payload[2] = 0xFE;
  payload[3] = 0xFF;
  payload[4] = 0xFE;
  payload[5] = 0xFF;
  if (mode == Mode::Fan) {
    payload[0] = 1;
    payload[1] = 2;
  } else if (mode == Mode::Heat) {
    if (!controlRoomFresh(millis())) return false;
    const int32_t setpoint_c10 = (static_cast<int32_t>(setpoint_f) - 32) * 50;
    const uint16_t setpoint_raw = static_cast<uint16_t>((setpoint_c10 + 4) / 9);
    const uint16_t room = controlRoomRaw();
    payload[0] = 1;
    payload[1] = 5;
    payload[2] = static_cast<uint8_t>(setpoint_raw);
    payload[3] = static_cast<uint8_t>(setpoint_raw >> 8);
    payload[4] = static_cast<uint8_t>(room);
    payload[5] = static_cast<uint8_t>(room >> 8);
  }
  const uint8_t config_a[8] = {0x10, 0x27, 0, 0, 0, 0, 0, 0};
  const uint8_t config_c[8] = {0, 0, 0xFE, 0xFF, 0xFE, 0xFF, 0, 0};
  return enqueue(0x54, payload, 8) && enqueue(0x55, config_a, 8) &&
         enqueue(0x56, config_a, 8) && enqueue(0x57, config_c, 8);
}

bool enqueueHeartbeat() {
  const uint8_t payload[8] = {0x0D, 0x10, 0x82, 0xB6, 0x09, 0x20, 0x70, 0};
  return enqueue(0x60D, payload, 8);
}

bool enqueueWake() {
  struct InitFrame { uint16_t id; uint8_t length; uint8_t data[8]; };
  static const InitFrame init[] = {
    {0x5C,8,{0x1E,0,0x1E,0,0,0,0,0}}, {0x5F,8,{0x1E,0,0x1E,0,0,0,0,0}},
    {0x62,8,{0x12,0,0,0,0,0,0,0xF1}}, {0x63,8,{0x32,1,1,0,0,0,0,0}},
    {0x66,8,{0,0,0,0,0,0,0,0}}, {0x6D,8,{0x12,0,0,0,0,0,0,0xF0}},
    {0x10A,6,{0x10,0,1,0x20,0x10,1,0,0}}, {0x5D,8,{0,0,0,0,0,0,0xFE,0xFF}},
    {0x5E,8,{0,0,0,0,0,0,0,0}}, {0x60,8,{0,0,0,0,0,0,0xFE,0xFF}},
    {0x61,8,{0,0,0,0,0,0,0,0}}, {0x64,8,{0x3C,0,5,0,0xC8,0,0xFF,3}},
    {0x67,8,{0xBE,0x3E,0x27,0,1,0x1E,0,0}}, {0x68,8,{0xBE,0x3E,0x27,0,1,0x1E,0,0}},
    {0x69,8,{0xBE,0x3E,0x27,0,1,0x1E,0,0}}, {0x6A,8,{0xBE,0x3E,0x27,0,1,0x1E,0,0}},
    {0x6B,8,{0xBE,0x3E,0x27,0,1,0x1E,0,0}}, {0x6C,8,{0xBE,0x3E,0x27,0,1,0x1E,0,0}}
  };
  if (tx_count + sizeof(init) / sizeof(init[0]) > TX_CAPACITY) return false;
  for (const InitFrame& f : init) {
    if (!enqueue(f.id, f.data, f.length)) return false;
  }
  return true;
}

void transmitFailure(uint32_t now) {
  noteTxFailed();
  if (phase != Phase::Stopping) {
    failAndStop("CAN transmit failed; attempting OFF, shutdown is not confirmed");
    return;
  }
  restart_heat = false;
  pending = Mode::Off;
  addError("CAN transmit failed during OFF; heater shutdown is not confirmed");
  clearQueue();
  last_command = now;
  if (!abortPendingTransmit()) {
    can_ready = false;
    addError("MCP2515 transmit abort failed; OFF delivery cannot be confirmed");
  }
}

void serviceTransmit(uint32_t now) {
  if (!can_ready) return;
  if (tx_inflight) {
    const uint8_t ctrl = readRegister(0x30);
    if (ctrl & 0x08) {
      if (now - tx_inflight_at >= TX_TIMEOUT_MS) transmitFailure(now);
      return;
    }
    const uint8_t interrupts = readRegister(0x2C);
    if ((ctrl & 0x70) || !(interrupts & MCP2515::CANINTF_TX0IF)) {
      transmitFailure(now);
      return;
    }
    tx_inflight = false;
    if (!off_transmitted && tx_inflight_frame.can_id == 0x54 &&
        tx_inflight_frame.data[0] == 0 && tx_inflight_frame.data[1] == 0) {
      off_transmitted = true;
      off_transmitted_at = millis();
    }
    if (phase == Phase::Running && !run_command_transmitted &&
        tx_inflight_frame.can_id == 0x54 && tx_inflight_frame.data[0] == 1 &&
        tx_inflight_frame.data[1] == (requested == Mode::Heat ? 5 : 2)) {
      run_command_transmitted = true;
      run_command_transmitted_at = millis();
    }
  }
  if (tx_count == 0 || now - last_tx < TX_GAP_MS) return;
  if (readRegister(0x30) & 0x08) {
    transmitFailure(now);
    return;
  }
  modifyRegister(0x2C, MCP2515::CANINTF_TX0IF, 0);
  MCP2515::ERROR result = heaterCan().sendMessage(MCP2515::TXB0, &tx_queue[tx_head]);
  if (result == MCP2515::ERROR_OK) {
    tx_inflight = true;
    tx_inflight_at = millis();
    tx_inflight_frame = tx_queue[tx_head];
    rememberFrame(tx_queue[tx_head], true);
    if (tx_queue[tx_head].can_id == 0x54) {
      last_sent_command = tx_queue[tx_head];
      last_command_sent_at = now;
      last_command_sent = true;
    }
    tx_head = (tx_head + 1) % TX_CAPACITY;
    --tx_count;
    last_tx = now;
  } else {
    transmitFailure(now);
  }
}

void beginDiagnostic(uint32_t now) {
  const uint8_t request[8] = {3, 0x22, 0xFD, 0x01, 0xAA, 0xAA, 0xAA, 0xAA};
  if (!enqueue(0x7A0, request, 8)) {
    failAndStop("CAN queue full while requesting intake temperature");
    return;
  }
  diag = Diag::First;
  diag_started = now;
  last_diag = now;
}

void handleDiagnostic(const can_frame& f) {
  if (f.can_dlc != 8 || diag == Diag::Idle) return;
  if (f.data[0] == 0x03 && f.data[1] == 0x7F && f.data[2] == 0x22) {
    diag = Diag::Idle;
    if (!diag_failed_logged) addError("Heater rejected UDS intake temperature request");
    diag_failed_logged = true;
    return;
  }
  if (diag == Diag::First && f.data[0] == 0x10 && f.data[1] == 0x0B &&
      f.data[2] == 0x62 && f.data[3] == 0xFD && f.data[4] == 0x01) {
    memcpy(diag_payload, f.data + 2, 6);
    const uint8_t flow[8] = {0x30, 0, 0x14, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA};
    if (!enqueue(0x7A0, flow, 8)) {
      failAndStop("CAN queue full during diagnostic flow control");
      return;
    }
    diag = Diag::Consecutive;
  } else if (diag == Diag::Consecutive && f.data[0] == 0x21) {
    memcpy(diag_payload + 6, f.data + 1, 5);
    const uint16_t raw = (static_cast<uint16_t>(diag_payload[5]) << 8) |
                         diag_payload[6];
    diag = Diag::Idle;
    // Range -20 C to +60 C; reject disconnected or implausible sensors.
    if (raw < 3000 || raw > 11000) {
      intake_valid = false;
      if (!diag_failed_logged) addError("Invalid or implausible UDS intake temperature");
      diag_failed_logged = true;
      return;
    }
    intake_hundredths = raw;
    intake_valid = true;
    last_intake = millis();
    diag_failed_logged = false;
  }
}

void receiveFrames() {
  can_frame frame = {};
  for (unsigned i = 0; i < 32 && heaterCan().readMessage(&frame) == MCP2515::ERROR_OK; ++i) {
    rememberFrame(frame, false);
    if ((frame.can_id & (CAN_EFF_FLAG | CAN_RTR_FLAG)) != 0) continue;
    const uint32_t id = frame.can_id & CAN_SFF_MASK;
    if (id == 0x625 && frame.can_dlc > 0) {
      alive_seen = true;
      last_alive = millis();
    } else if (id == 0x2C4 && frame.can_dlc >= 6) {
      const uint8_t previous_fault = fault;
      const uint8_t previous_state = state;
      state = frame.data[0];
      substate = frame.data[1];
      fault = frame.data[2];
      status_temp = frame.data[4] | (static_cast<uint16_t>(frame.data[5]) << 8);
      status_seen = true;
      last_status = millis();
      if (fault != 0 && fault != previous_fault) {
        char message[64];
        snprintf(message, sizeof(message), "Heater fault byte 0x%02X", fault);
        addError(message);
      } else if (state == 0x0B && previous_state != 0x0B && fault == 0) {
        addError("Heater reported FAULT state without a fault byte");
      }
    } else if (id == 0x73C) {
      handleDiagnostic(frame);
    }
  }
}

bool enterRunning(uint32_t now, Mode mode, bool reset_timer) {
  clearQueue();
  if (!abortPendingTransmit()) {
    can_ready = false;
    restart_heat = false;
    pending = Mode::Off;
    addError("MCP2515 transmit abort failed; heater state is unknown");
    return false;
  }
  if (!heaterFresh(millis()) || fault != 0 || state == 0x0B ||
      (mode == Mode::Heat && !controlRoomFresh(millis()))) {
    failAndStop("Heater status or temperature became stale before restart");
    return false;
  }
  requested = mode;
  pending = Mode::Off;
  restart_heat = false;
  phase = Phase::Running;
  run_started = now;
  if (reset_timer) timer_started = now;
  run_confirmed = false;
  run_command_transmitted = false;
  last_burst = now - 9000;
  last_burst_frame = now - 150;
  burst_index = 0;
  last_command = now - COMMAND_MS;
  return true;
}

void serviceControl(uint32_t now) {
  if (!can_ready) return;
  if (diag != Diag::Idle && now - diag_started >= DIAG_TIMEOUT_MS) {
    diag = Diag::Idle;
    if (!diag_failed_logged) addError("UDS intake temperature response timed out");
    diag_failed_logged = true;
  }
  if (phase == Phase::Idle) return;

  if (phase == Phase::Waking) {
    if (now - phase_started >= WAKE_TIMEOUT_MS) {
      failAndStop("Heater did not become ready with required temperature");
    } else if (plainIdle(now) && (pending != Mode::Heat ||
               (controlRoomFresh(now) && off_transmitted &&
                now - off_transmitted_at >= SETPOINT_OFF_GAP_MS))) {
      if (!enterRunning(now, pending, true)) return;
    } else if (!alive_seen && now - last_wake >= 150 && tx_count < 4) {
      if (!enqueueWake()) failAndStop("CAN queue full during heater wake-up");
      last_wake = now;
    }
  } else if (phase == Phase::Running) {
    if (run_command_transmitted &&
        static_cast<int32_t>(last_status - run_command_transmitted_at) > 0 &&
        ((requested == Mode::Heat && state == 0x09) ||
         (requested == Mode::Fan && state == 0x21))) run_confirmed = true;
    if (!heaterFresh(now)) {
      failAndStop("Heater communication lost; attempting OFF");
    } else if (fault != 0 || state == 0x0B) {
      failAndStop("Heater reported a fault; attempting OFF");
    } else if (requested == Mode::Heat && !controlRoomFresh(now)) {
      failAndStop("Room temperature stale or unavailable; attempting OFF");
    } else if (requested == Mode::Fan && state == 0x09) {
      failAndStop("Unexpected heating while fan was requested; attempting OFF");
    } else if (!run_confirmed && now - run_started >= CONFIRM_TIMEOUT_MS) {
      failAndStop("Heater did not confirm requested mode; attempting OFF");
    } else if (requested == Mode::Heat && timer_minutes != 0 &&
               now - timer_started >= static_cast<uint32_t>(timer_minutes) * 60000UL) {
      beginStop("Heating timer expired");
    }
  } else if (phase == Phase::Stopping) {
    if (restart_heat && (!heaterFresh(now) || fault != 0 ||
        (state != 0x01 && state != 0x02 && state != 0x03 &&
         state != 0x08 && state != 0x09) || !controlRoomFresh(now))) {
      restart_heat = false;
      pending = Mode::Off;
      addError("Setpoint restart cancelled: heater status or temperature is unsafe");
    } else if (restart_heat && timer_minutes != 0 &&
               now - timer_started >= static_cast<uint32_t>(timer_minutes) * 60000UL) {
      restart_heat = false;
      pending = Mode::Off;
      addError("Setpoint restart cancelled: heating timer expired");
    } else if (restart_heat && off_transmitted &&
               now - off_transmitted_at >= SETPOINT_OFF_GAP_MS) {
      if (heaterCan().getErrorFlags() & MCP2515::EFLG_TXBO) {
        restart_heat = false;
        pending = Mode::Off;
        addError("CAN bus-off; setpoint restart cancelled");
      } else if (!enterRunning(now, Mode::Heat, false)) return;
    }
    if (phase == Phase::Stopping && !restart_heat && off_transmitted && plainIdle(now) &&
        static_cast<int32_t>(last_status - off_transmitted_at) > 0) {
      phase = Phase::Idle;
      clearQueue();
      return;
    }
    if (phase == Phase::Stopping && now - phase_started >= STOP_TIMEOUT_MS) {
      addError("OFF timed out; heater shutdown is not confirmed");
      restart_heat = false;
      pending = Mode::Off;
      phase = Phase::Idle;
      clearQueue();
      return;
    }
  }

  if (phase == Phase::Idle) return;
  if (now - last_heartbeat >= HEARTBEAT_MS) {
    if (!enqueueHeartbeat()) { failAndStop("CAN queue full while sending heartbeat"); return; }
    last_heartbeat = now;
  }
  if (now - last_command >= COMMAND_MS) {
    if (!enqueueCommand(phase == Phase::Running ? requested : Mode::Off)) {
      failAndStop("Cannot queue heater command; attempting OFF");
      return;
    }
    last_command = now;
  }
  if (phase == Phase::Running) {
    if (burst_index == 0 && now - last_burst >= 10000) {
      last_burst = now;
      burst_index = 1;
    }
    if (burst_index != 0 && now - last_burst_frame >= 150) {
      const uint16_t room = controlRoomFresh(now)
          ? controlRoomRaw() : 0xFFFE;
      const uint8_t payload[8] = {static_cast<uint8_t>(room),
          static_cast<uint8_t>(room >> 8), burst_index, 0, 0, 0, 0, 0};
      if (!enqueue(0x65, payload, 8)) {
        failAndStop("CAN queue full while sending controller status");
        return;
      }
      last_burst_frame = now;
      if (++burst_index > 3) burst_index = 0;
    }
  }
  if (useIntakeDiagnostic() && phase != Phase::Stopping && heaterFresh(now) && diag == Diag::Idle &&
      now - last_diag >= DIAG_INTERVAL_MS) beginDiagnostic(now);
}

enum class RequestCode : uint8_t { Accepted, Invalid, Busy, Unavailable, SaveFailed };
struct RequestResult {
  RequestCode code;
  const char* message;
};

RequestResult requestHeaterOff(const char* reason) {
  if (!can_ready)
    return {RequestCode::Unavailable, "CAN unavailable; shutdown cannot be confirmed."};
  beginStop(reason);
  if (!can_ready)
    return {RequestCode::Unavailable, "CAN abort failed; shutdown cannot be confirmed."};
  return {RequestCode::Accepted, "OFF requested. Verify the heater shuts down."};
}

RequestResult requestHeaterMode(Mode desired, uint16_t temperature, uint16_t minutes) {
  if ((desired != Mode::Heat && desired != Mode::Fan) ||
      temperature < MIN_SETPOINT_F || temperature > MAX_SETPOINT_F ||
      minutes > 65530 || minutes % 10 != 0)
    return {RequestCode::Invalid, "Temperature must be 45-99 F; timer must use 10-minute steps."};
  if (!can_ready) return {RequestCode::Unavailable, "CAN or settings unavailable."};
  if (phase == Phase::Stopping || phase == Phase::Waking)
    return {RequestCode::Busy, "Wait until the current start or shutdown finishes."};
  if (phase == Phase::Running && requested != desired)
    return {RequestCode::Busy, "Select OFF and wait for idle before changing mode."};
  if (phase == Phase::Running && desired == Mode::Heat && !controlRoomFresh(millis()))
    return {RequestCode::Busy, "Room temperature unavailable; heat cannot be updated."};
  const bool setpoint_changed = setpoint_f != temperature;
  if (setpoint_changed) {
    if (!persistHeaterSetpoint(temperature)) {
      addError("Could not save requested setpoint");
      return {RequestCode::SaveFailed, "Could not save setpoint; request not applied."};
    }
    setpoint_f = temperature;
  }
  if (phase == Phase::Running) {
    const bool timer_changed = timer_minutes != minutes;
    if (timer_changed) {
      timer_minutes = minutes;
      timer_started = millis();
    }
    if (desired == Mode::Heat && setpoint_changed) {
      beginStop("Heat setpoint changed");
      if (!can_ready)
        return {RequestCode::Unavailable, "CAN abort failed; OFF and restart cannot be confirmed."};
      pending = Mode::Heat;
      restart_heat = true;
      return {RequestCode::Accepted, timer_changed
          ? "OFF requested; heat restarts after the delay if safe. Timer restarted."
          : "OFF requested; heat restarts after the delay if safe. Timer unchanged."};
    }
    return {RequestCode::Accepted, timer_changed
        ? "Settings updated; timer restarted." : "Settings updated; timer unchanged."};
  }
  timer_minutes = minutes;
  pending = desired;
  requested = Mode::Off;
  clearQueue();
  if (!abortPendingTransmit()) {
    can_ready = false;
    pending = Mode::Off;
    addError("MCP2515 transmit abort failed before start; heater state is unknown");
    return {RequestCode::Unavailable, "CAN abort failed; heater start cancelled."};
  }
  off_transmitted = false;
  intake_valid = false;
  diag = Diag::Idle;
  alive_seen = false;
  status_seen = false;
  phase = Phase::Waking;
  phase_started = millis();
  last_heartbeat = phase_started - HEARTBEAT_MS;
  last_command = phase_started - COMMAND_MS;
  last_wake = phase_started;
  last_diag = phase_started - DIAG_INTERVAL_MS;
  if (!enqueueWake()) {
    failAndStop("CAN queue full during wake-up");
    return {RequestCode::Unavailable, "Wake-up failed."};
  }
  return {RequestCode::Accepted,
          "Starting: waiting for idle and, for heat, a valid room reading and OFF delay."};
}

uint8_t readRegister(uint8_t address) {
  SPI.beginTransaction(SPISettings(SPI_HZ, MSBFIRST, SPI_MODE0));
  digitalWrite(CAN_CS_PIN, LOW);
  SPI.transfer(0x03);
  SPI.transfer(address);
  uint8_t value = SPI.transfer(0);
  digitalWrite(CAN_CS_PIN, HIGH);
  SPI.endTransaction();
  return value;
}

void modifyRegister(uint8_t address, uint8_t mask, uint8_t value) {
  SPI.beginTransaction(SPISettings(SPI_HZ, MSBFIRST, SPI_MODE0));
  digitalWrite(CAN_CS_PIN, LOW);
  SPI.transfer(0x05);
  SPI.transfer(address);
  SPI.transfer(mask);
  SPI.transfer(value);
  digitalWrite(CAN_CS_PIN, HIGH);
  SPI.endTransaction();
}

