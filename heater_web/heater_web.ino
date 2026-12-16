#include <Arduino.h>
#include <Preferences.h>
#include <SPI.h>
#include <WebServer.h>
#include <WiFi.h>
#include <mcp2515.h>
#include <new>

#include "../hardware_config.h"

namespace {

constexpr uint32_t SPI_HZ = 10000000;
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
constexpr size_t FRAME_CAPACITY = 100;
constexpr size_t ERROR_CAPACITY = 12;
constexpr size_t CAPTURE_CAPACITY = 2048;
constexpr size_t CAPTURE_BATCH = 32;
constexpr size_t CAPTURE_HEAP_RESERVE = 65536;

enum class Mode : uint8_t { Off, Fan, Heat };
enum class Phase : uint8_t { Idle, Waking, Running, Stopping };
enum class Diag : uint8_t { Idle, First, Consecutive };
enum class CaptureMode : uint8_t { None, Device, Browser };
enum class CaptureStop : uint8_t { None, User, Full, CounterLimit };

struct FrameEntry {
  can_frame frame;
  uint32_t time;
  bool tx;
};

struct ErrorEntry {
  uint32_t time;
  char text[112];
};

struct WebSettings {
  uint32_t version;
  char ssid[33];
  char password[64];
  uint8_t celsius;
};

MCP2515 can(CAN_CS_PIN, SPI_HZ, &SPI);
WebServer server(80);
Preferences settings;
WebSettings web_settings = {1, "Heater", "abcdefgh", 0};
bool ap_restart_pending = false;
uint32_t ap_restart_at = 0;
bool settings_ready = false;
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
uint32_t last_error_poll = 0;
uint8_t last_error_flags = 0;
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
FrameEntry frames[FRAME_CAPACITY] = {};
size_t frame_head = 0;
size_t frame_count = 0;
uint32_t frame_total = 0;
FrameEntry* capture_frames = nullptr;
CaptureMode capture_mode = CaptureMode::None;
CaptureStop capture_stop = CaptureStop::None;
bool capture_active = false;
bool capture_error_check_pending = false;
uint32_t capture_id = 0;
uint32_t capture_started = 0;
uint32_t capture_total = 0;
uint32_t capture_overflows = 0;
size_t capture_head = 0;
size_t capture_count = 0;
ErrorEntry errors[ERROR_CAPACITY] = {};
size_t error_head = 0;
size_t error_count = 0;

uint8_t readRegister(uint8_t address);
void modifyRegister(uint8_t address, uint8_t mask, uint8_t value);

void addError(const char* message) {
  Serial.printf("ERROR: %s\n", message);
  size_t index = (error_head + error_count) % ERROR_CAPACITY;
  if (error_count == ERROR_CAPACITY) {
    index = error_head;
    error_head = (error_head + 1) % ERROR_CAPACITY;
  } else {
    ++error_count;
  }
  errors[index].time = millis();
  snprintf(errors[index].text, sizeof(errors[index].text), "%s", message);
}

void stopCapture(CaptureStop reason) {
  capture_active = false;
  capture_stop = reason;
  capture_error_check_pending = true;
}

void rememberFrame(const can_frame& frame, bool tx) {
  const uint32_t now = millis();
  size_t index = (frame_head + frame_count) % FRAME_CAPACITY;
  if (frame_count == FRAME_CAPACITY) {
    index = frame_head;
    frame_head = (frame_head + 1) % FRAME_CAPACITY;
  } else {
    ++frame_count;
  }
  frames[index] = {frame, now, tx};
  ++frame_total;
  if (!capture_active) return;
  index = (capture_head + capture_count) % CAPTURE_CAPACITY;
  if (capture_count == CAPTURE_CAPACITY) {
    index = capture_head;
    capture_head = (capture_head + 1) % CAPTURE_CAPACITY;
  } else {
    ++capture_count;
  }
  capture_frames[index] = {frame, now, tx};
  ++capture_total;
  if (capture_mode == CaptureMode::Device && capture_count == CAPTURE_CAPACITY) {
    stopCapture(CaptureStop::Full);
  } else if (capture_total == INT32_MAX) {
    stopCapture(CaptureStop::CounterLimit);
  }
}

bool fresh(uint32_t now, uint32_t then, uint32_t limit) {
  return static_cast<uint32_t>(now - then) < limit;
}

bool heaterFresh(uint32_t now) {
  return status_seen && alive_seen && fresh(now, last_status, HEATER_STALE_MS) &&
         fresh(now, last_alive, HEATER_STALE_MS);
}

bool intakeFresh(uint32_t now) {
  return intake_valid && fresh(now, last_intake, TEMP_STALE_MS);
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
    if (!intakeFresh(millis())) return false;
    const int32_t setpoint_c10 = (static_cast<int32_t>(setpoint_f) - 32) * 50;
    const uint16_t setpoint_raw = static_cast<uint16_t>((setpoint_c10 + 4) / 9);
    // FD01 is hundredths of a degree with a 50 C offset; use the
    // experimentally observed 3 C intake correction for the room word.
    const uint16_t room = static_cast<uint16_t>((intake_hundredths + 5) / 10 - 30);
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
  MCP2515::ERROR result = can.sendMessage(MCP2515::TXB0, &tx_queue[tx_head]);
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
  for (unsigned i = 0; i < 32 && can.readMessage(&frame) == MCP2515::ERROR_OK; ++i) {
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
      (mode == Mode::Heat && !intakeFresh(millis()))) {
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
               (intakeFresh(now) && off_transmitted &&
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
    } else if (requested == Mode::Heat && !intakeFresh(now)) {
      failAndStop("Intake temperature stale or unavailable; attempting OFF");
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
         state != 0x08 && state != 0x09) || !intakeFresh(now))) {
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
      if (can.getErrorFlags() & MCP2515::EFLG_TXBO) {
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
      const uint16_t room = intakeFresh(now)
          ? static_cast<uint16_t>((intake_hundredths + 5) / 10 - 30) : 0xFFFE;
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
  if (phase != Phase::Stopping && heaterFresh(now) && diag == Diag::Idle &&
      now - last_diag >= DIAG_INTERVAL_MS) beginDiagnostic(now);
}

const char* modeName() {
  if (!can_ready) return "CAN unavailable";
  if (!heaterFresh(millis())) return "Unknown";
  if (fault != 0 || state == 0x0B) return "Fault";
  if (phase == Phase::Stopping) return "Shutting down";
  if (phase == Phase::Waking) return "Starting";
  if (state == 0x01 || (state == 0x03 && (substate & 0x08))) return "Shutting down";
  if (state == 0x09) return "Heating";
  if (state == 0x21) return "Fan";
  if (state == 0x02 || state == 0x08) return "Starting";
  if (state == 0x03) return "Idle";
  return "Unknown";
}

const char* shutdownStatus(uint32_t now) {
  if (!can_ready || !heaterFresh(now))
    return phase == Phase::Stopping ? "OFF requested; heater status unknown" : "Heater status unknown";
  if (fault != 0 || state == 0x0B) return "Fault reported; shutdown unconfirmed";
  if (state == 0x03 && (substate & 0x08)) return "Cooling down (heater reported)";
  if (phase == Phase::Stopping) return "OFF requested; awaiting heater";
  if (phase == Phase::Idle && state == 0x03 && substate == 0) return "Idle reported";
  if (phase == Phase::Idle) return "Shutdown unconfirmed";
  return "Not requested";
}

const char INDEX_HTML[] PROGMEM = R"HTML(<!doctype html>
<html><head><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Heater control</title><style>
*{box-sizing:border-box}body{font:16px system-ui;background:#111827;color:#eee;max-width:900px;margin:auto;padding:clamp(12px,3vw,24px)}
.card{background:#1f2937;padding:clamp(12px,3vw,20px);border-radius:12px;margin:12px 0}
.row{display:flex;justify-content:space-between;gap:12px;padding:6px}.row span:last-child{text-align:right}
.field{display:flex;align-items:center;justify-content:space-between;gap:12px;flex-wrap:wrap;margin:12px 0}
.field input{width:min(100%,220px)}.buttons{display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:8px}
.timer-control,.temp-control{display:flex;width:min(100%,220px)}.timer-control input,.temp-control input{width:100%;min-width:0;border-radius:6px 0 0 6px}
#temp{-moz-appearance:textfield;appearance:textfield}#temp::-webkit-inner-spin-button,#temp::-webkit-outer-spin-button{-webkit-appearance:none;margin:0}
.timer-arrows{display:flex;flex-direction:column}.timer-arrows button{min-height:22px;padding:0 12px;line-height:20px;border-radius:0}
.timer-arrows button:first-child{border-radius:0 6px 0 0}.timer-arrows button:last-child{border-radius:0 0 6px 0}
button,select,input{font:inherit;padding:10px;border-radius:6px;min-height:44px}button{cursor:pointer}a{color:#93c5fd}
#mode{font-weight:bold;padding:6px 12px;border-radius:8px;background:#4b5563}.Heating{background:#c53030!important}
.Fan{background:#2563eb!important}.Fault,.Offline{background:#991b1b!important}.Starting{background:#b45309!important}
.warning{color:#fbbf24}#message{color:#fca5a5}.link-ok{color:#86efac}.link-bad{color:#fca5a5}
@media(max-width:480px){.buttons{grid-template-columns:1fr}.field input,.timer-control,.temp-control{width:100%}}
</style></head><body><h1>Heater control</h1>
<p class="warning">Experimental: attend the heater, vent exhaust outdoors, and keep an independent emergency stop. Disconnect the OEM controller.</p>
<div class="card"><div class="row"><span>Browser to ESP32</span><span id="browserLink" class="link-bad">Connecting</span></div>
<div class="row"><span>ESP32 to heater</span><span id="heaterLink" class="link-bad">Unknown</span></div>
<div class="row"><span>Last heater messages</span><span id="heaterAge">Unknown</span></div>
<div class="row"><span>Shutdown status</span><span id="shutdown" class="link-bad">Heater status unknown</span></div></div>
<div class="card"><div class="row"><span>Observed mode</span><span id="mode">Connecting</span></div>
<div class="row"><span>Requested</span><span id="requested">--</span></div>
<div class="row"><span>Last set temperature</span><span id="last">--</span></div>
<div class="row"><span>Heat timer</span><span id="elapsed">--</span></div>
<div class="row"><span>Intake sensor (UDS)</span><span id="intake">--</span></div>
<div class="row"><span>Heater status temperature</span><span id="statusTemp">--</span></div>
<div class="row"><span>Last CAN heat setpoint / room value</span><span id="sentHeat">Unavailable</span></div>
<div class="row"><span>Fault byte</span><span id="fault">--</span></div>
<div class="row"><span>Fault description</span><span id="faultName">--</span></div></div>
<div class="card"><div class="field"><label id="tempLabel" for="temp">Set temperature (F)</label><div class="temp-control"><input id="temp" type="number" min="45" max="99" step="any" value="70"><div class="timer-arrows"><button type="button" id="tempUp" aria-label="Increase temperature">&#9650;</button><button type="button" id="tempDown" aria-label="Decrease temperature">&#9660;</button></div></div></div>
<p id="tempHelp" hidden>Setpoints are rounded to the nearest supported increment.</p>
<div class="field"><label for="timerDisplay">Heating time limit</label><div class="timer-control"><input id="timerDisplay" type="text" value="&#8734; (no limit)" readonly><div class="timer-arrows"><button type="button" id="timerUp" aria-label="Increase time limit by 10 minutes">&#9650;</button><button type="button" id="timerDown" aria-label="Decrease time limit by 10 minutes">&#9660;</button></div></div></div>
<div class="buttons"><button id="heat">Heat / update settings</button><button id="fan">Fan only</button><button id="off">OFF</button></div>
<p id="message" role="status"></p><p>OFF is a request, not proof of shutdown. Browser disconnect does not stop the heater.</p></div>
<p>CAN heat values are from the last command accepted by the MCP2515, not proof of delivery. The room value is based on the heater intake sensor.</p>
<p><a href="/settings">Settings</a> | <a href="/capture">CAN capture</a> | <a href="/frames">Last 100 CAN messages</a> | <a href="/errors">Last 12 errors</a></p>
<script>
let initialized=false,timerMinutes=0,timerDirty=false,unit='F',refreshBusy=false;
function toF(value,fromUnit){return fromUnit==='C'?value*9/5+32:value}
function fromF(value,toUnit){return toUnit==='C'?(value-32)*5/9:value}
function displayF(value){return unit==='C'?fromF(value,unit).toFixed(1):String(Math.round(value))}
function sensorTemp(c){return (unit==='C'?c:c*9/5+32).toFixed(1)+' '+unit}
function configureTemp(next,valueF){unit=next;const input=document.querySelector('#temp');input.min=unit==='C'?'7.2':'45';input.max=unit==='C'?'37.2':'99';input.value=displayF(valueF);document.querySelector('#tempLabel').textContent='Set temperature ('+unit+')';document.querySelector('#tempHelp').hidden=unit!=='C'}
function stepTemp(direction){const input=document.querySelector('#temp');const value=Number(input.value);if(input.value===''||!Number.isFinite(value))return;const f=Math.max(45,Math.min(99,Math.round(toF(value,unit))+direction));input.value=displayF(f)}
document.querySelector('#tempUp').onclick=()=>stepTemp(1);
document.querySelector('#tempDown').onclick=()=>stepTemp(-1);
function showTimer(){document.querySelector('#timerDisplay').value=timerMinutes===0?'\u221e (no limit)':timerMinutes+' min'}
document.querySelector('#timerUp').onclick=()=>{timerMinutes=Math.min(65530,timerMinutes+10);timerDirty=true;showTimer()};
document.querySelector('#timerDown').onclick=()=>{timerMinutes=Math.max(0,timerMinutes-10);timerDirty=true;showTimer()};
async function refresh(){if(refreshBusy)return;refreshBusy=true;const controller=new AbortController();const timeout=setTimeout(()=>controller.abort(),3000);try{const r=await fetch('/api/status',{cache:'no-store',signal:controller.signal});if(!r.ok)throw Error();const s=await r.json();
const browser=document.querySelector('#browserLink');browser.textContent='Connected';browser.className='link-ok';
const heater=document.querySelector('#heaterLink');heater.textContent=s.heaterLink;heater.className=s.heaterFresh?'link-ok':'link-bad';
const age=value=>value===null?'never':value+' s ago';document.querySelector('#heaterAge').textContent='Status: '+age(s.statusAge)+'; heartbeat: '+age(s.aliveAge);
const shutdown=document.querySelector('#shutdown');shutdown.textContent=s.shutdown;shutdown.className=s.shutdown==='Idle reported'?'link-ok':!s.heaterFresh||s.shutdown==='Shutdown unconfirmed'||s.shutdown.startsWith('Fault')?'link-bad':'';
const m=document.querySelector('#mode');m.textContent=s.mode;m.className=s.mode;
document.querySelector('#requested').textContent=s.requested;
if(!initialized){configureTemp(s.unit,s.setpoint);initialized=true}
else if(s.unit!==unit){const input=document.querySelector('#temp');const value=Number(input.value);configureTemp(s.unit,input.value!==''&&Number.isFinite(value)?toF(value,unit):s.setpoint)}
document.querySelector('#last').textContent=displayF(s.setpoint)+' '+unit;
const elapsed=Math.floor(s.elapsed/60);document.querySelector('#elapsed').textContent=s.runningHeat?(elapsed+' min elapsed'+(s.timer?' / '+s.timer+' min limit':' / no limit')):'Not running';
document.querySelector('#intake').textContent=s.intake===null?'Unavailable / stale':sensorTemp(s.intake);
document.querySelector('#statusTemp').textContent=s.statusTemp===null?'Unavailable':sensorTemp(s.statusTemp)+' ('+(s.heating?'controller value / echo':'heater status')+')';
document.querySelector('#sentHeat').textContent=s.sentHeatSetpoint===null||s.sentHeatRoom===null?'Unavailable':sensorTemp(s.sentHeatSetpoint)+' / '+sensorTemp(s.sentHeatRoom);
document.querySelector('#fault').textContent=s.heaterFresh?s.fault:'Unavailable';
document.querySelector('#faultName').textContent=s.faultName;
if(!timerDirty){timerMinutes=s.timer;showTimer()}
}catch(e){const browser=document.querySelector('#browserLink');browser.textContent='Connection lost';browser.className='link-bad';const heater=document.querySelector('#heaterLink');heater.textContent='Unknown';heater.className='link-bad';document.querySelector('#heaterAge').textContent='Unknown';const shutdown=document.querySelector('#shutdown');shutdown.textContent='Heater status unknown';shutdown.className='link-bad';document.querySelector('#mode').textContent='Unknown';document.querySelector('#mode').className='Offline';document.querySelector('#requested').textContent='Unknown';document.querySelector('#elapsed').textContent='Unknown';document.querySelector('#intake').textContent='Unavailable';document.querySelector('#statusTemp').textContent='Unavailable';document.querySelector('#sentHeat').textContent='Unavailable';document.querySelector('#fault').textContent='Unavailable';document.querySelector('#faultName').textContent='unk'}finally{clearTimeout(timeout);refreshBusy=false}}
async function action(mode){const input=document.querySelector('#temp');const value=Number(input.value);if(mode!=='off'&&(input.value===''||!Number.isFinite(value)||value<Number(input.min)||value>Number(input.max))){document.querySelector('#message').textContent='Error: temperature must be between '+input.min+' and '+input.max+' '+unit+'.';return}
const submittedTimer=timerMinutes;const updateTimer=timerDirty&&mode!=='off';const body=new URLSearchParams({mode,temperature:Math.round(toF(value,unit))});if(updateTimer)body.set('timer',submittedTimer);
try{const r=await fetch('/api/control',{method:'POST',body});const s=await r.json();document.querySelector('#message').textContent=s.message;if(!r.ok)document.querySelector('#message').textContent='Error: '+s.message;else if(updateTimer&&timerMinutes===submittedTimer)timerDirty=false;refresh()}
catch(e){document.querySelector('#message').textContent='Request failed. Heater state is unknown.'}}
for(const m of ['heat','fan','off'])document.querySelector('#'+m).onclick=()=>action(m);
refresh();setInterval(refresh,1000);
</script></body></html>)HTML";

#include "capture_page.h"

const char SETTINGS_HTML[] PROGMEM = R"HTML(<!doctype html>
<html><head><meta name="viewport" content="width=device-width,initial-scale=1"><title>Heater settings</title>
<style>*{box-sizing:border-box}body{font:16px system-ui;background:#111827;color:#eee;max-width:700px;margin:auto;padding:clamp(12px,3vw,24px)}
form{background:#1f2937;padding:clamp(12px,3vw,20px);border-radius:12px}label{display:block;margin:16px 0 6px}
input,select,button{font:inherit;padding:10px;border-radius:6px;min-height:44px;max-width:100%}input,select{width:100%}
button{cursor:pointer;margin-top:20px}a{color:#93c5fd}#message{color:#fbbf24}</style></head>
<body><h1>Settings</h1><form id="settings">
<label for="unit">Temperature units</label><select id="unit"><option value="F">Fahrenheit</option><option value="C">Celsius</option></select>
<label for="ssid">Wi-Fi network name (SSID)</label><input id="ssid" required maxlength="32" autocomplete="off">
<label for="password">New Wi-Fi password</label><input id="password" type="password" minlength="8" maxlength="63" autocomplete="new-password" placeholder="Leave blank to keep current password">
<p>Wi-Fi changes disconnect this browser. Change Wi-Fi only while the controller is idle; then reconnect to the saved network.</p>
<button id="save" type="submit" disabled>Save settings</button><p id="message" role="status">Loading...</p></form><p><a href="/">Back to controls</a></p>
<script>
async function load(){try{const r=await fetch('/api/settings',{cache:'no-store'});if(!r.ok)throw Error();const s=await r.json();document.querySelector('#unit').value=s.unit;document.querySelector('#ssid').value=s.ssid;document.querySelector('#save').disabled=false;document.querySelector('#message').textContent=''}catch(e){document.querySelector('#message').textContent='Unable to load settings.'}}
document.querySelector('#settings').onsubmit=async e=>{e.preventDefault();const button=document.querySelector('#save');button.disabled=true;const body=new URLSearchParams({unit:document.querySelector('#unit').value,ssid:document.querySelector('#ssid').value,password:document.querySelector('#password').value});try{const r=await fetch('/api/settings',{method:'POST',body});const s=await r.json();document.querySelector('#message').textContent=(r.ok?'':'Error: ')+s.message;if(r.ok)document.querySelector('#password').value=''}catch(err){document.querySelector('#message').textContent='Request failed. Reconnect and check settings.'}finally{button.disabled=false}};
load();
</script></body></html>)HTML";

const char LIST_HTML[] PROGMEM = R"HTML(<!doctype html>
<html><head><meta name="viewport" content="width=device-width,initial-scale=1"><title>Heater log</title>
<style>*{box-sizing:border-box}body{font:16px system-ui;background:#111827;color:#eee;max-width:1100px;margin:auto;padding:clamp(12px,3vw,24px)}
pre{white-space:pre-wrap;overflow-wrap:anywhere;background:#1f2937;padding:16px}a{color:#93c5fd}</style></head>
<body><h1 id="title"></h1><p>RAM only; cleared on reset. CAN TX means accepted by the controller, not confirmed delivered.</p>
<pre id="log">Loading...</pre><a href="/">Back to controls</a>
<script>const errors=location.pathname==='/errors';document.querySelector('#title').textContent=errors?'Last 12 errors':'Last 100 CAN messages';
async function refresh(){try{const r=await fetch(errors?'/api/errors':'/api/frames',{cache:'no-store'});if(!r.ok)throw Error();document.querySelector('#log').textContent=await r.text()}catch(e){document.querySelector('#log').textContent='Unable to load log'}}
refresh();setInterval(refresh,2000);</script></body></html>)HTML";

void sendStatus() {
  const uint32_t now = millis();
  char intake[24] = "null";
  char status_temperature[24] = "null";
  char sent_heat_setpoint[24] = "null";
  char sent_heat_room[24] = "null";
  char status_age[16] = "null";
  char alive_age[16] = "null";
  if (status_seen) snprintf(status_age, sizeof(status_age), "%lu", static_cast<unsigned long>((now - last_status) / 1000));
  if (alive_seen) snprintf(alive_age, sizeof(alive_age), "%lu", static_cast<unsigned long>((now - last_alive) / 1000));
  const bool heater_fresh = can_ready && heaterFresh(now);
  const char* heater_link = !can_ready ? "CAN unavailable" : heater_fresh ? "Receiving" : "No recent heater messages";
  if (heater_fresh && intakeFresh(now)) snprintf(intake, sizeof(intake), "%.2f", intake_hundredths / 100.0 - 50.0);
  if (status_seen && heaterFresh(now) && status_temp != 0xFFFE && status_temp != 0xFFFF)
    snprintf(status_temperature, sizeof(status_temperature), "%.1f", status_temp / 10.0 - 50.0);
  if (last_command_sent && fresh(now, last_command_sent_at, HEATER_STALE_MS) &&
      last_sent_command.can_dlc == 8 && last_sent_command.data[1] == 5) {
    const uint16_t setpoint_raw = last_sent_command.data[2] |
        (static_cast<uint16_t>(last_sent_command.data[3]) << 8);
    const uint16_t room_raw = last_sent_command.data[4] |
        (static_cast<uint16_t>(last_sent_command.data[5]) << 8);
    if (setpoint_raw < 0xFFFE && room_raw < 0xFFFE) {
      snprintf(sent_heat_setpoint, sizeof(sent_heat_setpoint), "%.1f", setpoint_raw / 10.0);
      snprintf(sent_heat_room, sizeof(sent_heat_room), "%.1f", room_raw / 10.0 - 50.0);
    }
  }
  const char* demand = restart_heat ? "Heat pending" :
      phase == Phase::Waking ? (pending == Mode::Heat ? "Heat pending" : "Fan pending") :
      requested == Mode::Heat ? "Heat" : requested == Mode::Fan ? "Fan" : "Off";
  char fault_name[112] = {};
  if (!status_seen || !heaterFresh(now)) {
    snprintf(fault_name, sizeof(fault_name), "unk");
  } else if (fault == 0) {
    snprintf(fault_name, sizeof(fault_name), "%s", state == 0x0B ? "unk" : "No reported fault");
  } else {
    if (fault & 0x04) strlcat(fault_name, "Power-up lock", sizeof(fault_name));
    if (fault & 0x20) {
      if (fault_name[0]) strlcat(fault_name, "; ", sizeof(fault_name));
      strlcat(fault_name, "Flame loss / fuel starvation", sizeof(fault_name));
    }
    if (fault & 0x40) {
      if (fault_name[0]) strlcat(fault_name, "; ", sizeof(fault_name));
      strlcat(fault_name, "Overtemperature / exhaust obstruction", sizeof(fault_name));
    }
    if (fault & static_cast<uint8_t>(~0x64)) {
      if (fault_name[0]) strlcat(fault_name, "; ", sizeof(fault_name));
      strlcat(fault_name, "unk", sizeof(fault_name));
    }
  }
  const bool running_heat = (phase == Phase::Running && requested == Mode::Heat) || restart_heat;
  const uint32_t elapsed = running_heat ? (now - timer_started) / 1000 : 0;
  char body[720];
  snprintf(body, sizeof(body), "{\"mode\":\"%s\",\"requested\":\"%s\",\"setpoint\":%u,"
           "\"intake\":%s,\"statusTemp\":%s,\"sentHeatSetpoint\":%s,\"sentHeatRoom\":%s,"
           "\"heating\":%s,\"fault\":\"0x%02X\",\"faultName\":\"%s\","
           "\"runningHeat\":%s,\"elapsed\":%lu,\"timer\":%u,\"unit\":\"%s\","
           "\"heaterFresh\":%s,\"heaterLink\":\"%s\",\"statusAge\":%s,\"aliveAge\":%s,\"shutdown\":\"%s\"}",
           modeName(), demand, setpoint_f, intake, status_temperature, sent_heat_setpoint, sent_heat_room,
           state == 0x09 ? "true" : "false", fault,
           fault_name, running_heat ? "true" : "false", static_cast<unsigned long>(elapsed), timer_minutes,
           web_settings.celsius ? "C" : "F", heater_fresh ? "true" : "false", heater_link,
           status_age, alive_age, shutdownStatus(now));
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", body);
}

bool parseNumber(const String& text, long minimum, long maximum, long& result) {
  if (text.length() == 0) return false;
  for (size_t i = 0; i < text.length(); ++i)
    if (text[i] < '0' || text[i] > '9') return false;
  char* end = nullptr;
  result = strtol(text.c_str(), &end, 10);
  return end != text.c_str() && *end == '\0' && result >= minimum && result <= maximum;
}

void respond(int code, const char* message) {
  String body = "{\"message\":\"";
  body += message;
  body += "\"}";
  server.send(code, "application/json", body);
}

bool validSsid(const String& ssid) {
  if (ssid.length() == 0 || ssid.length() > 32) return false;
  for (size_t i = 0; i < ssid.length(); ++i)
    if (static_cast<uint8_t>(ssid[i]) < 0x20 || static_cast<uint8_t>(ssid[i]) == 0x7F) return false;
  return true;
}

bool validPassword(const String& password) {
  if (password.length() < 8 || password.length() > 63) return false;
  for (size_t i = 0; i < password.length(); ++i)
    if (password[i] < 0x20 || password[i] > 0x7E) return false;
  return true;
}

void sendSettings() {
  if (!settings_ready) { respond(503, "Settings unavailable."); return; }
  String ssid = web_settings.ssid;
  ssid.replace("\\", "\\\\");
  ssid.replace("\"", "\\\"");
  String body = "{\"unit\":\"";
  body += web_settings.celsius ? "C" : "F";
  body += "\",\"ssid\":\"";
  body += ssid;
  body += "\"}";
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", body);
}

void updateSettings() {
  if (!settings_ready) { respond(503, "Settings unavailable."); return; }
  if (ap_restart_pending) { respond(409, "Wi-Fi change is already pending."); return; }
  const String unit = server.arg("unit");
  const String ssid = server.arg("ssid");
  const String password = server.arg("password");
  if ((unit != "F" && unit != "C") || !validSsid(ssid) ||
      (password.length() != 0 && !validPassword(password))) {
    respond(400, "Use a 1-32 byte SSID and an 8-63 character ASCII Wi-Fi password."); return;
  }
  const bool wifi_changed = ssid != web_settings.ssid ||
      (password.length() != 0 && password != web_settings.password);
  if (wifi_changed && phase != Phase::Idle) {
    respond(409, "Stop the heater and wait for idle before changing Wi-Fi."); return;
  }
  WebSettings next = web_settings;
  strlcpy(next.ssid, ssid.c_str(), sizeof(next.ssid));
  if (password.length() != 0) strlcpy(next.password, password.c_str(), sizeof(next.password));
  next.celsius = unit == "C" ? 1 : 0;
  if (wifi_changed || next.celsius != web_settings.celsius) {
    if (settings.putBytes("web-config", &next, sizeof(next)) != sizeof(next)) {
      addError("Could not save web settings");
      respond(500, "Could not save settings; changes not applied."); return;
    }
    web_settings = next;
  }
  if (wifi_changed) {
    ap_restart_pending = true;
    ap_restart_at = millis();
    respond(200, "Settings saved. Reconnect to the new Wi-Fi network.");
  } else {
    respond(200, "Settings saved.");
  }
}

void control() {
  const String mode = server.arg("mode");
  if (mode == "off") {
    if (!can_ready) { respond(503, "CAN unavailable; shutdown cannot be confirmed."); return; }
    beginStop("Web OFF request");
    if (!can_ready) { respond(503, "CAN abort failed; shutdown cannot be confirmed."); return; }
    respond(200, "OFF requested. Verify the heater shuts down.");
    return;
  }
  if (mode != "fan" && mode != "heat") { respond(400, "Invalid mode."); return; }
  if (ap_restart_pending) { respond(409, "Wait for Wi-Fi to restart."); return; }
  long temperature = 0;
  long minutes = timer_minutes;
  if (!parseNumber(server.arg("temperature"), MIN_SETPOINT_F, MAX_SETPOINT_F, temperature) ||
      (server.hasArg("timer") && !parseNumber(server.arg("timer"), 0, 65530, minutes)) ||
      minutes % 10 != 0) {
    respond(400, "Temperature must be 45-99 F; timer must use 10-minute steps."); return;
  }
  if (!can_ready || !settings_ready) { respond(503, "CAN or settings unavailable."); return; }
  if (phase == Phase::Stopping || phase == Phase::Waking) {
    respond(409, "Wait until the current start or shutdown finishes."); return;
  }
  const Mode desired = mode == "heat" ? Mode::Heat : Mode::Fan;
  if (phase == Phase::Running && requested != desired) {
    respond(409, "Select OFF and wait for idle before changing mode."); return;
  }
  if (phase == Phase::Running && desired == Mode::Heat && !intakeFresh(millis())) {
    respond(409, "Intake temperature unavailable; heat cannot be updated."); return;
  }
  const bool setpoint_changed = setpoint_f != temperature;
  if (setpoint_changed) {
    if (settings.putUShort("setpoint", static_cast<uint16_t>(temperature)) != sizeof(uint16_t)) {
      addError("Could not save requested setpoint");
      respond(500, "Could not save setpoint; request not applied."); return;
    }
    setpoint_f = static_cast<uint16_t>(temperature);
  }
  if (phase == Phase::Running) {
    const bool timer_changed = timer_minutes != static_cast<uint16_t>(minutes);
    if (timer_changed) {
      timer_minutes = static_cast<uint16_t>(minutes);
      timer_started = millis();
    }
    if (desired == Mode::Heat && setpoint_changed) {
      beginStop("Heat setpoint changed");
      if (!can_ready) {
        respond(503, "CAN abort failed; OFF and restart cannot be confirmed."); return;
      }
      pending = Mode::Heat;
      restart_heat = true;
      respond(200, timer_changed
          ? "OFF requested; heat restarts after the delay if safe. Timer restarted."
          : "OFF requested; heat restarts after the delay if safe. Timer unchanged.");
    } else if (timer_changed) {
      respond(200, "Settings updated; timer restarted.");
    } else {
      respond(200, "Settings updated; timer unchanged.");
    }
    return;
  }
  timer_minutes = static_cast<uint16_t>(minutes);
  pending = desired;
  requested = Mode::Off;
  clearQueue();
  if (!abortPendingTransmit()) {
    can_ready = false;
    pending = Mode::Off;
    addError("MCP2515 transmit abort failed before start; heater state is unknown");
    respond(503, "CAN abort failed; heater start cancelled."); return;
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
  if (!enqueueWake()) { failAndStop("CAN queue full during wake-up"); respond(503, "Wake-up failed."); return; }
  respond(200, "Starting: waiting for idle and, for heat, a valid intake reading and OFF delay.");
}

void startCapture() {
  if (!can_ready) { respond(503, "CAN unavailable; capture cannot start."); return; }
  if (capture_frames != nullptr) {
    respond(409, "Stop and clear the previous capture before starting another."); return;
  }
  const String mode = server.arg("mode");
  if (mode != "device" && mode != "browser") { respond(400, "Invalid capture storage."); return; }
  if (ESP.getFreeHeap() < sizeof(FrameEntry) * CAPTURE_CAPACITY + CAPTURE_HEAP_RESERVE) {
    respond(503, "Insufficient free memory for capture."); return;
  }
  capture_frames = new (std::nothrow) FrameEntry[CAPTURE_CAPACITY];
  if (capture_frames == nullptr) { respond(503, "Could not allocate capture memory."); return; }
  capture_mode = mode == "device" ? CaptureMode::Device : CaptureMode::Browser;
  capture_stop = CaptureStop::None;
  capture_head = 0;
  capture_count = 0;
  capture_total = 0;
  capture_overflows = 0;
  capture_error_check_pending = false;
  uint32_t next_id;
  do { next_id = esp_random(); } while (next_id == 0 || next_id == capture_id);
  capture_id = next_id;
  capture_started = millis();
  capture_active = true;
  respond(200, "Capture started.");
}

void stopCaptureRequest() {
  if (!capture_active) { respond(409, "Capture is not running."); return; }
  stopCapture(CaptureStop::User);
  respond(200, "Capture stopped.");
}

void clearCapture() {
  if (capture_active) { respond(409, "Stop the capture before clearing it."); return; }
  if (capture_error_check_pending) { respond(409, "Wait for the final CAN error check."); return; }
  delete[] capture_frames;
  capture_frames = nullptr;
  capture_mode = CaptureMode::None;
  capture_stop = CaptureStop::None;
  capture_head = 0;
  capture_count = 0;
  capture_total = 0;
  capture_overflows = 0;
  respond(200, "Capture cleared.");
}

void sendCapture() {
  long from = 0;
  if (server.hasArg("from") && !parseNumber(server.arg("from"), 0, INT32_MAX, from)) {
    respond(400, "Invalid capture position."); return;
  }
  if (static_cast<uint32_t>(from) > capture_total) {
    respond(409, "Capture position is no longer available."); return;
  }
  const uint32_t first = capture_total - static_cast<uint32_t>(capture_count);
  uint32_t next = static_cast<uint32_t>(from) < first ? first : static_cast<uint32_t>(from);
  const uint32_t end = min(capture_total, next + static_cast<uint32_t>(CAPTURE_BATCH));
  const char* mode = capture_mode == CaptureMode::Device ? "device" :
      capture_mode == CaptureMode::Browser ? "browser" : "none";
  const char* stop = capture_stop == CaptureStop::User ? "user" :
      capture_stop == CaptureStop::Full ? "full" :
      capture_stop == CaptureStop::CounterLimit ? "counter_limit" : "none";
  static char body[4096];
  int used = snprintf(body, sizeof(body),
      "{\"id\":%lu,\"mode\":\"%s\",\"active\":%s,\"total\":%lu,\"first\":%lu,"
      "\"overflows\":%lu,\"checking\":%s,\"stop\":\"%s\",\"unit\":\"%s\",\"frames\":[",
      static_cast<unsigned long>(capture_mode == CaptureMode::None ? 0 : capture_id), mode,
      capture_active ? "true" : "false", static_cast<unsigned long>(capture_total),
      static_cast<unsigned long>(first), static_cast<unsigned long>(capture_overflows),
      capture_error_check_pending ? "true" : "false", stop, web_settings.celsius ? "C" : "F");
  if (used < 0 || static_cast<size_t>(used) >= sizeof(body)) {
    respond(500, "Could not format capture metadata."); return;
  }
  bool comma = false;
  while (next < end) {
    const FrameEntry& entry = capture_frames[(capture_head + next - first) % CAPTURE_CAPACITY];
    char data[17] = {};
    if ((entry.frame.can_id & CAN_RTR_FLAG) == 0) {
      for (uint8_t i = 0; i < entry.frame.can_dlc && i < 8; ++i)
        snprintf(data + i * 2, sizeof(data) - i * 2, "%02X", entry.frame.data[i]);
    }
    const int written = snprintf(body + used, sizeof(body) - used, "%s[%lu,%u,%lu,%u,\"%s\"]",
        comma ? "," : "", static_cast<unsigned long>(entry.time - capture_started),
        entry.tx ? 1 : 0, static_cast<unsigned long>(entry.frame.can_id),
        entry.frame.can_dlc, data);
    if (written < 0 || static_cast<size_t>(written) >= sizeof(body) - static_cast<size_t>(used)) {
      respond(500, "Could not format capture frames."); return;
    }
    used += written;
    comma = true;
    ++next;
  }
  const int written = snprintf(body + used, sizeof(body) - used, "],\"next\":%lu}",
                               static_cast<unsigned long>(next));
  if (written < 0 || static_cast<size_t>(written) >= sizeof(body) - static_cast<size_t>(used)) {
    respond(500, "Could not finish capture response."); return;
  }
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", body);
}

void sendFrames() {
  String text;
  text.reserve(FRAME_CAPACITY * 80);
  for (size_t i = 0; i < frame_count; ++i) {
    const FrameEntry& entry = frames[(frame_head + i) % FRAME_CAPACITY];
    char line[120];
    const bool extended = (entry.frame.can_id & CAN_EFF_FLAG) != 0;
    const bool remote = (entry.frame.can_id & CAN_RTR_FLAG) != 0;
    char data[25] = {};
    for (uint8_t j = 0; j < entry.frame.can_dlc && j < 8 && !remote; ++j)
      snprintf(data + j * 3, sizeof(data) - j * 3, "%02X ", entry.frame.data[j]);
    snprintf(line, sizeof(line), "+%lu ms %s ID=%lX%s%s DLC=%u %s\n",
             static_cast<unsigned long>(entry.time), entry.tx ? "TX queued" : "RX",
             static_cast<unsigned long>(entry.frame.can_id & (extended ? CAN_EFF_MASK : CAN_SFF_MASK)),
             extended ? " EXT" : "", remote ? " RTR" : "", entry.frame.can_dlc, data);
    text += line;
  }
  if (frame_count == 0) text = "No CAN messages observed.";
  server.send(200, "text/plain; charset=utf-8", text);
}

void sendErrors() {
  String text;
  for (size_t i = 0; i < error_count; ++i) {
    const ErrorEntry& entry = errors[(error_head + i) % ERROR_CAPACITY];
    text += "+";
    text += String(entry.time);
    text += " ms ";
    text += entry.text;
    text += '\n';
  }
  if (error_count == 0) text = "No errors recorded.";
  server.send(200, "text/plain; charset=utf-8", text);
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

}  // namespace

void setup() {
  Serial.begin(115200);
  settings_ready = settings.begin("heater-web", false);
  if (settings_ready) {
    if (settings.isKey("web-config")) {
      if (settings.getBytesLength("web-config") != sizeof(web_settings) ||
          settings.getBytes("web-config", &web_settings, sizeof(web_settings)) != sizeof(web_settings) ||
          web_settings.version != 1 ||
          memchr(web_settings.ssid, '\0', sizeof(web_settings.ssid)) == nullptr ||
          memchr(web_settings.password, '\0', sizeof(web_settings.password)) == nullptr ||
          web_settings.celsius > 1 || !validSsid(web_settings.ssid) ||
          !validPassword(web_settings.password)) {
        addError("Saved Wi-Fi or unit settings are invalid; access point disabled");
        return;
      }
    }
    setpoint_f = settings.getUShort("setpoint", DEFAULT_SETPOINT_F);
    if (setpoint_f < MIN_SETPOINT_F || setpoint_f > MAX_SETPOINT_F) {
      addError("Saved setpoint invalid; using 70 F");
      setpoint_f = DEFAULT_SETPOINT_F;
    }
  } else {
    addError("Persistent settings unavailable; access point disabled");
    return;
  }
  pinMode(CAN_CS_PIN, OUTPUT);
  digitalWrite(CAN_CS_PIN, HIGH);
  SPI.begin(CAN_SCK_PIN, CAN_MISO_PIN, CAN_MOSI_PIN, CAN_CS_PIN);
  if (can.reset() == MCP2515::ERROR_OK &&
      can.setBitrate(CAN_500KBPS, CAN_CRYSTAL) == MCP2515::ERROR_OK) {
    can.setNormalOneShotMode();
    can_ready = (readRegister(0x0F) & 0xE8) == 0x08 && (readRegister(0x0E) & 0xE0) == 0;
  }
  if (!can_ready) addError("MCP2515 initialization failed");
  WiFi.mode(WIFI_AP);
  if (!WiFi.softAP(web_settings.ssid, web_settings.password)) {
    addError("Access point startup failed");
    return;
  }
  server.on("/", HTTP_GET, [] { server.send_P(200, "text/html; charset=utf-8", INDEX_HTML); });
  server.on("/settings", HTTP_GET, [] { server.send_P(200, "text/html; charset=utf-8", SETTINGS_HTML); });
  server.on("/capture", HTTP_GET, [] { server.send_P(200, "text/html; charset=utf-8", CAPTURE_HTML); });
  server.on("/frames", HTTP_GET, [] { server.send_P(200, "text/html; charset=utf-8", LIST_HTML); });
  server.on("/errors", HTTP_GET, [] { server.send_P(200, "text/html; charset=utf-8", LIST_HTML); });
  server.on("/api/status", HTTP_GET, sendStatus);
  server.on("/api/settings", HTTP_GET, sendSettings);
  server.on("/api/settings", HTTP_POST, updateSettings);
  server.on("/api/control", HTTP_POST, control);
  server.on("/api/capture", HTTP_GET, sendCapture);
  server.on("/api/capture/start", HTTP_POST, startCapture);
  server.on("/api/capture/stop", HTTP_POST, stopCaptureRequest);
  server.on("/api/capture/clear", HTTP_POST, clearCapture);
  server.on("/api/frames", HTTP_GET, sendFrames);
  server.on("/api/errors", HTTP_GET, sendErrors);
  server.begin();
  Serial.printf("Heater web controller ready at http://%s/; no automatic heat start\n",
                WiFi.softAPIP().toString().c_str());
}

void loop() {
  if (can_ready) {
    receiveFrames();
    const uint32_t now = millis();
    if (capture_error_check_pending || now - last_error_poll >= (capture_active ? 20 : 250)) {
      last_error_poll = now;
      const uint8_t flags = can.getErrorFlags();
      if (flags != 0 && flags != last_error_flags) {
        char message[64];
        snprintf(message, sizeof(message), "MCP2515 error flags 0x%02X", flags);
        addError(message);
      }
      last_error_flags = flags;
      if (flags & (MCP2515::EFLG_RX0OVR | MCP2515::EFLG_RX1OVR)) {
        if (capture_active || capture_error_check_pending) ++capture_overflows;
        can.clearRXnOVRFlags();
      }
      capture_error_check_pending = false;
      if (flags & MCP2515::EFLG_TXBO) {
        if (phase == Phase::Stopping && restart_heat) {
          restart_heat = false;
          pending = Mode::Off;
          addError("CAN bus-off; setpoint restart cancelled");
        } else if (phase != Phase::Idle && phase != Phase::Stopping) {
          failAndStop("CAN bus-off; OFF delivery cannot be confirmed");
        }
      }
    }
    serviceControl(now);
    serviceTransmit(millis());
  }
  server.handleClient();
  if (ap_restart_pending && phase == Phase::Idle && millis() - ap_restart_at >= 1000) {
    ap_restart_pending = false;
    if (!WiFi.softAPdisconnect(false)) addError("Could not stop the previous access point");
    if (!WiFi.softAP(web_settings.ssid, web_settings.password))
      addError("Could not restart access point with saved settings");
  }
  delay(1);
}
