#include <Arduino.h>
#include <SPI.h>
#include <WebServer.h>
#include <WiFi.h>
#include <mcp2515.h>

#include <stdlib.h>
#include <string.h>

#include "hardware_config.h"
#include "secrets.h"

namespace {

constexpr uint8_t CAN_TX_QUEUE_CAPACITY = 32;
constexpr uint32_t CAN_SPI_CLOCK_HZ = 10000000;
constexpr uint32_t SERIAL_CONNECT_WAIT_MS = 3000;
constexpr uint32_t LISTEN_ONLY_MS = 2000;
constexpr uint32_t INIT_FALLBACK_DELAY_MS = 30000;
constexpr uint32_t HEARTBEAT_INTERVAL_MS = 100;
constexpr uint32_t COMMAND_INTERVAL_MS = 200;
constexpr uint32_t STATUS_INTERVAL_MS = 10000;
constexpr uint32_t STATUS_FRAME_INTERVAL_MS = 150;
constexpr uint32_t HEATER_TIMEOUT_MS = 5000;
constexpr uint8_t REQUIRED_IDLE_FRAMES = 3;
constexpr uint8_t WEB_LOG_CAPACITY = 64;
constexpr size_t WEB_LOG_LINE_LENGTH = 144;

constexpr uint8_t HEATER_STATE_STARTUP = 0x02;
constexpr uint8_t HEATER_STATE_IDLE = 0x03;
constexpr uint8_t HEATER_STATE_HEATING = 0x09;
constexpr uint8_t HEATER_STATE_FAULT = 0x0B;
constexpr uint8_t HEATER_STATE_FAN = 0x21;
constexpr uint8_t HEATER_STATE_STOPPING = 0x01;

enum class ControlMode : uint8_t {
  Off,
  Fan,
  Heat
};

MCP2515 canController(CAN_CS_PIN, CAN_SPI_CLOCK_HZ, &SPI);
can_frame can_tx_queue[CAN_TX_QUEUE_CAPACITY] = {};
uint8_t can_tx_queue_head = 0;
uint8_t can_tx_queue_count = 0;
WebServer server(80);
bool can_started = false;
bool probe_started = false;
bool heater_connected = false;
bool ready_for_control = false;
bool heater_idle_seen = false;
bool fallback_init_sent = false;
bool status_burst_active = false;
uint8_t consecutive_idle_frames = 0;
uint8_t status_burst_index = 0;
uint8_t status_sequence = 0;
uint8_t heater_state = 0;
uint8_t heater_substate = 0;
uint8_t heater_fault_code = 0;
uint8_t heater_status_data[8] = {};
uint8_t heater_status_length = 0;
uint16_t room_word = 0xFFFE;
int setpoint_f = 72;
ControlMode requested_mode = ControlMode::Off;
uint32_t started_at_ms = 0;
uint32_t can_started_at_ms = 0;
uint32_t last_heater_seen_ms = 0;
uint32_t last_heartbeat_ms = 0;
uint32_t last_command_ms = 0;
uint32_t last_status_ms = 0;
uint32_t last_status_frame_ms = 0;
uint32_t can_tx_errors = 0;
uint32_t last_tx_error_log_ms = 0;
uint32_t last_can_error_poll_ms = 0;
uint8_t last_can_error_flags = 0;
const char* last_can_tx_error = "none";
char web_log[WEB_LOG_CAPACITY][WEB_LOG_LINE_LENGTH] = {};
uint8_t web_log_start = 0;
uint8_t web_log_count = 0;
bool web_log_overflowed = false;

void appendWebLog(const char* level, const char* message) {
  char line[WEB_LOG_LINE_LENGTH];
  uint32_t elapsed_ms = millis() - started_at_ms;
  snprintf(line, sizeof(line), "[%lu.%03lu] %s: %s",
           static_cast<unsigned long>(elapsed_ms / 1000),
           static_cast<unsigned long>(elapsed_ms % 1000), level, message);

  uint8_t index;
  if (web_log_count < WEB_LOG_CAPACITY) {
    index = static_cast<uint8_t>((web_log_start + web_log_count) % WEB_LOG_CAPACITY);
    web_log_count++;
  } else {
    index = web_log_start;
    web_log_start = static_cast<uint8_t>((web_log_start + 1) % WEB_LOG_CAPACITY);
    web_log_overflowed = true;
  }
  snprintf(web_log[index], WEB_LOG_LINE_LENGTH, "%s", line);
}

const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!doctype html>
<html lang="en">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <meta name="theme-color" content="#111827">
  <title>Espar Heater</title>
  <style>
    :root { color-scheme: dark; font-family: system-ui, sans-serif; background: #111827; color: #f3f4f6; }
    body { max-width: 680px; margin: 0 auto; padding: 20px; }
    h1 { margin-bottom: 4px; }
    .muted { color: #9ca3af; }
    .card { background: #1f2937; border: 1px solid #374151; border-radius: 12px; padding: 16px; margin: 14px 0; }
    .row { display: flex; justify-content: space-between; gap: 12px; padding: 6px 0; }
    .value { font-weight: 650; text-align: right; }
    .controls { display: grid; grid-template-columns: repeat(3, 1fr); gap: 10px; }
    button { border: 0; border-radius: 9px; padding: 13px 10px; font-size: 1rem; font-weight: 700; color: white; background: #2563eb; }
    button[data-mode="off"] { background: #4b5563; }
    button[data-mode="fan"] { background: #0e7490; }
    button:disabled { opacity: .42; }
    label { display: block; margin: 12px 0 6px; }
    input { width: 100%; accent-color: #60a5fa; }
    .warning { color: #fbbf24; }
    #message { min-height: 1.4em; color: #fca5a5; }
    a { color: #93c5fd; }
    @media (max-width: 420px) { body { padding: 12px; } .controls { gap: 6px; } button { padding: 12px 4px; } }
  </style>
</head>
<body>
  <h1>Espar Heater</h1>
  <div class="muted">Local controller · Access point</div>
  <section class="card" aria-live="polite">
    <div class="row"><span>Controller</span><span class="value" id="phase">Connecting...</span></div>
    <div class="row"><span>Heater</span><span class="value" id="state">Unknown</span></div>
    <div class="row"><span>Flame / heat state</span><span class="value" id="flame">Unknown</span></div>
    <div class="row"><span>Fault byte (0x2C4 D3)</span><span class="value" id="fault">--</span></div>
    <div class="row"><span>Last status (0x2C4)</span><span class="value" id="raw">--</span></div>
    <div class="row"><span>CAN TX errors</span><span class="value" id="txErrors">0</span></div>
  </section>
  <section class="card">
    <label for="setpoint">Heat setpoint: <strong><span id="setpointValue">72</span> °F</strong></label>
    <input id="setpoint" type="range" min="50" max="95" value="72">
    <div class="controls">
      <button data-mode="off">OFF</button>
      <button data-mode="fan">FAN</button>
      <button data-mode="heat">HEAT</button>
    </div>
    <div id="message" role="status"></div>
    <p class="muted">Controls unlock after three consecutive IDLE status frames. OFF remains available at all times.</p>
  </section>
  <p><a href="/log">View diagnostic / failure log</a></p>
  <p class="warning">Combustion heater: use only with safe exhaust ventilation and an independent way to cut heater power. Never leave it unattended.</p>
  <script>
    const buttons = [...document.querySelectorAll('button[data-mode]')];
    const slider = document.querySelector('#setpoint');
    let sliderDirty = false;
    slider.addEventListener('input', () => {
      sliderDirty = true;
      document.querySelector('#setpointValue').textContent = slider.value;
    });
    async function refresh() {
      try {
        const response = await fetch('/api/status', {cache: 'no-store'});
        const s = await response.json();
        document.querySelector('#phase').textContent = s.phase;
        document.querySelector('#state').textContent = `${s.state} (${s.stateHex})${s.connected ? '' : ' · offline'}`;
        document.querySelector('#flame').textContent = s.flameActive ? 'Heating state active' : 'Not heating';
        document.querySelector('#fault').textContent = s.faultHex;
        document.querySelector('#raw').textContent = s.rawStatus;
        document.querySelector('#txErrors').textContent = s.canTxErrors;
        if (!sliderDirty) {
          slider.value = s.setpointF;
          document.querySelector('#setpointValue').textContent = s.setpointF;
        }
        buttons.forEach(button => button.disabled = button.dataset.mode !== 'off' && !s.ready);
      } catch (_) {
        document.querySelector('#phase').textContent = 'Connection lost';
        buttons.forEach(button => button.disabled = button.dataset.mode !== 'off');
      }
    }
    buttons.forEach(button => button.addEventListener('click', async () => {
      try {
        const body = new URLSearchParams({mode: button.dataset.mode, setpointF: slider.value});
        const response = await fetch('/api/control', {method: 'POST', body});
        const result = await response.json();
        document.querySelector('#message').textContent = result.error || '';
        if (response.ok && button.dataset.mode === 'heat') sliderDirty = false;
        refresh();
      } catch (_) {
        document.querySelector('#message').textContent = 'Could not reach the controller.';
      }
    }));
    refresh();
    setInterval(refresh, 1000);
  </script>
</body>
</html>
)rawliteral";

const char LOG_HTML[] PROGMEM = R"rawliteral(
<!doctype html>
<html lang="en">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <meta name="theme-color" content="#111827">
  <title>Controller diagnostic log</title>
  <style>
    :root { color-scheme: dark; font-family: system-ui, sans-serif; background: #111827; color: #f3f4f6; }
    body { max-width: 900px; margin: 0 auto; padding: 20px; }
    a { color: #93c5fd; }
    button { border: 0; border-radius: 9px; padding: 11px 14px; margin: 8px 8px 8px 0; color: white; background: #2563eb; font-size: 1rem; }
    textarea { box-sizing: border-box; width: 100%; min-height: 65vh; padding: 12px; color: #e5e7eb; background: #030712; border: 1px solid #4b5563; border-radius: 8px; font: 0.85rem/1.4 monospace; white-space: pre; }
    .muted { color: #9ca3af; }
  </style>
</head>
<body>
  <h1>Diagnostic / failure log</h1>
  <p class="muted">RAM-only log; cleared on reset. The newest 64 events are retained. Copy this text and paste it into your support request.</p>
  <button id="refresh">Refresh log</button>
  <button id="copy">Copy log</button>
  <span id="message" role="status"></span>
  <textarea id="log" readonly spellcheck="false" aria-label="Diagnostic log"></textarea>
  <p><a href="/">Back to heater controls</a></p>
  <script>
    const logArea = document.querySelector('#log');
    const message = document.querySelector('#message');
    async function refreshLog() {
      try {
        const response = await fetch('/api/log', {cache: 'no-store'});
        if (!response.ok) throw new Error('HTTP ' + response.status);
        logArea.value = await response.text();
        message.textContent = 'Log refreshed.';
      } catch (error) {
        message.textContent = 'Could not load log: ' + error.message;
      }
    }
    document.querySelector('#refresh').addEventListener('click', refreshLog);
    document.querySelector('#copy').addEventListener('click', async () => {
      logArea.focus();
      logArea.select();
      logArea.setSelectionRange(0, logArea.value.length);
      try {
        await navigator.clipboard.writeText(logArea.value);
        message.textContent = 'Log copied.';
      } catch (_) {
        message.textContent = document.execCommand('copy')
          ? 'Log copied.' : 'Copy unavailable; select the log and copy it manually.';
      }
    });
    refreshLog();
  </script>
</body>
</html>
)rawliteral";

const char* modeName(ControlMode mode) {
  switch (mode) {
    case ControlMode::Fan: return "FAN";
    case ControlMode::Heat: return "HEAT";
    default: return "OFF";
  }
}

const char* heaterStateName() {
  if (heater_state == HEATER_STATE_IDLE && (heater_substate & 0x08) != 0 &&
      heater_fault_code == 0) {
    return "COOLDOWN";
  }
  switch (heater_state) {
    case HEATER_STATE_STOPPING: return "STOPPING";
    case HEATER_STATE_STARTUP: return "STARTUP";
    case HEATER_STATE_IDLE: return "IDLE";
    case HEATER_STATE_HEATING: return "HEATING";
    case HEATER_STATE_FAULT: return "FAULT";
    case HEATER_STATE_FAN: return "FAN";
    default: return "UNKNOWN";
  }
}

const char* startupPhaseName() {
  if (!can_started) return "CAN unavailable";
  if (!probe_started) return "Listening";
  if (ready_for_control && heater_connected) return "Ready";
  if (fallback_init_sent && !heater_idle_seen) return "Init sent; waiting for IDLE";
  if (!heater_connected) return "Waiting for heater";
  if (heater_state == HEATER_STATE_STARTUP) return "Heater starting";
  if (heater_state == HEATER_STATE_FAULT) return "Heater fault";
  if ((heater_fault_code & 0x04) != 0) return "Power-up lock; controls disabled";
  if (heater_fault_code != 0) return "Fault code; controls disabled";
  if (heater_state == HEATER_STATE_IDLE && (heater_substate & 0x08) != 0) {
    return "Cooldown; controls disabled";
  }
  return "Waiting for stable IDLE";
}

void sendJsonError(int status, const char* message) {
  char body[160];
  snprintf(body, sizeof(body), "{\"error\":\"%s\"}", message);
  server.send(status, "application/json", body);
}

bool parseSetpoint(const String& text, int& value) {
  if (text.length() == 0) return false;
  char* end = nullptr;
  long parsed = strtol(text.c_str(), &end, 10);
  if (end == text.c_str() || *end != '\0' || parsed < 50 || parsed > 95) return false;
  value = static_cast<int>(parsed);
  return true;
}

uint16_t fahrenheitToCan(int fahrenheit) {
  float celsiusTimesTen = (fahrenheit - 32.0f) * 50.0f / 9.0f;
  return static_cast<uint16_t>(celsiusTimesTen + 0.5f);
}

const char* canErrorName(MCP2515::ERROR error) {
  switch (error) {
    case MCP2515::ERROR_OK: return "ERROR_OK";
    case MCP2515::ERROR_FAIL: return "ERROR_FAIL";
    case MCP2515::ERROR_ALLTXBUSY: return "ERROR_ALLTXBUSY";
    case MCP2515::ERROR_FAILINIT: return "ERROR_FAILINIT";
    case MCP2515::ERROR_FAILTX: return "ERROR_FAILTX";
    case MCP2515::ERROR_NOMSG: return "ERROR_NOMSG";
  }
  return "ERROR_UNKNOWN";
}

void recordCanTxError(const char* error) {
  can_tx_errors++;
  last_can_tx_error = error;
  uint32_t now = millis();
  if (now - last_tx_error_log_ms >= 1000) {
    Serial.printf("CAN transmit failed: %s (%lu total)\n",
                  error, static_cast<unsigned long>(can_tx_errors));
    char message[96];
    snprintf(message, sizeof(message), "Transmit failed: %s (total=%lu)",
             error, static_cast<unsigned long>(can_tx_errors));
    appendWebLog("ERROR", message);
    last_tx_error_log_ms = now;
  }
}

void sendCanFrame(uint32_t identifier, const uint8_t* data, uint8_t length) {
  if (length > CAN_MAX_DLEN || can_tx_queue_count >= CAN_TX_QUEUE_CAPACITY) {
    recordCanTxError(length > CAN_MAX_DLEN ? "invalid_dlc" : "tx_queue_full");
    return;
  }

  uint8_t tail = static_cast<uint8_t>(
      (can_tx_queue_head + can_tx_queue_count) % CAN_TX_QUEUE_CAPACITY);
  can_frame& frame = can_tx_queue[tail];
  frame.can_id = identifier;
  frame.can_dlc = length;
  memcpy(frame.data, data, length);
  can_tx_queue_count++;
}

void serviceCanTransmit() {
  if (!can_started || can_tx_queue_count == 0) return;

  MCP2515::ERROR result = canController.sendMessage(&can_tx_queue[can_tx_queue_head]);
  if (result == MCP2515::ERROR_ALLTXBUSY) return;
  if (result != MCP2515::ERROR_OK) {
    recordCanTxError(canErrorName(result));
  }

  can_tx_queue_head = static_cast<uint8_t>(
      (can_tx_queue_head + 1) % CAN_TX_QUEUE_CAPACITY);
  can_tx_queue_count--;
}

void handleCanErrors() {
  uint8_t error_flags = canController.getErrorFlags();
  if (error_flags != last_can_error_flags) {
    if (error_flags != 0) {
      Serial.printf("MCP2515 CAN error flags: 0x%02X\n", error_flags);
      char message[64];
      snprintf(message, sizeof(message), "MCP2515 CAN error flags changed to 0x%02X",
               error_flags);
      appendWebLog("ERROR", message);
    }
    last_can_error_flags = error_flags;
  }
  if ((error_flags & (MCP2515::EFLG_RX0OVR | MCP2515::EFLG_RX1OVR)) != 0) {
    canController.clearRXnOVRFlags();
  }
}

void sendControllerHeartbeat() {
  static const uint8_t payload[] = {0x0D, 0x10, 0x82, 0xB6, 0x09, 0x20, 0x70, 0x00};
  sendCanFrame(0x60D, payload, sizeof(payload));
}

void sendInitBurst() {
  static const uint8_t d5c[] = {0x1E, 0x00, 0x1E, 0x00, 0, 0, 0, 0};
  static const uint8_t d5d[] = {0, 0, 0, 0, 0, 0, 0xFE, 0xFF};
  static const uint8_t d5e[] = {0, 0, 0, 0, 0, 0, 0, 0};
  static const uint8_t d62[] = {0x12, 0, 0, 0, 0, 0, 0, 0xF1};
  static const uint8_t d63[] = {0x32, 0x01, 0x01, 0, 0, 0, 0, 0};
  static const uint8_t d64[] = {0x3C, 0, 0x05, 0, 0xC8, 0, 0xFF, 0x03};
  static const uint8_t d66[] = {0, 0, 0, 0, 0, 0, 0, 0};
  static const uint8_t d67[] = {0xBE, 0x3E, 0x27, 0, 0x01, 0x1E, 0, 0};
  static const uint8_t d6d[] = {0x12, 0, 0, 0, 0, 0, 0, 0xF0};
  static const uint8_t d10a[] = {0x10, 0, 0x01, 0x20, 0x10, 0x01, 0, 0};

  sendCanFrame(0x5C, d5c, sizeof(d5c));
  sendCanFrame(0x5F, d5c, sizeof(d5c));
  sendCanFrame(0x62, d62, sizeof(d62));
  sendCanFrame(0x63, d63, sizeof(d63));
  sendCanFrame(0x66, d66, sizeof(d66));
  sendCanFrame(0x6D, d6d, sizeof(d6d));
  sendCanFrame(0x10A, d10a, 6);
  sendCanFrame(0x5D, d5d, sizeof(d5d));
  sendCanFrame(0x5E, d5e, sizeof(d5e));
  sendCanFrame(0x60, d5d, sizeof(d5d));
  sendCanFrame(0x61, d5e, sizeof(d5e));
  sendCanFrame(0x64, d64, sizeof(d64));
  sendCanFrame(0x67, d67, sizeof(d67));
  sendCanFrame(0x68, d67, sizeof(d67));
  sendCanFrame(0x69, d67, sizeof(d67));
  sendCanFrame(0x6A, d67, sizeof(d67));
  sendCanFrame(0x6B, d67, sizeof(d67));
  sendCanFrame(0x6C, d67, sizeof(d67));
}

void sendCommandGroup() {
  bool permit_control = ready_for_control && heater_connected &&
                        heater_state != HEATER_STATE_FAULT &&
                        heater_fault_code == 0 &&
                        !(heater_state == HEATER_STATE_IDLE && (heater_substate & 0x08) != 0);
  ControlMode mode = permit_control ? requested_mode : ControlMode::Off;

  uint8_t command[8] = {};
  if (mode == ControlMode::Heat) {
    uint16_t setpoint = fahrenheitToCan(setpoint_f);
    command[0] = 0x01;
    command[1] = 0x05;
    command[2] = static_cast<uint8_t>(setpoint & 0xFF);
    command[3] = static_cast<uint8_t>(setpoint >> 8);
  } else if (mode == ControlMode::Fan) {
    command[0] = 0x01;
    command[1] = 0x02;
    command[2] = 0xFE;
    command[3] = 0xFF;
  } else {
    command[2] = 0xFE;
    command[3] = 0xFF;
  }
  command[4] = static_cast<uint8_t>(room_word & 0xFF);
  command[5] = static_cast<uint8_t>(room_word >> 8);
  sendCanFrame(0x54, command, sizeof(command));

  static const uint8_t config_a[] = {0x10, 0x27, 0, 0, 0, 0, 0, 0};
  static const uint8_t config_b[] = {0x10, 0x27, 0, 0, 0, 0, 0, 0};
  static const uint8_t config_c[] = {0, 0, 0xFE, 0xFF, 0xFE, 0xFF, 0, 0};
  sendCanFrame(0x55, config_a, sizeof(config_a));
  sendCanFrame(0x56, config_b, sizeof(config_b));
  sendCanFrame(0x57, config_c, sizeof(config_c));
}

void handleStatusBurst(uint32_t now) {
  if (!status_burst_active) {
    if (now - last_status_ms < STATUS_INTERVAL_MS) return;
    status_burst_active = true;
    status_burst_index = 0;
    last_status_frame_ms = now - STATUS_FRAME_INTERVAL_MS;
  }

  if (now - last_status_frame_ms < STATUS_FRAME_INTERVAL_MS) return;
  static const uint8_t sequence[] = {0x01, 0x02, 0x03};
  uint8_t payload[8] = {
      static_cast<uint8_t>(room_word & 0xFF),
      static_cast<uint8_t>(room_word >> 8),
      sequence[status_sequence],
      0, 0, 0, 0, 0};
  sendCanFrame(0x65, payload, sizeof(payload));
  last_status_frame_ms = now;
  status_burst_index++;

  if (status_burst_index >= 4) {
    status_burst_active = false;
    status_sequence = static_cast<uint8_t>((status_sequence + 1) % 3);
    last_status_ms = now;
  }
}

void updateHeaterLiveness(uint32_t now) {
  if (heater_connected && now - last_heater_seen_ms > HEATER_TIMEOUT_MS) {
    heater_connected = false;
    ready_for_control = false;
    consecutive_idle_frames = 0;
    requested_mode = ControlMode::Off;
    Serial.println("Heater communication lost; controls disabled and command set to OFF");
    appendWebLog("ERROR", "Heater communication lost (>5 seconds without a recognized frame); controls disabled and requested mode set to OFF");
  }
}

void handleStatusFrame(const can_frame& message) {
  bool had_status = heater_status_length > 0;
  uint8_t previous_state = heater_state;
  uint8_t previous_substate = heater_substate;
  uint8_t previous_fault = heater_fault_code;
  bool was_ready = ready_for_control;

  heater_connected = true;
  last_heater_seen_ms = millis();
  heater_state = message.data[0];
  heater_substate = message.data[1];
  heater_fault_code = message.data[2];
  if (heater_state == HEATER_STATE_IDLE) heater_idle_seen = true;
  heater_status_length = message.can_dlc;
  memcpy(heater_status_data, message.data, sizeof(heater_status_data));

  uint16_t received_room_word = static_cast<uint16_t>(message.data[4]) |
                                (static_cast<uint16_t>(message.data[5]) << 8);
  if (received_room_word != 0xFFFE && received_room_word != 500) {
    room_word = received_room_word;
  }

  bool cooldown = heater_state == HEATER_STATE_IDLE &&
                  (heater_substate & 0x08) != 0 && heater_fault_code == 0;
  bool blocked = heater_state == HEATER_STATE_FAULT || heater_fault_code != 0;
  if (heater_state == HEATER_STATE_IDLE && !cooldown && !blocked) {
    if (consecutive_idle_frames < REQUIRED_IDLE_FRAMES) consecutive_idle_frames++;
    if (consecutive_idle_frames >= REQUIRED_IDLE_FRAMES) ready_for_control = true;
  } else {
    consecutive_idle_frames = 0;
    if (cooldown || blocked) {
      ready_for_control = false;
      requested_mode = ControlMode::Off;
    }
  }

  if (!had_status || previous_state != heater_state ||
      previous_substate != heater_substate || previous_fault != heater_fault_code) {
    char raw_status[3 * 8 + 1] = {};
    size_t offset = 0;
    for (uint8_t i = 0; i < heater_status_length && i < 8; i++) {
      int written = snprintf(raw_status + offset, sizeof(raw_status) - offset,
                             "%s%02X", i == 0 ? "" : " ", heater_status_data[i]);
      if (written < 0 || static_cast<size_t>(written) >= sizeof(raw_status) - offset) break;
      offset += static_cast<size_t>(written);
    }
    char message[128];
    snprintf(message, sizeof(message),
             "Heater status 0x2C4: %s state=0x%02X substate=0x%02X fault=0x%02X data=[%s]",
             heaterStateName(), heater_state, heater_substate, heater_fault_code, raw_status);
    appendWebLog(heater_fault_code != 0 || heater_state == HEATER_STATE_FAULT
                     ? "ERROR"
                     : "INFO",
                 message);
  }
  if (!was_ready && ready_for_control) {
    appendWebLog("INFO", "Controls ready after three consecutive valid IDLE status frames");
  } else if (was_ready && !ready_for_control) {
    appendWebLog("WARN", "Controls locked because heater is no longer in valid IDLE");
  }
}

void receiveCanFrames() {
  can_frame message = {};
  while (canController.readMessage(&message) == MCP2515::ERROR_OK) {
    if ((message.can_id & (CAN_RTR_FLAG | CAN_EFF_FLAG)) != 0) continue;
    uint32_t identifier = message.can_id & CAN_SFF_MASK;

    if (identifier == 0x2C4 && message.can_dlc >= 6) {
      handleStatusFrame(message);
    } else if (identifier == 0x625 && message.can_dlc > 0) {
      if (!heater_connected) {
        appendWebLog("INFO", "Heater presence frame received (CAN ID 0x625)");
      }
      heater_connected = true;
      last_heater_seen_ms = millis();
    }
  }
}

void handleControlRequest() {
  String mode = server.arg("mode");
  mode.toLowerCase();

  if (mode == "off") {
    bool changed = requested_mode != ControlMode::Off;
    requested_mode = ControlMode::Off;
    if (changed) appendWebLog("INFO", "OFF requested from web interface");
    server.send(200, "application/json", "{\"mode\":\"OFF\"}");
    return;
  }

  if (!ready_for_control || !heater_connected) {
    appendWebLog("WARN", "FAN/HEAT request rejected: waiting for stable heater IDLE");
    sendJsonError(409, "Wait for stable heater IDLE before selecting FAN or HEAT.");
    return;
  }
  if (heater_state == HEATER_STATE_FAULT || heater_fault_code != 0) {
    requested_mode = ControlMode::Off;
    appendWebLog("ERROR", "FAN/HEAT request rejected: heater fault or power-up lock is active");
    sendJsonError(409, "Heater fault or power-up lock is active; automatic lock clearing is disabled.");
    return;
  }
  if (heater_state == HEATER_STATE_IDLE && (heater_substate & 0x08) != 0) {
    requested_mode = ControlMode::Off;
    appendWebLog("WARN", "FAN/HEAT request rejected: heater cooldown is active");
    sendJsonError(409, "Heater cooldown is active; wait for stable IDLE.");
    return;
  }

  if (mode == "fan") {
    requested_mode = ControlMode::Fan;
    appendWebLog("INFO", "FAN requested from web interface");
    server.send(200, "application/json", "{\"mode\":\"FAN\"}");
    return;
  }

  if (mode == "heat") {
    int new_setpoint = 0;
    if (!parseSetpoint(server.arg("setpointF"), new_setpoint)) {
      appendWebLog("WARN", "HEAT request rejected: setpoint must be a whole number from 50 to 95 F");
      sendJsonError(400, "Setpoint must be a whole number from 50 to 95 F.");
      return;
    }
    setpoint_f = new_setpoint;
    requested_mode = ControlMode::Heat;
    char message[64];
    snprintf(message, sizeof(message), "HEAT requested from web interface; setpoint=%d F", setpoint_f);
    appendWebLog("INFO", message);
    server.send(200, "application/json", "{\"mode\":\"HEAT\"}");
    return;
  }

  appendWebLog("WARN", "Control request rejected: mode must be off, fan, or heat");
  sendJsonError(400, "Mode must be off, fan, or heat.");
}

void sendStatus() {
  char raw_status[3 * 8 + 1] = {};
  size_t raw_offset = 0;
  for (uint8_t i = 0; i < heater_status_length && i < 8; i++) {
    int written = snprintf(raw_status + raw_offset, sizeof(raw_status) - raw_offset,
                           "%s%02X", i == 0 ? "" : " ", heater_status_data[i]);
    if (written < 0 || static_cast<size_t>(written) >= sizeof(raw_status) - raw_offset) break;
    raw_offset += static_cast<size_t>(written);
  }
  if (heater_status_length == 0) snprintf(raw_status, sizeof(raw_status), "--");

  char body[640];
  snprintf(body, sizeof(body),
           "{\"canReady\":%s,\"phase\":\"%s\",\"connected\":%s,"
           "\"ready\":%s,\"state\":\"%s\","
           "\"stateHex\":\"0x%02X\",\"faultHex\":\"0x%02X\","
           "\"flameActive\":%s,\"rawStatus\":\"%s\","
           "\"mode\":\"%s\",\"setpointF\":%d,\"canTxErrors\":%lu,"
           "\"lastCanTxError\":\"%s\",\"uptimeSec\":%lu}",
           can_started ? "true" : "false", startupPhaseName(),
           heater_connected ? "true" : "false",
           (ready_for_control && heater_connected) ? "true" : "false",
           heaterStateName(), heater_state, heater_fault_code,
           heater_state == HEATER_STATE_HEATING ? "true" : "false",
           raw_status, modeName(requested_mode), setpoint_f,
           static_cast<unsigned long>(can_tx_errors),
           last_can_tx_error,
           static_cast<unsigned long>((millis() - started_at_ms) / 1000));
  server.send(200, "application/json", body);
}

void sendDiagnosticLog() {
  String text;
  text.reserve(WEB_LOG_CAPACITY * WEB_LOG_LINE_LENGTH + 512);
  text += "EsparWebController diagnostic log\n";
  text += "RAM-only; cleared on reset. Newest 64 events retained; timestamps are uptime.\n";
  if (web_log_overflowed) {
    text += "NOTE: older entries were dropped because the log buffer filled.\n";
  }

  char snapshot[256];
  snprintf(snapshot, sizeof(snapshot),
           "NOW uptime=%lu s phase=%s can_ready=%s heater_connected=%s "
           "controls_ready=%s state=%s(0x%02X) substate=0x%02X fault=0x%02X "
           "mode=%s setpoint=%dF can_tx_errors=%lu last_can_tx_error=%s\n\n",
           static_cast<unsigned long>((millis() - started_at_ms) / 1000),
           startupPhaseName(), can_started ? "yes" : "no",
           heater_connected ? "yes" : "no",
           (ready_for_control && heater_connected) ? "yes" : "no",
           heaterStateName(), heater_state, heater_substate, heater_fault_code,
           modeName(requested_mode), setpoint_f,
           static_cast<unsigned long>(can_tx_errors), last_can_tx_error);
  text += snapshot;

  for (uint8_t i = 0; i < web_log_count; i++) {
    uint8_t index = static_cast<uint8_t>((web_log_start + i) % WEB_LOG_CAPACITY);
    text += web_log[index];
    text += '\n';
  }
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "text/plain; charset=utf-8", text);
}

bool validApCredentials() {
  size_t password_length = strlen(AP_PASSWORD);
  return strlen(AP_SSID) > 0 && strlen(AP_SSID) <= 32 &&
         password_length >= 8 && password_length <= 63 &&
         strcmp(AP_PASSWORD, "change-this-before-flashing") != 0;
}

void startCan() {
  Serial.printf("Initializing MCP2515 SPI (SCK=%u MISO=%u MOSI=%u CS=%u INT=%u)...\n",
                CAN_SCK_PIN, CAN_MISO_PIN, CAN_MOSI_PIN, CAN_CS_PIN, CAN_INT_PIN);
  SPI.begin(CAN_SCK_PIN, CAN_MISO_PIN, CAN_MOSI_PIN, CAN_CS_PIN);
  pinMode(CAN_INT_PIN, INPUT_PULLUP);

  MCP2515::ERROR result = canController.reset();
  if (result != MCP2515::ERROR_OK) {
    Serial.printf("MCP2515 reset failed: %s\n", canErrorName(result));
    char message[80];
    snprintf(message, sizeof(message), "MCP2515 reset failed: %s", canErrorName(result));
    appendWebLog("ERROR", message);
    return;
  }
  result = canController.setBitrate(CAN_500KBPS, CAN_CRYSTAL);
  if (result != MCP2515::ERROR_OK) {
    Serial.printf("MCP2515 bitrate setup failed: %s\n", canErrorName(result));
    char message[80];
    snprintf(message, sizeof(message), "MCP2515 bitrate setup failed: %s", canErrorName(result));
    appendWebLog("ERROR", message);
    return;
  }
  result = canController.setNormalMode();
  if (result != MCP2515::ERROR_OK) {
    Serial.printf("MCP2515 normal-mode setup failed: %s\n", canErrorName(result));
    char message[80];
    snprintf(message, sizeof(message), "MCP2515 normal-mode setup failed: %s", canErrorName(result));
    appendWebLog("ERROR", message);
    return;
  }

  can_started = true;
  can_started_at_ms = millis();
  appendWebLog("INFO", "MCP2515 initialized at 500 kbps");
  Serial.printf("MCP2515 ready at 500 kbps with %u MHz oscillator; fallback init is delayed until 30 seconds without IDLE\n",
                CAN_CRYSTAL == MCP_8MHZ ? 8 : 16);
}

}  // namespace

void setup() {
  Serial.begin(115200);
  const uint32_t serial_wait_started_ms = millis();
  while (!Serial && millis() - serial_wait_started_ms < SERIAL_CONNECT_WAIT_MS) {
    delay(10);
  }
  Serial.println("Espar Web Controller booting (115200 baud)");
  Serial.flush();

  started_at_ms = millis();
  char boot_message[128];
  snprintf(boot_message, sizeof(boot_message),
           "Boot; CAN=500 kbps MCP2515_crystal=%u MHz SPI(SCK=%u MISO=%u MOSI=%u CS=%u INT=%u)",
           CAN_CRYSTAL == MCP_8MHZ ? 8 : 16,
           CAN_SCK_PIN, CAN_MISO_PIN, CAN_MOSI_PIN, CAN_CS_PIN, CAN_INT_PIN);
  appendWebLog("INFO", boot_message);
  Serial.println(boot_message);

  if (!validApCredentials()) {
    Serial.println("Invalid AP credentials. Set a unique SSID and WPA2 password in secrets.h.");
    appendWebLog("ERROR", "Invalid AP credentials; set a unique SSID and WPA2 password in secrets.h");
    while (true) delay(1000);
  }

  Serial.println("Starting Wi-Fi access point...");
  WiFi.mode(WIFI_AP);
  if (!WiFi.softAP(AP_SSID, AP_PASSWORD)) {
    Serial.println("Wi-Fi access point failed to start");
    appendWebLog("ERROR", "Wi-Fi access point failed to start");
    while (true) delay(1000);
  }
  Serial.printf("AP started: %s at http://%s/\n",
                AP_SSID, WiFi.softAPIP().toString().c_str());
  char ap_message[80];
  snprintf(ap_message, sizeof(ap_message), "Wi-Fi AP started at http://%s/",
           WiFi.softAPIP().toString().c_str());
  appendWebLog("INFO", ap_message);

  startCan();

  server.on("/", HTTP_GET, []() {
    server.send_P(200, "text/html; charset=utf-8", INDEX_HTML);
  });
  server.on("/log", HTTP_GET, []() {
    server.send_P(200, "text/html; charset=utf-8", LOG_HTML);
  });
  server.on("/api/log", HTTP_GET, sendDiagnosticLog);
  server.on("/api/status", HTTP_GET, sendStatus);
  server.on("/api/control", HTTP_POST, handleControlRequest);
  server.onNotFound([]() {
    sendJsonError(404, "Not found.");
  });
  server.begin();
  Serial.println("Web server ready; startup complete");

  last_heartbeat_ms = millis();
  last_command_ms = millis();
  last_status_ms = millis();
}

void loop() {
  server.handleClient();
  uint32_t now = millis();

  if (can_started) {
    receiveCanFrames();
    now = millis();
    updateHeaterLiveness(now);
    if (now - last_can_error_poll_ms >= 250) {
      handleCanErrors();
      last_can_error_poll_ms = now;
    }

    if (!probe_started && now - can_started_at_ms >= LISTEN_ONLY_MS) {
      probe_started = true;
      last_heartbeat_ms = now - HEARTBEAT_INTERVAL_MS;
      last_command_ms = now - COMMAND_INTERVAL_MS;
      last_status_ms = now - STATUS_INTERVAL_MS;
      Serial.println("Startup probe: sending heartbeat, IDLE/config, and status; controls wait for stable IDLE");
      appendWebLog("INFO", "Startup probe started after 2-second listen; controller traffic is now being sent");
    }

    if (probe_started) {
      now = millis();
      if (!fallback_init_sent && !heater_idle_seen &&
          now - started_at_ms >= INIT_FALLBACK_DELAY_MS) {
        sendInitBurst();
        fallback_init_sent = true;
        Serial.println("No heater IDLE seen within 30 seconds; sent one fallback init burst");
        appendWebLog("WARN", "No heater IDLE seen within 30 seconds; sent one fallback initialization burst");
      }
      if (now - last_heartbeat_ms >= HEARTBEAT_INTERVAL_MS) {
        sendControllerHeartbeat();
        last_heartbeat_ms = now;
      }
      if (now - last_command_ms >= COMMAND_INTERVAL_MS) {
        sendCommandGroup();
        last_command_ms = now;
      }
      handleStatusBurst(now);
    }
    serviceCanTransmit();
  }

  delay(1);
}
