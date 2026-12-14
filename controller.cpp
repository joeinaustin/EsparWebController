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

constexpr uint32_t CAN_SPI_CLOCK_HZ = 10000000;
constexpr uint32_t SERIAL_CONNECT_WAIT_MS = 3000;
constexpr uint32_t HEATER_TIMEOUT_MS = 5000;
constexpr uint8_t MCP2515_SPI_READ = 0x03;
constexpr uint8_t MCP2515_REG_CANSTAT = 0x0E;
constexpr uint8_t MCP2515_REG_CANCTRL = 0x0F;
constexpr uint8_t MCP2515_CANSTAT_OPMOD_MASK = 0xE0;
constexpr uint8_t MCP2515_CANCTRL_ONESHOT_MASK = 0xE8;
constexpr uint8_t MCP2515_CANCTRL_NORMAL_ONESHOT = 0x08;
constexpr uint8_t REQUIRED_IDLE_FRAMES = 3;
constexpr uint8_t WEB_LOG_CAPACITY = 64;
constexpr size_t WEB_LOG_LINE_LENGTH = 144;
constexpr uint8_t CAN_MONITOR_CAPACITY = 16;
constexpr size_t SERIAL_COMMAND_CAPACITY = 24;
constexpr uint32_t FAN_TEST_DURATION_MS = 60000;
constexpr uint32_t FAN_HEARTBEAT_INTERVAL_MS = 100;
constexpr uint32_t FAN_COMMAND_INTERVAL_MS = 200;
constexpr uint32_t FAN_STATUS_INTERVAL_MS = 10000;
constexpr uint32_t FAN_STATUS_FRAME_INTERVAL_MS = 150;
constexpr uint32_t FAN_STOP_DURATION_MS = 2000;

constexpr uint8_t HEATER_STATE_STARTUP = 0x02;
constexpr uint8_t HEATER_STATE_IDLE = 0x03;
constexpr uint8_t HEATER_STATE_HEATING = 0x09;
constexpr uint8_t HEATER_STATE_FAULT = 0x0B;
constexpr uint8_t HEATER_STATE_FAN = 0x21;
constexpr uint8_t HEATER_STATE_STOPPING = 0x01;

enum class FanTestState : uint8_t {
  Inactive,
  Running,
  Stopping
};

MCP2515 canController(CAN_CS_PIN, CAN_SPI_CLOCK_HZ, &SPI);
WebServer server(80);
bool can_started = false;
bool heater_connected = false;
bool ready_for_control = false;
bool one_shot_mode_active = false;
bool can_capture_active = false;
bool tx_step_pending_review = false;
bool tx_test_halted = false;
FanTestState fan_test_state = FanTestState::Inactive;
bool fan_stop_to_listen_only = false;
uint8_t tx_step_index = 0;
uint16_t room_word = 0xFFFE;
uint8_t consecutive_idle_frames = 0;
uint8_t heater_state = 0;
uint8_t heater_substate = 0;
uint8_t heater_fault_code = 0;
uint8_t heater_status_data[8] = {};
uint8_t heater_status_length = 0;
uint32_t started_at_ms = 0;
uint32_t last_heater_seen_ms = 0;
uint32_t last_can_error_poll_ms = 0;
uint8_t last_can_error_flags = 0;
uint32_t fan_test_started_ms = 0;
uint32_t fan_stop_started_ms = 0;
uint32_t fan_last_heartbeat_ms = 0;
uint32_t fan_last_command_ms = 0;
uint32_t fan_last_status_burst_ms = 0;
uint32_t fan_last_status_frame_ms = 0;
uint8_t fan_status_burst_index = 0;
uint8_t fan_status_sequence = 0;
uint32_t fan_heartbeat_count = 0;
uint32_t fan_command_group_count = 0;
uint32_t fan_status_frame_count = 0;
uint32_t fan_off_group_count = 0;
struct CanMonitorFrame {
  uint32_t timestamp_ms;
  uint32_t id;
  uint8_t dlc;
  uint8_t data[8];
  bool extended;
  bool remote;
};
CanMonitorFrame can_monitor_frames[CAN_MONITOR_CAPACITY] = {};
uint8_t can_monitor_start = 0;
uint8_t can_monitor_count = 0;
uint32_t can_monitor_total = 0;
char web_log[WEB_LOG_CAPACITY][WEB_LOG_LINE_LENGTH] = {};
uint8_t web_log_start = 0;
uint8_t web_log_count = 0;
bool web_log_overflowed = false;
char serial_command_buffer[SERIAL_COMMAND_CAPACITY] = {};
size_t serial_command_length = 0;
bool serial_command_overflow = false;

const char* canErrorName(MCP2515::ERROR error);

uint8_t readMcp2515Register(uint8_t address) {
  SPI.beginTransaction(SPISettings(CAN_SPI_CLOCK_HZ, MSBFIRST, SPI_MODE0));
  digitalWrite(CAN_CS_PIN, LOW);
  SPI.transfer(MCP2515_SPI_READ);
  SPI.transfer(address);
  uint8_t value = SPI.transfer(0x00);
  digitalWrite(CAN_CS_PIN, HIGH);
  SPI.endTransaction();
  return value;
}

bool enterVerifiedNormalOneShotMode() {
  MCP2515::ERROR result = canController.setNormalOneShotMode();
  uint8_t canctrl = readMcp2515Register(MCP2515_REG_CANCTRL);
  uint8_t canstat = readMcp2515Register(MCP2515_REG_CANSTAT);
  bool mode_verified =
      (canctrl & MCP2515_CANCTRL_ONESHOT_MASK) ==
          MCP2515_CANCTRL_NORMAL_ONESHOT &&
      (canstat & MCP2515_CANSTAT_OPMOD_MASK) == 0;
  Serial.printf("MCP2515 mode registers: CANCTRL=0x%02X CANSTAT=0x%02X\n",
                canctrl, canstat);
  if (!mode_verified) {
    Serial.printf("One-shot register verification failed: library=%s CANCTRL=0x%02X CANSTAT=0x%02X\n",
                  canErrorName(result), canctrl, canstat);
    return false;
  }
  if (result != MCP2515::ERROR_OK) {
    Serial.printf("Library mode verifier returned %s, but CANCTRL/CANSTAT confirm normal one-shot mode\n",
                  canErrorName(result));
  }
  return true;
}

enum class TxPayloadKind : uint8_t {
  Fixed,
  OffCommandRoomWord,
  StatusRoomWord
};

struct TxTestStep {
  uint16_t can_id;
  const char* label;
  TxPayloadKind payload_kind;
  uint8_t data[8];
};

const TxTestStep TX_TEST_STEPS[] = {
    {0x60D, "Legacy controller heartbeat",
     TxPayloadKind::Fixed, {0x0D, 0x10, 0x82, 0xB6, 0x09, 0x20, 0x70, 0x00}},
    {0x54, "OFF command",
     TxPayloadKind::OffCommandRoomWord, {0x00, 0x00, 0xFE, 0xFF, 0x00, 0x00, 0x00, 0x00}},
    {0x55, "Configuration A",
     TxPayloadKind::Fixed, {0x10, 0x27, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}},
    {0x56, "Configuration B",
     TxPayloadKind::Fixed, {0x10, 0x27, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}},
    {0x57, "Configuration C",
     TxPayloadKind::Fixed, {0x00, 0x00, 0xFE, 0xFF, 0xFE, 0xFF, 0x00, 0x00}},
    {0x65, "Startup status burst frame 1 of 4",
     TxPayloadKind::StatusRoomWord, {0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00}},
    {0x65, "Startup status burst frame 2 of 4",
     TxPayloadKind::StatusRoomWord, {0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00}},
    {0x65, "Startup status burst frame 3 of 4",
     TxPayloadKind::StatusRoomWord, {0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00}},
    {0x65, "Startup status burst frame 4 of 4",
     TxPayloadKind::StatusRoomWord, {0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00}},
};

constexpr uint8_t TX_TEST_STEP_COUNT =
    sizeof(TX_TEST_STEPS) / sizeof(TX_TEST_STEPS[0]);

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
    button { border: 0; border-radius: 9px; padding: 13px 10px; font-size: 1rem; font-weight: 700; color: white; background: #2563eb; }
    button:disabled { opacity: .42; }
    .warning { color: #fbbf24; }
    #captureMessage { min-height: 1.4em; color: #fca5a5; }
    #frames { box-sizing: border-box; width: 100%; min-height: 220px; overflow: auto; padding: 12px; color: #e5e7eb; background: #030712; border: 1px solid #4b5563; border-radius: 8px; font: 0.85rem/1.4 monospace; white-space: pre-wrap; }
    a { color: #93c5fd; }
    @media (max-width: 420px) { body { padding: 12px; } button { padding: 12px 4px; } }
  </style>
</head>
<body>
  <h1>Espar Heater</h1>
  <div class="muted">Local controller · Access point</div>
  <section class="card" aria-live="polite">
    <div class="row"><span>Controller</span><span class="value" id="phase">Connecting...</span></div>
    <div class="row"><span>CAN mode</span><span class="value" id="canMode">Starting...</span></div>
    <div class="row"><span>Heater</span><span class="value" id="state">Unknown</span></div>
    <div class="row"><span>Flame / heat state</span><span class="value" id="flame">Unknown</span></div>
    <div class="row"><span>Fault byte (0x2C4 D3)</span><span class="value" id="fault">--</span></div>
    <div class="row"><span>Last status (0x2C4)</span><span class="value" id="raw">--</span></div>
    <div class="row"><span>Room word for staged packets</span><span class="value" id="roomWord">0xFFFE (default)</span></div>
    <div class="row"><span>Stable IDLE observed</span><span class="value" id="idleReady">No</span></div>
    <div class="row"><span>Fan-only test</span><span class="value" id="fanTestState">Inactive</span></div>
  </section>
  <section class="card">
    <h2>CAN monitor</h2>
    <p class="muted" id="canModeDescription">One-shot ACK mode is active. No CAN data frame is sent automatically.</p>
    <div class="row"><span>Capture</span><span class="value" id="captureState">Stopped</span></div>
    <div class="row"><span>Frames captured</span><span class="value" id="frameCount">0</span></div>
    <pre id="frames" aria-live="polite">Waiting for incoming CAN frames.</pre>
  </section>
  <section class="card">
    <h2>Manual packet test</h2>
    <p class="warning">OEM controller disconnected. Each click sends exactly one legacy startup packet, in one-shot mode (no automatic retries). No packet is sent at boot. Wait for review after each packet; the next packet is blocked until explicitly allowed.</p>
    <div class="row"><span>Sequence</span><span class="value" id="testStep">Loading...</span></div>
    <div class="row"><span>Next / last packet</span><span class="value" id="testStepLabel">--</span></div>
    <button id="sendNext" disabled>Send next packet</button>
    <button id="allowNext" disabled>Allow next packet</button>
    <button id="stopTest" disabled>Stop and return to listen-only</button>
    <p id="testMessage" role="status"></p>
  </section>
  <p><a href="/log">View diagnostic / failure log</a></p>
  <p class="warning">Combustion heater: use only with safe exhaust ventilation and an independent way to cut heater power. Never leave it unattended.</p>
  <script>
    const sendNext = document.querySelector('#sendNext');
    const allowNext = document.querySelector('#allowNext');
    const stopTest = document.querySelector('#stopTest');
    async function refresh() {
      try {
        const response = await fetch('/api/status', {cache: 'no-store'});
        if (!response.ok) throw new Error('HTTP ' + response.status);
        const s = await response.json();
        document.querySelector('#phase').textContent = s.phase;
        document.querySelector('#canMode').textContent =
          s.oneShotModeActive ? 'Normal one-shot (ACK enabled)' : 'Listen-only / unavailable';
        document.querySelector('#canModeDescription').textContent =
          s.fanTestActive
            ? 'A guarded fan-only test is active; periodic frames are allowlisted and it stops automatically.'
            : s.oneShotModeActive
            ? 'Incoming frames are acknowledged. No data frame is sent except one manual packet per approved step.'
            : 'Packet transmission is stopped; the MCP2515 is in listen-only mode or unavailable.';
        document.querySelector('#state').textContent = `${s.state} (${s.stateHex})${s.connected ? '' : ' · offline'}`;
        document.querySelector('#flame').textContent = s.flameActive ? 'Heating state active' : 'Not heating';
        document.querySelector('#fault').textContent = s.faultHex;
        document.querySelector('#raw').textContent = s.rawStatus;
        document.querySelector('#roomWord').textContent = s.roomWord;
        document.querySelector('#idleReady').textContent = s.idleReady ? 'Yes' : 'No';
        document.querySelector('#fanTestState').textContent =
          `${s.fanTestState}${s.fanTestActive ? ` · ${Math.floor(s.fanElapsedMs / 1000)}s` : ''}`;
        document.querySelector('#testStep').textContent =
          s.txStepPendingReview
            ? `Review packet ${s.txStep} of ${s.txStepCount}`
            : `Next packet ${s.txStep} of ${s.txStepCount}`;
        document.querySelector('#testStepLabel').textContent = s.txStepLabel;
        sendNext.disabled = !s.canReady || !s.oneShotModeActive ||
          s.txStepPendingReview || s.txTestHalted || s.fanTestActive ||
          s.txStep > s.txStepCount;
        allowNext.disabled = !s.txStepPendingReview || s.txTestHalted ||
          s.fanTestActive;
        stopTest.disabled = !s.oneShotModeActive;
        document.querySelector('#testMessage').textContent =
          s.txTestHalted ? 'Transmission halted after an MCP2515 send error. Stop and inspect before proceeding.' :
          s.txStepPendingReview ? 'Packet attempted. Inspect the response before allowing the next packet.' :
          s.txStep > s.txStepCount ? 'Initial startup packet sequence complete; no further packets will be sent.' : '';

        const monitorResponse = await fetch('/api/frames', {cache: 'no-store'});
        if (!monitorResponse.ok) throw new Error('HTTP ' + monitorResponse.status);
        const monitor = await monitorResponse.json();
        document.querySelector('#captureState').textContent =
          monitor.captureActive ? 'Capturing' : 'Stopped';
        document.querySelector('#frameCount').textContent = monitor.total;
        const lines = monitor.frames.map(frame => {
          const type = frame.extended ? ' ext' : '';
          const remote = frame.remote ? ' RTR' : '';
          return `+${(frame.ms / 1000).toFixed(3)}s 0x${frame.id}${type}${remote} [${frame.dlc}] ${frame.data}`;
        });
        document.querySelector('#frames').textContent =
          lines.length ? lines.join('\n') : 'No frames captured yet.';
      } catch (_) {
        document.querySelector('#phase').textContent = 'Connection lost';
      }
    }
    async function postTestAction(path) {
      try {
        const response = await fetch(path, {method: 'POST'});
        const result = await response.json();
        if (!response.ok) {
          document.querySelector('#testMessage').textContent =
            result.error || ('HTTP ' + response.status);
          return;
        }
        document.querySelector('#testMessage').textContent = result.message || '';
        refresh();
      } catch (_) {
        document.querySelector('#testMessage').textContent = 'Could not update the packet test.';
      }
    }
    sendNext.addEventListener('click', () => postTestAction('/api/test/next'));
    allowNext.addEventListener('click', () => postTestAction('/api/test/continue'));
    stopTest.addEventListener('click', () => postTestAction('/api/test/stop'));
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

const char* fanTestStateName() {
  switch (fan_test_state) {
    case FanTestState::Running: return "running";
    case FanTestState::Stopping: return "stopping";
    default: return "inactive";
  }
}

const char* startupPhaseName() {
  if (fan_test_state == FanTestState::Running) return "Fan-only test active";
  if (fan_test_state == FanTestState::Stopping) return "Fan-only shutdown in progress";
  if (!can_started) return "CAN unavailable";
  if (!one_shot_mode_active) return "Listen-only; packet test stopped";
  if (tx_test_halted) return "One-shot mode; packet test halted";
  if (tx_step_pending_review) return "One-shot mode; awaiting packet review";
  if (tx_step_index >= TX_TEST_STEP_COUNT) return "One-shot mode; initial sequence complete";
  if (heater_connected) return "One-shot mode; heater connected";
  return "One-shot mode; ready for manual packet";
}

void sendJsonError(int status, const char* message) {
  char body[160];
  snprintf(body, sizeof(body), "{\"error\":\"%s\"}", message);
  server.send(status, "application/json", body);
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

void updateHeaterLiveness(uint32_t now) {
  if (heater_connected && now - last_heater_seen_ms > HEATER_TIMEOUT_MS) {
    heater_connected = false;
    ready_for_control = false;
    consecutive_idle_frames = 0;
    Serial.println("Heater communication lost; stable IDLE status cleared");
    appendWebLog("WARN", "Heater communication lost (>5 seconds without a recognized frame); stable IDLE status cleared");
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
    appendWebLog("INFO", "Three consecutive valid IDLE status frames observed; transmit remains disabled");
  } else if (was_ready && !ready_for_control) {
    appendWebLog("WARN", "Stable IDLE observation cleared");
  }
}

void recordCanMonitorFrame(const can_frame& message) {
  if (!can_capture_active) return;

  uint8_t index;
  if (can_monitor_count < CAN_MONITOR_CAPACITY) {
    index = static_cast<uint8_t>((can_monitor_start + can_monitor_count) %
                                 CAN_MONITOR_CAPACITY);
    can_monitor_count++;
  } else {
    index = can_monitor_start;
    can_monitor_start = static_cast<uint8_t>((can_monitor_start + 1) %
                                             CAN_MONITOR_CAPACITY);
  }

  CanMonitorFrame& frame = can_monitor_frames[index];
  frame.timestamp_ms = millis() - started_at_ms;
  frame.extended = (message.can_id & CAN_EFF_FLAG) != 0;
  frame.remote = (message.can_id & CAN_RTR_FLAG) != 0;
  frame.id = message.can_id & (frame.extended ? CAN_EFF_MASK : CAN_SFF_MASK);
  frame.dlc = message.can_dlc > 8 ? 8 : message.can_dlc;
  memset(frame.data, 0, sizeof(frame.data));
  if (!frame.remote) memcpy(frame.data, message.data, frame.dlc);
  can_monitor_total++;

  char identifier[9];
  snprintf(identifier, sizeof(identifier),
           frame.extended ? "%08lX" : "%03lX",
           static_cast<unsigned long>(frame.id));
  char data[3 * 8 + 1] = {};
  size_t offset = 0;
  for (uint8_t byte = 0; byte < frame.dlc; byte++) {
    int written = snprintf(data + offset, sizeof(data) - offset,
                           "%s%02X", byte == 0 ? "" : " ", frame.data[byte]);
    if (written < 0 || static_cast<size_t>(written) >= sizeof(data) - offset) break;
    offset += static_cast<size_t>(written);
  }
  char line[112];
  int line_length = snprintf(line, sizeof(line),
                             "CAN RX +%lu ms ID=0x%s%s%s DLC=%u DATA=%s\n",
                             static_cast<unsigned long>(frame.timestamp_ms),
                             identifier, frame.extended ? " EXT" : "",
                             frame.remote ? " RTR" : "", frame.dlc, data);
  if (line_length > 0 && static_cast<size_t>(line_length) < sizeof(line) &&
      Serial.availableForWrite() >= line_length) {
    Serial.write(reinterpret_cast<const uint8_t*>(line), line_length);
  }
}

struct TestActionResult {
  int http_status;
  const char* message;
};

bool sendCanFrameOnce(uint16_t can_id, const uint8_t* payload, uint8_t dlc,
                      const char* label, bool quiet) {
  if (!can_started || !one_shot_mode_active || dlc > 8) return false;

  can_frame frame = {};
  frame.can_id = can_id;
  frame.can_dlc = dlc;
  memcpy(frame.data, payload, dlc);
  MCP2515::ERROR result = canController.sendMessage(&frame);
  if (result != MCP2515::ERROR_OK) {
    tx_test_halted = true;
    Serial.printf("TX failed: %s ID=0x%03X DLC=%u: %s; no automatic retry\n",
                  label, can_id, dlc, canErrorName(result));
    appendWebLog("ERROR", "Serial CAN command failed; no automatic retry");
    return false;
  }

  if (!quiet) {
    char data[3 * 8 + 1] = {};
    size_t offset = 0;
    for (uint8_t i = 0; i < dlc; i++) {
      int written = snprintf(data + offset, sizeof(data) - offset,
                             "%s%02X", i == 0 ? "" : " ", frame.data[i]);
      if (written < 0 || static_cast<size_t>(written) >= sizeof(data) - offset) break;
      offset += static_cast<size_t>(written);
    }
    Serial.printf("TX accepted by MCP2515 (not ACK proof): %s ID=0x%03X DLC=%u DATA=%s\n",
                  label, can_id, dlc, data);
    appendWebLog("WARN", "Serial CAN frame accepted by MCP2515; awaiting bus response");
  }
  return true;
}

bool sendControllerHeartbeat(bool quiet) {
  static const uint8_t payload[] = {
      0x0D, 0x10, 0x82, 0xB6, 0x09, 0x20, 0x70, 0x00};
  return sendCanFrameOnce(0x60D, payload, sizeof(payload),
                          "Legacy controller heartbeat", quiet);
}

bool sendFanCommandGroup(bool fan_mode, bool quiet) {
  uint8_t command[8] = {};
  if (fan_mode) {
    command[0] = 0x01;
    command[1] = 0x02;
  }
  command[2] = 0xFE;
  command[3] = 0xFF;
  command[4] = static_cast<uint8_t>(room_word & 0xFF);
  command[5] = static_cast<uint8_t>(room_word >> 8);

  if (!sendCanFrameOnce(0x54, command, sizeof(command),
                        fan_mode ? "Fan-only command" : "OFF command", quiet)) {
    return false;
  }

  static const uint8_t config_a[] = {0x10, 0x27, 0, 0, 0, 0, 0, 0};
  static const uint8_t config_b[] = {0x10, 0x27, 0, 0, 0, 0, 0, 0};
  static const uint8_t config_c[] = {0, 0, 0xFE, 0xFF, 0xFE, 0xFF, 0, 0};
  if (!sendCanFrameOnce(0x55, config_a, sizeof(config_a), "Configuration A", quiet) ||
      !sendCanFrameOnce(0x56, config_b, sizeof(config_b), "Configuration B", quiet) ||
      !sendCanFrameOnce(0x57, config_c, sizeof(config_c), "Configuration C", quiet)) {
    return false;
  }
  return true;
}

bool sendFanStatusFrame(bool quiet) {
  uint8_t payload[8] = {
      static_cast<uint8_t>(room_word & 0xFF),
      static_cast<uint8_t>(room_word >> 8),
      static_cast<uint8_t>(fan_status_sequence + 1),
      0, 0, 0, 0, 0};
  return sendCanFrameOnce(0x65, payload, sizeof(payload),
                          "Fan-test status frame", quiet);
}

TestActionResult startFanTest() {
  if (!can_started || !one_shot_mode_active) {
    return {409, "Normal one-shot CAN mode is not active."};
  }
  if (tx_test_halted) {
    return {409, "CAN transmission is halted after an earlier send error."};
  }
  if (fan_test_state != FanTestState::Inactive || tx_step_pending_review) {
    return {409, "Finish the active packet/fan test before starting fan-only mode."};
  }
  if (!heater_connected || !ready_for_control ||
      heater_state != HEATER_STATE_IDLE || heater_fault_code != 0 ||
      (heater_substate & 0x08) != 0) {
    return {409, "Fan-only mode requires three valid IDLE frames and no fault/cooldown."};
  }

  uint32_t now = millis();
  fan_test_state = FanTestState::Running;
  fan_test_started_ms = now;
  fan_stop_to_listen_only = false;
  fan_last_heartbeat_ms = now - FAN_HEARTBEAT_INTERVAL_MS;
  fan_last_command_ms = now - FAN_COMMAND_INTERVAL_MS;
  fan_last_status_burst_ms = now - FAN_STATUS_INTERVAL_MS;
  fan_last_status_frame_ms = now - FAN_STATUS_FRAME_INTERVAL_MS;
  fan_status_burst_index = 0;
  fan_status_sequence = 0;
  fan_heartbeat_count = 0;
  fan_command_group_count = 0;
  fan_status_frame_count = 0;
  fan_off_group_count = 0;
  appendWebLog("INFO", "One-minute fan-only test started after stable IDLE");
  Serial.println("Fan-only test started; 60-second limit; no heat command will be sent");
  return {200, "Fan-only test started for up to 60 seconds; OFF will be sent at timeout."};
}

TestActionResult requestFanTestStop(bool to_listen_only, const char* reason) {
  if (fan_test_state == FanTestState::Inactive) {
    return {409, "No fan-only test is active."};
  }
  if (to_listen_only) fan_stop_to_listen_only = true;
  if (fan_test_state == FanTestState::Running) {
    fan_test_state = FanTestState::Stopping;
    fan_stop_started_ms = millis();
    fan_last_heartbeat_ms = fan_stop_started_ms - FAN_HEARTBEAT_INTERVAL_MS;
    fan_last_command_ms = fan_stop_started_ms - FAN_COMMAND_INTERVAL_MS;
    fan_status_burst_index = 0;
    Serial.printf("Fan-only test stopping: %s; sending OFF group for %lu ms\n",
                  reason, static_cast<unsigned long>(FAN_STOP_DURATION_MS));
    appendWebLog("INFO", "Fan-only request stopped; sending bounded OFF group");
  }
  return {200, "Fan-only request stopped; OFF/heartbeat cleanup is in progress."};
}

TestActionResult sendNextTestPacket() {
  if (fan_test_state != FanTestState::Inactive) {
    return {409, "A fan-only test is active; packet sequence is blocked."};
  }
  if (!can_started || !one_shot_mode_active) {
    return {409, "One-shot CAN mode is not active; no packet was sent."};
  }
  if (tx_test_halted) {
    return {409, "The packet test is halted after an earlier send error."};
  }
  if (tx_step_pending_review) {
    return {409, "Review the previous packet before allowing another packet."};
  }
  if (tx_step_index >= TX_TEST_STEP_COUNT) {
    return {409, "The initial startup packet sequence is complete."};
  }

  const TxTestStep& step = TX_TEST_STEPS[tx_step_index];
  can_frame frame = {};
  frame.can_id = step.can_id;
  frame.can_dlc = 8;
  memcpy(frame.data, step.data, sizeof(frame.data));
  if (step.payload_kind == TxPayloadKind::OffCommandRoomWord) {
    frame.data[4] = static_cast<uint8_t>(room_word & 0xFF);
    frame.data[5] = static_cast<uint8_t>(room_word >> 8);
  } else if (step.payload_kind == TxPayloadKind::StatusRoomWord) {
    frame.data[0] = static_cast<uint8_t>(room_word & 0xFF);
    frame.data[1] = static_cast<uint8_t>(room_word >> 8);
  }

  const uint8_t step_number = static_cast<uint8_t>(tx_step_index + 1);
  tx_step_index++;
  tx_step_pending_review = true;
  MCP2515::ERROR result = canController.sendMessage(&frame);
  if (result != MCP2515::ERROR_OK) {
    tx_test_halted = true;
    tx_step_pending_review = false;
    Serial.printf("Packet %u/%u (%s) send failed: %s; no automatic retry\n",
                  step_number, TX_TEST_STEP_COUNT, step.label, canErrorName(result));
    appendWebLog("ERROR", "Manual packet send failed; sequence halted with no automatic retry");
    return {503, "Packet send failed; sequence halted and will not retry."};
  }

  char data[3 * 8 + 1] = {};
  size_t offset = 0;
  for (uint8_t i = 0; i < frame.can_dlc; i++) {
    int written = snprintf(data + offset, sizeof(data) - offset,
                           "%s%02X", i == 0 ? "" : " ", frame.data[i]);
    if (written < 0 || static_cast<size_t>(written) >= sizeof(data) - offset) break;
    offset += static_cast<size_t>(written);
  }
  Serial.printf("TX step %u/%u accepted by MCP2515 (not ACK proof): %s ID=0x%03X DLC=%u DATA=%s\n",
                step_number, TX_TEST_STEP_COUNT, step.label, step.can_id,
                frame.can_dlc, data);
  appendWebLog("WARN", "One-shot packet accepted by MCP2515; awaiting bus response and manual review");
  return {200, "One packet attempted; inspect the response before allowing the next packet."};
}

TestActionResult allowNextTestPacket() {
  if (tx_test_halted) {
    return {409, "The packet test is halted after an earlier send error."};
  }
  if (fan_test_state != FanTestState::Inactive) {
    return {409, "The fan-only test is active; packet review is unavailable."};
  }
  if (!tx_step_pending_review) {
    return {409, "There is no packet awaiting review."};
  }
  tx_step_pending_review = false;
  return {200, "Review acknowledged. The next packet is available; none was sent."};
}

TestActionResult stopTest() {
  if (fan_test_state != FanTestState::Inactive) {
    return requestFanTestStop(true, "STOP command");
  }
  if (!can_started || !one_shot_mode_active) {
    return {409, "One-shot CAN mode is not active."};
  }
  MCP2515::ERROR result = canController.setListenOnlyMode();
  if (result != MCP2515::ERROR_OK) {
    tx_test_halted = true;
    tx_step_pending_review = false;
    Serial.printf("Could not return MCP2515 to listen-only mode: %s\n",
                  canErrorName(result));
    appendWebLog("ERROR", "Failed to return MCP2515 to listen-only mode after packet test");
    return {503, "Could not return MCP2515 to listen-only mode; treat CAN mode as active."};
  }
  one_shot_mode_active = false;
  tx_step_pending_review = false;
  appendWebLog("INFO", "Manual packet test stopped; MCP2515 returned to listen-only mode");
  Serial.println("Manual packet test stopped; MCP2515 returned to listen-only mode");
  return {200, "Stopped. MCP2515 is in listen-only mode; no more packets can be sent."};
}

void sendTestActionResult(const TestActionResult& result) {
  char body[192];
  if (result.http_status == 200) {
    snprintf(body, sizeof(body), "{\"message\":\"%s\"}", result.message);
  } else {
    snprintf(body, sizeof(body), "{\"error\":\"%s\"}", result.message);
  }
  server.send(result.http_status, "application/json", body);
}

void handleNextTestPacket() {
  sendTestActionResult(sendNextTestPacket());
}

void handleContinueTest() {
  sendTestActionResult(allowNextTestPacket());
}

void handleStopTest() {
  sendTestActionResult(stopTest());
}

void printRecentCanFrames() {
  Serial.printf("CAN frames: retained=%u total=%lu overflow=%s\n",
                can_monitor_count, static_cast<unsigned long>(can_monitor_total),
                can_monitor_total > can_monitor_count ? "true" : "false");
  for (uint8_t i = 0; i < can_monitor_count; i++) {
    uint8_t index = static_cast<uint8_t>(
        (can_monitor_start + i) % CAN_MONITOR_CAPACITY);
    const CanMonitorFrame& frame = can_monitor_frames[index];
    char data[3 * 8 + 1] = {};
    size_t offset = 0;
    for (uint8_t j = 0; j < frame.dlc && j < 8; j++) {
      int written = snprintf(data + offset, sizeof(data) - offset,
                             "%s%02X", j == 0 ? "" : " ", frame.data[j]);
      if (written < 0 || static_cast<size_t>(written) >= sizeof(data) - offset) break;
      offset += static_cast<size_t>(written);
    }
    Serial.printf("+%lu ms ID=0x%03lX DLC=%u%s%s DATA=%s\n",
                  static_cast<unsigned long>(millis() - frame.timestamp_ms),
                  static_cast<unsigned long>(frame.id), frame.dlc,
                  frame.extended ? " EXT" : "",
                  frame.remote ? " RTR" : "", data);
  }
}

void printSerialStatus() {
  char raw_status[3 * 8 + 1] = {};
  size_t raw_offset = 0;
  for (uint8_t i = 0; i < heater_status_length && i < 8; i++) {
    int written = snprintf(raw_status + raw_offset, sizeof(raw_status) - raw_offset,
                           "%s%02X", i == 0 ? "" : " ", heater_status_data[i]);
    if (written < 0 || static_cast<size_t>(written) >= sizeof(raw_status) - raw_offset) break;
    raw_offset += static_cast<size_t>(written);
  }
  if (heater_status_length == 0) snprintf(raw_status, sizeof(raw_status), "--");

  uint8_t displayed_step = tx_step_index >= TX_TEST_STEP_COUNT
                               ? static_cast<uint8_t>(TX_TEST_STEP_COUNT + 1)
                               : static_cast<uint8_t>(tx_step_index + 1);
  const char* step_label = "Initial packet sequence complete";
  if (tx_step_pending_review && tx_step_index > 0) {
    step_label = TX_TEST_STEPS[tx_step_index - 1].label;
    displayed_step = tx_step_index;
  } else if (tx_step_index < TX_TEST_STEP_COUNT) {
    step_label = TX_TEST_STEPS[tx_step_index].label;
  }

  Serial.printf(
      "STATUS uptime=%lu phase=%s canReady=%s oneShot=%s connected=%s "
      "idleReady=%s state=%s stateHex=0x%02X fault=0x%02X rawStatus=%s "
      "roomWord=0x%04X step=%u/%u stepLabel=%s pendingReview=%s halted=%s "
      "fanTest=%s fanElapsedMs=%lu fanHeartbeats=%lu fanGroups=%lu "
      "fanStatusFrames=%lu fanOffGroups=%lu capturedFrames=%lu "
      "lastCanErrorFlags=0x%02X\n",
      static_cast<unsigned long>((millis() - started_at_ms) / 1000),
      startupPhaseName(), can_started ? "true" : "false",
      one_shot_mode_active ? "true" : "false",
      heater_connected ? "true" : "false",
      (ready_for_control && heater_connected) ? "true" : "false",
      heaterStateName(), heater_state, heater_fault_code, raw_status, room_word,
      displayed_step, TX_TEST_STEP_COUNT, step_label,
      tx_step_pending_review ? "true" : "false",
      tx_test_halted ? "true" : "false",
      fanTestStateName(),
      static_cast<unsigned long>(
          fan_test_state == FanTestState::Inactive
              ? 0
              : millis() - (fan_test_state == FanTestState::Stopping
                                ? fan_stop_started_ms
                                : fan_test_started_ms)),
      static_cast<unsigned long>(fan_heartbeat_count),
      static_cast<unsigned long>(fan_command_group_count),
      static_cast<unsigned long>(fan_status_frame_count),
      static_cast<unsigned long>(fan_off_group_count),
      static_cast<unsigned long>(can_monitor_total), last_can_error_flags);
}

void printSerialHelp() {
  Serial.println("Serial commands: HELP, STATUS, READ, HEARTBEAT, FAN, FANOFF, NEXT, CONTINUE, STOP");
  Serial.println("NEXT attempts one packet; CONTINUE only unlocks the next step.");
  Serial.println("FAN starts a guarded 60-second fan-only test; FANOFF sends bounded OFF then listen-only.");
  Serial.println("HEARTBEAT sends one allowlisted 0x60D frame; READ prints recent received CAN frames.");
}

void executeSerialCommand(const char* command) {
  if (command[0] == '\0') return;

  if (strcmp(command, "HELP") == 0) {
    printSerialHelp();
    return;
  }
  if (strcmp(command, "STATUS") == 0) {
    printSerialStatus();
    return;
  }
  if (strcmp(command, "READ") == 0) {
    printRecentCanFrames();
    return;
  }

  TestActionResult result;
  if (strcmp(command, "NEXT") == 0) {
    result = sendNextTestPacket();
  } else if (strcmp(command, "CONTINUE") == 0) {
    result = allowNextTestPacket();
  } else if (strcmp(command, "HEARTBEAT") == 0) {
    if (!can_started || !one_shot_mode_active || tx_test_halted) {
      result = {409, "Heartbeat requires active one-shot CAN mode with no latched TX error."};
    } else if (sendControllerHeartbeat(false)) {
      result = {200, "One heartbeat attempted; MCP2515 acceptance is not CAN ACK proof."};
    } else {
      result = {503, "Heartbeat send failed; CAN transmission is halted."};
    }
  } else if (strcmp(command, "FAN") == 0) {
    result = startFanTest();
  } else if (strcmp(command, "FANOFF") == 0) {
    result = requestFanTestStop(true, "FANOFF command");
  } else if (strcmp(command, "STOP") == 0) {
    result = stopTest();
  } else {
    Serial.println("ERROR Unknown command. Send HELP for the command list.");
    return;
  }

  Serial.printf("COMMAND %s: %s\n",
                result.http_status == 200 ? "OK" : "ERROR", result.message);
}

void processSerialCommands() {
  while (Serial.available() > 0) {
    int value = Serial.read();
    if (value < 0) break;
    if (value == '\r') continue;

    if (value == '\n') {
      if (serial_command_overflow) {
        Serial.println("ERROR Command too long; discarded.");
      } else {
        serial_command_buffer[serial_command_length] = '\0';
        executeSerialCommand(serial_command_buffer);
      }
      serial_command_length = 0;
      serial_command_overflow = false;
      continue;
    }

    if (!serial_command_overflow) {
      if (serial_command_length + 1 >= sizeof(serial_command_buffer)) {
        serial_command_overflow = true;
      } else {
        serial_command_buffer[serial_command_length++] = static_cast<char>(value);
      }
    }
  }
}

void completeFanTest(bool off_phase_completed) {
  if (fan_stop_to_listen_only && one_shot_mode_active) {
    MCP2515::ERROR result = canController.setListenOnlyMode();
    if (result != MCP2515::ERROR_OK) {
      tx_test_halted = true;
      Serial.printf("Fan test stopped, but listen-only transition failed: %s\n",
                    canErrorName(result));
      appendWebLog("ERROR", "Fan test ended but MCP2515 could not return to listen-only");
    } else {
      one_shot_mode_active = false;
      Serial.println("Fan test ended; MCP2515 returned to listen-only mode");
    }
  }
  fan_test_state = FanTestState::Inactive;
  Serial.printf("Fan test totals: heartbeats=%lu fanGroups=%lu statusFrames=%lu offGroups=%lu\n",
                static_cast<unsigned long>(fan_heartbeat_count),
                static_cast<unsigned long>(fan_command_group_count),
                static_cast<unsigned long>(fan_status_frame_count),
                static_cast<unsigned long>(fan_off_group_count));
  appendWebLog(off_phase_completed ? "INFO" : "ERROR",
               off_phase_completed
                   ? "Fan-only test ended; bounded OFF phase complete"
                   : "Fan-only test aborted after CAN TX failure; final OFF attempt made");
}

void abortFanTestAfterTxFailure() {
  if (fan_test_state == FanTestState::Inactive) return;
  requestFanTestStop(true, "CAN TX failure");
  if (sendFanCommandGroup(false, true)) fan_off_group_count++;
  completeFanTest(false);
}

void serviceFanTest(uint32_t now) {
  if (fan_test_state == FanTestState::Inactive) return;

  if (fan_test_state == FanTestState::Running) {
    const char* stop_reason = nullptr;
    if (now - fan_test_started_ms >= FAN_TEST_DURATION_MS) {
      stop_reason = "60-second limit";
    } else if (!heater_connected ||
               now - last_heater_seen_ms >= HEATER_TIMEOUT_MS) {
      stop_reason = "heater communication lost";
    } else if (heater_state == HEATER_STATE_HEATING ||
               heater_state == HEATER_STATE_FAULT ||
               heater_fault_code != 0 ||
               (heater_substate & 0x08) != 0) {
      stop_reason = "unexpected heat/fault/cooldown status";
    } else if (heater_state != HEATER_STATE_IDLE &&
               heater_state != HEATER_STATE_STARTUP &&
               heater_state != HEATER_STATE_FAN &&
               heater_state != HEATER_STATE_STOPPING) {
      stop_reason = "unexpected heater state";
    }
    if (stop_reason != nullptr) {
      requestFanTestStop(true, stop_reason);
    }
  }

  if (tx_test_halted) {
    abortFanTestAfterTxFailure();
    return;
  }

  if (now - fan_last_heartbeat_ms >= FAN_HEARTBEAT_INTERVAL_MS) {
    fan_last_heartbeat_ms = now;
    if (!sendControllerHeartbeat(true)) {
      abortFanTestAfterTxFailure();
      return;
    }
    fan_heartbeat_count++;
  }

  if (now - fan_last_command_ms >= FAN_COMMAND_INTERVAL_MS) {
    fan_last_command_ms = now;
    bool fan_mode = fan_test_state == FanTestState::Running;
    if (!sendFanCommandGroup(fan_mode, true)) {
      abortFanTestAfterTxFailure();
      return;
    }
    if (fan_mode) {
      fan_command_group_count++;
    } else {
      fan_off_group_count++;
    }
  }

  if (fan_test_state == FanTestState::Running) {
    if (fan_status_burst_index == 0 &&
        now - fan_last_status_burst_ms >= FAN_STATUS_INTERVAL_MS) {
      fan_last_status_burst_ms = now;
      fan_status_burst_index = 1;
    }
    if (fan_status_burst_index > 0 &&
        now - fan_last_status_frame_ms >= FAN_STATUS_FRAME_INTERVAL_MS) {
      fan_last_status_frame_ms = now;
      if (!sendFanStatusFrame(true)) {
        abortFanTestAfterTxFailure();
        return;
      }
      fan_status_frame_count++;
      fan_status_burst_index++;
      if (fan_status_burst_index > 4) {
        fan_status_burst_index = 0;
        fan_status_sequence++;
      }
    }
  }

  if (fan_test_state == FanTestState::Stopping &&
      now - fan_stop_started_ms >= FAN_STOP_DURATION_MS) {
    completeFanTest(true);
  }
}

void receiveCanFrames() {
  can_frame message = {};
  while (canController.readMessage(&message) == MCP2515::ERROR_OK) {
    recordCanMonitorFrame(message);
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

void rejectTransmitRequest() {
  appendWebLog("WARN", "Heater control request rejected: only the fixed manual test sequence can transmit");
  sendJsonError(409, "Heater controls are disabled; only the fixed manual packet sequence is available.");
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

  uint8_t displayed_step = tx_step_index >= TX_TEST_STEP_COUNT
                               ? static_cast<uint8_t>(TX_TEST_STEP_COUNT + 1)
                               : static_cast<uint8_t>(tx_step_index + 1);
  const char* step_label = "Initial packet sequence complete";
  if (tx_step_pending_review && tx_step_index > 0) {
    step_label = TX_TEST_STEPS[tx_step_index - 1].label;
    displayed_step = tx_step_index;
  } else if (tx_step_index < TX_TEST_STEP_COUNT) {
    step_label = TX_TEST_STEPS[tx_step_index].label;
  }

  uint32_t fan_elapsed_ms = fan_test_state == FanTestState::Inactive
                                ? 0
                                : millis() - (fan_test_state == FanTestState::Stopping
                                                  ? fan_stop_started_ms
                                                  : fan_test_started_ms);
  char body[900];
  snprintf(body, sizeof(body),
           "{\"canReady\":%s,\"phase\":\"%s\",\"connected\":%s,"
           "\"idleReady\":%s,\"oneShotModeActive\":%s,\"captureActive\":%s,"
           "\"txStepPendingReview\":%s,\"txTestHalted\":%s,"
           "\"txStep\":%u,\"txStepCount\":%u,\"txStepLabel\":\"%s\","
           "\"fanTestState\":\"%s\",\"fanTestActive\":%s,\"fanElapsedMs\":%lu,"
           "\"roomWord\":\"0x%04X\",\"state\":\"%s\","
           "\"stateHex\":\"0x%02X\",\"faultHex\":\"0x%02X\","
           "\"flameActive\":%s,\"rawStatus\":\"%s\",\"uptimeSec\":%lu}",
           can_started ? "true" : "false", startupPhaseName(),
           heater_connected ? "true" : "false",
           (ready_for_control && heater_connected) ? "true" : "false",
           one_shot_mode_active ? "true" : "false",
           can_capture_active ? "true" : "false",
           tx_step_pending_review ? "true" : "false",
           tx_test_halted ? "true" : "false",
           displayed_step, TX_TEST_STEP_COUNT, step_label,
           fanTestStateName(),
           fan_test_state == FanTestState::Inactive ? "false" : "true",
           static_cast<unsigned long>(fan_elapsed_ms), room_word,
           heaterStateName(), heater_state, heater_fault_code,
           heater_state == HEATER_STATE_HEATING ? "true" : "false",
           raw_status,
           static_cast<unsigned long>((millis() - started_at_ms) / 1000));
  server.send(200, "application/json", body);
}

void sendCanMonitorFrames() {
  String response;
  response.reserve(3000);
  response += "{\"captureActive\":";
  response += can_capture_active ? "true" : "false";
  response += ",\"total\":";
  response += String(can_monitor_total);
  response += ",\"frames\":[";

  for (uint8_t i = 0; i < can_monitor_count; i++) {
    uint8_t index = static_cast<uint8_t>((can_monitor_start + i) %
                                         CAN_MONITOR_CAPACITY);
    const CanMonitorFrame& frame = can_monitor_frames[index];
    char identifier[9];
    snprintf(identifier, sizeof(identifier),
             frame.extended ? "%08lX" : "%03lX",
             static_cast<unsigned long>(frame.id));
    char data[3 * 8 + 1] = {};
    size_t offset = 0;
    for (uint8_t byte = 0; byte < frame.dlc; byte++) {
      int written = snprintf(data + offset, sizeof(data) - offset,
                             "%s%02X", byte == 0 ? "" : " ", frame.data[byte]);
      if (written < 0 || static_cast<size_t>(written) >= sizeof(data) - offset) break;
      offset += static_cast<size_t>(written);
    }

    char entry[160];
    snprintf(entry, sizeof(entry),
             "%s{\"ms\":%lu,\"id\":\"%s\",\"extended\":%s,"
             "\"remote\":%s,\"dlc\":%u,\"data\":\"%s\"}",
             i == 0 ? "" : ",",
             static_cast<unsigned long>(frame.timestamp_ms), identifier,
             frame.extended ? "true" : "false",
             frame.remote ? "true" : "false", frame.dlc, data);
    response += entry;
  }
  response += "]}";
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", response);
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
           "NOW uptime=%lu s phase=%s can_ready=%s one_shot_mode=%s "
           "capture_active=%s captured_frames=%lu heater_connected=%s "
           "stable_idle=%s state=%s(0x%02X) substate=0x%02X fault=0x%02X\n\n",
           static_cast<unsigned long>((millis() - started_at_ms) / 1000),
           startupPhaseName(), can_started ? "yes" : "no",
           one_shot_mode_active ? "yes" : "no",
           can_capture_active ? "yes" : "no",
           static_cast<unsigned long>(can_monitor_total),
           heater_connected ? "yes" : "no",
           (ready_for_control && heater_connected) ? "yes" : "no",
           heaterStateName(), heater_state, heater_substate, heater_fault_code);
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

void startCan() {
  Serial.printf("Initializing MCP2515 SPI (SCK=%u MISO=%u MOSI=%u CS=%u INT=%u)...\n",
                CAN_SCK_PIN, CAN_MISO_PIN, CAN_MOSI_PIN, CAN_CS_PIN, CAN_INT_PIN);
  pinMode(CAN_CS_PIN, OUTPUT);
  digitalWrite(CAN_CS_PIN, HIGH);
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
  if (!enterVerifiedNormalOneShotMode()) {
    appendWebLog("ERROR", "MCP2515 failed normal one-shot CANCTRL/CANSTAT verification");
    return;
  }

  can_started = true;
  one_shot_mode_active = true;
  can_capture_active = true;
  appendWebLog("INFO", "MCP2515 initialized at 500 kbps in normal one-shot mode; no data frames sent at startup");
  Serial.printf("MCP2515 ready in normal one-shot mode at 500 kbps with %u MHz oscillator; incoming frames are ACKed, no data frame sent at startup\n",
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
  server.on("/api/frames", HTTP_GET, sendCanMonitorFrames);
  server.on("/api/test/next", HTTP_POST, handleNextTestPacket);
  server.on("/api/test/continue", HTTP_POST, handleContinueTest);
  server.on("/api/test/stop", HTTP_POST, handleStopTest);
  server.on("/api/control", HTTP_POST, rejectTransmitRequest);
  server.onNotFound([]() {
    sendJsonError(404, "Not found.");
  });
  server.begin();
  Serial.println("Web server ready; startup complete");
  printSerialHelp();
}

void loop() {
  server.handleClient();

  if (can_started) {
    receiveCanFrames();
    uint32_t now = millis();
    updateHeaterLiveness(now);
    if (now - last_can_error_poll_ms >= 250) {
      handleCanErrors();
      last_can_error_poll_ms = now;
    }
  }

  processSerialCommands();
  serviceFanTest(millis());
  delay(1);
}
