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
constexpr uint8_t REQUIRED_IDLE_FRAMES = 3;
constexpr uint8_t WEB_LOG_CAPACITY = 64;
constexpr size_t WEB_LOG_LINE_LENGTH = 144;
constexpr uint8_t CAN_MONITOR_CAPACITY = 16;

constexpr uint8_t HEATER_STATE_STARTUP = 0x02;
constexpr uint8_t HEATER_STATE_IDLE = 0x03;
constexpr uint8_t HEATER_STATE_HEATING = 0x09;
constexpr uint8_t HEATER_STATE_FAULT = 0x0B;
constexpr uint8_t HEATER_STATE_FAN = 0x21;
constexpr uint8_t HEATER_STATE_STOPPING = 0x01;

MCP2515 canController(CAN_CS_PIN, CAN_SPI_CLOCK_HZ, &SPI);
WebServer server(80);
bool can_started = false;
bool heater_connected = false;
bool ready_for_control = false;
bool read_only_capture_active = false;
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
    <div class="row"><span>Heater</span><span class="value" id="state">Unknown</span></div>
    <div class="row"><span>Flame / heat state</span><span class="value" id="flame">Unknown</span></div>
    <div class="row"><span>Fault byte (0x2C4 D3)</span><span class="value" id="fault">--</span></div>
    <div class="row"><span>Last status (0x2C4)</span><span class="value" id="raw">--</span></div>
    <div class="row"><span>Stable IDLE observed</span><span class="value" id="idleReady">No</span></div>
  </section>
  <section class="card">
    <h2>Read-only CAN monitor</h2>
    <p class="muted">The MCP2515 is in listen-only mode. This controller will not transmit or acknowledge CAN frames. The OEM controller may remain attached during this capture.</p>
    <div class="row"><span>Capture</span><span class="value" id="captureState">Stopped</span></div>
    <div class="row"><span>Frames captured</span><span class="value" id="frameCount">0</span></div>
    <button id="startCapture">Start / clear read-only capture</button>
    <button id="stopCapture" disabled>Stop capture</button>
    <p id="captureMessage" role="status"></p>
    <pre id="frames" aria-live="polite">Start capture to record incoming CAN frames.</pre>
    <p class="muted">Transmit testing is not enabled in this firmware. Each later transmit step will require an explicit manual action.</p>
  </section>
  <p><a href="/log">View diagnostic / failure log</a></p>
  <p class="warning">Combustion heater: use only with safe exhaust ventilation and an independent way to cut heater power. Never leave it unattended.</p>
  <script>
    const startCapture = document.querySelector('#startCapture');
    const stopCapture = document.querySelector('#stopCapture');
    async function refresh() {
      try {
        const response = await fetch('/api/status', {cache: 'no-store'});
        if (!response.ok) throw new Error('HTTP ' + response.status);
        const s = await response.json();
        document.querySelector('#phase').textContent = s.phase;
        document.querySelector('#state').textContent = `${s.state} (${s.stateHex})${s.connected ? '' : ' · offline'}`;
        document.querySelector('#flame').textContent = s.flameActive ? 'Heating state active' : 'Not heating';
        document.querySelector('#fault').textContent = s.faultHex;
        document.querySelector('#raw').textContent = s.rawStatus;
        document.querySelector('#idleReady').textContent = s.idleReady ? 'Yes' : 'No';
        startCapture.disabled = !s.canReady;

        const monitorResponse = await fetch('/api/frames', {cache: 'no-store'});
        if (!monitorResponse.ok) throw new Error('HTTP ' + monitorResponse.status);
        const monitor = await monitorResponse.json();
        document.querySelector('#captureState').textContent =
          monitor.captureActive ? 'Capturing (listen-only)' : 'Stopped (listen-only)';
        document.querySelector('#frameCount').textContent = monitor.total;
        stopCapture.disabled = !monitor.captureActive;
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
    async function setCapture(path) {
      try {
        const response = await fetch(path, {method: 'POST'});
        const result = await response.json();
        if (!response.ok) {
          document.querySelector('#captureMessage').textContent =
            result.error || ('HTTP ' + response.status);
          return;
        }
        document.querySelector('#captureMessage').textContent = result.message || '';
        refresh();
      } catch (_) {
        document.querySelector('#captureMessage').textContent = 'Could not update read-only capture.';
      }
    }
    startCapture.addEventListener('click', () => setCapture('/api/read-only/start'));
    stopCapture.addEventListener('click', () => setCapture('/api/read-only/stop'));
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

const char* startupPhaseName() {
  if (!can_started) return "CAN unavailable";
  if (read_only_capture_active) return "Read-only capture";
  if (heater_connected) return "Listen-only; capture stopped";
  return "Listen-only; waiting for frames";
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
  if (!read_only_capture_active) return;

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

void clearCanMonitor() {
  can_monitor_start = 0;
  can_monitor_count = 0;
  can_monitor_total = 0;
  memset(can_monitor_frames, 0, sizeof(can_monitor_frames));
  heater_connected = false;
  ready_for_control = false;
  consecutive_idle_frames = 0;
  heater_state = 0;
  heater_substate = 0;
  heater_fault_code = 0;
  heater_status_length = 0;
  memset(heater_status_data, 0, sizeof(heater_status_data));
}

void handleReadOnlyCaptureStart() {
  if (!can_started) {
    sendJsonError(503, "MCP2515 is unavailable; read-only capture cannot start.");
    return;
  }
  clearCanMonitor();
  read_only_capture_active = true;
  appendWebLog("INFO", "Read-only CAN capture started; MCP2515 remains in listen-only mode");
  Serial.println("Read-only CAN capture started; listen-only mode remains active");
  server.send(200, "application/json",
              "{\"message\":\"Read-only capture started; transmit remains disabled.\"}");
}

void handleReadOnlyCaptureStop() {
  read_only_capture_active = false;
  appendWebLog("INFO", "Read-only CAN capture stopped; MCP2515 remains in listen-only mode");
  Serial.println("Read-only CAN capture stopped; listen-only mode remains active");
  server.send(200, "application/json",
              "{\"message\":\"Capture stopped; listen-only mode remains active.\"}");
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
  appendWebLog("WARN", "Transmit request rejected: firmware is in read-only listen-only mode");
  sendJsonError(409, "Transmit is disabled in read-only monitor mode.");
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
           "\"idleReady\":%s,\"readOnly\":true,\"captureActive\":%s,"
           "\"state\":\"%s\","
           "\"stateHex\":\"0x%02X\",\"faultHex\":\"0x%02X\","
           "\"flameActive\":%s,\"rawStatus\":\"%s\",\"uptimeSec\":%lu}",
           can_started ? "true" : "false", startupPhaseName(),
           heater_connected ? "true" : "false",
           (ready_for_control && heater_connected) ? "true" : "false",
           read_only_capture_active ? "true" : "false",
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
  response += read_only_capture_active ? "true" : "false";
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
           "NOW uptime=%lu s phase=%s can_ready=%s listen_only=yes "
           "capture_active=%s captured_frames=%lu heater_connected=%s "
           "stable_idle=%s state=%s(0x%02X) substate=0x%02X fault=0x%02X\n\n",
           static_cast<unsigned long>((millis() - started_at_ms) / 1000),
           startupPhaseName(), can_started ? "yes" : "no",
           read_only_capture_active ? "yes" : "no",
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
  result = canController.setListenOnlyMode();
  if (result != MCP2515::ERROR_OK) {
    Serial.printf("MCP2515 listen-only mode setup failed: %s\n", canErrorName(result));
    char message[80];
    snprintf(message, sizeof(message), "MCP2515 listen-only mode setup failed: %s", canErrorName(result));
    appendWebLog("ERROR", message);
    return;
  }

  can_started = true;
  appendWebLog("INFO", "MCP2515 initialized at 500 kbps in listen-only mode; CAN transmit disabled");
  Serial.printf("MCP2515 ready in listen-only mode at 500 kbps with %u MHz oscillator; no frames will be transmitted or acknowledged\n",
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
  server.on("/api/read-only/start", HTTP_POST, handleReadOnlyCaptureStart);
  server.on("/api/read-only/stop", HTTP_POST, handleReadOnlyCaptureStop);
  server.on("/api/control", HTTP_POST, rejectTransmitRequest);
  server.onNotFound([]() {
    sendJsonError(404, "Not found.");
  });
  server.begin();
  Serial.println("Web server ready; startup complete");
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

  delay(1);
}
