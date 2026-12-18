#include <Arduino.h>
#include <SPI.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <math.h>
#include <string.h>
#include <stdio.h>
#include <mcp2515.h>
#include "driver/twai.h"
#include "hardware_config.h"

#ifndef HEATER_CAN_CRYSTAL
#define HEATER_CAN_CRYSTAL CAN_CRYSTAL
#endif
#ifndef HEATER_CAN_INT_PIN
#define HEATER_CAN_INT_PIN CAN_INT_PIN
#endif

// ============================================================================
// Wi-Fi Access Point (matches heater_web.ino startup)
// ============================================================================
#define BRIDGE_AP_SSID "EsparFireflyBridge"
#define BRIDGE_AP_PASS "abcdefgh"

// Required by heater_control_core.h before #include
constexpr uint32_t SPI_HZ = 1000000UL;

MCP2515& heaterCan();
bool controlRoomFresh(uint32_t now);
uint16_t controlRoomRaw();
bool useIntakeDiagnostic();
bool persistHeaterSetpoint(uint16_t temperature);
void addError(const char* message);
void rememberFrame(const can_frame& frame, bool tx);
void noteTxFailed();
uint8_t readRegister(uint8_t address);
void modifyRegister(uint8_t address, uint8_t mask, uint8_t value);

#include "heater_control_core.h"

namespace {

Preferences g_prefs;

// AP settings (loaded from NVS, fall back to compile-time defaults)
char g_ap_ssid[33] = BRIDGE_AP_SSID;
char g_ap_pass[65] = BRIDGE_AP_PASS;

static constexpr char PREFS_NAMESPACE[] = "bridge";
static constexpr char PREFS_KEY_SSID[] = "ap_ssid";
static constexpr char PREFS_KEY_PASS[] = "ap_pass";

void loadApSettings() {
  if (!g_prefs.begin(PREFS_NAMESPACE, false)) {
    addError("NVS open failed; using compile-time AP defaults");
    snprintf(g_ap_ssid, sizeof(g_ap_ssid), "%s", BRIDGE_AP_SSID);
    snprintf(g_ap_pass, sizeof(g_ap_pass), "%s", BRIDGE_AP_PASS);
    return;
  }
  String ssid = g_prefs.getString(PREFS_KEY_SSID, BRIDGE_AP_SSID);
  String pass = g_prefs.getString(PREFS_KEY_PASS, BRIDGE_AP_PASS);
  g_prefs.end();
  if (ssid.length() == 0 || ssid.length() >= sizeof(g_ap_ssid)) {
    snprintf(g_ap_ssid, sizeof(g_ap_ssid), "%s", BRIDGE_AP_SSID);
  } else {
    snprintf(g_ap_ssid, sizeof(g_ap_ssid), "%s", ssid.c_str());
  }
  if (pass.length() == 0 || pass.length() >= sizeof(g_ap_pass)) {
    snprintf(g_ap_pass, sizeof(g_ap_pass), "%s", BRIDGE_AP_PASS);
  } else {
    snprintf(g_ap_pass, sizeof(g_ap_pass), "%s", pass.c_str());
  }
}

bool saveApSettings(const char* ssid, const char* pass) {
  if (!g_prefs.begin(PREFS_NAMESPACE, false)) {
    addError("NVS open failed; cannot save AP settings");
    return false;
  }
  g_prefs.putString(PREFS_KEY_SSID, ssid);
  g_prefs.putString(PREFS_KEY_PASS, pass);
  g_prefs.end();
  snprintf(g_ap_ssid, sizeof(g_ap_ssid), "%s", ssid);
  snprintf(g_ap_pass, sizeof(g_ap_pass), "%s", pass);
  return true;
}

void applyApSettings() {
  WiFi.softAP(g_ap_ssid, g_ap_pass);
  Serial.printf("[AP] SSID=%s pass=%s URL=http://%s/\n",
                g_ap_ssid, g_ap_pass, WiFi.softAPIP().toString().c_str());
}

// ============================================================================
// Hardware & Bus Configuration (ESP32-C3 SuperMini + MCP2515 + SN65HVD230)
// ============================================================================
#ifndef FIREFLY_TWAI_TX_PIN
#define FIREFLY_TWAI_TX_PIN 7
#endif
#ifndef FIREFLY_TWAI_RX_PIN
#define FIREFLY_TWAI_RX_PIN 3
#endif

static constexpr uint8_t MAX_RX_PER_LOOP = 24;

static constexpr uint32_t CAN_ACTIVE_WINDOW_MS = 30000UL; // RX within 30s = active
static constexpr uint32_t STATUS_ACTIVE_MS = 5000UL;      // 5s log interval when active
static constexpr uint32_t STATUS_IDLE_MS = 60000UL;       // 1 min log interval when idle

static constexpr uint8_t FIREFLY_HEATER_INSTANCE = 0;
static constexpr uint8_t FIREFLY_COOLING_INSTANCES = 3;
static constexpr bool BRIDGE_FIREFLY_FAN_TO_HEATER_FAN = false;

// ============================================================================
// Timing, Debounce, Safety & Rate-Limit Rules
// ============================================================================
static constexpr uint32_t ROOM_STALE_MS = 20000UL;           // 4 missed 5 s ambient frames
static constexpr uint32_t THERMOSTAT_STALE_MS = 30000UL;     // 6 missed 5 s status frames
static constexpr uint32_t CMD_STATUS_SUPPRESS_MS = 500UL;

static constexpr uint32_t SETPOINT_SETTLE_MS = 30000UL;      // Rule 1
static constexpr uint32_t EXTERNAL_COOLING_HOLD_MS = 15000UL; // Rule 4
static constexpr uint32_t MIN_OFF_DWELL_MS = 12000UL;        // Rule 5
static constexpr uint32_t MIN_CONTROL_INTERVAL_MS = 15000UL; // Rule 5
static constexpr uint32_t RATE_WINDOW_MS = 60000UL;          // Rule 5
static constexpr uint8_t MAX_CONTROL_CHANGES_PER_MIN = 2;    // Rule 5

static constexpr uint32_t DGN_THERMOSTAT_AMBIENT_STATUS = 0x1FFE0UL;
static constexpr uint32_t DGN_THERMOSTAT_COMMAND_1      = 0x1FFE2UL;
static constexpr uint32_t DGN_THERMOSTAT_STATUS_1       = 0x1FF9CUL;
static constexpr uint32_t DGN_AC_COMMAND                = 0x1FFF9UL;
static constexpr uint32_t DGN_AC_STATUS                 = 0x1FFE3UL;

static constexpr uint8_t RVC_MODE_OFF      = 0;
static constexpr uint8_t RVC_MODE_COOL     = 1;
static constexpr uint8_t RVC_MODE_HEAT     = 2;
static constexpr uint8_t RVC_MODE_AUTO     = 3;
static constexpr uint8_t RVC_MODE_FAN_ONLY = 4;
static constexpr uint8_t RVC_MODE_AUX_HEAT = 5;

// ============================================================================
// Commissioning State Machine
// ============================================================================
enum class BridgePhase : uint8_t {
  PASSIVE_LISTEN = 0, // Listen passively on 250k & 500k (zero TX until GO LIVE or test button)
  WAKE_VERIFY    = 1, // Manual probe step (no TX until button clicked)
  STEP_DECODE    = 2, // Inspect live 250k Firefly decode
  STEP_SAFE_OFF  = 3, // Send & confirm 500k OFF command
  STEP_RULES     = 4, // Observe 30s settle timer & simulated AC cool override
  STEP_LIVE_TEST = 5, // Optional single HEAT / OFF test
  LIVE           = 6  // Full automatic bridge active
};

struct RecentFrame {
  uint32_t id = 0;
  uint8_t dlc = 0;
  uint8_t data[8] = {0};
  uint32_t ms = 0;
};

static constexpr uint8_t RECENT_250K_SLOTS = 6;

// ============================================================================
// Globals
// ============================================================================
MCP2515 g_heaterCan(CAN_CS_PIN, SPI_HZ, &SPI);
WebServer server(80);

bool g_fireflyTwaiReady = false;
uint32_t g_lastErrorPollMs = 0;
uint8_t g_lastErrorFlags = 0;

BridgePhase g_phase = BridgePhase::PASSIVE_LISTEN;
bool g_liveMode = false; // true only when GO LIVE is active (continuous bridge TX)
bool g_bussesConfirmed = false;
bool g_simCoolingTest = false;
char g_lastActionMsg[96] = "Listening passively on both buses. TX is locked until you approve it via the web UI.";

// Bus counters
uint32_t g_250kRxCount = 0;
uint32_t g_250kLastRxMs = 0;
uint32_t g_250kLastId = 0;
RecentFrame g_recent250[RECENT_250K_SLOTS];
uint8_t g_recent250Head = 0;

static constexpr uint8_t RECENT_TX_SLOTS = 6;
RecentFrame g_recentTx[RECENT_TX_SLOTS];
uint8_t g_recentTxHead = 0;

static constexpr uint8_t RECENT_RX_SLOTS = 6;
RecentFrame g_recentRx[RECENT_RX_SLOTS];
uint8_t g_recentRxHead = 0;

uint32_t g_500kRxCount = 0;
uint32_t g_500kTxCount = 0;
uint32_t g_500kLastRxMs = 0;
uint32_t g_500kLastId = 0;
uint32_t g_lastCanRxMs = 0; // last RX frame on either bus (for status log throttling)

// Firefly decoded state
bool g_fireflyRoomValid = false;
uint16_t g_fireflyRoomRaw = 0;
uint32_t g_fireflyRoomRxMs = 0;

bool g_thermostatValid = false;
uint32_t g_lastThermostatRxMs = 0;
uint32_t g_lastCommand1RxMs = 0;
Mode g_fireflyDesiredMode = Mode::Off;

uint16_t g_fireflySetpointF = DEFAULT_SETPOINT_F;
bool g_hasFireflySetpoint = false;
uint32_t g_setpointLastChangedMs = 0;

bool g_zoneCoolingActive[FIREFLY_COOLING_INSTANCES] = {false, false, false};
bool g_externalCoolingActive = false;
uint32_t g_externalCoolingRxMs = 0;

// Bridge arbitration & rate-limit state
bool g_pendingSetpointRestart = false;
uint16_t g_pendingResetTargetF = DEFAULT_SETPOINT_F;
uint32_t g_lastOffIssuedMs = 0;
uint32_t g_lastControlActionMs = 0;
uint32_t g_controlHistoryMs[MAX_CONTROL_CHANGES_PER_MIN] = {0};
uint8_t g_controlHistoryCount = 0;
uint8_t g_controlHistoryHead = 0;

uint32_t g_lastStatusLogMs = 0;

// Error deduplication counters (limit serial msg error rate)
char g_lastErrText[96] = "";
uint32_t g_lastErrRepeatCount = 0;
uint32_t g_totalErrorCount = 0;
uint32_t g_txFailedCount = 0;

// Last test result tracking (for test page success/fail indicator)
char g_lastTestCmd[32] = "";
bool g_lastTestOk = false;
uint32_t g_lastTestMs = 0;

// ============================================================================
// Helpers
// ============================================================================
const char* modeText(Mode m) {
  switch (m) {
    case Mode::Off:  return "OFF";
    case Mode::Fan:  return "FAN";
    case Mode::Heat: return "HEAT";
  }
  return "UNKNOWN";
}

const char* phaseText(Phase p) {
  switch (p) {
    case Phase::Idle:     return "Idle";
    case Phase::Waking:   return "Waking";
    case Phase::Running:  return "Running";
    case Phase::Stopping: return "Stopping";
  }
  return "Unknown";
}

void setActionMsg(const char* msg) {
  snprintf(g_lastActionMsg, sizeof(g_lastActionMsg), "%s", msg);
  Serial.printf("[UI] %s\n", g_lastActionMsg);
}

bool heaterCoreBusy() {
  return (phase == Phase::Waking || phase == Phase::Stopping || restart_heat || tx_inflight);
}

// Clear any pending CAN transmits (MCP2515 abort + software queue flush).
// Call on boot and whenever TX state changes (approve, go live, pause).
void clearPendingTransmits() {
  if (!can_ready) return;
  if (tx_inflight) {
    abortPendingTransmit();
  }
  clearQueue();
}

bool rvcTempValid(uint16_t raw) {
  return raw >= 7000U && raw <= 11500U;
}

float rvcRawToCelsius(uint16_t raw) {
  return (static_cast<float>(raw) * 0.03125f) - 273.0f;
}

uint16_t celsiusToHeaterRaw(float tempC) {
  long raw = lroundf((tempC + 50.0f) * 10.0f);
  if (raw < 100L) raw = 100L;
  if (raw > 1200L) raw = 1200L;
  return static_cast<uint16_t>(raw);
}

uint16_t celsiusToClampedFahrenheit(float tempC) {
  long f = lroundf((tempC * 9.0f / 5.0f) + 32.0f);
  if (f < static_cast<long>(MIN_SETPOINT_F)) f = MIN_SETPOINT_F;
  if (f > static_cast<long>(MAX_SETPOINT_F)) f = MAX_SETPOINT_F;
  return static_cast<uint16_t>(f);
}

bool isCoolingActive(uint32_t now) {
  if (g_simCoolingTest) {
    return true;
  }
  for (uint8_t i = 0; i < FIREFLY_COOLING_INSTANCES; ++i) {
    if (g_zoneCoolingActive[i]) {
      return true;
    }
  }
  if (g_externalCoolingActive && (now - g_externalCoolingRxMs) <= EXTERNAL_COOLING_HOLD_MS) {
    return true;
  }
  if (g_externalCoolingActive && (now - g_externalCoolingRxMs) > EXTERNAL_COOLING_HOLD_MS) {
    g_externalCoolingActive = false;
  }
  return false;
}

void pruneRateHistory(uint32_t now) {
  while (g_controlHistoryCount > 0) {
    uint8_t oldestIdx =
        (g_controlHistoryHead + MAX_CONTROL_CHANGES_PER_MIN - g_controlHistoryCount) %
        MAX_CONTROL_CHANGES_PER_MIN;
    if ((now - g_controlHistoryMs[oldestIdx]) >= RATE_WINDOW_MS) {
      g_controlHistoryCount--;
    } else {
      break;
    }
  }
}

bool canMakeControlChange(uint32_t now) {
  if (g_lastControlActionMs != 0 && (now - g_lastControlActionMs) < MIN_CONTROL_INTERVAL_MS) {
    return false;
  }
  pruneRateHistory(now);
  return g_controlHistoryCount < MAX_CONTROL_CHANGES_PER_MIN;
}

void recordControlChange(uint32_t now) {
  pruneRateHistory(now);
  g_controlHistoryMs[g_controlHistoryHead] = now;
  g_controlHistoryHead = (g_controlHistoryHead + 1) % MAX_CONTROL_CHANGES_PER_MIN;
  if (g_controlHistoryCount < MAX_CONTROL_CHANGES_PER_MIN) {
    g_controlHistoryCount++;
  }
  g_lastControlActionMs = now;
}

void issueSafeHeaterOff(const char* reason, uint32_t now) {
  g_pendingSetpointRestart = false;
  if (phase != Phase::Idle && phase != Phase::Stopping) {
    requestHeaterOff(reason);
    g_lastOffIssuedMs = now;
    recordControlChange(now);
    Serial.printf("[BRIDGE] OFF issued: %s\n", reason);
  } else if (restart_heat) {
    requestHeaterOff(reason);
    g_lastOffIssuedMs = now;
    recordControlChange(now);
    Serial.printf("[BRIDGE] Cancelled restart -> OFF: %s\n", reason);
  }
}

void recordRecent250(uint32_t canId, uint8_t dlc, const uint8_t* data, uint32_t now) {
  for (uint8_t i = 0; i < RECENT_250K_SLOTS; ++i) {
    if (g_recent250[i].id == canId) {
      g_recent250[i].dlc = dlc;
      g_recent250[i].ms = now;
      memcpy(g_recent250[i].data, data, dlc <= 8 ? dlc : 8);
      return;
    }
  }
  g_recent250[g_recent250Head].id = canId;
  g_recent250[g_recent250Head].dlc = dlc;
  g_recent250[g_recent250Head].ms = now;
  memcpy(g_recent250[g_recent250Head].data, data, dlc <= 8 ? dlc : 8);
  g_recent250Head = (g_recent250Head + 1) % RECENT_250K_SLOTS;
}

// ============================================================================
// Hook for Future AC Cooling Captures (Rule 4)
// ============================================================================
void decodeCoolingFrame(uint32_t dgn, uint8_t sa, uint8_t dlc, const uint8_t* data, uint32_t now) {
  (void)sa;
  (void)dlc;
  (void)data;
  (void)now;
  if (dgn == DGN_AC_COMMAND || dgn == DGN_AC_STATUS) {
    // Populate once dedicated AC cooling captures are analyzed
  }
}

// ============================================================================
// Firefly 250k Decoder (TWAI Listen-Only)
// ============================================================================
void updateFireflySetpoint(uint16_t newTempF, uint32_t now) {
  if (!g_hasFireflySetpoint || newTempF != g_fireflySetpointF) {
    g_fireflySetpointF = newTempF;
    g_hasFireflySetpoint = true;
    g_setpointLastChangedMs = now;
    Serial.printf("[FIREFLY] Setpoint -> %u F (30s settle timer started)\n", g_fireflySetpointF);
  }
}

void processThermostatFrame(uint32_t dgn, uint8_t dlc, const uint8_t* data, uint32_t now) {
  if (dlc < 7) return;

  const uint8_t inst = data[0];
  const uint8_t opMode = data[1] & 0x0F;

  if (inst < FIREFLY_COOLING_INSTANCES) {
    const bool coolingNow = (opMode == RVC_MODE_COOL);
    if (coolingNow != g_zoneCoolingActive[inst]) {
      g_zoneCoolingActive[inst] = coolingNow;
      Serial.printf("[FIREFLY] Zone %u cooling -> %s\n", inst, coolingNow ? "ON" : "OFF");
    }
  }

  if (inst != FIREFLY_HEATER_INSTANCE) return;

  if (dgn == DGN_THERMOSTAT_COMMAND_1) {
    g_lastCommand1RxMs = now;
  } else if (dgn == DGN_THERMOSTAT_STATUS_1) {
    if (g_lastCommand1RxMs != 0 && (now - g_lastCommand1RxMs) < CMD_STATUS_SUPPRESS_MS) {
      return;
    }
  }

  Mode mappedMode = Mode::Off;
  if (opMode == RVC_MODE_HEAT) {
    mappedMode = Mode::Heat;
  } else if (opMode == RVC_MODE_FAN_ONLY && BRIDGE_FIREFLY_FAN_TO_HEATER_FAN) {
    mappedMode = Mode::Fan;
  }

  if (mappedMode != g_fireflyDesiredMode || !g_thermostatValid) {
    g_fireflyDesiredMode = mappedMode;
    Serial.printf("[FIREFLY] Inst %u mode=%u -> Target=%s\n",
                  inst, opMode, modeText(g_fireflyDesiredMode));
  }

  const uint16_t heatRaw = static_cast<uint16_t>(data[3]) |
                           (static_cast<uint16_t>(data[4]) << 8);
  if (rvcTempValid(heatRaw)) {
    updateFireflySetpoint(celsiusToClampedFahrenheit(rvcRawToCelsius(heatRaw)), now);
  }

  g_thermostatValid = true;
  g_lastThermostatRxMs = now;
}

void processFireflyTwaiMessage(const twai_message_t& msg, uint32_t now) {
  if (!msg.extd || msg.rtr) return;

  const uint32_t canId = msg.identifier & 0x1FFFFFFFUL;
  g_250kRxCount++;
  g_250kLastRxMs = now;
  g_250kLastId = canId;
  g_lastCanRxMs = now;
  recordRecent250(canId, msg.data_length_code, msg.data, now);

  const uint32_t dgn = (canId >> 8) & 0x3FFFFUL;
  const uint8_t sa = static_cast<uint8_t>(canId & 0xFFU);

  if (dgn == DGN_THERMOSTAT_AMBIENT_STATUS) {
    if (msg.data_length_code >= 3 && msg.data[0] == FIREFLY_HEATER_INSTANCE) {
      const uint16_t raw = static_cast<uint16_t>(msg.data[1]) |
                           (static_cast<uint16_t>(msg.data[2]) << 8);
      if (rvcTempValid(raw)) {
        g_fireflyRoomRaw = celsiusToHeaterRaw(rvcRawToCelsius(raw));
        g_fireflyRoomRxMs = now;
        g_fireflyRoomValid = true;
      }
    }
    return;
  }

  if (dgn == DGN_THERMOSTAT_COMMAND_1 || dgn == DGN_THERMOSTAT_STATUS_1) {
    processThermostatFrame(dgn, msg.data_length_code, msg.data, now);
    return;
  }

  decodeCoolingFrame(dgn, sa, msg.data_length_code, msg.data, now);
}

void pollFireflyTwai(uint32_t now) {
  twai_message_t rxMsg{};
  uint8_t count = 0;
  while (count < MAX_RX_PER_LOOP && twai_receive(&rxMsg, 0) == ESP_OK) {
    processFireflyTwaiMessage(rxMsg, now);
    count++;
  }
}

// ============================================================================
// Commissioning Startup (Passive -> 0x60D Heartbeat -> Fallback OFF) & Bridge
// ============================================================================
void send500kHeartbeatPing(uint32_t now) {
  if (!can_ready) {
    setActionMsg("500k MCP2515 not initialized.");
    return;
  }
  if (enqueueHeartbeat()) {
    setActionMsg("Queued 0x60D heartbeat on 500k; listening for heater response...");
  } else {
    setActionMsg("500k TX queue full for 0x60D heartbeat.");
  }
}

void send500kOffWake(uint32_t now) {
  if (!can_ready) {
    setActionMsg("500k MCP2515 not initialized.");
    return;
  }
  RequestResult res = requestHeaterOff("500k wake OFF");
  g_lastOffIssuedMs = now;
  setActionMsg(res.message);
}

void serviceCommissioningAndBridge(uint32_t now) {
  // ========================================================================
  // ZERO TX until the user explicitly approves via the web UI.
  // No auto-advance, no auto-heartbeat, no auto-OFF fallback.
  // ========================================================================
  // Bus confirmation (RX only, no TX required)
  if (!g_bussesConfirmed && g_250kRxCount > 0 && g_500kRxCount > 0) {
    g_bussesConfirmed = true;
    setActionMsg("Both 250k and 500k buses confirmed active.");
  }

  // Zero TX unless GO LIVE is active
  if (!g_liveMode) {
    return;
  }

  // ======================== FULL LIVE BRIDGE MODE ===========================
  if (isCoolingActive(now)) {
    issueSafeHeaterOff("AC cooling active", now);
    return;
  }

  if (!g_thermostatValid || (now - g_lastThermostatRxMs) > THERMOSTAT_STALE_MS) {
    issueSafeHeaterOff("Firefly thermostat signal unavailable", now);
    return;
  }

  if (g_fireflyDesiredMode == Mode::Off) {
    issueSafeHeaterOff("Firefly OFF", now);
    return;
  }

  if (heaterCoreBusy()) {
    return;
  }

  if (g_fireflyDesiredMode == Mode::Fan) {
    if (!(phase == Phase::Running && requested == Mode::Fan)) {
      if ((now - g_lastOffIssuedMs) >= MIN_OFF_DWELL_MS && canMakeControlChange(now)) {
        if (phase == Phase::Running) {
          issueSafeHeaterOff("Mode change to FAN", now);
        } else {
          RequestResult res = requestHeaterMode(Mode::Fan, g_fireflySetpointF, 0);
          if (res.code == RequestCode::Accepted) {
            recordControlChange(now);
          }
        }
      }
    }
    return;
  }

  if (!controlRoomFresh(now) || !g_hasFireflySetpoint) {
    return;
  }

  if (g_pendingSetpointRestart) {
    if (phase != Phase::Idle || (now - g_lastOffIssuedMs) < MIN_OFF_DWELL_MS) {
      return;
    }
    if ((now - g_setpointLastChangedMs) < SETPOINT_SETTLE_MS) {
      return;
    }

    g_pendingResetTargetF = g_fireflySetpointF;
    RequestResult res = requestHeaterMode(Mode::Heat, g_pendingResetTargetF, 0);
    if (res.code == RequestCode::Accepted) {
      g_pendingSetpointRestart = false;
      Serial.printf("[BRIDGE] Restarting HEAT after OFF idle -> %u F\n", g_pendingResetTargetF);
    }
    return;
  }

  if (phase == Phase::Idle) {
    if ((now - g_lastOffIssuedMs) < MIN_OFF_DWELL_MS) return;
    if (!canMakeControlChange(now)) return;

    RequestResult res = requestHeaterMode(Mode::Heat, g_fireflySetpointF, 0);
    if (res.code == RequestCode::Accepted) {
      recordControlChange(now);
      Serial.printf("[BRIDGE] Starting HEAT -> %u F\n", g_fireflySetpointF);
    }
    return;
  }

  if (phase == Phase::Running && requested != Mode::Heat) {
    issueSafeHeaterOff("Switching from FAN to HEAT", now);
    return;
  }

  if (phase == Phase::Running && requested == Mode::Heat && g_fireflySetpointF != setpoint_f) {
    if ((now - g_setpointLastChangedMs) < SETPOINT_SETTLE_MS) return;
    if (!canMakeControlChange(now)) return;

    g_pendingSetpointRestart = true;
    g_pendingResetTargetF = g_fireflySetpointF;
    requestHeaterOff("Setpoint reset (OFF before reset)");
    g_lastOffIssuedMs = now;
    recordControlChange(now);
    Serial.printf("[BRIDGE] Setpoint settled 30s (%u F). Issued OFF before reset.\n",
                  g_pendingResetTargetF);
  }
}

// ============================================================================
// Web UI & REST API
// ============================================================================
const char HOME_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Firefly -> Espar Bridge — Home</title>
<style>
  body{font-family:system-ui,-apple-system,sans-serif;background:#111827;color:#f3f4f6;margin:0;padding:16px;max-width:780px;margin-inline:auto}
  .card{background:#1f2937;border:1px solid #374151;border-radius:10px;padding:16px;margin-bottom:16px}
  .badge{display:inline-block;padding:4px 9px;border-radius:999px;font-size:12px;font-weight:700}
  .ok{background:#065f46;color:#a7f3d0}.warn{background:#92400e;color:#fde68a}.live{background:#1d4ed8;color:#dbeafe}.bad{background:#7f1d1d;color:#fecaca}
  button{border:0;border-radius:10px;padding:28px 40px;font-weight:900;cursor:pointer;font-size:20px;min-height:72px;min-width:200px;display:block;width:100%;margin:10px 0}
  button:active{transform:scale(0.97)}
  .btn-pri{background:#2563eb;color:#fff}.btn-sec{background:#374151;color:#f3f4f6}
  .grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(150px,1fr));gap:10px;margin:12px 0}
  .kv{background:#111827;padding:10px 12px;border-radius:8px;font-size:13px}
  .kv b{display:block;color:#9ca3af;font-size:11px;text-transform:uppercase}
  .status-row{background:#111827;border:1px solid #374151;border-radius:8px;padding:14px;margin:14px 0}
  p{font-size:13px;color:#9ca3af;margin:8px 0}
  a{color:#93c5fd;text-decoration:none}
  a:hover{text-decoration:underline}
</style>
</head>
<body>
<div class="card">
  <h2 style="margin-top:0">Firefly &rarr; Espar Bridge</h2>
  <p>Main landing page. Status summary and links to every sub-page.</p>
</div>

<div class="status-row" id="homeStatus">
  <div class="grid">
    <div class="kv"><b>Phase</b><span id="homePhase" class="badge warn">-</span></div>
    <div class="kv"><b>Bridge TX</b><span id="homeTx" class="badge bad">IDLE</span></div>
    <div class="kv"><b>250k Firefly RX</b><span id="home250" class="badge bad">-</span></div>
    <div class="kv"><b>500k Heater RX/TX</b><span id="home500" class="badge bad">-</span></div>
    <div class="kv"><b>Errors</b><span id="homeErr" class="badge bad">-</span></div>
  </div>
</div>

<div class="card">
  <h3>Bridge Commissioning UI</h3>
  <p>Main control page: GO LIVE / STOP LIVE, telemetry, commissioning steps, recent TX/RX frames (500k MCP2515). No test buttons here.</p>
  <button class="btn-pri" onclick="location.href='/bridge'">Open Bridge UI</button>
</div>

<div class="card">
  <h3>500k Heater CAN Test</h3>
  <p>Test buttons send a single frame on the 500k MCP2515 bus. Disabled when LIVE BRIDGE is active.</p>
  <button class="btn-sec" onclick="location.href='/test-500k'">Open 500k Test Page</button>
</div>

<div class="card">
  <h3>250k Firefly CAN Test</h3>
  <p>Listen-only page showing primary Firefly frame status. No TX possible on 250k bus.</p>
  <button class="btn-sec" onclick="location.href='/test-250k'">Open 250k Test Page</button>
</div>

<div class="card">
  <h3>Access Point Settings</h3>
  <p>Change Wi-Fi AP name (SSID) and password. Saved in ESP32 NVS.</p>
  <button class="btn-sec" onclick="location.href='/settings'">Open Settings</button>
</div>

<script>
async function refresh(){
  try{
    const r = await fetch('/api/status');
    const s = await r.json();
    const p = s.phase;
    document.getElementById('homePhase').textContent = (p === 6) ? 'LIVE BRIDGE' : ('Step ' + p);
    document.getElementById('homePhase').className = 'badge ' + (p === 6 ? 'live' : 'warn');
    document.getElementById('homeTx').textContent = s.liveMode ? 'LIVE' : 'IDLE';
    document.getElementById('homeTx').className = 'badge ' + (s.liveMode ? 'live' : 'bad');
    document.getElementById('home250').textContent = s.rx250 + ' (miss=' + s.twaiMiss + ' err=' + s.twaiErr + ')';
    document.getElementById('home250').className = 'badge ' + (s.rx250 > 0 ? 'ok' : 'bad');
    document.getElementById('home500').textContent = s.rx500 + ' / ' + s.tx500;
    document.getElementById('home500').className = 'badge ' + (s.rx500 > 0 ? 'ok' : 'bad');
    document.getElementById('homeErr').textContent = s.errTotal + (s.errRep > 1 ? ' (x' + s.errRep + ')' : '');
  } catch(e){}
}
setInterval(refresh, 1000);
refresh();
</script>
</body>
</html>
)rawliteral";

const char BRIDGE_HTML[] PROGMEM = R"rawliteral(
<style>
  body{font-family:system-ui,-apple-system,sans-serif;background:#111827;color:#f3f4f6;margin:0;padding:12px;max-width:780px;margin-inline:auto}
  .sticky{position:sticky;top:0;background:#1f2937;border:1px solid #374151;border-radius:10px;padding:12px;margin-bottom:12px;z-index:10}
  .row{display:flex;flex-wrap:wrap;gap:8px;align-items:center;justify-content:space-between}
  .card{background:#1f2937;border:1px solid #374151;border-radius:10px;padding:14px;margin-bottom:12px}
  .badge{display:inline-block;padding:4px 9px;border-radius:999px;font-size:12px;font-weight:700}
.ok{background:#065f46;color:#a7f3d0}.warn{background:#92400e;color:#fde68a}.live{background:#1d4ed8;color:#dbeafe}.bad{background:#7f1d1d;color:#fecaca}
button{border:0;border-radius:10px;padding:24px 36px;font-weight:900;cursor:pointer;font-size:19px;min-height:64px;min-width:140px}
button:active{transform:scale(0.97)}
button.sent{background:#6b7280!important;color:#e5e7eb!important;opacity:1;pointer-events:none}
button.sent:after{content:" ▪"}
  button:disabled{opacity:.4;cursor:not-allowed}
  .btn-live{background:#16a34a;color:#fff}.btn-warn{background:#d97706;color:#fff}
  .btn-sec{background:#374151;color:#f3f4f6}.btn-pri{background:#2563eb;color:#fff}.btn-red{background:#dc2626;color:#fff}
  .grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(160px,1fr));gap:8px;margin-top:8px}
  .kv{background:#111827;padding:8px 10px;border-radius:8px;font-size:13px}
  .kv b{display:block;color:#9ca3af;font-size:11px;text-transform:uppercase}
  pre{background:#111827;padding:10px;border-radius:8px;overflow:auto;font-size:12px;margin:8px 0 0}
  h2{margin:0 0 8px;font-size:17px}
  input{background:#111827;border:1px solid #374151;color:#f3f4f6;padding:6px 8px;border-radius:6px;width:100%;box-sizing:border-box}
  label{font-size:12px;color:#9ca3af;display:block;margin-bottom:4px}
</style>
</head>
<body>
<div class="sticky">
  <div class="row">
    <div>
      <span id="phaseBadge" class="badge warn">LOADING</span>
      <span id="txBadge" class="badge bad">IDLE</span>
      <span id="b250Badge" class="badge warn">250k: 0</span>
      <span id="b500Badge" class="badge warn">500k: 0</span>
    </div>
    <div style="display:flex;gap:8px">
      <button class="btn-sec" onclick="location.href='/'">Home</button>
      <button class="btn-sec" onclick="history.back()">Back</button>
      <button id="btnGoLiveTop" class="btn-live" style="font-size:18px;padding:20px 32px;min-height:60px" onclick="act('golive')">GO LIVE (Skip Tests)</button>
    </div>
  </div>
  <div id="msgLine" style="margin-top:8px;font-size:13px;color:#d1d5db"></div>
</div>

<div class="card">
  <h2>Live Telemetry</h2>
  <div class="grid">
    <div class="kv"><b>250k Firefly RX</b><span id="t250">-</span></div>
    <div class="kv"><b>500k Heater RX / TX</b><span id="t500">-</span></div>
    <div class="kv"><b>Firefly Command</b><span id="tFf">-</span></div>
    <div class="kv"><b>Ambient Temp</b><span id="tRoom">-</span></div>
    <div class="kv"><b>Heater Core (0x2C4)</b><span id="tHeat">-</span></div>
    <div class="kv"><b>30s Settle / Cool</b><span id="tRules">-</span></div>
  </div>
</div>

<div class="card">
  <h2>Commissioning Step</h2>
  <p id="stepTitle" style="font-size:16px;color:#9ca3af">Step 0: Passive Listen</p>
  <p id="stepDesc" style="font-size:14px;color:#d1d5db;margin:6px 0 12px">Listening passively on 250k TWAI and 500k MCP2515. No frame will be sent until you approve TX.</p>
</div>

<div class="card">
  <h2>Recent 250k Firefly Frames (TWAI Listen-Only)</h2>
  <pre id="recent250">Waiting for frames...</pre>
</div>

<div class="card">
  <h2>Recent TX / RX Frames (500k MCP2515)</h2>
  <pre id="txFrames">No frames sent yet...</pre>
</div>

<script>
const STEPS = [
  {t:"Step 1: Passive Listen (Zero TX)", d:"Listening passively on 250k TWAI and 500k MCP2515. No frame will be sent until you click Approve TX."},
  {t:"Step 2: TX Approved — Manual Probes", d:"TX is approved. Use the buttons below to send a single 0x60D heartbeat or safe OFF probe on 500k. Nothing sends automatically."},
  {t:"Step 3: Verify 250k Firefly Decoding", d:"Tap Furnace, Setpoint +/-, Cool, and Heat Pump on Firefly and verify the decoded values above match."},
  {t:"Step 4: Test Safe 500k OFF Command", d:"Send a benign OFF command to the 500k Airtronic heater and confirm TX/RX increments and heater moves to Idle."},
  {t:"Step 5: Verify 30s Setpoint Settle & Cooling Override", d:"Adjust Firefly setpoint to watch the 30s settle countdown above, and toggle Simulated Cooling to verify immediate OFF override."},
  {t:"Step 6: Optional Live HEAT / OFF Check", d:"Optionally send a live HEAT command (requires fresh ambient temp and Cooling=OFF), then click Test OFF or GO LIVE."},
  {t:"Step 7: LIVE BRIDGE ACTIVE", d:"Automatic bridging is active with all safety rules (30s settle, OFF before reset, AC cooling override, rate limiting)."}
];

async function act(cmd){
  document.querySelectorAll('button').forEach(b=>{b.classList.add('sent');b.disabled=true});
  const res = await fetch('/api/action?cmd='+encodeURIComponent(cmd), {method:'POST'});
  const t = await res.text();
  document.querySelectorAll('button.sent').forEach(b=>{b.classList.remove('sent');b.disabled=false});
  refresh();
}

function el(id){return document.getElementById(id);}

async function refresh(){
  try{
    const r = await fetch('/api/status');
    const s = await r.json();
    const p = s.phase;

    el('phaseBadge').textContent = (p === 6) ? 'LIVE BRIDGE' : ('TEST STEP ' + p);
    el('phaseBadge').className = 'badge ' + (p === 6 ? 'live' : 'warn');

    el('txBadge').textContent = s.liveMode ? 'LIVE BRIDGE' : 'IDLE';
    el('txBadge').className = 'badge ' + (s.liveMode ? 'live' : 'bad');

    el('b250Badge').textContent = '250k RX: ' + s.rx250;
    el('b250Badge').className = 'badge ' + (s.rx250 > 0 ? 'ok' : 'bad');

    el('b500Badge').textContent = '500k RX: ' + s.rx500;
    el('b500Badge').className = 'badge ' + (s.rx500 > 0 ? 'ok' : 'bad');

    const isLive = (p === 6);
    const topBtn = el('btnGoLiveTop');
    topBtn.style.display = 'inline-block';
    if(isLive){
      topBtn.textContent = 'STOP LIVE BRIDGE';
      topBtn.className = 'btn-red';
      topBtn.onclick = function(){ act('pause'); };
    } else {
      topBtn.textContent = 'GO LIVE (Skip Tests)';
      topBtn.className = 'btn-live';
      topBtn.onclick = function(){ act('golive'); };
    }
    el('msgLine').textContent = s.msg;

    el('t250').textContent = s.rx250 + ' (miss=' + s.twaiMiss + ' err=' + s.twaiErr + ')';
    el('t500').textContent = s.rx500 + ' / ' + s.tx500 + (s.last500 ? ' ('+s.last500+')' : '');
    el('tFf').textContent = s.ffMode + ' @ ' + s.ffSpF + ' F';
    el('tRoom').textContent = (s.roomFresh ? 'FRESH ' : 'STALE ') + s.roomF + ' F';
    el('tHeat').textContent = s.corePhase + '/' + s.heaterMode + ' @ ' + s.heaterSpF + 'F' +
      ' | St=0x' + s.stateHex + ' Flt=0x' + s.faultHex;
    el('tRules').textContent = 'Settle ' + s.settleRemS + 's | Cool=' + (s.cool ? 'ON' : 'OFF') +
      ' | Err=' + s.errTotal + (s.errRep > 1 ? ' (x' + s.errRep + ')' : '');

    const info = STEPS[p] || STEPS[0];
    el('stepTitle').textContent = info.t;
    el('stepDesc').textContent = info.d;

    el('recent250').textContent = s.frames.length ? s.frames.join('\n') : 'No 250k frames yet...';
    const txLines = s.txFrames.length ? s.txFrames : [];
    const rxLines = s.rxFrames.length ? s.rxFrames : [];
    const allLines = [...txLines, ...rxLines];
    let html = '';
    if (allLines.length === 0) {
      html = 'No frames yet...';
    } else {
      if (s.txFailed > 0) {
        html += '<span style="color:#fecaca">FAILED TX: ' + s.txFailed + '</span>\n';
      }
      allLines.forEach(function(line){
        if (line.startsWith('TX')) {
          html += '<span style="color:#a7f3d0">' + line + '</span>\n';
        } else if (line.startsWith('RX')) {
          html += '<span style="color:#93c5fd">' + line + '</span>\n';
        } else {
          html += line + '\n';
        }
      });
    }
    el('txFrames').innerHTML = html;
  } catch(e){}
}

setInterval(refresh, 1000);
refresh();
</script>
</body>
</html>
)rawliteral";

const char SETTINGS_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Bridge Settings — Firefly -> Espar</title>
<style>
  body{font-family:system-ui,-apple-system,sans-serif;background:#111827;color:#f3f4f6;margin:0;padding:12px;max-width:560px;margin-inline:auto}
  .card{background:#1f2937;border:1px solid #374151;border-radius:10px;padding:16px;margin-bottom:12px}
  label{font-size:12px;color:#9ca3af;display:block;margin-bottom:4px;text-transform:uppercase}
input{background:#111827;border:1px solid #374151;color:#f3f4f6;padding:8px 10px;border-radius:6px;width:100%;box-sizing:border-box}
button{border:0;border-radius:10px;padding:24px 36px;font-weight:900;cursor:pointer;font-size:19px;min-height:64px;min-width:140px}
button:active{transform:scale(0.97)}
button.sent{background:#6b7280!important;color:#e5e7eb!important;opacity:1;pointer-events:none}
button.sent:after{content:" ▪"}
  .btn-pri{background:#2563eb;color:#fff}.btn-sec{background:#374151;color:#f3f4f6}
  .btn-red{background:#dc2626;color:#fff}
  p{font-size:13px;color:#9ca3af;margin:8px 0}
  .warn{color:#fde68a}
  a{color:#93c5fd;text-decoration:none}
  a:hover{text-decoration:underline}
</style>
</head>
<body>
<div class="nav-row">
  <button class="btn-sec" onclick="location.href='/'">Home</button>
  <button class="btn-sec" onclick="history.back()">Back</button>
</div>

<div class="card">
  <h2 style="margin-top:0">Access Point Settings</h2>
  <form id="settingsForm">
    <label>AP Name (SSID)</label>
    <input id="ssid" name="ssid" maxlength="32" required>
    <label>AP Password (leave blank to keep current)</label>
    <input id="pass" name="pass" type="password" maxlength="63">
    <p class="warn">Changing the AP will disconnect this page. Reconnect to the new network and reopen the bridge URL after saving.</p>
    <div style="display:flex;gap:8px;margin-top:12px">
      <button class="btn-pri" type="submit">Save & Apply</button>
      <button type="button" class="btn-sec" onclick="location.href='/'">Cancel</button>
      <button type="button" class="btn-red" style="margin-left:auto" onclick="if(confirm('Reset AP settings to defaults?')){fetch('/settings/reset',{method:'POST'}).then(()=>location.reload())}">Reset to Defaults</button>
    </div>
  </form>
  <p id="msg" style="margin-top:10px"></p>
</div>
<script>
async function load(){
  const r = await fetch('/api/settings');
  const j = await r.json();
  document.getElementById('ssid').value = j.ssid || '';
  document.getElementById('msg').textContent = j.msg || '';
}
document.getElementById('settingsForm').addEventListener('submit', async (e)=>{
  e.preventDefault();
  const ssid = document.getElementById('ssid').value;
  const pass = document.getElementById('pass').value;
  const form = new FormData();
  form.append('ssid', ssid);
  form.append('pass', pass);
  const r = await fetch('/settings/save', {method:'POST', body:form});
  const t = await r.text();
  const msg = document.getElementById('msg');
  if(r.ok){ msg.style.color='#a7f3d0'; msg.textContent = 'Saved. Reconnect to AP "' + ssid + '" and reload.'; setTimeout(()=>location.href='/', 1500); }
  else { msg.style.color='#fecaca'; msg.textContent = 'Save failed: ' + t; }
});
load();
</script>
</body>
</html>
)rawliteral";

const char TEST_500K_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>500k Heater CAN Test — Firefly -> Espar Bridge</title>
<style>
  body{font-family:system-ui,-apple-system,sans-serif;background:#111827;color:#f3f4f6;margin:0;padding:16px;max-width:780px;margin-inline:auto}
  .card{background:#1f2937;border:1px solid #374151;border-radius:10px;padding:16px;margin-bottom:16px}
  .badge{display:inline-block;padding:4px 9px;border-radius:999px;font-size:12px;font-weight:700}
  .ok{background:#065f46;color:#a7f3d0}.warn{background:#92400e;color:#fde68a}.live{background:#1d4ed8;color:#dbeafe}.bad{background:#7f1d1d;color:#fecaca}
  button{border:0;border-radius:10px;padding:24px 36px;font-weight:900;cursor:pointer;font-size:19px;min-height:64px;min-width:140px;display:block;width:100%;margin:10px 0}
  button:active{transform:scale(0.97)}
  button.sent{background:#6b7280!important;color:#e5e7eb!important;opacity:1;pointer-events:none}
  button.sent:after{content:" ▪"}
  button:disabled{opacity:.4;cursor:not-allowed}
  .btn-pri{background:#2563eb;color:#fff}.btn-sec{background:#374151;color:#f3f4f6}
  .btn-warn{background:#d97706;color:#fff}.btn-red{background:#dc2626;color:#fff}
  .btn-live{background:#16a34a;color:#fff}
  .grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(150px,1fr));gap:10px;margin:12px 0}
  .kv{background:#111827;padding:10px 12px;border-radius:8px;font-size:13px}
  .kv b{display:block;color:#9ca3af;font-size:11px;text-transform:uppercase}
  pre{background:#111827;padding:10px;border-radius:8px;overflow:auto;font-size:12px;margin:8px 0 0}
  h2{margin:0 0 8px;font-size:17px}
  h3{margin:0 0 8px;font-size:15px;color:#9ca3af}
  p{font-size:13px;color:#d1d5db;margin:8px 0}
  .nav-row{display:flex;gap:8px;flex-wrap:wrap;align-items:center;margin-bottom:12px}
  .result{padding:8px 12px;border-radius:8px;margin:10px 0;font-size:13px}
  .result.ok{background:#065f46;color:#a7f3d0}
  .result.bad{background:#7f1d1d;color:#fecaca}
  .result.none{background:#374151;color:#9ca3af}
  .live-toggle{background:#1f2937;border:1px solid #374151;border-radius:8px;padding:12px;margin-bottom:16px;display:flex;gap:8px;align-items:center;justify-content:space-between}
</style>
</head>
<body>
<div class="card">
  <h2 style="margin-top:0">500k Heater CAN Test</h2>
  <p>Test buttons send a single frame on the 500k MCP2515 bus. Disabled when LIVE BRIDGE is active.</p>
</div>

<div class="nav-row">
  <button class="btn-sec" onclick="location.href='/'">Home</button>
  <button class="btn-sec" onclick="history.back()">Back</button>
</div>

<div class="live-toggle" id="liveToggle500k">
  <span><strong id="liveLabel500k">IDLE</strong> — Bridge TX</span>
  <button id="liveBtn500k" class="btn-live" onclick="act('golive')">GO LIVE</button>
</div>

<div class="card">
  <h3>Last Test Result</h3>
  <div id="testResult500k" class="result none">No test run yet.</div>
</div>

<div class="card">
  <h3>Test Buttons (500k CAN)</h3>
  <p id="testButtonsDesc500k" style="font-size:13px;color:#d1d5db;margin:6px 0 12px">Bridge is IDLE. Test buttons are enabled.</p>
  <div id="testControls500k" style="display:flex;flex-wrap:wrap;gap:12px"></div>
</div>

<div class="card">
  <h3>Sent Test / Control Frames (500k MCP2515)</h3>
  <pre id="txFrames500k">No frames sent yet...</pre>
</div>

<script>
async function act(cmd){
  document.querySelectorAll('button').forEach(b=>{b.classList.add('sent');b.disabled=true});
  const res = await fetch('/api/action?cmd='+encodeURIComponent(cmd), {method:'POST'});
  const t = await res.text();
  document.querySelectorAll('button.sent').forEach(b=>{b.classList.remove('sent');b.disabled=false});
  refresh();
}

function el(id){return document.getElementById(id);}

async function refresh(){
  try{
    const r = await fetch('/api/status');
    const s = await r.json();
    const liveMode = s.liveMode === 'true';

    const liveBtn = el('liveBtn500k');
    const liveLabel = el('liveLabel500k');
    if(liveMode){
      liveLabel.textContent = 'LIVE BRIDGE';
      liveLabel.className = 'badge live';
      liveBtn.textContent = 'STOP LIVE BRIDGE';
      liveBtn.className = 'btn-red';
      liveBtn.onclick = function(){ act('pause'); };
    } else {
      liveLabel.textContent = 'IDLE';
      liveLabel.className = 'badge bad';
      liveBtn.textContent = 'GO LIVE';
      liveBtn.className = 'btn-live';
      liveBtn.onclick = function(){ act('golive'); };
    }

    const resDiv = el('testResult500k');
    if(s.lastTestMs > 0){
      const ok = s.lastTestOk === 'true';
      resDiv.className = 'result ' + (ok ? 'ok' : 'bad');
      resDiv.textContent = s.lastTestCmd + ' — ' + (ok ? 'OK (frame queued)' : 'FAILED (blocked or not accepted)');
    } else {
      resDiv.className = 'result none';
      resDiv.textContent = 'No test run yet.';
    }

    const disabled = liveMode ? 'disabled' : '';
    const disabledTip = liveMode ? ' (bridge is live — tests disabled)' : '';
    el('testButtonsDesc500k').textContent = liveMode
      ? 'LIVE BRIDGE is active. Test buttons are disabled.'
      : 'Bridge is IDLE. Test buttons are enabled.';

    let testBtns = '';
    testBtns += `<button class="btn-pri" ${disabled} onclick="act('hb500')">Ping 1x 0x60D Heartbeat (500k CAN)${disabledTip}</button>`;
    testBtns += `<button class="btn-sec" ${disabled} onclick="act('wake500')">Send 1x Safe OFF Probe (500k CAN)${disabledTip}</button>`;
    testBtns += `<button class="btn-warn" ${disabled} onclick="act('test_off')">Test OFF — Cancels All Tests${disabledTip}</button>`;
    testBtns += `<button class="btn-red" ${disabled} onclick="act('test_heat')">Test Live HEAT (${s.ffSpF} F) (500k CAN)${disabledTip}</button>`;
    testBtns += `<button class="btn-sec" ${disabled} onclick="act('listen250k')">Listen 250k (TWAI CAN - RX Only)${disabledTip}</button>`;
    el('testControls500k').innerHTML = testBtns;

    el('txFrames500k').textContent = s.txFrames.length ? s.txFrames.join('\n') : 'No frames sent yet...';
  } catch(e){}
}
setInterval(refresh, 1000);
refresh();
</script>
</body>
</html>
)rawliteral";

const char TEST_250K_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>250k Firefly CAN Test — Firefly -> Espar Bridge</title>
<style>
  body{font-family:system-ui,-apple-system,sans-serif;background:#111827;color:#f3f4f6;margin:0;padding:16px;max-width:780px;margin-inline:auto}
  .card{background:#1f2937;border:1px solid #374151;border-radius:10px;padding:16px;margin-bottom:16px}
  .badge{display:inline-block;padding:4px 9px;border-radius:999px;font-size:12px;font-weight:700}
  .ok{background:#065f46;color:#a7f3d0}.warn{background:#92400e;color:#fde68a}.live{background:#1d4ed8;color:#dbeafe}.bad{background:#7f1d1d;color:#fecaca}
  button{border:0;border-radius:10px;padding:24px 36px;font-weight:900;cursor:pointer;font-size:19px;min-height:64px;min-width:140px;display:block;width:100%;margin:10px 0}
  button:active{transform:scale(0.97)}
  button.sent{background:#6b7280!important;color:#e5e7eb!important;opacity:1;pointer-events:none}
  button.sent:after{content:" ▪"}
  button:disabled{opacity:.4;cursor:not-allowed}
  .btn-pri{background:#2563eb;color:#fff}.btn-sec{background:#374151;color:#f3f4f6}
  .btn-live{background:#16a34a;color:#fff}
  .grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(150px,1fr));gap:10px;margin:12px 0}
  .kv{background:#111827;padding:10px 12px;border-radius:8px;font-size:13px}
  .kv b{display:block;color:#9ca3af;font-size:11px;text-transform:uppercase}
  pre{background:#111827;padding:10px;border-radius:8px;overflow:auto;font-size:12px;margin:8px 0 0}
  h2{margin:0 0 8px;font-size:17px}
  h3{margin:0 0 8px;font-size:15px;color:#9ca3af}
  p{font-size:13px;color:#d1d5db;margin:8px 0}
  .nav-row{display:flex;gap:8px;flex-wrap:wrap;align-items:center;margin-bottom:12px}
  .live-toggle{background:#1f2937;border:1px solid #374151;border-radius:8px;padding:12px;margin-bottom:16px;display:flex;gap:8px;align-items:center;justify-content:space-between}
</style>
</head>
<body>
<div class="card">
  <h2 style="margin-top:0">250k Firefly CAN Test</h2>
  <p>Listen-only page showing the status of primary Firefly frames the bridge decodes. No TX possible on 250k bus.</p>
</div>

<div class="nav-row">
  <button class="btn-sec" onclick="location.href='/'">Home</button>
  <button class="btn-sec" onclick="history.back()">Back</button>
</div>

<div class="live-toggle" id="liveToggle250k">
  <span><strong id="liveLabel250k">IDLE</strong> — Bridge TX</span>
  <button id="liveBtn250k" class="btn-live" onclick="act('golive')">GO LIVE</button>
</div>

<div class="card">
  <h3>Primary Firefly Frame Status (250k TWAI Listen-Only)</h3>
  <div class="grid">
    <div class="kv"><b>Heater Mode</b><span id="ffMode250k">-</span></div>
    <div class="kv"><b>Mode Last Updated</b><span id="lastModeMs250k">never</span></div>
    <div class="kv"><b>Setpoint</b><span id="ffSpF250k">-</span> °F</div>
    <div class="kv"><b>Setpoint Last Updated</b><span id="lastSetpointMs250k">never</span></div>
    <div class="kv"><b>Ambient Temp</b><span id="roomF250k">-</span> °F</div>
    <div class="kv"><b>Ambient Last Updated</b><span id="lastRoomMs250k">never</span></div>
    <div class="kv"><b>Last 250k Frame</b><span id="last250RxMs250k">never</span></div>
    <div class="kv"><b>250k RX Count</b><span id="rx250250k">0</span></div>
  </div>
  <p style="font-size:12px;color:#9ca3af">Mode values: OFF=heater off, COOL=cooling active (forces heater OFF), HEAT=heater heating, AUTO/FAN_ONLY/AUX_HEAT=heater OFF</p>
</div>

<div class="card">
  <h3>Recent 250k Firefly Frames (TWAI Listen-Only)</h3>
  <pre id="recent250250k">Waiting for frames...</pre>
</div>

<script>
async function act(cmd){
  document.querySelectorAll('button').forEach(b=>{b.classList.add('sent');b.disabled=true});
  const res = await fetch('/api/action?cmd='+encodeURIComponent(cmd), {method:'POST'});
  const t = await res.text();
  document.querySelectorAll('button.sent').forEach(b=>{b.classList.remove('sent');b.disabled=false});
  refresh();
}

function el(id){return document.getElementById(id);}

function fmtMs(ms){
  if(!ms || ms === 0) return 'never';
  const s = Math.floor((Date.now() - ms) / 1000);
  if(s < 60) return s + 's ago';
  if(s < 3600) return Math.floor(s/60) + 'm ago';
  return Math.floor(s/3600) + 'h ago';
}

async function refresh(){
  try{
    const r = await fetch('/api/status');
    const s = await r.json();
    const liveMode = s.liveMode === 'true';

    const liveBtn = el('liveBtn250k');
    const liveLabel = el('liveLabel250k');
    if(liveMode){
      liveLabel.textContent = 'LIVE BRIDGE';
      liveLabel.className = 'badge live';
      liveBtn.textContent = 'STOP LIVE BRIDGE';
      liveBtn.className = 'btn-red';
      liveBtn.onclick = function(){ act('pause'); };
    } else {
      liveLabel.textContent = 'IDLE';
      liveLabel.className = 'badge bad';
      liveBtn.textContent = 'GO LIVE';
      liveBtn.className = 'btn-live';
      liveBtn.onclick = function(){ act('golive'); };
    }

    el('ffMode250k').textContent = s.ffMode;
    el('ffMode250k').className = 'badge ' + (s.ffMode === 'OFF' ? 'bad' : (s.ffMode === 'HEAT' ? 'ok' : 'warn'));
    el('lastModeMs250k').textContent = fmtMs(s.lastModeMs);
    el('ffSpF250k').textContent = s.ffSpF;
    el('lastSetpointMs250k').textContent = fmtMs(s.lastSetpointMs);
    el('roomF250k').textContent = s.roomFresh ? s.roomF : 'STALE';
    el('roomF250k').className = 'badge ' + (s.roomFresh ? 'ok' : 'bad');
    el('lastRoomMs250k').textContent = fmtMs(s.lastRoomMs);
    el('last250RxMs250k').textContent = fmtMs(s.last250RxMs);
    el('rx250250k').textContent = s.rx250;

    el('recent250250k').textContent = s.frames.length ? s.frames.join('\n') : 'No 250k frames yet...';
  } catch(e){}
}
setInterval(refresh, 1000);
refresh();
</script>
</body>
</html>
)rawliteral";

void handleRoot() {
  server.sendHeader("Cache-Control", "no-store");
  server.send_P(200, "text/html; charset=utf-8", HOME_HTML);
}

void handleBridge() {
  server.sendHeader("Cache-Control", "no-store");
  server.send_P(200, "text/html; charset=utf-8", BRIDGE_HTML);
}

void handleSettings() {
  server.sendHeader("Cache-Control", "no-store");
  char json[320];
  snprintf(json, sizeof(json),
           "{\"ssid\":\"%s\",\"pass\":\"%s\",\"msg\":\"AP settings\"}",
           g_ap_ssid, g_ap_pass);
  server.send(200, "application/json", json);
}

void handleSettingsPage() {
  server.sendHeader("Cache-Control", "no-store");
  server.send_P(200, "text/html; charset=utf-8", SETTINGS_HTML);
}

void handleSettingsSave() {
  String ssid = server.arg("ssid");
  String pass = server.arg("pass");
  if (ssid.length() == 0) {
    server.send(400, "text/plain", "SSID is required");
    return;
  }
  if (ssid.length() > 32) {
    server.send(400, "text/plain", "SSID too long (max 32)");
    return;
  }
  if (pass.length() > 0 && pass.length() < 8) {
    server.send(400, "text/plain", "Password must be at least 8 chars or left blank");
    return;
  }
  const char* passStr = pass.length() == 0 ? g_ap_pass : pass.c_str();
  if (!saveApSettings(ssid.c_str(), passStr)) {
    server.send(500, "text/plain", "NVS save failed");
    return;
  }
  applyApSettings();
  server.send(200, "text/plain", "OK");
}

void handleSettingsReset() {
  snprintf(g_ap_ssid, sizeof(g_ap_ssid), "%s", BRIDGE_AP_SSID);
  snprintf(g_ap_pass, sizeof(g_ap_pass), "%s", BRIDGE_AP_PASS);
  if (!saveApSettings(g_ap_ssid, g_ap_pass)) {
    server.send(500, "text/plain", "NVS reset failed");
    return;
  }
  applyApSettings();
  server.send(200, "text/plain", "OK");
}

void handleTest500k() {
  server.sendHeader("Cache-Control", "no-store");
  server.send_P(200, "text/html; charset=utf-8", TEST_500K_HTML);
}

void handleTest250k() {
  server.sendHeader("Cache-Control", "no-store");
  server.send_P(200, "text/html; charset=utf-8", TEST_250K_HTML);
}

void handleStatus() {
  const uint32_t now = millis();

  twai_status_info_t twaiStatus{};
  uint32_t twaiMiss = 0;
  uint32_t twaiErr = 0;
  if (g_fireflyTwaiReady && twai_get_status_info(&twaiStatus) == ESP_OK) {
    twaiMiss = twaiStatus.rx_missed_count;
    twaiErr = twaiStatus.bus_error_count;
  }

  float roomF = 0.0f;
  if (g_fireflyRoomValid) {
    float c = static_cast<float>(g_fireflyRoomRaw) / 10.0f - 50.0f;
    roomF = c * 9.0f / 5.0f + 32.0f;
  }

  uint32_t settleRemS = 0;
  if (g_hasFireflySetpoint && (now - g_setpointLastChangedMs) < SETPOINT_SETTLE_MS) {
    settleRemS = (SETPOINT_SETTLE_MS - (now - g_setpointLastChangedMs) + 999UL) / 1000UL;
  }

  char framesJson[700];
  size_t pos = 0;
  pos += snprintf(framesJson + pos, sizeof(framesJson) - pos, "[");
  bool first = true;
  for (uint8_t i = 0; i < RECENT_250K_SLOTS; ++i) {
    uint8_t idx = (g_recent250Head + i) % RECENT_250K_SLOTS;
    const RecentFrame& rf = g_recent250[idx];
    if (rf.id == 0) continue;
    char hexBytes[24];
    size_t hp = 0;
    for (uint8_t b = 0; b < rf.dlc && b < 8; ++b) {
      hp += snprintf(hexBytes + hp, sizeof(hexBytes) - hp, "%02X%s", rf.data[b], (b + 1 < rf.dlc) ? " " : "");
    }
    uint32_t dgn = (rf.id >> 8) & 0x3FFFFUL;
    pos += snprintf(framesJson + pos, sizeof(framesJson) - pos,
                    "%s\"%08lX (DGN %05lX): %s\"",
                    first ? "" : ",",
                    static_cast<unsigned long>(rf.id),
                    static_cast<unsigned long>(dgn),
                    hexBytes);
    first = false;
  }
  snprintf(framesJson + pos, sizeof(framesJson) - pos, "]");

  char txFramesJson[700];
  pos = 0;
  pos += snprintf(txFramesJson + pos, sizeof(txFramesJson) - pos, "[");
  first = true;
  for (uint8_t i = 0; i < RECENT_TX_SLOTS; ++i) {
    uint8_t idx = (g_recentTxHead + i) % RECENT_TX_SLOTS;
    const RecentFrame& rf = g_recentTx[idx];
    if (rf.id == 0) continue;
    char hexBytes[24];
    size_t hp = 0;
    for (uint8_t b = 0; b < rf.dlc && b < 8; ++b) {
      hp += snprintf(hexBytes + hp, sizeof(hexBytes) - hp, "%02X%s", rf.data[b], (b + 1 < rf.dlc) ? " " : "");
    }
    pos += snprintf(txFramesJson + pos, sizeof(txFramesJson) - pos,
                    "%s\"TX %08lX: %s\"",
                    first ? "" : ",",
                    static_cast<unsigned long>(rf.id),
                    hexBytes);
    first = false;
  }
  snprintf(txFramesJson + pos, sizeof(txFramesJson) - pos, "]");

  char rxFramesJson[700];
  pos = 0;
  pos += snprintf(rxFramesJson + pos, sizeof(rxFramesJson) - pos, "[");
  first = true;
  for (uint8_t i = 0; i < RECENT_RX_SLOTS; ++i) {
    uint8_t idx = (g_recentRxHead + i) % RECENT_RX_SLOTS;
    const RecentFrame& rf = g_recentRx[idx];
    if (rf.id == 0) continue;
    char hexBytes[24];
    size_t hp = 0;
    for (uint8_t b = 0; b < rf.dlc && b < 8; ++b) {
      hp += snprintf(hexBytes + hp, sizeof(hexBytes) - hp, "%02X%s", rf.data[b], (b + 1 < rf.dlc) ? " " : "");
    }
    pos += snprintf(rxFramesJson + pos, sizeof(rxFramesJson) - pos,
                    "%s\"RX %08lX: %s\"",
                    first ? "" : ",",
                    static_cast<unsigned long>(rf.id),
                    hexBytes);
    first = false;
  }
  snprintf(rxFramesJson + pos, sizeof(rxFramesJson) - pos, "]");

  char json[1800];
   snprintf(json, sizeof(json),
            "{\"phase\":%u,\"bussesOk\":%s,\"rx250\":%lu,\"rx500\":%lu,\"tx500\":%lu,\"txFailed\":%lu,"
            "\"last500\":\"%03lX\",\"twaiMiss\":%lu,\"twaiErr\":%lu,"
            "\"ffMode\":\"%s\",\"ffSpF\":%u,\"roomFresh\":%s,\"roomF\":%.1f,"
            "\"corePhase\":\"%s\",\"heaterMode\":\"%s\",\"heaterSpF\":%u,"
            "\"stateHex\":\"%02X\",\"faultHex\":\"%02X\","
            "\"errTotal\":%lu,\"errRep\":%lu,\"liveMode\":%s,"
            "\"lastTestCmd\":\"%s\",\"lastTestOk\":%s,\"lastTestMs\":%lu,"
            "\"lastModeMs\":%lu,\"lastSetpointMs\":%lu,\"lastRoomMs\":%lu,\"last250RxMs\":%lu,"
            "\"settleRemS\":%lu,\"cool\":%s,\"coolSim\":%s,\"msg\":\"%s\",\"frames\":%s,\"txFrames\":%s,\"rxFrames\":%s}",
            static_cast<unsigned>(g_phase),
            g_bussesConfirmed ? "true" : "false",
            static_cast<unsigned long>(g_250kRxCount),
            static_cast<unsigned long>(g_500kRxCount),
            static_cast<unsigned long>(g_500kTxCount),
            static_cast<unsigned long>(g_txFailedCount),
            static_cast<unsigned long>(g_500kLastId),
            static_cast<unsigned long>(twaiMiss),
            static_cast<unsigned long>(twaiErr),
            modeText(g_fireflyDesiredMode),
            g_fireflySetpointF,
            controlRoomFresh(now) ? "true" : "false",
            roomF,
            phaseText(phase),
            modeText(requested),
            setpoint_f,
            state,
            fault,
            static_cast<unsigned long>(g_totalErrorCount),
            static_cast<unsigned long>(g_lastErrRepeatCount),
            g_liveMode ? "true" : "false",
            g_lastTestCmd,
            g_lastTestOk ? "true" : "false",
            static_cast<unsigned long>(g_lastTestMs),
            static_cast<unsigned long>(g_lastThermostatRxMs),
            static_cast<unsigned long>(g_setpointLastChangedMs),
            static_cast<unsigned long>(g_fireflyRoomRxMs),
            static_cast<unsigned long>(g_250kLastRxMs),
            static_cast<unsigned long>(settleRemS),
           isCoolingActive(now) ? "true" : "false",
           g_simCoolingTest ? "true" : "false",
           g_lastActionMsg,
           framesJson,
           txFramesJson,
           rxFramesJson);

  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", json);
}

void processBridgeCmd(const char* cmd, const char* source) {
  const uint32_t now = millis();
  String cmdStr(cmd);
  cmdStr.toLowerCase();
  const bool serialSource = (strcmp(source, "serial") == 0);
  const auto serialPrint = [&](const char* msg) {
    if (serialSource) Serial.println(msg);
  };

  if (cmdStr == "help") {
    if (serialSource) {
      Serial.println("Commands: HELP, STATUS, GO LIVE/GOLIVE, PAUSE/STOP, HB500, WAKE500, TEST OFF, TEST HEAT [F], TEST COOL ON/OFF, LISTEN250K, NEXT, PREV, DUMP, SIM COOL ON/OFF");
    }
    return;
  }

  if (cmdStr == "status") {
    if (serialSource) {
      Serial.printf("[STATUS] phase=%u live=%d bussesOk=%d rx250=%lu rx500=%lu tx500=%lu txFailed=%lu\n",
                    static_cast<unsigned>(g_phase),
                    g_liveMode ? 1 : 0,
                    g_bussesConfirmed ? 1 : 0,
                    static_cast<unsigned long>(g_250kRxCount),
                    static_cast<unsigned long>(g_500kRxCount),
                    static_cast<unsigned long>(g_500kTxCount),
                    static_cast<unsigned long>(g_txFailedCount));
      Serial.printf("[STATUS] ffMode=%s ffSpF=%u roomFresh=%d cool=%d coolSim=%d errTotal=%lu errRep=%lu\n",
                    modeText(g_fireflyDesiredMode),
                    g_fireflySetpointF,
                    controlRoomFresh(now) ? 1 : 0,
                    isCoolingActive(now) ? 1 : 0,
                    g_simCoolingTest ? 1 : 0,
                    static_cast<unsigned long>(g_totalErrorCount),
                    static_cast<unsigned long>(g_lastErrRepeatCount));
    }
    return;
  }

  if (cmdStr == "golive") {
    g_simCoolingTest = false;
    g_bussesConfirmed = true;
    g_liveMode = true;
    g_phase = BridgePhase::LIVE;
    clearPendingTransmits();
    setActionMsg("GO LIVE activated! Automatic bridge running (TX now enabled).");
    snprintf(g_lastTestCmd, sizeof(g_lastTestCmd), "GO LIVE");
    g_lastTestOk = true;
    g_lastTestMs = now;
    serialPrint("[SERIAL] GO LIVE activated. Automatic bridge running (TX now enabled).");
  } else if (cmdStr == "pause" || cmdStr == "stop") {
    g_liveMode = false;
    g_simCoolingTest = false;
    g_phase = BridgePhase::PASSIVE_LISTEN;
    clearPendingTransmits();
    if (can_ready && (phase != Phase::Idle && phase != Phase::Stopping)) {
      requestHeaterOff("Paused to listen-only");
      g_lastOffIssuedMs = now;
      recordControlChange(now);
    }
    serviceTransmit(now);
    setActionMsg("Paused. Returned to passive listen (zero TX).");
    snprintf(g_lastTestCmd, sizeof(g_lastTestCmd), "PAUSE");
    g_lastTestOk = true;
    g_lastTestMs = now;
    serialPrint("[SERIAL] Paused. Returned to passive listen (zero TX).");
  } else if (cmdStr == "hb500") {
    if (!can_ready) {
      setActionMsg("500k MCP2515 not initialized.");
      snprintf(g_lastTestCmd, sizeof(g_lastTestCmd), "Ping Heartbeat");
      g_lastTestOk = false;
      g_lastTestMs = now;
      serialPrint("[SERIAL] 500k MCP2515 not initialized.");
    } else {
      send500kHeartbeatPing(now);
      serviceTransmit(now);
      snprintf(g_lastTestCmd, sizeof(g_lastTestCmd), "Ping Heartbeat");
      g_lastTestOk = true;
      g_lastTestMs = now;
      serialPrint("[SERIAL] Ping 1x 0x60D Heartbeat (500k CAN) sent.");
    }
  } else if (cmdStr == "wake500") {
    if (!can_ready) {
      setActionMsg("500k MCP2515 not initialized.");
      snprintf(g_lastTestCmd, sizeof(g_lastTestCmd), "Safe OFF Probe");
      g_lastTestOk = false;
      g_lastTestMs = now;
      serialPrint("[SERIAL] 500k MCP2515 not initialized.");
    } else {
      send500kOffWake(now);
      serviceTransmit(now);
      snprintf(g_lastTestCmd, sizeof(g_lastTestCmd), "Safe OFF Probe");
      g_lastTestOk = true;
      g_lastTestMs = now;
      serialPrint("[SERIAL] Send 1x Safe OFF Probe (500k CAN) sent.");
    }
  } else if (cmdStr == "next") {
    if (g_phase == BridgePhase::WAKE_VERIFY && g_bussesConfirmed) {
      g_phase = BridgePhase::STEP_DECODE;
      setActionMsg("Step 2: Verify 250k Firefly decoding.");
    } else if (g_phase == BridgePhase::STEP_DECODE) {
      g_phase = BridgePhase::STEP_SAFE_OFF;
      setActionMsg("Step 3: Send & verify safe 500k OFF command.");
    } else if (g_phase == BridgePhase::STEP_SAFE_OFF) {
      g_phase = BridgePhase::STEP_RULES;
      setActionMsg("Step 4: Test 30s settle timer & simulated cooling override.");
    } else if (g_phase == BridgePhase::STEP_RULES) {
      g_simCoolingTest = false;
      g_phase = BridgePhase::STEP_LIVE_TEST;
      setActionMsg("Step 5: Optional single HEAT/OFF test, or click GO LIVE.");
    }
    serialPrint("[SERIAL] NEXT");
  } else if (cmdStr == "prev") {
    if (g_phase > BridgePhase::WAKE_VERIFY && g_phase < BridgePhase::LIVE) {
      g_simCoolingTest = false;
      g_phase = static_cast<BridgePhase>(static_cast<uint8_t>(g_phase) - 1);
      setActionMsg("Moved back one test step.");
    }
    serialPrint("[SERIAL] PREV");
  } else if (cmdStr == "listen250k") {
    if (g_recent250Head == 0 && g_250kRxCount == 0) {
      setActionMsg("250k listen: no frames seen yet.");
    } else {
      setActionMsg("250k listen: latest frames shown in Recent 250k card above.");
    }
    snprintf(g_lastTestCmd, sizeof(g_lastTestCmd), "Listen 250k");
    g_lastTestOk = true;
    g_lastTestMs = now;
    serialPrint("[SERIAL] Listen 250k");
  } else if (cmdStr == "test_off") {
    g_simCoolingTest = false;
    RequestResult res = requestHeaterOff("Serial test OFF - cancelling all tests");
    g_lastOffIssuedMs = now;
    recordControlChange(now);
    setActionMsg(res.message);
    serviceTransmit(now);
    snprintf(g_lastTestCmd, sizeof(g_lastTestCmd), "Test OFF");
    g_lastTestOk = (res.code == RequestCode::Accepted);
    g_lastTestMs = now;
    if (serialSource) Serial.printf("[SERIAL] Test OFF: %s\n", res.message);
  } else if (cmdStr == "test_cool_on") {
    g_simCoolingTest = true;
    issueSafeHeaterOff("Simulated AC cooling ON", now);
    setActionMsg("Simulated AC cooling ON -> heater forced OFF.");
    serviceTransmit(now);
    snprintf(g_lastTestCmd, sizeof(g_lastTestCmd), "Sim Cooling ON");
    g_lastTestOk = true;
    g_lastTestMs = now;
    serialPrint("[SERIAL] Simulated AC cooling ON -> heater forced OFF.");
  } else if (cmdStr == "test_cool_off") {
    g_simCoolingTest = false;
    setActionMsg("Simulated AC cooling cleared.");
    snprintf(g_lastTestCmd, sizeof(g_lastTestCmd), "Sim Cooling OFF");
    g_lastTestOk = true;
    g_lastTestMs = now;
    serialPrint("[SERIAL] Simulated AC cooling cleared.");
  } else if (cmdStr == "test_heat") {
    if (isCoolingActive(now)) {
      setActionMsg("Blocked: AC cooling is active.");
      snprintf(g_lastTestCmd, sizeof(g_lastTestCmd), "Test HEAT");
      g_lastTestOk = false;
      g_lastTestMs = now;
      serialPrint("[SERIAL] Blocked: AC cooling is active.");
    } else if (!controlRoomFresh(now)) {
      setActionMsg("Blocked: Firefly ambient temp not fresh yet.");
      snprintf(g_lastTestCmd, sizeof(g_lastTestCmd), "Test HEAT");
      g_lastTestOk = false;
      g_lastTestMs = now;
      serialPrint("[SERIAL] Blocked: Firefly ambient temp not fresh yet.");
    } else {
      RequestResult res = requestHeaterMode(Mode::Heat, g_fireflySetpointF, 0);
      if (res.code == RequestCode::Accepted) {
        recordControlChange(now);
      }
      setActionMsg(res.message);
      serviceTransmit(now);
      snprintf(g_lastTestCmd, sizeof(g_lastTestCmd), "Test HEAT");
      g_lastTestOk = (res.code == RequestCode::Accepted);
      g_lastTestMs = now;
      if (serialSource) Serial.printf("[SERIAL] Test HEAT: %s\n", res.message);
    }
  } else if (cmdStr == "dump") {
    if (serialSource) {
      Serial.printf("[DUMP] phase=%u live=%d bussesOk=%d rx250=%lu rx500=%lu tx500=%lu txFailed=%lu\n",
                    static_cast<unsigned>(g_phase),
                    g_liveMode ? 1 : 0,
                    g_bussesConfirmed ? 1 : 0,
                    static_cast<unsigned long>(g_250kRxCount),
                    static_cast<unsigned long>(g_500kRxCount),
                    static_cast<unsigned long>(g_500kTxCount),
                    static_cast<unsigned long>(g_txFailedCount));
      Serial.printf("[DUMP] ffMode=%s ffSpF=%u roomFresh=%d cool=%d coolSim=%d\n",
                    modeText(g_fireflyDesiredMode),
                    g_fireflySetpointF,
                    controlRoomFresh(now) ? 1 : 0,
                    isCoolingActive(now) ? 1 : 0,
                    g_simCoolingTest ? 1 : 0);
    }
    return;
  }

  if (serialSource) {
    Serial.printf("[SERIAL] cmd=%s ok=%d\n", cmdStr.c_str(), g_lastTestOk ? 1 : 0);
  }
}

void handleAction() {
  String cmd = server.arg("cmd");
  processBridgeCmd(cmd.c_str(), "web");
  server.send(200, "text/plain", "OK");
}

bool initFireflyTwai() {
  twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(
      static_cast<gpio_num_t>(FIREFLY_TWAI_TX_PIN),
      static_cast<gpio_num_t>(FIREFLY_TWAI_RX_PIN),
      TWAI_MODE_LISTEN_ONLY);
  g_config.rx_queue_len = 32;

  twai_timing_config_t t_config = TWAI_TIMING_CONFIG_250KBITS();
  twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  if (twai_driver_install(&g_config, &t_config, &f_config) != ESP_OK) {
    return false;
  }
  return twai_start() == ESP_OK;
}

void logPeriodicStatus(uint32_t now) {
  const bool canActive = (now - g_lastCanRxMs) <= CAN_ACTIVE_WINDOW_MS;
  const uint32_t interval = canActive ? STATUS_ACTIVE_MS : STATUS_IDLE_MS;
  if ((now - g_lastStatusLogMs) < interval) return;
  g_lastStatusLogMs = now;
  Serial.printf("[STATUS] UI=%u Core=%s/%s | 250kRX=%lu | 500kRX=%lu TX=%lu | Firefly=%s %uF | AP=%s\n",
                static_cast<unsigned>(g_phase),
                phaseText(phase),
                modeText(requested),
                static_cast<unsigned long>(g_250kRxCount),
                static_cast<unsigned long>(g_500kRxCount),
                static_cast<unsigned long>(g_500kTxCount),
                modeText(g_fireflyDesiredMode),
                g_fireflySetpointF,
                WiFi.softAPIP().toString().c_str());
}

}  // namespace

// ============================================================================
// Hooks Required by heater_control_core.h
// ============================================================================
MCP2515& heaterCan() { return g_heaterCan; }

bool controlRoomFresh(uint32_t now) {
  return g_fireflyRoomValid && (now - g_fireflyRoomRxMs) <= ROOM_STALE_MS;
}

uint16_t controlRoomRaw() {
  return g_fireflyRoomRaw;
}

bool useIntakeDiagnostic() {
  return false;
}

bool persistHeaterSetpoint(uint16_t temperature) {
  (void)temperature;
  return true;
}

static bool isBufferError(const char* message) {
  return strstr(message, "queue full") != nullptr ||
         strstr(message, "transmit failed") != nullptr ||
         strstr(message, "transmit abort failed") != nullptr ||
         strstr(message, "buffer") != nullptr;
}

void addError(const char* message) {
  g_totalErrorCount++;
  if (g_liveMode && isBufferError(message)) {
    // Suppress buffer-related Serial noise in LIVE mode; still count it.
    if (strcmp(message, g_lastErrText) == 0) {
      g_lastErrRepeatCount++;
    } else {
      if (g_lastErrRepeatCount > 1) {
        Serial.printf("ERROR: (previous error repeated %lu times)\n",
                      static_cast<unsigned long>(g_lastErrRepeatCount));
      }
      snprintf(g_lastErrText, sizeof(g_lastErrText), "%s", message);
      g_lastErrRepeatCount = 1;
    }
    snprintf(g_lastActionMsg, sizeof(g_lastActionMsg),
             "ERR (x%lu): %s [suppressed]", static_cast<unsigned long>(g_lastErrRepeatCount), g_lastErrText);
    return;
  }
  if (strcmp(message, g_lastErrText) == 0) {
    g_lastErrRepeatCount++;
    snprintf(g_lastActionMsg, sizeof(g_lastActionMsg),
             "ERR (x%lu): %s", static_cast<unsigned long>(g_lastErrRepeatCount), g_lastErrText);
    return;
  }

  if (g_lastErrRepeatCount > 1) {
    Serial.printf("ERROR: (previous error repeated %lu times)\n",
                  static_cast<unsigned long>(g_lastErrRepeatCount));
  }
  snprintf(g_lastErrText, sizeof(g_lastErrText), "%s", message);
  g_lastErrRepeatCount = 1;
  Serial.printf("ERROR: %s\n", g_lastErrText);
  snprintf(g_lastActionMsg, sizeof(g_lastActionMsg), "ERR: %s", g_lastErrText);
}

void recordRecentTx(uint32_t canId, uint8_t dlc, const uint8_t* data, uint32_t now) {
  for (uint8_t i = 0; i < RECENT_TX_SLOTS; ++i) {
    if (g_recentTx[i].id == canId) {
      g_recentTx[i].dlc = dlc;
      g_recentTx[i].ms = now;
      memcpy(g_recentTx[i].data, data, dlc <= 8 ? dlc : 8);
      return;
    }
  }
  g_recentTx[g_recentTxHead].id = canId;
  g_recentTx[g_recentTxHead].dlc = dlc;
  g_recentTx[g_recentTxHead].ms = now;
  memcpy(g_recentTx[g_recentTxHead].data, data, dlc <= 8 ? dlc : 8);
  g_recentTxHead = (g_recentTxHead + 1) % RECENT_TX_SLOTS;
}

void recordRecentRx(uint32_t canId, uint8_t dlc, const uint8_t* data, uint32_t now) {
  for (uint8_t i = 0; i < RECENT_RX_SLOTS; ++i) {
    if (g_recentRx[i].id == canId) {
      g_recentRx[i].dlc = dlc;
      g_recentRx[i].ms = now;
      memcpy(g_recentRx[i].data, data, dlc <= 8 ? dlc : 8);
      return;
    }
  }
  g_recentRx[g_recentRxHead].id = canId;
  g_recentRx[g_recentRxHead].dlc = dlc;
  g_recentRx[g_recentRxHead].ms = now;
  memcpy(g_recentRx[g_recentRxHead].data, data, dlc <= 8 ? dlc : 8);
  g_recentRxHead = (g_recentRxHead + 1) % RECENT_RX_SLOTS;
}

void noteTxFailed() {
  g_txFailedCount++;
}

void rememberFrame(const can_frame& frame, bool tx) {
  const uint32_t now = millis();
  const uint32_t id = (frame.can_id & CAN_EFF_FLAG)
                          ? (frame.can_id & CAN_EFF_MASK)
                          : (frame.can_id & CAN_SFF_MASK);
  if (tx) {
    g_500kTxCount++;
    recordRecentTx(id, frame.can_dlc, frame.data, now);
  } else {
    g_500kRxCount++;
    g_500kLastRxMs = now;
    g_500kLastId = id;
    g_lastCanRxMs = now;
    recordRecentRx(id, frame.can_dlc, frame.data, now);
  }
}

// ============================================================================
// Setup & Loop (Serial & Wi-Fi matching heater_web.ino)
// ============================================================================
void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("Firefly-Espar bridge starting...");

  loadApSettings();

  pinMode(CAN_CS_PIN, OUTPUT);
  digitalWrite(CAN_CS_PIN, HIGH);
  pinMode(HEATER_CAN_INT_PIN, INPUT_PULLUP);
  SPI.begin(CAN_SCK_PIN, CAN_MISO_PIN, CAN_MOSI_PIN, CAN_CS_PIN);

  if (g_heaterCan.reset() == MCP2515::ERROR_OK &&
      g_heaterCan.setBitrate(CAN_500KBPS, HEATER_CAN_CRYSTAL) == MCP2515::ERROR_OK) {
    g_heaterCan.setNormalOneShotMode();
    can_ready = (readRegister(0x0F) & 0xE8) == 0x08 && (readRegister(0x0E) & 0xE0) == 0;
  }
  if (!can_ready) addError("MCP2515 initialization failed");

  // Clear any stale CAN transmits on boot so nothing is pending before user approval.
  clearPendingTransmits();

  g_fireflyTwaiReady = initFireflyTwai();
  if (!g_fireflyTwaiReady) addError("TWAI initialization failed");

  WiFi.mode(WIFI_AP);
  applyApSettings();

  server.on("/", HTTP_GET, handleRoot);
  server.on("/bridge", HTTP_GET, handleBridge);
  server.on("/test-500k", HTTP_GET, handleTest500k);
  server.on("/test-250k", HTTP_GET, handleTest250k);
  server.on("/api/status", HTTP_GET, handleStatus);
  server.on("/api/settings", HTTP_GET, handleSettings);
  server.on("/settings", HTTP_GET, handleSettingsPage);
  server.on("/settings/save", HTTP_POST, handleSettingsSave);
  server.on("/settings/reset", HTTP_POST, handleSettingsReset);
  server.on("/api/action", HTTP_POST, handleAction);
  server.begin();

  Serial.printf("Firefly bridge ready at http://%s/ (SSID: %s)\n",
                WiFi.softAPIP().toString().c_str(),
                g_ap_ssid);
}

void loop() {
  const uint32_t now = millis();

  if (can_ready) {
    receiveFrames();

    if (now - g_lastErrorPollMs >= 250) {
      g_lastErrorPollMs = now;
      const uint8_t flags = g_heaterCan.getErrorFlags();
      if (flags != 0 && flags != g_lastErrorFlags) {
        char message[64];
        snprintf(message, sizeof(message), "MCP2515 error flags 0x%02X", flags);
        addError(message);
      }
      g_lastErrorFlags = flags;
      if (flags & (MCP2515::EFLG_RX0OVR | MCP2515::EFLG_RX1OVR)) {
        g_heaterCan.clearRXnOVRFlags();
      }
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
  }

  if (g_fireflyTwaiReady) {
    pollFireflyTwai(now);
  }

  serviceCommissioningAndBridge(now);

  if (can_ready && g_liveMode) {
    serviceControl(now);
    serviceTransmit(now);
  }

  server.handleClient();

  // Serial command input (newline-terminated): HELP, STATUS, GO LIVE, PAUSE,
  // HB500, WAKE500, TEST OFF, TEST HEAT, TEST COOL ON/OFF, LISTEN250K, NEXT,
  // PREV, DUMP, SIM COOL ON/OFF
  static String serialLine;
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (serialLine.length() > 0) {
        processBridgeCmd(serialLine.c_str(), "serial");
        serialLine = "";
      }
    } else {
      serialLine += c;
    }
  }

  logPeriodicStatus(now);
  delay(1);
}
