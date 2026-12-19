#include <Arduino.h>
#include <SPI.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <math.h>
#include <string.h>
#include <stdio.h>
#include <driver/twai.h>
#include <mcp2515.h>

// Forward declarations for PROGMEM HTML pages (defined near end of file)
extern const char HOME_HTML[] PROGMEM;
extern const char BRIDGE_HTML[] PROGMEM;
extern const char DEBUG_HTML[] PROGMEM;
extern const char TEST_250K_HTML[] PROGMEM;
extern const char TEST_500K_HTML[] PROGMEM;
extern const char SETTINGS_HTML[] PROGMEM;

// ============================================================================
// Kilo-Bridge — ESP32-C3 + MCP2515 (250k Firefly listen-only) + TWAI (500k heater)
// SWAPPED vs original plan:
//   MCP2515 (SPI, CS=10)  -> 250k Firefly bus, listen-only, receives extended frames
//   TWAI  (internal, TX=7 RX=3) -> 500k heater bus, normal mode, TX+RX standard frames
// Transceiver: SN65HVD230 on TWAI GPIO 7/3 for the 500k heater bus.
// ============================================================================

// ============================================================================
// Wi-Fi Access Point
// ============================================================================
#define BRIDGE_AP_SSID "EsparFireflyBridge"
#define BRIDGE_AP_PASS "abcdefgh"

// ============================================================================
// Hardware pin map (ESP32-C3 SuperMini)
// ============================================================================
// MCP2515 (250k Firefly bus, listen-only)
#ifndef CAN_CS_PIN
#define CAN_CS_PIN 10
#endif
#ifndef CAN_INT_PIN
#define CAN_INT_PIN 1
#endif
#ifndef CAN_SCK_PIN
#define CAN_SCK_PIN 4
#endif
#ifndef CAN_MISO_PIN
#define CAN_MISO_PIN 5
#endif
#ifndef CAN_MOSI_PIN
#define CAN_MOSI_PIN 6
#endif
#ifndef CAN_CRYSTAL
#define CAN_CRYSTAL MCP_8MHZ
#endif

// Internal TWAI (500k heater bus, normal mode) via SN65HVD230
#ifndef FIREFLY_TWAI_TX_PIN
#define FIREFLY_TWAI_TX_PIN 7
#endif
#ifndef FIREFLY_TWAI_RX_PIN
#define FIREFLY_TWAI_RX_PIN 3
#endif

// ============================================================================
// 250k MCP2515 constants (Firefly listen-only)
// ============================================================================
namespace mcp250k {

constexpr uint32_t ID_FIREFLY_AMBIENT_STATUS = 0x1FFE0UL; // DGN + SA in extended ID
constexpr uint32_t ID_FIREFLY_THERMOSTAT_CMD = 0x1FFE2UL;
constexpr uint32_t ID_FIREFLY_THERMOSTAT_STATUS = 0x1FF9CUL;
constexpr uint32_t ID_FIREFLY_AC_COMMAND = 0x1FFF9UL;
constexpr uint32_t ID_FIREFLY_AC_STATUS = 0x1FFE3UL;

constexpr uint8_t FIREFLY_HEATER_INSTANCE = 0;
constexpr uint8_t FIREFLY_COOLING_INSTANCES = 3;
static constexpr bool BRIDGE_FIREFLY_FAN_TO_HEATER_FAN = false;

constexpr uint32_t ROOM_STALE_MS = 20000UL;
constexpr uint32_t THERMOSTAT_STALE_MS = 30000UL;
constexpr uint32_t CMD_STATUS_SUPPRESS_MS = 500UL;

constexpr uint32_t SETPOINT_SETTLE_MS = 30000UL;
constexpr uint32_t EXTERNAL_COOLING_HOLD_MS = 15000UL;
constexpr uint32_t MIN_OFF_DWELL_MS = 12000UL;
constexpr uint32_t MIN_CONTROL_INTERVAL_MS = 15000UL;
constexpr uint32_t RATE_WINDOW_MS = 60000UL;
constexpr uint8_t MAX_CONTROL_CHANGES_PER_MIN = 2;

constexpr uint8_t RVC_MODE_OFF      = 0;
constexpr uint8_t RVC_MODE_COOL     = 1;
constexpr uint8_t RVC_MODE_HEAT     = 2;
constexpr uint8_t RVC_MODE_AUTO     = 3;
constexpr uint8_t RVC_MODE_FAN_ONLY = 4;
constexpr uint8_t RVC_MODE_AUX_HEAT = 5;

enum class Phase : uint8_t { Monitor, Hello, Running, Stopping };

struct QueuedFrame {
  twai_message_t msg;
  const char* label;
};

struct SeenId {
  uint32_t id = 0;
  uint8_t dlc = 0;
  uint8_t data[8] = {0};
  uint32_t last_logged_ms = 0;
};

MCP2515 can(CAN_CS_PIN, 10000000, &SPI);
Phase phase = Phase::Monitor;

constexpr size_t TX_QUEUE_SIZE = 40;
constexpr size_t SEEN_IDS = 24;
constexpr uint32_t TX_GAP_MS = 3;
constexpr uint8_t MAX_TX_FAILURES = 20;
constexpr uint32_t HEATER_STALE_MS = 5000;
constexpr uint32_t HEARTBEAT_MS = 100;
constexpr uint32_t COMMAND_MS = 200;
constexpr uint32_t STATUS_BURST_MS = 10000;
constexpr uint32_t STATUS_FRAME_GAP_MS = 150;
constexpr uint32_t OFF_WAIT_MAX_MS = 420000;
constexpr uint16_t HEAT_SETPOINT_X10 = 267;   // 80 F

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
uint32_t rx_total = 0;
uint32_t rx_overflows = 0;
uint8_t burst_index = 0;
uint16_t status_counter = 0x0269;

bool have_status = false;
uint32_t last_status_ms = 0;
uint32_t last_alive_ms = 0;
uint8_t heater_state = 0;
uint8_t heater_substate = 0;
uint8_t heater_fault = 0;
uint16_t heater_temp_raw = 0;
bool fan_confirmed = false;

}  // namespace mcp250k

using namespace mcp250k;

// ============================================================================
// 500k TWAI constants (heater, normal mode)
// ============================================================================
static constexpr uint8_t MAX_RX_PER_LOOP = 24;

static constexpr uint32_t CAN_ACTIVE_WINDOW_MS = 30000UL;
static constexpr uint32_t STATUS_ACTIVE_MS = 5000UL;
static constexpr uint32_t STATUS_IDLE_MS = 60000UL;

// Firefly decoded state (from 250k MCP2515)
bool g_fireflyRoomValid = false;
uint16_t g_fireflyRoomRaw = 0;
uint32_t g_fireflyRoomRxMs = 0;
bool g_thermostatValid = false;
uint32_t g_lastThermostatRxMs = 0;
uint32_t g_lastCommand1RxMs = 0;
uint8_t g_fireflyDesiredMode = RVC_MODE_OFF;
uint16_t g_fireflySetpointF = 70;
bool g_hasFireflySetpoint = false;
uint32_t g_setpointLastChangedMs = 0;
bool g_zoneCoolingActive[FIREFLY_COOLING_INSTANCES] = {false, false, false};
bool g_externalCoolingActive = false;
uint32_t g_externalCoolingRxMs = 0;

// Bridge arbitration & rate-limit state
uint32_t g_lastOffIssuedMs = 0;
uint32_t g_lastControlActionMs = 0;
uint32_t g_controlHistoryMs[MAX_CONTROL_CHANGES_PER_MIN] = {0};
uint8_t g_controlHistoryCount = 0;
uint8_t g_controlHistoryHead = 0;
uint32_t g_lastStatusLogMs = 0;

// Error deduplication
char g_lastErrText[96] = "";
uint32_t g_lastErrRepeatCount = 0;
uint32_t g_totalErrorCount = 0;

// Last test result
char g_lastTestCmd[32] = "";
bool g_lastTestOk = false;
uint32_t g_lastTestMs = 0;

// ============================================================================
// Globals
// ============================================================================
WebServer server(80);
Preferences g_prefs;

// AP settings (NVS)
char g_ap_ssid[33] = BRIDGE_AP_SSID;
char g_ap_pass[65] = BRIDGE_AP_PASS;
static constexpr char PREFS_NAMESPACE[] = "bridge";
static constexpr char PREFS_KEY_SSID[] = "ap_ssid";
static constexpr char PREFS_KEY_PASS[] = "ap_pass";

// Bridge state
enum class BridgePhase : uint8_t {
  PASSIVE_LISTEN = 0,
  WAKE_VERIFY    = 1,
  STEP_DECODE    = 2,
  STEP_SAFE_OFF  = 3,
  STEP_RULES     = 4,
  STEP_LIVE_TEST = 5,
  LIVE           = 6
};

struct RecentFrame {
  uint32_t id = 0;
  uint8_t dlc = 0;
  uint8_t data[8] = {0};
  uint32_t ms = 0;
};

static constexpr uint8_t RECENT_250K_SLOTS = 6;
static constexpr uint8_t RECENT_TX_SLOTS = 6;
static constexpr uint8_t RECENT_RX_SLOTS = 6;

BridgePhase g_phase = BridgePhase::PASSIVE_LISTEN;
bool g_liveMode = false;
bool g_bussesConfirmed = false;
bool g_simCoolingTest = false;
char g_lastActionMsg[96] = "Listening passively on both buses. TX is locked until you approve it via the web UI.";

// Serial debug mode (ON by default until final release)
static bool g_debugMode = false;

// TWAI (500k heater) bus counters
bool g_fireflyTwaiReady = false;   // TWAI driver ready
uint32_t g_250kRxCount = 0;        // MCP2515 Firefly RX count
uint32_t g_250kLastRxMs = 0;
uint32_t g_250kLastId = 0;
RecentFrame g_recent250[RECENT_250K_SLOTS];
uint8_t g_recent250Head = 0;
RecentFrame g_recentTx[RECENT_TX_SLOTS];
uint8_t g_recentTxHead = 0;
RecentFrame g_recentRx[RECENT_RX_SLOTS];
uint8_t g_recentRxHead = 0;
uint32_t g_500kRxCount = 0;        // TWAI heater RX count
uint32_t g_500kTxCount = 0;        // TWAI heater TX count
uint32_t g_500kLastRxMs = 0;
uint32_t g_500kLastId = 0;
uint32_t g_txFailedCount = 0;
uint32_t g_lastCanRxMs = 0;

// ============================================================================
// Helpers (shared)
// ============================================================================
const char* modeText(uint8_t m) {
  switch (m) {
    case RVC_MODE_OFF:      return "OFF";
    case RVC_MODE_COOL:     return "COOL";
    case RVC_MODE_HEAT:     return "HEAT";
    case RVC_MODE_AUTO:     return "AUTO";
    case RVC_MODE_FAN_ONLY: return "FAN_ONLY";
    case RVC_MODE_AUX_HEAT: return "AUX_HEAT";
  }
  return "UNKNOWN";
}

const char* phaseText(BridgePhase p) {
  switch (p) {
    case BridgePhase::PASSIVE_LISTEN: return "Passive Listen";
    case BridgePhase::WAKE_VERIFY:    return "Wake Verify";
    case BridgePhase::STEP_DECODE:    return "Step Decode";
    case BridgePhase::STEP_SAFE_OFF:  return "Step Safe Off";
    case BridgePhase::STEP_RULES:     return "Step Rules";
    case BridgePhase::STEP_LIVE_TEST: return "Step Live Test";
    case BridgePhase::LIVE:           return "LIVE BRIDGE";
  }
  return "Unknown";
}

const char* mcpPhaseName() {
  switch (phase) {
    case Phase::Monitor: return "MONITOR";
    case Phase::Hello:   return "HELLO";
    case Phase::Running: return "RUNNING";
    case Phase::Stopping:return "STOPPING";
  }
  return "?";
}

void setActionMsg(const char* msg) {
  snprintf(g_lastActionMsg, sizeof(g_lastActionMsg), "%s", msg);
  Serial.printf("[UI] %s\n", g_lastActionMsg);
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
  if (f < 45L) f = 45L;
  if (f > 99L) f = 99L;
  return static_cast<uint16_t>(f);
}

bool controlRoomFresh(uint32_t now) {
  return g_fireflyRoomValid && (now - g_fireflyRoomRxMs) <= ROOM_STALE_MS;
}

bool isCoolingActive(uint32_t now) {
  if (g_simCoolingTest) return true;
  for (uint8_t i = 0; i < FIREFLY_COOLING_INSTANCES; ++i) {
    if (g_zoneCoolingActive[i]) return true;
  }
  if (g_externalCoolingActive && (now - g_externalCoolingRxMs) <= EXTERNAL_COOLING_HOLD_MS) return true;
  if (g_externalCoolingActive && (now - g_externalCoolingRxMs) > EXTERNAL_COOLING_HOLD_MS) {
    g_externalCoolingActive = false;
  }
  return false;
}

void pruneRateHistory(uint32_t now) {
  while (g_controlHistoryCount > 0) {
    uint8_t oldestIdx = (g_controlHistoryHead + MAX_CONTROL_CHANGES_PER_MIN - g_controlHistoryCount) % MAX_CONTROL_CHANGES_PER_MIN;
    if ((now - g_controlHistoryMs[oldestIdx]) >= RATE_WINDOW_MS) {
      g_controlHistoryCount--;
    } else {
      break;
    }
  }
}

bool canMakeControlChange(uint32_t now) {
  if (g_lastControlActionMs != 0 && (now - g_lastControlActionMs) < MIN_CONTROL_INTERVAL_MS) return false;
  pruneRateHistory(now);
  return g_controlHistoryCount < MAX_CONTROL_CHANGES_PER_MIN;
}

void recordControlChange(uint32_t now) {
  pruneRateHistory(now);
  g_controlHistoryMs[g_controlHistoryHead] = now;
  g_controlHistoryHead = (g_controlHistoryHead + 1) % MAX_CONTROL_CHANGES_PER_MIN;
  if (g_controlHistoryCount < MAX_CONTROL_CHANGES_PER_MIN) g_controlHistoryCount++;
  g_lastControlActionMs = now;
}

// ============================================================================
// AP Settings (NVS)
// ============================================================================
void loadApSettings() {
  if (!g_prefs.begin(PREFS_NAMESPACE, false)) {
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
  if (!g_prefs.begin(PREFS_NAMESPACE, false)) return false;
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
// TWAI (500k heater) functions
// ============================================================================
bool initHeaterTwai() {
  twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(
      static_cast<gpio_num_t>(FIREFLY_TWAI_TX_PIN),
      static_cast<gpio_num_t>(FIREFLY_TWAI_RX_PIN),
      TWAI_MODE_NORMAL);
  g_config.tx_queue_len = 5;
  g_config.rx_queue_len = 32;
  twai_timing_config_t t_config = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  if (twai_driver_install(&g_config, &t_config, &f_config) != ESP_OK) return false;
  return twai_start() == ESP_OK;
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

// --- TWAI receive (500k heater) ---
void decodeHeaterStatus(const twai_message_t& msg);
void receiveHeaterFrames() {
  twai_message_t rxMsg{};
  uint8_t count = 0;
  while (count < MAX_RX_PER_LOOP && twai_receive(&rxMsg, 0) == ESP_OK) {
    rx_total++;
    count++;
    uint32_t id = rxMsg.identifier;
    uint32_t now = millis();
    if ((rxMsg.flags & TWAI_MSG_FLAG_RTR) != 0) continue; // skip remote frames just in case
    if (id == 0x625) last_alive_ms = now;            // heater alive
    if (id == 0x2C4) decodeHeaterStatus(rxMsg);       // heater status
    if (id == 0x2C4 || id == 0x625) {
      g_500kRxCount++;
      g_500kLastRxMs = now;
      g_500kLastId = id;
      g_lastCanRxMs = now;
      recordRecentRx(id, rxMsg.data_length_code, rxMsg.data, now);
    }
  }
}

void decodeHeaterStatus(const twai_message_t& msg) {
  if (msg.data_length_code < 6) return;
  heater_state = msg.data[0];
  heater_substate = msg.data[1];
  heater_fault = msg.data[2];
  heater_temp_raw = msg.data[4] | (static_cast<uint16_t>(msg.data[5]) << 8);
  have_status = true;
  last_status_ms = millis();
  if (heater_state == 0x09 && !fan_confirmed && phase == Phase::Running) {
    fan_confirmed = true;
    Serial.println("*** Heater reports HEATING (0x09): heat confirmed ***");
  }
}

// --- TWAI transmit queue (500k heater) ---
bool enqueue(uint32_t id, const uint8_t* data, uint8_t dlc, const char* label) {
  if (tx_count >= TX_QUEUE_SIZE) return false;
  QueuedFrame& q = tx_queue[(tx_head + tx_count) % TX_QUEUE_SIZE];
  q.msg = {};
  q.msg.identifier = id;
  q.msg.data_length_code = dlc;
  q.msg.flags = 0; // standard 11-bit frame
  memcpy(q.msg.data, data, dlc <= 8 ? dlc : 8);
  q.label = label;
  tx_count++;
  return true;
}

void clearTxQueue() {
  tx_head = 0;
  tx_count = 0;
}

void queueCommandGroup(bool heat) {
  uint16_t room = heater_temp_raw != 0 ? heater_temp_raw : 0x0258;
  const uint8_t cmd[8] = {
      static_cast<uint8_t>(heat ? 0x01 : 0x00), static_cast<uint8_t>(heat ? 0x05 : 0x00),
      static_cast<uint8_t>(heat ? (HEAT_SETPOINT_X10 & 0xFF) : 0xFE),
      static_cast<uint8_t>(heat ? (HEAT_SETPOINT_X10 >> 8) : 0xFF),
      static_cast<uint8_t>(heat ? (room & 0xFF) : 0xFE),
      static_cast<uint8_t>(heat ? (room >> 8) : 0xFF), 0x00, 0x00};
  static const uint8_t cfg_a[8] = {0x10, 0x27, 0, 0, 0, 0, 0, 0};
  static const uint8_t cfg_c[8] = {0x00, 0x00, 0xFE, 0xFF, 0xFE, 0xFF, 0, 0};
  enqueue(0x54, cmd, 8, heat ? "0x54 HEAT" : "0x54 OFF");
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
    uint32_t id;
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

void pumpTx(uint32_t now) {
  if (tx_count == 0 || now - last_tx_ms < TX_GAP_MS) return;
  last_tx_ms = now;
  QueuedFrame& q = tx_queue[tx_head];
  // Non-blocking transmit: do not wait if TX queue is full internally.
  esp_err_t r = twai_transmit(&q.msg, pdMS_TO_TICKS(10));
  if (r == ESP_OK) {
    tx_failures = 0;
    tx_head = (tx_head + 1) % TX_QUEUE_SIZE;
    tx_count--;
    g_500kTxCount++;
    recordRecentTx(q.msg.identifier, q.msg.data_length_code, q.msg.data, now);
    return;
  }
  Serial.printf("TX %s id=0x%03lX failed: %d\n", q.label,
                static_cast<unsigned long>(q.msg.identifier), static_cast<int>(r));
  if (++tx_failures >= MAX_TX_FAILURES) {
    tx_failures = 0;
    clearTxQueue();
    phase = Phase::Monitor;
    g_txFailedCount++;
  }
}

void checkErrorFlags(uint32_t now) {
  (void)now;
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

void beginStopping(const char* reason) {
  if (phase != Phase::Running) return;
  Serial.printf("Stopping: %s. Sending OFF until heater reports IDLE.\n", reason);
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
    if (!heaterFresh(now)) {
      reason = "heater status/heartbeat lost";
    } else if (heater_state == 0x0B || heater_fault != 0) {
      reason = "heater reported a fault";
    } else if (!fan_confirmed && now - run_started_ms >= 90000) {
      reason = "heater did not report HEATING within 90 s";
    }
    if (reason != nullptr) beginStopping(reason);
  } else if (phase == Phase::Stopping) {
    bool idle = heater_state == 0x03 && (heater_substate & 0x08) == 0;
    if (heaterFresh(now) && idle && now - stop_started_ms > 1000) {
      Serial.printf("Heater is IDLE again after %lu ms. Monitoring only.\n",
                    static_cast<unsigned long>(now - stop_started_ms));
      clearTxQueue();
      phase = Phase::Monitor;
    } else if (now - stop_started_ms >= OFF_WAIT_MAX_MS) {
      Serial.println("WARN: heater did not return to IDLE in 120 s; monitoring only.");
      clearTxQueue();
      phase = Phase::Monitor;
    }
  }
}

bool heaterFresh(uint32_t now) {
  return have_status &&
         static_cast<int32_t>(now - last_status_ms) < static_cast<int32_t>(HEATER_STALE_MS) &&
         static_cast<int32_t>(now - last_alive_ms) < static_cast<int32_t>(HEATER_STALE_MS);
}

void mcpStartHello() {
  uint32_t now = millis();
  if (phase != Phase::Monitor) {
    Serial.println("REFUSED: a run is already in progress.");
    return;
  }
  Serial.println("HELLO: init burst + heartbeat + IDLE command for 20 s.");
  clearTxQueue();
  run_started_ms = now;
  last_heartbeat_ms = now - HEARTBEAT_MS;
  last_command_ms = now - COMMAND_MS;
  queueInitBurst();
  phase = Phase::Hello;
}

void mcpStartHeat() {
  uint32_t now = millis();
  if (phase != Phase::Monitor && phase != Phase::Hello) {
    Serial.println("REFUSED: a run is already in progress.");
    return;
  }
  if (!heaterFresh(now)) {
    Serial.println("REFUSED: no fresh 500k heater status/heartbeat from TWAI.");
    return;
  }
  if (heater_state != 0x03 || heater_fault != 0 || (heater_substate & 0x08)) {
    Serial.printf("REFUSED: heater must be plain IDLE (state=0x%02X sub=0x%02X fault=0x%02X).\n",
                  heater_state, heater_substate, heater_fault);
    return;
  }
  if (!controlRoomFresh(now)) {
    Serial.println("REFUSED: Firefly ambient temp not fresh on 250k bus.");
    return;
  }
  Serial.println("Starting HEAT run at 80 F until OFF/STOP is sent.");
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

void mcpStop() {
  if (phase == Phase::Hello) {
    clearTxQueue();
    phase = Phase::Monitor;
    Serial.println("HELLO stopped.");
  } else if (phase == Phase::Running) {
    beginStopping("operator request");
  } else {
    Serial.println("No run in progress.");
  }
}

void printStatus() {
  uint32_t now = millis();
  Serial.printf("STATUS phase=%s mcpPhase=%s live=%d bussesOk=%d rx250=%lu rx500=%lu tx500=%lu txFailed=%lu rxOverflows=%lu\n",
                phaseText(g_phase), mcpPhaseName(),
                g_liveMode ? 1 : 0, g_bussesConfirmed ? 1 : 0,
                static_cast<unsigned long>(g_250kRxCount),
                static_cast<unsigned long>(g_500kRxCount),
                static_cast<unsigned long>(g_500kTxCount),
                static_cast<unsigned long>(g_txFailedCount),
                static_cast<unsigned long>(rx_overflows));
  Serial.printf("STATUS ffMode=%s ffSpF=%u roomFresh=%d cool=%d coolSim=%d errTotal=%lu errRep=%lu\n",
                modeText(g_fireflyDesiredMode), g_fireflySetpointF,
                controlRoomFresh(now) ? 1 : 0, isCoolingActive(now) ? 1 : 0,
                g_simCoolingTest ? 1 : 0,
                static_cast<unsigned long>(g_totalErrorCount),
                static_cast<unsigned long>(g_lastErrRepeatCount));
  Serial.printf("STATUS heaterState=0x%02X heaterFault=0x%02X fanConfirmed=%s\n",
                heater_state, heater_fault, fan_confirmed ? "yes" : "no");
  Serial.printf("STATUS lastAction=%s\n", g_lastActionMsg);
}

// ============================================================================
// MCP2515 (250k Firefly listen-only) functions
// ============================================================================
bool initFireflyMcp2515() {
  MCP2515::ERROR r = can.reset();
  if (r != MCP2515::ERROR_OK) return false;
  r = can.setBitrate(CAN_250KBPS, CAN_CRYSTAL);
  if (r != MCP2515::ERROR_OK) return false;
  r = can.setListenOnlyMode();
  return r == MCP2515::ERROR_OK;
}

const char* mcpErrorName(MCP2515::ERROR e) {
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

void updateFireflySetpoint(uint16_t newTempF, uint32_t now) {
  if (!g_hasFireflySetpoint || newTempF != g_fireflySetpointF) {
    g_fireflySetpointF = newTempF;
    g_hasFireflySetpoint = true;
    g_setpointLastChangedMs = now;
    Serial.printf("[FIREFLY] Setpoint -> %u F\n", g_fireflySetpointF);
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
  if (dgn == 0x1FFE2) { // DGN_THERMOSTAT_COMMAND_1
    g_lastCommand1RxMs = now;
  } else if (dgn == 0x1FF9C) { // DGN_THERMOSTAT_STATUS_1
    if (g_lastCommand1RxMs != 0 && (now - g_lastCommand1RxMs) < CMD_STATUS_SUPPRESS_MS) return;
  }
  const uint16_t heatRaw = static_cast<uint16_t>(data[3]) | (static_cast<uint16_t>(data[4]) << 8);
  if (rvcTempValid(heatRaw)) {
    updateFireflySetpoint(celsiusToClampedFahrenheit(rvcRawToCelsius(heatRaw)), now);
  }
  g_thermostatValid = true;
  g_lastThermostatRxMs = now;
}

void processFireflyMcpMessage(const can_frame& f, uint32_t now) {
  if ((f.can_id & CAN_EFF_FLAG) == 0) return; // Firefly uses extended IDs only
  if (f.can_id & CAN_RTR_FLAG) return;
  const uint32_t canId = f.can_id & CAN_EFF_MASK;
  g_250kRxCount++;
  g_250kLastRxMs = now;
  g_250kLastId = canId;
  g_lastCanRxMs = now;
  recordRecent250(canId, f.can_dlc, f.data, now);
  const uint32_t dgn = (canId >> 8) & 0x3FFFFUL;
  const uint8_t sa = static_cast<uint8_t>(canId & 0xFFU);
  if (dgn == 0x1FFE0) { // DGN_THERMOSTAT_AMBIENT_STATUS
    if (f.can_dlc >= 3 && f.data[0] == FIREFLY_HEATER_INSTANCE) {
      const uint16_t raw = static_cast<uint16_t>(f.data[1]) | (static_cast<uint16_t>(f.data[2]) << 8);
      if (rvcTempValid(raw)) {
        g_fireflyRoomRaw = celsiusToHeaterRaw(rvcRawToCelsius(raw));
        g_fireflyRoomRxMs = now;
        g_fireflyRoomValid = true;
      }
    }
    return;
  }
  if (dgn == 0x1FFE2 || dgn == 0x1FF9C) {
    processThermostatFrame(dgn, f.can_dlc, f.data, now);
    return;
  }
}

void pollFireflyMcp2515(uint32_t now) {
  can_frame f = {};
  while (can.checkReceive()) {
    if (can.readMessage(&f) != MCP2515::ERROR_OK) break;
    processFireflyMcpMessage(f, now);
  }
}

// ============================================================================
// Error handling (serial-only)
// ============================================================================
bool isBufferError(const char* message) {
  return strstr(message, "queue full") != nullptr ||
         strstr(message, "transmit failed") != nullptr ||
         strstr(message, "transmit abort failed") != nullptr ||
         strstr(message, "buffer") != nullptr;
}

void addError(const char* message) {
  g_totalErrorCount++;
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

// ============================================================================
// Serial command interface
// ============================================================================
void processBridgeCmd(const char* cmd, const char* source) {
  const uint32_t now = millis();
  String cmdStr(cmd);
  cmdStr.toLowerCase();
  cmdStr.trim();
  const bool serialSource = (strcmp(source, "serial") == 0);
  const auto serialPrint = [&](const char* msg) {
    if (serialSource) Serial.println(msg);
  };
  const auto serialPrintf = [&](const char* fmt, ...) {
    if (!serialSource) return;
    va_list args;
    va_start(args, fmt);
    char buf[256];
    vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    Serial.println(buf);
  };

  int sp = cmdStr.indexOf(' ');
  String cmdWord = (sp >= 0) ? cmdStr.substring(0, sp) : cmdStr;
  String cmdArgs = (sp >= 0) ? cmdStr.substring(sp + 1) : "";
  cmdArgs.trim();

  if (serialSource && !g_debugMode && cmdWord != "debug" && cmdWord != "help") {
    serialPrint("[DEBUG] Debug mode is disabled. Send 'DEBUG ON' to enable.");
    return;
  }

  if (cmdWord == "debug") {
    if (cmdArgs == "on") {
      g_debugMode = true;
      serialPrint("[DEBUG] Debug mode ON");
    } else if (cmdArgs == "off") {
      g_debugMode = false;
      serialPrint("[DEBUG] Debug mode OFF");
    } else {
      serialPrintf("[DEBUG] Debug mode is %s", g_debugMode ? "ON" : "OFF");
    }
    return;
  }

  if (cmdWord == "help") {
    if (serialSource) {
      Serial.println("=== Kilo-Bridge Serial Commands ===");
      Serial.println("DEBUG ON/OFF        - Toggle serial debug mode");
      Serial.println("STATUS              - Full bridge status");
      Serial.println("FRAMES 250K         - Dump recent 250k MCP2515 Firefly frames");
      Serial.println("FRAMES RX           - Dump recent 250k RX frames");
      Serial.println("GO LIVE / GOLIVE    - Activate continuous bridge TX (500k heater)");
      Serial.println("PAUSE / STOP        - Return to passive listen (zero TX)");
      Serial.println("HELLO               - TWAI wake/init burst (500k heater)");
      Serial.println("HEAT                - Start 500k heat run at 80 F (needs fresh Firefly ambient)");
      Serial.println("OFF / STOP          - Stop heater (500k OFF)");
      Serial.println("TEST COOL ON/OFF    - Toggle simulated AC cooling");
      Serial.println("NEXT / PREV         - Advance/retreat commissioning step");
      Serial.println("CLEAR               - Clear frame buffers");
      Serial.println("RESET               - Reset bridge to passive listen");
    }
    return;
  }

  if (serialSource && !g_debugMode) {
    serialPrint("[DEBUG] Debug mode is disabled. Send 'DEBUG ON' to enable.");
    return;
  }

  if (cmdWord == "status") {
    printStatus();
    return;
  }

  if (cmdWord == "frames") {
    const char* target = cmdArgs.c_str();
    if (strcmp(target, "250k") == 0 || strcmp(target, "250K") == 0 ||
        strcmp(target, "rx") == 0 || strcmp(target, "RX") == 0) {
      serialPrint("[FRAMES] Recent 250k MCP2515 Firefly RX frames:");
      bool any = false;
      for (uint8_t i = 0; i < RECENT_250K_SLOTS; ++i) {
        uint8_t idx = (g_recent250Head + i) % RECENT_250K_SLOTS;
        const RecentFrame& rf = g_recent250[idx];
        if (rf.id == 0) continue;
        any = true;
        char hex[32];
        size_t hp = 0;
        for (uint8_t b = 0; b < rf.dlc && b < 8; ++b) {
          hp += snprintf(hex + hp, sizeof(hex) - hp, "%02X%s", rf.data[b], (b + 1 < rf.dlc) ? " " : "");
        }
        serialPrintf("[FRAMES] RX %08lX (DGN %05lX): %s",
                     static_cast<unsigned long>(rf.id),
                     static_cast<unsigned long>((rf.id >> 8) & 0x3FFFFUL), hex);
      }
      if (!any) serialPrint("[FRAMES] No 250k frames yet.");
    } else {
      serialPrint("[FRAMES] Usage: FRAMES 250K | RX");
    }
    return;
  }

  if (cmdWord == "golive" || cmdWord == "go live") {
    g_liveMode = true;
    g_phase = BridgePhase::LIVE;
    g_bussesConfirmed = (g_250kRxCount > 0);
    setActionMsg("GO LIVE active — continuous bridge TX enabled on 500k heater bus.");
    serialPrint("[SERIAL] ok=1");
    return;
  }

  if (cmdWord == "pause" || cmdWord == "stop") {
    g_liveMode = false;
    g_phase = BridgePhase::PASSIVE_LISTEN;
    setActionMsg("Paused. Returned to passive listen (zero TX on 500k bus).");
    serialPrint("[SERIAL] ok=1");
    return;
  }

  if (cmdWord == "hello") {
    mcpStartHello();
    serialPrint("[SERIAL] ok=1");
    return;
  }

  if (cmdWord == "heat") {
    mcpStartHeat();
    serialPrint("[SERIAL] ok=1");
    return;
  }

  if (cmdWord == "off" || cmdWord == "stop") {
    mcpStop();
    serialPrint("[SERIAL] ok=1");
    return;
  }

  if (cmdWord == "test" && cmdArgs.startsWith("cool")) {
    if (cmdArgs.indexOf("on") >= 0) {
      g_simCoolingTest = true;
      setActionMsg("Simulated AC cooling ON.");
    } else if (cmdArgs.indexOf("off") >= 0) {
      g_simCoolingTest = false;
      setActionMsg("Simulated AC cooling OFF.");
    }
    serialPrintf("[TEST COOL] Simulated cooling is %s", g_simCoolingTest ? "ON" : "OFF");
    serialPrint("[SERIAL] ok=1");
    return;
  }

  if (cmdWord == "hb500") {
    if (g_liveMode) { serialPrint("[TEST HB500] Blocked: bridge is LIVE."); serialPrint("[SERIAL] ok=0"); return; }
    queueHeartbeat();
    snprintf(g_lastTestCmd, sizeof(g_lastTestCmd), "hb500");
    g_lastTestOk = true;
    g_lastTestMs = millis();
    setActionMsg("Queued 0x60D heartbeat on 500k heater bus.");
    serialPrint("[TEST HB500] ok=1 queued 0x60D heartbeat");
    serialPrint("[SERIAL] ok=1");
    return;
  }

  if (cmdWord == "wake500") {
    if (g_liveMode) { serialPrint("[TEST WAKE500] Blocked: bridge is LIVE."); serialPrint("[SERIAL] ok=0"); return; }
    queueInitBurst();
    snprintf(g_lastTestCmd, sizeof(g_lastTestCmd), "wake500");
    g_lastTestOk = true;
    g_lastTestMs = millis();
    setActionMsg("Queued 500k init burst (wake probe).");
    serialPrint("[TEST WAKE500] ok=1 queued init burst");
    serialPrint("[SERIAL] ok=1");
    return;
  }

  if (cmdWord == "test_off") {
    if (g_liveMode) { serialPrint("[TEST OFF] Blocked: bridge is LIVE."); serialPrint("[SERIAL] ok=0"); return; }
    queueCommandGroup(false);
    snprintf(g_lastTestCmd, sizeof(g_lastTestCmd), "test_off");
    g_lastTestOk = true;
    g_lastTestMs = millis();
    setActionMsg("Queued 500k OFF probe (no heat).");
    serialPrint("[TEST OFF] ok=1 queued OFF probe");
    serialPrint("[SERIAL] ok=1");
    return;
  }

  if (cmdWord == "test_heat") {
    if (g_liveMode) { serialPrint("[TEST HEAT] Blocked: bridge is LIVE."); serialPrint("[SERIAL] ok=0"); return; }
    if (!heaterFresh(now)) {
      serialPrint("[TEST HEAT] Blocked: no fresh 500k heater status/heartbeat.");
      serialPrint("[SERIAL] ok=0");
      return;
    }
    if (heater_state != 0x03 || heater_fault != 0 || (heater_substate & 0x08)) {
      serialPrintf("[TEST HEAT] Blocked: heater not plain IDLE (state=0x%02X sub=0x%02X fault=0x%02X).",
                   heater_state, heater_substate, heater_fault);
      serialPrint("[SERIAL] ok=0");
      return;
    }
    if (!controlRoomFresh(now)) {
      serialPrint("[TEST HEAT] Blocked: Firefly ambient temp not fresh yet.");
      serialPrint("[SERIAL] ok=0");
      return;
    }
    queueCommandGroup(true);
    snprintf(g_lastTestCmd, sizeof(g_lastTestCmd), "test_heat");
    g_lastTestOk = true;
    g_lastTestMs = millis();
    setActionMsg("Queued 500k HEAT command at 80 F with Firefly ambient temp.");
    serialPrint("[TEST HEAT] ok=1 queued HEAT command");
    serialPrint("[SERIAL] ok=1");
    return;
  }

  if (cmdWord == "temp-only-bridge") {
    if (g_liveMode) { serialPrint("[TEMP-ONLY-BRIDGE] Blocked: bridge is LIVE."); serialPrint("[SERIAL] ok=0"); return; }
    if (!g_fireflyRoomValid) {
      serialPrint("[TEMP-ONLY-BRIDGE] Blocked: no Firefly ambient temp from 250k MCP2515 bus.");
      serialPrint("[SERIAL] ok=0");
      return;
    }
    if (!controlRoomFresh(now)) {
      serialPrint("[TEMP-ONLY-BRIDGE] Blocked: Firefly ambient temp is stale.");
      serialPrint("[SERIAL] ok=0");
      return;
    }
    // Pull ambient from 250k Firefly (MCP2515) and forward to 500k heater (TWAI)
    // as room temperature bytes in an OFF frame. Does NOT start heat.
    uint16_t room = g_fireflyRoomRaw != 0 ? g_fireflyRoomRaw : 0x0258;
    const uint8_t cmd[8] = {
        0x00, 0x00, 0xFE, 0xFF,
        static_cast<uint8_t>(room & 0xFF), static_cast<uint8_t>(room >> 8), 0x00, 0x00};
    enqueue(0x54, cmd, 8, "0x54 TEMP-ONLY-BRIDGE");
    snprintf(g_lastTestCmd, sizeof(g_lastTestCmd), "temp-only-bridge");
    g_lastTestOk = true;
    g_lastTestMs = now;
    float roomF = static_cast<float>(g_fireflyRoomRaw) / 10.0f - 50.0f;
    roomF = roomF * 9.0f / 5.0f + 32.0f;
    serialPrintf("[TEMP-ONLY-BRIDGE] ok=1 forwarded 250k ambient %.1f F to 500k heater room bytes", roomF);
    setActionMsg("Temp-only bridge: forwarded Firefly ambient to 500k heater.");
    serialPrint("[SERIAL] ok=1");
    return;
  }

  if (cmdWord == "listen250k") {
    serialPrintf("[LISTEN250K] rx250=%lu lastId=%08lX lastRxMs=%lu",
                 static_cast<unsigned long>(g_250kRxCount),
                 static_cast<unsigned long>(g_250kLastId),
                 static_cast<unsigned long>(g_250kLastRxMs));
    serialPrint("[SERIAL] ok=1");
    return;
  }

  if (cmdWord == "next") {
    if (static_cast<uint8_t>(g_phase) < static_cast<uint8_t>(BridgePhase::LIVE)) {
      g_phase = static_cast<BridgePhase>(static_cast<uint8_t>(g_phase) + 1);
    }
    setActionMsg(phaseText(g_phase));
    serialPrint("[SERIAL] ok=1");
    return;
  }

  if (cmdWord == "prev") {
    if (static_cast<uint8_t>(g_phase) > 0) {
      g_phase = static_cast<BridgePhase>(static_cast<uint8_t>(g_phase) - 1);
    }
    setActionMsg(phaseText(g_phase));
    serialPrint("[SERIAL] ok=1");
    return;
  }

  if (cmdWord == "clear") {
    g_recent250Head = 0;
    for (uint8_t i = 0; i < RECENT_250K_SLOTS; ++i) g_recent250[i] = RecentFrame{};
    serialPrint("[SERIAL] Frame buffers cleared.");
    serialPrint("[SERIAL] ok=1");
    return;
  }

  if (cmdWord == "reset") {
    g_liveMode = false;
    g_simCoolingTest = false;
    g_phase = BridgePhase::PASSIVE_LISTEN;
    g_bussesConfirmed = false;
    phase = Phase::Monitor;
    clearTxQueue();
    setActionMsg("Reset. Returned to passive listen (zero TX).");
    snprintf(g_lastTestCmd, sizeof(g_lastTestCmd), "RESET");
    serialPrint("[SERIAL] ok=1");
    return;
  }

  serialPrint("[SERIAL] ok=0 Unknown command.");
}

// ============================================================================
// Web Server Handlers
// ============================================================================
void handleRoot() {
  server.sendHeader("Cache-Control", "no-store");
  server.send_P(200, "text/html; charset=utf-8", HOME_HTML);
}

void handleDebug() {
  server.sendHeader("Cache-Control", "no-store");
  server.send_P(200, "text/html; charset=utf-8", DEBUG_HTML);
}

void handleBridge() {
  server.sendHeader("Cache-Control", "no-store");
  server.send_P(200, "text/html; charset=utf-8", BRIDGE_HTML);
}

void handleTest250k() {
  server.sendHeader("Cache-Control", "no-store");
  server.send_P(200, "text/html; charset=utf-8", TEST_250K_HTML);
}

void handleTest500k() {
  server.sendHeader("Cache-Control", "no-store");
  server.send_P(200, "text/html; charset=utf-8", TEST_500K_HTML);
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

void handleAction() {
  String cmd = server.arg("cmd");
  if (cmd.length() == 0) {
    server.send(400, "text/plain", "Missing cmd parameter");
    return;
  }
  processBridgeCmd(cmd.c_str(), "web");
  server.send(200, "text/plain", "OK");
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

  char json[1600];
  snprintf(json, sizeof(json),
           "{\"phase\":%u,\"bussesOk\":%s,\"rx250\":%lu,\"rx500\":%lu,\"tx500\":%lu,\"txFailed\":%lu,"
           "\"twaiMiss\":%lu,\"twaiErr\":%lu,\"rxOverflows\":%lu,"
           "\"ffMode\":\"%s\",\"ffSpF\":%u,\"roomFresh\":%s,\"roomF\":%.1f,"
           "\"errTotal\":%lu,\"errRep\":%lu,\"liveMode\":%s,\"debugMode\":%s,"
           "\"lastTestCmd\":\"%s\",\"lastTestOk\":%s,\"lastTestMs\":%lu,"
           "\"lastModeMs\":%lu,\"lastSetpointMs\":%lu,\"lastRoomMs\":%lu,\"last250RxMs\":%lu,"
           "\"settleRemS\":%lu,\"cool\":%s,\"coolSim\":%s,\"msg\":\"%s\","
           "\"corePhase\":\"%s\",\"heaterMode\":\"%s\",\"heaterSpF\":%u,"
           "\"stateHex\":\"%02X\",\"faultHex\":\"%02X\","
           "\"last500\":\"%03lX\",\"frames\":%s,\"txFrames\":%s,\"rxFrames\":%s}",
           static_cast<unsigned>(g_phase),
           g_bussesConfirmed ? "true" : "false",
           static_cast<unsigned long>(g_250kRxCount),
           static_cast<unsigned long>(g_500kRxCount),
           static_cast<unsigned long>(g_500kTxCount),
           static_cast<unsigned long>(g_txFailedCount),
           static_cast<unsigned long>(twaiMiss),
           static_cast<unsigned long>(twaiErr),
           static_cast<unsigned long>(rx_overflows),
           modeText(g_fireflyDesiredMode), g_fireflySetpointF,
           controlRoomFresh(now) ? "true" : "false", roomF,
           static_cast<unsigned long>(g_totalErrorCount),
           static_cast<unsigned long>(g_lastErrRepeatCount),
           g_liveMode ? "true" : "false", g_debugMode ? "true" : "false",
           g_lastTestCmd, g_lastTestOk ? "true" : "false",
           static_cast<unsigned long>(g_lastTestMs),
           static_cast<unsigned long>(g_lastThermostatRxMs),
           static_cast<unsigned long>(g_setpointLastChangedMs),
           static_cast<unsigned long>(g_fireflyRoomRxMs),
           static_cast<unsigned long>(g_250kLastRxMs),
           static_cast<unsigned long>(settleRemS),
           isCoolingActive(now) ? "true" : "false",
           g_simCoolingTest ? "true" : "false",
           g_lastActionMsg,
           mcpPhaseName(),
           modeText(g_fireflyDesiredMode),
           g_fireflySetpointF,
           heater_state, heater_fault,
           static_cast<unsigned long>(g_500kLastId),
           framesJson, txFramesJson, rxFramesJson);

  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", json);
}

void logPeriodicStatus(uint32_t now) {
  const bool canActive = (now - g_lastCanRxMs) <= CAN_ACTIVE_WINDOW_MS;
  const uint32_t interval = canActive ? STATUS_ACTIVE_MS : STATUS_IDLE_MS;
  if ((now - g_lastStatusLogMs) < interval) return;
  g_lastStatusLogMs = now;
  Serial.printf("[STATUS] UI=%u MCP=%s | 250kRX=%lu 500kRX=%lu TX=%lu | Firefly=%s %uF | AP=%s\n",
                static_cast<unsigned>(g_phase), mcpPhaseName(),
                static_cast<unsigned long>(g_250kRxCount),
                static_cast<unsigned long>(g_500kRxCount),
                static_cast<unsigned long>(g_500kTxCount),
                modeText(g_fireflyDesiredMode), g_fireflySetpointF,
                WiFi.softAPIP().toString().c_str());
}

// ============================================================================
// HTML Pages (embedded PROGMEM)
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
  <p>Main control page: GO LIVE / STOP LIVE, telemetry, commissioning steps, recent TX/RX frames. No test buttons here.</p>
  <button class="btn-pri" onclick="location.href='/bridge'">Open Bridge UI</button>
</div>
<div class="card">
  <h3>500k Heater CAN Test</h3>
  <p>Test buttons send a single frame on the 500k TWAI heater bus. Disabled when LIVE BRIDGE is active.</p>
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
    document.getElementById('homeTx').textContent = s.liveMode === 'true' ? 'LIVE' : 'IDLE';
    document.getElementById('homeTx').className = 'badge ' + (s.liveMode === 'true' ? 'live' : 'bad');
    document.getElementById('home250').textContent = s.rx250 + ' (miss=' + s.twaiMiss + ' err=' + s.twaiErr + ' ovf=' + s.rxOverflows + ')';
    document.getElementById('home250').className = 'badge ' + (s.rx250 > 0 ? 'ok' : 'bad');
    document.getElementById('home500').textContent = (s.rx500||0) + ' / ' + (s.tx500||0);
    document.getElementById('home500').className = 'badge ' + ((s.rx500||0) > 0 ? 'ok' : 'bad');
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
<!DOCTYPE html>
<html>
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Firefly -> Espar Bridge — Bridge UI</title>
<style>
  body{font-family:system-ui,-apple-system,sans-serif;background:#111827;color:#f3f4f6;margin:0;padding:12px;max-width:780px;margin-inline:auto}
  .card{background:#1f2937;border:1px solid #374151;border-radius:10px;padding:14px;margin-bottom:12px}
  .badge{display:inline-block;padding:4px 9px;border-radius:999px;font-size:12px;font-weight:700}
  .ok{background:#065f46;color:#a7f3d0}.warn{background:#92400e;color:#fde68a}.live{background:#1d4ed8;color:#dbeafe}.bad{background:#7f1d1d;color:#fecaca}
  button{border:0;border-radius:10px;padding:24px 36px;font-weight:900;cursor:pointer;font-size:19px;min-height:64px;min-width:140px}
  button:active{transform:scale(0.97)}
  .btn-sec{background:#374151;color:#f3f4f6}.btn-pri{background:#2563eb;color:#fff}.btn-live{background:#16a34a;color:#fff}.btn-red{background:#dc2626;color:#fff}
  .grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(160px,1fr));gap:8px;margin-top:8px}
  .kv{background:#111827;padding:8px 10px;border-radius:8px;font-size:13px}
  .kv b{display:block;color:#9ca3af;font-size:11px;text-transform:uppercase}
  pre{background:#111827;padding:10px;border-radius:8px;overflow:auto;font-size:12px;margin:8px 0 0;min-height:120px;max-height:400px}
  h2{margin:0 0 8px;font-size:17px}
  h3{margin:0 0 8px;font-size:15px;color:#9ca3af}
  p{font-size:13px;color:#d1d5db;margin:8px 0}
  .sticky{position:sticky;top:0;background:#1f2937;border:1px solid #374151;border-radius:10px;padding:12px;margin-bottom:12px;z-index:10}
  .row{display:flex;flex-wrap:wrap;gap:8px;align-items:center;justify-content:space-between}
  .msg{margin-top:8px;font-size:13px;color:#d1d5db}
  .entity-box{display:grid;grid-template-columns:repeat(auto-fit,minmax(150px,1fr));gap:8px;margin-top:8px}
  .entity-box h3{grid-column:1/-1}
</style>
</head>
<body>

<div class="sticky">
  <div class="row">
    <div>
      <span id="phaseBadge" class="badge warn">LOADING</span>
      <span id="txBadge" class="badge bad">IDLE</span>
      <span id="b250Badge" class="badge bad">250k: 0</span>
      <span id="b500Badge" class="badge bad">500k: 0</span>
    </div>
    <div style="display:flex;gap:8px">
      <button class="btn-sec" onclick="location.href='/'">Home</button>
      <button class="btn-sec" onclick="history.back()">Back</button>
      <button id="btnGoLiveTop" class="btn-live" style="font-size:18px;padding:20px 32px;min-height:60px">GO LIVE (Skip Tests)</button>
    </div>
  </div>
  <div class="msg" id="msgLine">Listening passively on both buses. TX is locked until you approve it via the web UI.</div>
</div>

<div class="card">
  <h2>Heater Status (500k TWAI)</h2>
  <div class="entity-box">
    <div class="kv"><b>Phase</b><span id="hPhase">-</span></div>
    <div class="kv"><b>Mode</b><span id="hMode">-</span></div>
    <div class="kv"><b>Setpoint</b><span id="hSpF">-</span> °F</div>
    <div class="kv"><b>State</b><span id="hState">-</span></div>
    <div class="kv"><b>Fault</b><span id="hFault">-</span></div>
    <div class="kv"><b>Cooling Active</b><span id="hCool">-</span></div>
    <div class="kv"><b>Sim Cooling</b><span id="hCoolSim">-</span></div>
    <div class="kv"><b>Settle Remaining</b><span id="hSettle">-</span> s</div>
    <div class="kv"><b>500k RX / TX</b><span id="h500RxTx">- / -</span></div>
    <div class="kv"><b>Failed TX</b><span id="hTxFailed">-</span></div>
    <div class="kv"><b>Last 500k ID</b><span id="hLast500">-</span></div>
    <div class="kv"><b>TWAI Miss / Err</b><span id="hTwai">- / -</span></div>
  </div>
</div>

<div class="card">
  <h2>Firefly Status (250k MCP2515 Listen-Only)</h2>
  <div class="entity-box">
    <div class="kv"><b>Mode</b><span id="fMode">-</span></div>
    <div class="kv"><b>Setpoint</b><span id="fSpF">-</span> °F</div>
    <div class="kv"><b>Ambient Temp</b><span id="fRoom">-</span> °F</div>
    <div class="kv"><b>Ambient Fresh?</b><span id="fRoomFresh">-</span></div>
    <div class="kv"><b>Mode Last Updated</b><span id="fLastMode">-</span></div>
    <div class="kv"><b>Setpoint Last Updated</b><span id="fLastSp">-</span></div>
    <div class="kv"><b>Ambient Last Updated</b><span id="fLastRoom">-</span></div>
    <div class="kv"><b>Last 250k Frame</b><span id="fLast250Rx">-</span></div>
    <div class="kv"><b>250k RX Count</b><span id="fRx250">-</span></div>
    <div class="kv"><b>RX Overflows</b><span id="fOvr">-</span></div>
  </div>
</div>

<div class="card">
  <h2>Live Telemetry</h2>
  <div class="grid">
    <div class="kv"><b>250k Firefly RX</b><span id="t250">-</span></div>
    <div class="kv"><b>500k Heater RX / TX</b><span id="t500">-</span></div>
    <div class="kv"><b>Firefly Command</b><span id="tFf">-</span></div>
    <div class="kv"><b>Ambient Temp</b><span id="tRoom">-</span></div>
    <div class="kv"><b>Heater Core</b><span id="tHeat">-</span></div>
    <div class="kv"><b>30s Settle / Cool</b><span id="tRules">-</span></div>
  </div>
</div>

<div class="card">
  <h2>Commissioning Step</h2>
  <p id="stepTitle" style="font-size:16px;color:#9ca3af">Step 1: Passive Listen (Zero TX)</p>
  <p id="stepDesc" style="font-size:14px;color:#d1d5db;margin:6px 0 12px">Listening passively on 250k MCP2515 and 500k TWAI. No frame will be sent until you click GO LIVE.</p>
</div>

<div class="card">
  <h2>Recent 250k Firefly Frames (MCP2515 Listen-Only)</h2>
  <pre id="recent250">Waiting for frames...</pre>
</div>

<div class="card">
  <h2>Recent TX / RX Frames (500k TWAI)</h2>
  <pre id="txFrames">No frames sent yet...</pre>
</div>

<div class="mock" style="margin-top:24px;color:#6b7280;font-size:12px">Preview mode — click between pages to simulate navigation. Flash the sketch and open http://192.168.4.1/ for live data.</div>

<script>
function el(id){return document.getElementById(id);}
async function act(cmd){
  document.querySelectorAll('button').forEach(b=>{b.classList.add('sent');b.disabled=true});
  const res = await fetch('/api/action?cmd='+encodeURIComponent(cmd), {method:'POST'});
  const t = await res.text();
  document.querySelectorAll('button.sent').forEach(b=>{b.classList.remove('sent');b.disabled=false});
  refresh();
}
async function refresh(){
  try{
    const r = await fetch('/api/status');
    const s = await r.json();
    const p = s.phase;
    const isLive = (p === 6);

    el('phaseBadge').textContent = isLive ? 'LIVE BRIDGE' : ('TEST STEP ' + p);
    el('phaseBadge').className = 'badge ' + (isLive ? 'live' : 'warn');

    el('txBadge').textContent = s.liveMode === 'true' ? 'LIVE BRIDGE' : 'IDLE';
    el('txBadge').className = 'badge ' + (s.liveMode === 'true' ? 'live' : 'bad');

    el('b250Badge').textContent = '250k RX: ' + s.rx250;
    el('b250Badge').className = 'badge ' + (s.rx250 > 0 ? 'ok' : 'bad');

    el('b500Badge').textContent = '500k RX: ' + (s.rx500||0);
    el('b500Badge').className = 'badge bad';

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

    el('hPhase').textContent = s.corePhase;
    el('hPhase').className = 'badge ' + (s.corePhase === 'Running' ? 'ok' : (s.corePhase === 'Idle' ? 'bad' : 'warn'));
    el('hMode').textContent = s.heaterMode;
    el('hMode').className = 'badge ' + (s.heaterMode === 'OFF' ? 'bad' : (s.heaterMode === 'HEAT' ? 'ok' : 'warn'));
    el('hSpF').textContent = s.heaterSpF;
    el('hState').textContent = '0x' + s.stateHex;
    el('hFault').textContent = '0x' + s.faultHex;
    el('hCool').textContent = s.cool === 'true' ? 'YES' : 'NO';
    el('hCool').className = 'badge ' + (s.cool === 'true' ? 'bad' : 'ok');
    el('hCoolSim').textContent = s.coolSim === 'true' ? 'YES' : 'NO';
    el('hSettle').textContent = s.settleRemS;
    el('h500RxTx').textContent = s.rx500 + ' / ' + s.tx500;
    el('hTxFailed').textContent = s.txFailed;
    el('hLast500').textContent = s.last500 ? '0x' + s.last500 : '-';
    el('hTwai').textContent = s.twaiMiss + ' / ' + s.twaiErr;

    el('fMode').textContent = s.ffMode;
    el('fMode').className = 'badge ' + (s.ffMode === 'OFF' ? 'bad' : (s.ffMode === 'HEAT' ? 'ok' : 'warn'));
    el('fSpF').textContent = s.ffSpF;
    el('fRoom').textContent = s.roomFresh === 'true' ? s.roomF : 'STALE';
    el('fRoom').className = 'badge ' + (s.roomFresh === 'true' ? 'ok' : 'bad');
    el('fRoomFresh').textContent = s.roomFresh === 'true' ? 'FRESH' : 'STALE';
    el('fRoomFresh').className = 'badge ' + (s.roomFresh === 'true' ? 'ok' : 'bad');
    el('fLastMode').textContent = s.lastModeMs ? Math.floor((Date.now() - s.lastModeMs) / 1000) + 's ago' : 'never';
    el('fLastSp').textContent = s.lastSetpointMs ? Math.floor((Date.now() - s.lastSetpointMs) / 1000) + 's ago' : 'never';
    el('fLastRoom').textContent = s.lastRoomMs ? Math.floor((Date.now() - s.lastRoomMs) / 1000) + 's ago' : 'never';
    el('fLast250Rx').textContent = s.last250RxMs ? Math.floor((Date.now() - s.last250RxMs) / 1000) + 's ago' : 'never';
    el('fRx250').textContent = s.rx250;
    el('fOvr').textContent = s.rxOverflows;

    el('t250').textContent = s.rx250 + ' (miss=' + s.twaiMiss + ' err=' + s.twaiErr + ' ovf=' + s.rxOverflows + ')';
    el('t500').textContent = (s.rx500||0) + ' / ' + (s.tx500||0) + (s.last500 ? ' (0x'+s.last500+')' : '');
    el('tFf').textContent = s.ffMode + ' @ ' + s.ffSpF + ' F';
    el('tRoom').textContent = (s.roomFresh === 'true' ? 'FRESH ' : 'STALE ') + s.roomF + ' F';
    el('tHeat').textContent = s.corePhase + '/' + s.heaterMode + ' @ ' + s.heaterSpF + 'F' +
      ' | St=0x' + s.stateHex + ' Flt=0x' + s.faultHex;
    el('tRules').textContent = 'Settle ' + s.settleRemS + 's | Cool=' + (s.cool === 'true' ? 'ON' : 'OFF') +
      ' | Err=' + s.errTotal + (s.errRep > 1 ? ' (x' + s.errRep + ')' : '');

    const STEPS = [
      {t:"Step 1: Passive Listen (Zero TX)", d:"Listening passively on 250k MCP2515 Firefly and 500k TWAI heater."},
      {t:"Step 2: Wake Verify", d:"Manual probe step."},
      {t:"Step 3: Verify 250k Firefly Decoding", d:"Tap Furnace, Setpoint +/-, Cool, Heat Pump on Firefly and verify decoded values above."},
      {t:"Step 4: Test Safe 500k OFF Command", d:"Send a benign OFF command to the 500k heater and confirm TX/RX increments."},
      {t:"Step 5: Verify 30s Setpoint Settle & Cooling Override", d:"Adjust Firefly setpoint to watch the 30s settle countdown; toggle Simulated Cooling."},
      {t:"Step 6: Optional Live Heat / Off Check", d:"Optionally send a live HEAT command (requires fresh ambient temp and Cooling=OFF)."},
      {t:"Step 7: LIVE BRIDGE ACTIVE", d:"Automatic bridging is active with all safety rules."}
    ];
    const info = STEPS[p] || STEPS[0];
    el('stepTitle').textContent = info.t;
    el('stepDesc').textContent = info.d;

    el('recent250').textContent = s.frames && s.frames.length ? s.frames.join('\n') : 'No 250k frames yet...';
    const txLines = s.txFrames && s.txFrames.length ? s.txFrames : [];
    const rxLines = s.rxFrames && s.rxFrames.length ? s.rxFrames : [];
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
  .btn-sec{background:#374151;color:#f3f4f6}.btn-live{background:#16a34a;color:#fff}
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
  <p>Listen-only page showing the status of primary Firefly frames decoded from the 250k MCP2515 bus. No TX possible on 250k bus.</p>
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
  <h3>Primary Firefly Frame Status (250k MCP2515 Listen-Only)</h3>
  <div class="grid">
    <div class="kv"><b>Heater Mode</b><span id="ffMode250k">-</span></div>
    <div class="kv"><b>Mode Last Updated</b><span id="lastModeMs250k">never</span></div>
    <div class="kv"><b>Setpoint</b><span id="ffSpF250k">-</span> °F</div>
    <div class="kv"><b>Setpoint Last Updated</b><span id="lastSetpointMs250k">never</span></div>
    <div class="kv"><b>Ambient Temp</b><span id="roomF250k">-</span> °F</div>
    <div class="kv"><b>Ambient Last Updated</b><span id="lastRoomMs250k">never</span></div>
    <div class="kv"><b>Last 250k Frame</b><span id="last250RxMs250k">never</span></div>
    <div class="kv"><b>250k RX Count</b><span id="rx250250k">0</span></div>
    <div class="kv"><b>RX Overflows</b><span id="ovf250k">0</span></div>
  </div>
  <p style="font-size:12px;color:#9ca3af">Mode values: OFF=heater off, COOL=cooling active (forces heater OFF), HEAT=heater heating, AUTO/FAN_ONLY/AUX_HEAT=heater OFF</p>
</div>

<div class="card">
  <h3>Recent 250k Firefly Frames (MCP2515 Listen-Only)</h3>
  <pre id="recent250250k">Waiting for frames...</pre>
</div>

<div class="mock" style="margin-top:24px;color:#6b7280;font-size:12px">Preview mode — click between pages to simulate navigation. Flash the sketch and open http://192.168.4.1/ for live data.</div>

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
    el('roomF250k').textContent = s.roomFresh === 'true' ? s.roomF : 'STALE';
    el('roomF250k').className = 'badge ' + (s.roomFresh === 'true' ? 'ok' : 'bad');
    el('lastRoomMs250k').textContent = fmtMs(s.lastRoomMs);
    el('last250RxMs250k').textContent = fmtMs(s.last250RxMs);
    el('rx250250k').textContent = s.rx250;
    el('ovf250k').textContent = s.rxOverflows;

    el('recent250250k').textContent = s.frames && s.frames.length ? s.frames.join('\n') : 'No 250k frames yet...';
  } catch(e){}
}
setInterval(refresh, 1000);
refresh();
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
  <p>Test buttons send a single frame on the 500k TWAI heater bus. Disabled when LIVE BRIDGE is active.</p>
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
  <h3>Sent Test / Control Frames (500k TWAI)</h3>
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
    testBtns += `<button class="btn-pri" ${disabled} onclick="act('hb500')">Ping 1x 0x60D Heartbeat (500k TWAI)${disabledTip}</button>`;
    testBtns += `<button class="btn-sec" ${disabled} onclick="act('wake500')">Send 1x Safe OFF Probe (500k TWAI)${disabledTip}</button>`;
    testBtns += `<button class="btn-warn" ${disabled} onclick="act('test_off')">Test OFF — Cancels All Tests${disabledTip}</button>`;
    testBtns += `<button class="btn-red" ${disabled} onclick="act('test_heat')">Test Live HEAT (${s.ffSpF||0} F) (500k TWAI)${disabledTip}</button>`;
    testBtns += `<button class="btn-sec" ${disabled} onclick="act('temp-only-bridge')">Temp-Only Bridge (250k ambient -> 500k)${disabledTip}</button>`;
    testBtns += `<button class="btn-sec" ${disabled} onclick="act('listen250k')">Listen 250k (MCP2515 - RX Only)${disabledTip}</button>`;
    el('testControls500k').innerHTML = testBtns;

    el('txFrames500k').textContent = s.txFrames && s.txFrames.length ? s.txFrames.join('\n') : 'No frames sent yet...';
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

const char DEBUG_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Serial Debug — Firefly Bridge</title>
<style>
  body{font-family:system-ui,-apple-system,sans-serif;background:#111827;color:#f3f4f6;margin:0;padding:16px;max-width:780px;margin-inline:auto}
  .card{background:#1f2937;border:1px solid #374151;border-radius:10px;padding:16px;margin-bottom:16px}
  .badge{display:inline-block;padding:4px 9px;border-radius:999px;font-size:12px;font-weight:700}
  .ok{background:#065f46;color:#a7f3d0}.warn{background:#92400e;color:#fde68a}.live{background:#1d4ed8;color:#dbeafe}.bad{background:#7f1d1d;color:#fecaca}
  button{border:0;border-radius:10px;padding:12px 20px;font-weight:700;cursor:pointer;font-size:15px;min-height:44px;min-width:120px;display:block;width:100%;margin:8px 0}
  button:active{transform:scale(0.97)}
  button:disabled{opacity:.4;cursor:not-allowed}
  .btn-pri{background:#2563eb;color:#fff}.btn-sec{background:#374151;color:#f3f4f6}
  .grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(150px,1fr));gap:10px;margin:12px 0}
  .kv{background:#111827;padding:10px 12px;border-radius:8px;font-size:13px}
  .kv b{display:block;color:#9ca3af;font-size:11px;text-transform:uppercase}
  pre{background:#111827;padding:10px;border-radius:8px;overflow:auto;font-size:12px;margin:8px 0 0}
  h2{margin:0 0 8px;font-size:17px}
  h3{margin:0 0 8px;font-size:15px;color:#9ca3af}
  p{font-size:13px;color:#d1d5db;margin:8px 0}
  .nav-row{display:flex;gap:8px;flex-wrap:wrap;align-items:center;margin-bottom:12px}
  .mono{font-family:ui-monospace,SFMono-Regular,Menlo,monospace;font-size:12px}
  input{background:#111827;border:1px solid #374151;border-radius:6px;color:#f3f4f6;padding:8px 10px;width:100%;box-sizing:border-box}
  label{font-size:12px;color:#9ca3af;display:block;margin-bottom:4px}
</style>
</head>
<body>
<div class="card">
  <h2 style="margin-top:0">Serial Debug (hidden orphan page)</h2>
  <p>Debug mode is currently <strong id="dbgState">loading...</strong>. Serial commands are accepted when debug mode is ON.</p>
  <div class="nav-row">
    <button class="btn-sec" onclick="toggleDbg('on')">DEBUG ON</button>
    <button class="btn-sec" onclick="toggleDbg('off')">DEBUG OFF</button>
  </div>
  <div class="card">
    <h3>Send Serial Command</h3>
    <label for="dbgCmd">Command (e.g. STATUS, FRAMES 250K, GO LIVE, PAUSE, HELLO, HEAT, OFF)</label>
    <input type="text" id="dbgCmd" placeholder="TYPE COMMAND HERE">
    <button class="btn-pri" onclick="sendDbg()">Send</button>
  </div>
  <div class="card">
    <h3>Serial Output</h3>
    <pre id="dbgOut">Waiting for commands...</pre>
  </div>
</div>
<div class="nav-row">
  <button class="btn-sec" onclick="location.href='/'">Home</button>
</div>
<script>
function el(id){return document.getElementById(id);}
async function toggleDbg(state){
  el('dbgState').textContent = state.toUpperCase();
  el('dbgOut').textContent = 'DEBUG ' + state.toUpperCase() + ' — serial commands ' + (state==='on'?'accepted':'blocked') + '.';
}
async function sendDbg(){
  const cmd = el('dbgCmd').value.trim();
  if(!cmd) return;
  el('dbgOut').textContent = '> ' + cmd + '\n(send via Serial Monitor — this page is a UI placeholder)';
  el('dbgCmd').value = '';
}
async function refresh(){
  try{
    const r = await fetch('/api/status');
    const s = await r.json();
    el('dbgState').textContent = s.debugMode === 'true' ? 'ON' : 'OFF';
  }catch(e){}
}
setInterval(refresh, 1000);
refresh();
</script>
</body>
</html>
)rawliteral";

// ============================================================================
// setup & loop
// ============================================================================
void setup() {
  Serial.begin(115200);
  delay(1000);
  boot_ms = millis();
  Serial.println("Kilo-Bridge starting...");

  loadApSettings();

  // --- MCP2515: 250k Firefly bus, listen-only ---
  pinMode(CAN_CS_PIN, OUTPUT);
  digitalWrite(CAN_CS_PIN, HIGH);
  pinMode(CAN_INT_PIN, INPUT_PULLUP);
  SPI.begin(CAN_SCK_PIN, CAN_MISO_PIN, CAN_MOSI_PIN, CAN_CS_PIN);

  MCP2515::ERROR r = MCP2515::ERROR_FAIL;
  for (int attempt = 1; attempt <= 10 && r != MCP2515::ERROR_OK; attempt++) {
    const char* step = "reset";
    r = can.reset();
    if (r == MCP2515::ERROR_OK) { step = "setBitrate"; r = can.setBitrate(CAN_250KBPS, CAN_CRYSTAL); }
    if (r == MCP2515::ERROR_OK) { step = "setListenOnlyMode"; r = can.setListenOnlyMode(); }
    if (r != MCP2515::ERROR_OK) {
      Serial.printf("MCP2515 init attempt %d failed at %s: %s\n", attempt, step, mcpErrorName(r));
      delay(300);
    }
  }
  if (r != MCP2515::ERROR_OK) {
    Serial.println("MCP2515 (250k Firefly) init failed after 10 attempts.");
    addError("MCP2515 init failed");
  } else {
    Serial.println("MCP2515 ready on 250k Firefly bus (listen-only).");
  }

  // --- TWAI: 500k heater bus, normal mode ---
  g_fireflyTwaiReady = initHeaterTwai();
  if (!g_fireflyTwaiReady) addError("TWAI (500k heater) initialization failed");
  else Serial.println("TWAI ready on 500k heater bus (normal mode).");

  WiFi.mode(WIFI_AP);
  applyApSettings();

  server.on("/", HTTP_GET, handleRoot);
  server.on("/debug", HTTP_GET, handleDebug);
  server.on("/bridge", HTTP_GET, handleBridge);
  server.on("/test-250k", HTTP_GET, handleTest250k);
  server.on("/test-500k", HTTP_GET, handleTest500k);
  server.on("/api/status", HTTP_GET, handleStatus);
  server.on("/api/settings", HTTP_GET, handleSettings);
  server.on("/settings", HTTP_GET, handleSettingsPage);
  server.on("/settings/save", HTTP_POST, handleSettingsSave);
  server.on("/settings/reset", HTTP_POST, handleSettingsReset);
  server.on("/api/action", HTTP_POST, handleAction);
  server.begin();

  Serial.printf("Kilo-Bridge ready at http://%s/ (SSID: %s)\n",
                WiFi.softAPIP().toString().c_str(), g_ap_ssid);
}

void loop() {
  const uint32_t now = millis();

  // MCP2515: 250k Firefly listen-only receive
  pollFireflyMcp2515(now);

  // TWAI: 500k heater receive + transmit + safety + periodic
  receiveHeaterFrames();
  checkErrorFlags(now);
  serviceSafety(now);
  servicePeriodic(now);
  pumpTx(now);

  // Drain any TWAI frames that arrived while the web server was handling a client.
  server.handleClient();
  receiveHeaterFrames();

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
