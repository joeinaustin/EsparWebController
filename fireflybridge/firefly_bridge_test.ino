#include <SPI.h>
#include <math.h>
#include <string.h>
#include <stdlib.h>
#include <mcp2515.h>
#include "hardware_config.h"
#include "heater_control_core.h"

// Set to 1 ONLY when wired to a 500k Airtronic bus and ready for live heater TX.
// Leave at 0 for safe bench / Serial / 250k-listen testing.
#define ALLOW_LIVE_500K_TX 0

namespace {

// ============================================================================
// Configuration (matching fireflybridge)
// ============================================================================
static constexpr uint32_t CAN_SPI_HZ = 1000000UL;
static constexpr uint8_t MAX_RX_PER_LOOP = 16;

static constexpr uint8_t FIREFLY_HEATER_INSTANCE = 0;
static constexpr uint8_t FIREFLY_COOLING_INSTANCES = 3;
static constexpr bool BRIDGE_FIREFLY_FAN_TO_HEATER_FAN = false;

static constexpr int MIN_SETPOINT_F = 45;
static constexpr int MAX_SETPOINT_F = 95;

static constexpr uint32_t ROOM_STALE_MS = 20000UL;
static constexpr uint32_t THERMOSTAT_STALE_MS = 30000UL;
static constexpr uint32_t CMD_STATUS_SUPPRESS_MS = 500UL;

static constexpr uint32_t SETPOINT_SETTLE_MS = 30000UL;        // Rule 1
static constexpr uint32_t EXTERNAL_COOLING_HOLD_MS = 15000UL;  // Rule 4
static constexpr uint32_t MIN_OFF_DWELL_MS = 12000UL;          // Rule 5
static constexpr uint32_t MIN_CONTROL_INTERVAL_MS = 15000UL;   // Rule 5
static constexpr uint32_t RATE_WINDOW_MS = 60000UL;            // Rule 5
static constexpr uint8_t MAX_CONTROL_CHANGES_PER_MIN = 2;      // Rule 5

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
// Dual MCP2515 Instances
// ============================================================================
MCP2515 g_heaterCan(HEATER_CAN_CS_PIN, CAN_SPI_HZ);
MCP2515 g_fireflyCan(FIREFLY_CAN_CS_PIN, CAN_SPI_HZ);

bool g_heaterCanReady = false;
bool g_fireflyCanReady = false;

// ============================================================================
// Dry-Run Heater Simulator (used when ALLOW_LIVE_500K_TX == 0 or in unit tests)
// ============================================================================
struct SimHeaterState {
  HeaterMode mode = HeaterMode::OFF;
  uint16_t setpoint = DEFAULT_SETPOINT_RAW;
  bool pendingHeatRestart = false;
  bool txPending = false;
  uint16_t pendingSetpoint = DEFAULT_SETPOINT_RAW;
  uint32_t lastOffConfirmedTxMs = 0;
  uint32_t heatStartCount = 0;
  uint32_t offCount = 0;
};

SimHeaterState g_simHeater;
bool g_forceDryRunSim = (ALLOW_LIVE_500K_TX == 0);

// ============================================================================
// Bridge State
// ============================================================================
bool g_fireflyRoomValid = false;
uint16_t g_fireflyRoomRaw = 0;
uint32_t g_fireflyRoomRxMs = 0;

bool g_thermostatValid = false;
uint32_t g_lastThermostatRxMs = 0;
uint32_t g_lastCommand1RxMs = 0;
HeaterMode g_fireflyDesiredMode = HeaterMode::OFF;

int g_fireflySetpointF = DEFAULT_SETPOINT_F;
bool g_hasFireflySetpoint = false;
uint32_t g_setpointLastChangedMs = 0;

bool g_zoneCoolingActive[FIREFLY_COOLING_INSTANCES] = {false, false, false};
bool g_externalCoolingActive = false;
uint32_t g_externalCoolingRxMs = 0;

bool g_pendingSetpointRestart = false;
int g_pendingResetTargetF = DEFAULT_SETPOINT_F;

uint32_t g_lastOffIssuedMs = 0;
uint32_t g_lastControlActionMs = 0;
uint32_t g_controlHistoryMs[MAX_CONTROL_CHANGES_PER_MIN] = {0};
uint8_t g_controlHistoryCount = 0;
uint8_t g_controlHistoryHead = 0;

uint32_t g_lastStatusLogMs = 0;
char g_serialBuf[128];
uint8_t g_serialLen = 0;

// ============================================================================
// Heater Abstraction (Live heater_control_core vs Safe Dry-Run Sim)
// ============================================================================
HeaterMode activeHeaterMode() {
  return g_forceDryRunSim ? g_simHeater.mode : g_heaterState.mode;
}

uint16_t activeHeaterSetpoint() {
  return g_forceDryRunSim ? g_simHeater.setpoint : g_heaterState.setpoint;
}

bool activeHeaterBusy() {
  return g_forceDryRunSim ? (g_simHeater.txPending || g_simHeater.pendingHeatRestart)
                          : (g_heaterState.txPending || g_heaterState.pendingHeatRestart);
}

bool bridgeRequestHeaterOff(const char* reason, uint32_t now) {
  if (!g_forceDryRunSim) {
    requestHeaterOff(reason);
    return true;
  }
  g_simHeater.pendingHeatRestart = false;
  g_simHeater.mode = HeaterMode::OFF;
  g_simHeater.lastOffConfirmedTxMs = now;
  g_simHeater.offCount++;
  Serial.printf("[SIM_500K t=%lu] TX OFF (%s)\n", static_cast<unsigned long>(now), reason);
  return true;
}

bool bridgeRequestHeaterMode(HeaterMode desired, int tempF, int minutes, uint32_t now) {
  if (!g_forceDryRunSim) {
    return requestHeaterMode(desired, tempF, minutes);
  }
  (void)minutes;
  if (desired == HeaterMode::HEAT) {
    if (!(g_fireflyRoomValid && (now - g_fireflyRoomRxMs) <= ROOM_STALE_MS)) {
      Serial.println("[SIM_500K] Refused HEAT: room temp unavailable");
      return false;
    }
    uint16_t newSp = tempToRaw(tempF);
    if (g_simHeater.mode == HeaterMode::HEAT && g_simHeater.setpoint == newSp) {
      return true;
    }
    // Mirror heater_control_core.h: OFF TX + SETPOINT_OFF_GAP_MS (7001 ms) before HEAT
    g_simHeater.mode = HeaterMode::OFF;
    g_simHeater.lastOffConfirmedTxMs = now;
    g_simHeater.offCount++;
    g_simHeater.pendingHeatRestart = true;
    g_simHeater.pendingSetpoint = newSp;
    Serial.printf("[SIM_500K t=%lu] TX OFF -> queued HEAT %d F (raw=%u) after 7001 ms\n",
                  static_cast<unsigned long>(now), tempF, newSp);
    return true;
  }
  if (desired == HeaterMode::FAN) {
    g_simHeater.pendingHeatRestart = false;
    g_simHeater.mode = HeaterMode::FAN;
    Serial.printf("[SIM_500K t=%lu] TX FAN\n", static_cast<unsigned long>(now));
    return true;
  }
  return bridgeRequestHeaterOff("Requested OFF", now);
}

void serviceSimHeater(uint32_t now) {
  if (!g_forceDryRunSim) {
    return;
  }
  if (g_simHeater.pendingHeatRestart &&
      (now - g_simHeater.lastOffConfirmedTxMs) >= SETPOINT_OFF_GAP_MS) {
    g_simHeater.pendingHeatRestart = false;
    g_simHeater.mode = HeaterMode::HEAT;
    g_simHeater.setpoint = g_simHeater.pendingSetpoint;
    g_simHeater.heatStartCount++;
    Serial.printf("[SIM_500K t=%lu] TX HEAT active (raw=%u)\n",
                  static_cast<unsigned long>(now), g_simHeater.setpoint);
  }
}

// ============================================================================
// RV-C Helpers & Bridge Logic
// ============================================================================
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

int celsiusToClampedFahrenheit(float tempC) {
  int f = static_cast<int>(lroundf((tempC * 9.0f / 5.0f) + 32.0f));
  if (f < MIN_SETPOINT_F) f = MIN_SETPOINT_F;
  if (f > MAX_SETPOINT_F) f = MAX_SETPOINT_F;
  return f;
}

uint16_t fahrenheitToRvcRaw(int tempF) {
  float tempC = (static_cast<float>(tempF) - 32.0f) * 5.0f / 9.0f;
  long raw = lroundf((tempC + 273.0f) / 0.03125f);
  return static_cast<uint16_t>(raw);
}

bool isCoolingActive(uint32_t now) {
  for (uint8_t i = 0; i < FIREFLY_COOLING_INSTANCES; ++i) {
    if (g_zoneCoolingActive[i]) return true;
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
  if (activeHeaterMode() != HeaterMode::OFF || activeHeaterBusy()) {
    bridgeRequestHeaterOff(reason, now);
    g_lastOffIssuedMs = now;
    recordControlChange(now);
  }
}

void decodeCoolingFrame(uint32_t dgn, uint8_t sa, const can_frame& frame, uint32_t now) {
  (void)sa;
  (void)frame;
  (void)now;
  if (dgn == DGN_AC_COMMAND || dgn == DGN_AC_STATUS) {
    // Hook for future AC cooling captures
  }
}

void updateFireflySetpoint(int newTempF, uint32_t now) {
  if (!g_hasFireflySetpoint || newTempF != g_fireflySetpointF) {
    g_fireflySetpointF = newTempF;
    g_hasFireflySetpoint = true;
    g_setpointLastChangedMs = now;
    Serial.printf("[FIREFLY t=%lu] Setpoint -> %d F (30s settle timer reset)\n",
                  static_cast<unsigned long>(now), g_fireflySetpointF);
  }
}

void processThermostatFrame(uint32_t dgn, const can_frame& frame, uint32_t now) {
  if (frame.can_dlc < 7) return;

  const uint8_t inst = frame.data[0];
  const uint8_t opMode = frame.data[1] & 0x0F;

  if (inst < FIREFLY_COOLING_INSTANCES) {
    const bool coolingNow = (opMode == RVC_MODE_COOL);
    if (coolingNow != g_zoneCoolingActive[inst]) {
      g_zoneCoolingActive[inst] = coolingNow;
      Serial.printf("[FIREFLY t=%lu] Zone %u cooling -> %s\n",
                    static_cast<unsigned long>(now), inst, coolingNow ? "ON" : "OFF");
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

  HeaterMode mappedMode = HeaterMode::OFF;
  if (opMode == RVC_MODE_HEAT) {
    mappedMode = HeaterMode::HEAT;
  } else if (opMode == RVC_MODE_FAN_ONLY && BRIDGE_FIREFLY_FAN_TO_HEATER_FAN) {
    mappedMode = HeaterMode::FAN;
  }

  if (mappedMode != g_fireflyDesiredMode || !g_thermostatValid) {
    g_fireflyDesiredMode = mappedMode;
    Serial.printf("[FIREFLY t=%lu] Inst %u opMode=%u -> Target=%s\n",
                  static_cast<unsigned long>(now), inst, opMode, modeName(g_fireflyDesiredMode));
  }

  const uint16_t heatRaw = static_cast<uint16_t>(frame.data[3]) |
                           (static_cast<uint16_t>(frame.data[4]) << 8);
  if (rvcTempValid(heatRaw)) {
    updateFireflySetpoint(celsiusToClampedFahrenheit(rvcRawToCelsius(heatRaw)), now);
  }

  g_thermostatValid = true;
  g_lastThermostatRxMs = now;
}

void processFireflyFrame(const can_frame& frame, uint32_t now) {
  if ((frame.can_id & CAN_EFF_FLAG) == 0) return;

  const uint32_t canId = frame.can_id & CAN_EFF_MASK;
  const uint32_t dgn = (canId >> 8) & 0x3FFFFUL;
  const uint8_t sa = static_cast<uint8_t>(canId & 0xFFU);

  if (dgn == DGN_THERMOSTAT_AMBIENT_STATUS) {
    if (frame.can_dlc >= 3 && frame.data[0] == FIREFLY_HEATER_INSTANCE) {
      const uint16_t raw = static_cast<uint16_t>(frame.data[1]) |
                           (static_cast<uint16_t>(frame.data[2]) << 8);
      if (rvcTempValid(raw)) {
        g_fireflyRoomRaw = celsiusToHeaterRaw(rvcRawToCelsius(raw));
        g_fireflyRoomRxMs = now;
        g_fireflyRoomValid = true;
      }
    }
    return;
  }

  if (dgn == DGN_THERMOSTAT_COMMAND_1 || dgn == DGN_THERMOSTAT_STATUS_1) {
    processThermostatFrame(dgn, frame, now);
    return;
  }

  decodeCoolingFrame(dgn, sa, frame, now);
}

void serviceFireflyBridge(uint32_t now) {
  if (isCoolingActive(now)) {
    issueSafeHeaterOff("AC cooling active", now);
    return;
  }

  if (!g_thermostatValid || (now - g_lastThermostatRxMs) > THERMOSTAT_STALE_MS) {
    issueSafeHeaterOff("Firefly thermostat signal unavailable", now);
    return;
  }

  if (g_fireflyDesiredMode == HeaterMode::OFF) {
    issueSafeHeaterOff("Firefly OFF", now);
    return;
  }

  if (activeHeaterBusy()) {
    return;
  }

  if (g_fireflyDesiredMode == HeaterMode::FAN) {
    if (activeHeaterMode() != HeaterMode::FAN) {
      if ((now - g_lastOffIssuedMs) >= MIN_OFF_DWELL_MS && canMakeControlChange(now)) {
        if (bridgeRequestHeaterMode(HeaterMode::FAN, g_fireflySetpointF, 0, now)) {
          recordControlChange(now);
        }
      }
    }
    return;
  }

  if (!controlRoomFresh(now) || !g_hasFireflySetpoint) {
    return;
  }

  if (g_pendingSetpointRestart) {
    if ((now - g_lastOffIssuedMs) < MIN_OFF_DWELL_MS) return;
    if ((now - g_setpointLastChangedMs) < SETPOINT_SETTLE_MS) return;

    g_pendingResetTargetF = g_fireflySetpointF;
    if (bridgeRequestHeaterMode(HeaterMode::HEAT, g_pendingResetTargetF, 0, now)) {
      g_pendingSetpointRestart = false;
    }
    return;
  }

  if (activeHeaterMode() != HeaterMode::HEAT) {
    if ((now - g_lastOffIssuedMs) < MIN_OFF_DWELL_MS) return;
    if (!canMakeControlChange(now)) return;

    if (bridgeRequestHeaterMode(HeaterMode::HEAT, g_fireflySetpointF, 0, now)) {
      recordControlChange(now);
    }
    return;
  }

  const uint16_t targetRaw = tempToRaw(g_fireflySetpointF);
  if (targetRaw != activeHeaterSetpoint()) {
    if ((now - g_setpointLastChangedMs) < SETPOINT_SETTLE_MS) return;
    if (!canMakeControlChange(now)) return;

    g_pendingSetpointRestart = true;
    g_pendingResetTargetF = g_fireflySetpointF;
    bridgeRequestHeaterOff("Setpoint reset (OFF before reset)", now);
    g_lastOffIssuedMs = now;
    recordControlChange(now);
  }
}

// ============================================================================
// Self-Test Harness (Replays Captured Firefly Frames)
// ============================================================================
void resetBridgeTestState() {
  g_simHeater = SimHeaterState{};
  g_fireflyRoomValid = false;
  g_fireflyRoomRaw = 0;
  g_fireflyRoomRxMs = 0;
  g_thermostatValid = false;
  g_lastThermostatRxMs = 0;
  g_lastCommand1RxMs = 0;
  g_fireflyDesiredMode = HeaterMode::OFF;
  g_fireflySetpointF = DEFAULT_SETPOINT_F;
  g_hasFireflySetpoint = false;
  g_setpointLastChangedMs = 0;
  for (uint8_t i = 0; i < FIREFLY_COOLING_INSTANCES; ++i) g_zoneCoolingActive[i] = false;
  g_externalCoolingActive = false;
  g_externalCoolingRxMs = 0;
  g_pendingSetpointRestart = false;
  g_pendingResetTargetF = DEFAULT_SETPOINT_F;
  g_lastOffIssuedMs = 0;
  g_lastControlActionMs = 0;
  memset(g_controlHistoryMs, 0, sizeof(g_controlHistoryMs));
  g_controlHistoryCount = 0;
  g_controlHistoryHead = 0;
}

can_frame makeExtFrame(uint32_t id, uint8_t b0, uint8_t b1, uint8_t b2, uint8_t b3,
                       uint8_t b4, uint8_t b5, uint8_t b6, uint8_t b7) {
  can_frame f{};
  f.can_id = id | CAN_EFF_FLAG;
  f.can_dlc = 8;
  f.data[0] = b0; f.data[1] = b1; f.data[2] = b2; f.data[3] = b3;
  f.data[4] = b4; f.data[5] = b5; f.data[6] = b6; f.data[7] = b7;
  return f;
}

void simTick(uint32_t& simNow, uint32_t advanceMs, uint32_t stepMs = 1000UL) {
  uint32_t end = simNow + advanceMs;
  while (simNow < end) {
    uint32_t dt = (end - simNow < stepMs) ? (end - simNow) : stepMs;
    simNow += dt;
    if ((simNow - g_fireflyRoomRxMs) >= 5000UL && g_fireflyRoomValid) {
      g_fireflyRoomRxMs = simNow;
    }
    if ((simNow - g_lastThermostatRxMs) >= 5000UL && g_thermostatValid) {
      g_lastThermostatRxMs = simNow;
    }
    serviceSimHeater(simNow);
    serviceFireflyBridge(simNow);
  }
}

bool expect(bool cond, const char* label, int& passCount, int& failCount) {
  if (cond) {
    passCount++;
    Serial.printf("  [PASS] %s\n", label);
  } else {
    failCount++;
    Serial.printf("  [FAIL] %s\n", label);
  }
  return cond;
}

void runSelfTests() {
  Serial.println("\n================ RUNNING SELF-TESTS ================");
  const bool prevDryRun = g_forceDryRunSim;
  g_forceDryRunSim = true;
  resetBridgeTestState();

  int pass = 0;
  int fail = 0;
  uint32_t simNow = 100000UL;

  // 1. Captured Ambient Frame: 19FFE098 -> 00 DE 24 FF FF FF FF FF (21.9 C / 71.5 F)
  processFireflyFrame(makeExtFrame(0x19FFE098, 0x00, 0xDE, 0x24, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF), simNow);
  expect(g_fireflyRoomValid && g_fireflyRoomRaw == 719, "Ambient 19FFE098 0x24DE decodes to 719 (21.9 C)", pass, fail);

  // 2. Captured Furnace ON @ 72F: 19FFE29E -> 00 C2 FF E7 24 FF FF FF
  processFireflyFrame(makeExtFrame(0x19FFE29E, 0x00, 0xC2, 0xFF, 0xE7, 0x24, 0xFF, 0xFF, 0xFF), simNow);
  serviceFireflyBridge(simNow);
  simTick(simNow, 8000UL);
  expect(g_simHeater.mode == HeaterMode::HEAT && g_simHeater.setpoint == tempToRaw(72),
         "Initial HEAT starts at 72 F after 7s core gap", pass, fail);

  // 3. Rule 1: Captured setpoint ramp 72 -> 76 -> 79 -> 81 F (every 10 s)
  simTick(simNow, 5000UL);
  processFireflyFrame(makeExtFrame(0x19FFE29E, 0x00, 0xC2, 0xFF, 0x27, 0x25, 0xFF, 0xFF, 0xFF), simNow);
  simTick(simNow, 10000UL);
  processFireflyFrame(makeExtFrame(0x19FFE29E, 0x00, 0xC2, 0xFF, 0x67, 0x25, 0xFF, 0xFF, 0xFF), simNow);
  simTick(simNow, 10000UL);
  processFireflyFrame(makeExtFrame(0x19FFE29E, 0x00, 0xC2, 0xFF, 0x87, 0x25, 0xFF, 0xFF, 0xFF), simNow);
  simTick(simNow, 25000UL);
  expect(g_simHeater.mode == HeaterMode::HEAT && g_simHeater.setpoint == tempToRaw(72) && !g_pendingSetpointRestart,
         "Rule 1: No setpoint reset before 30s settle (still running at 72 F at +25s)", pass, fail);

  // 4. Rule 1 + Rule 2 + Rule 5: Cross 30s settle -> must issue OFF first, dwell, then restart at 81F
  simTick(simNow, 6000UL);
  expect(g_pendingSetpointRestart && g_simHeater.mode == HeaterMode::OFF,
         "Rule 2: Issued OFF prior to setpoint reset once 30s settled", pass, fail);

  simTick(simNow, 22000UL);
  expect(g_simHeater.mode == HeaterMode::HEAT && g_simHeater.setpoint == tempToRaw(81),
         "Rule 5: Completed OFF dwell and restarted HEAT at 81 F", pass, fail);

  // 5. Rule 4: Captured AC Cooling ON (19FFE29E -> 00 C1 FF FF FF E7 24 FF) forces OFF immediately
  processFireflyFrame(makeExtFrame(0x19FFE29E, 0x00, 0xC1, 0xFF, 0xFF, 0xFF, 0xE7, 0x24, 0xFF), simNow);
  serviceFireflyBridge(simNow);
  expect(g_simHeater.mode == HeaterMode::OFF && isCoolingActive(simNow),
         "Rule 4: AC Cooling (mode=1) immediately forces heater OFF", pass, fail);

  // 6. Heat Pump ON (19FFE29E -> 00 C5 FF E7 24 FF FF FF) clears Cool but keeps Espar OFF
  simTick(simNow, 20000UL);
  processFireflyFrame(makeExtFrame(0x19FFE29E, 0x00, 0xC5, 0xFF, 0xE7, 0x24, 0xFF, 0xFF, 0xFF), simNow);
  serviceFireflyBridge(simNow);
  expect(g_simHeater.mode == HeaterMode::OFF && !isCoolingActive(simNow),
         "Heat Pump (mode=5 AUX_HEAT) keeps Espar OFF", pass, fail);

  // 7. Rule 5: Rate limiting blocks >2 control changes within 60s
  simTick(simNow, 65000UL);
  uint32_t startsBefore = g_simHeater.heatStartCount;
  processFireflyFrame(makeExtFrame(0x19FFE29E, 0x00, 0xC2, 0xFF, 0xE7, 0x24, 0xFF, 0xFF, 0xFF), simNow);
  simTick(simNow, 8000UL);
  processFireflyFrame(makeExtFrame(0x19FFE29E, 0x00, 0xC0, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF), simNow);
  serviceFireflyBridge(simNow);
  simTick(simNow, 16000UL);
  processFireflyFrame(makeExtFrame(0x19FFE29E, 0x00, 0xC2, 0xFF, 0xE7, 0x24, 0xFF, 0xFF, 0xFF), simNow);
  simTick(simNow, 10000UL);
  expect(g_simHeater.mode == HeaterMode::OFF && g_simHeater.heatStartCount == startsBefore + 1,
         "Rule 5: Rate limiter blocks 3rd control change inside 60s window", pass, fail);

  simTick(simNow, 45000UL);
  expect(g_simHeater.mode == HeaterMode::HEAT,
         "Rule 5: HEAT starts once 60s rate window clears", pass, fail);

  Serial.printf("================ SELF-TEST DONE: %d PASS, %d FAIL ================\n\n",
                pass, fail);

  resetBridgeTestState();
  g_forceDryRunSim = prevDryRun;
}

// ============================================================================
// Serial Command Console for Bench Testing
// ============================================================================
void printHelp() {
  Serial.println("Commands:");
  Serial.println("  help                - show this help");
  Serial.println("  test                - run automated capture-replay self-tests");
  Serial.println("  status              - print current bridge & heater state");
  Serial.println("  ambient <F>         - inject Firefly ambient temp (e.g. ambient 70)");
  Serial.println("  heat <F>            - inject Firefly Furnace HEAT cmd (e.g. heat 75)");
  Serial.println("  cool                - inject Firefly AC COOL cmd");
  Serial.println("  aux                 - inject Firefly Heat Pump (AUX_HEAT) cmd");
  Serial.println("  off                 - inject Firefly OFF cmd");
  Serial.println("  rx <id> <16hex>     - inject raw 29-bit frame, e.g. rx 19FFE29E 00C2FFE724FFFFFF");
}

void printStatus(uint32_t now) {
  float roomC = g_fireflyRoomValid ? (static_cast<float>(g_fireflyRoomRaw) / 10.0f - 50.0f) : 0.0f;
  Serial.printf("[STATUS %s] Heater=%s (spRaw=%u) Pending=%d | Firefly=%s SP=%dF | Room=%s(%.1fC) | Cool=%d\n",
                g_forceDryRunSim ? "DRY_RUN" : "LIVE_500K",
                modeName(activeHeaterMode()),
                activeHeaterSetpoint(),
                (activeHeaterBusy() || g_pendingSetpointRestart) ? 1 : 0,
                modeName(g_fireflyDesiredMode),
                g_fireflySetpointF,
                controlRoomFresh(now) ? "FRESH" : "STALE",
                roomC,
                isCoolingActive(now) ? 1 : 0);
}

void handleSerialCommand(char* line, uint32_t now) {
  while (*line == ' ' || *line == '\t') line++;
  if (*line == '\0') return;

  if (strcmp(line, "help") == 0) {
    printHelp();
  } else if (strcmp(line, "test") == 0) {
    runSelfTests();
  } else if (strcmp(line, "status") == 0) {
    printStatus(now);
  } else if (strncmp(line, "ambient ", 8) == 0) {
    int f = atoi(line + 8);
    uint16_t rvc = fahrenheitToRvcRaw(f);
    processFireflyFrame(makeExtFrame(0x19FFE098, 0x00, rvc & 0xFF, (rvc >> 8) & 0xFF,
                                     0xFF, 0xFF, 0xFF, 0xFF, 0xFF), now);
    Serial.printf("[INJECT] Ambient=%d F (raw=0x%04X)\n", f, rvc);
  } else if (strncmp(line, "heat ", 5) == 0) {
    int f = atoi(line + 5);
    uint16_t rvc = fahrenheitToRvcRaw(f);
    processFireflyFrame(makeExtFrame(0x19FFE29E, 0x00, 0xC2, 0xFF, rvc & 0xFF, (rvc >> 8) & 0xFF,
                                     0xFF, 0xFF, 0xFF), now);
  } else if (strcmp(line, "cool") == 0) {
    processFireflyFrame(makeExtFrame(0x19FFE29E, 0x00, 0xC1, 0xFF, 0xFF, 0xFF, 0xE7, 0x24, 0xFF), now);
  } else if (strcmp(line, "aux") == 0) {
    processFireflyFrame(makeExtFrame(0x19FFE29E, 0x00, 0xC5, 0xFF, 0xE7, 0x24, 0xFF, 0xFF, 0xFF), now);
  } else if (strcmp(line, "off") == 0) {
    processFireflyFrame(makeExtFrame(0x19FFE29E, 0x00, 0xC0, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF), now);
  } else if (strncmp(line, "rx ", 3) == 0) {
    char* p = line + 3;
    uint32_t id = strtoul(p, &p, 16);
    while (*p == ' ') p++;
    if (strlen(p) >= 16) {
      can_frame f{};
      f.can_id = id | CAN_EFF_FLAG;
      f.can_dlc = 8;
      for (int i = 0; i < 8; ++i) {
        char byteHex[3] = {p[i * 2], p[i * 2 + 1], '\0'};
        f.data[i] = static_cast<uint8_t>(strtoul(byteHex, nullptr, 16));
      }
      processFireflyFrame(f, now);
    } else {
      Serial.println("Usage: rx <8-hex-id> <16-hex-data>");
    }
  } else {
    Serial.printf("Unknown command: '%s' (type 'help')\n", line);
  }
}

void pollSerial(uint32_t now) {
  while (Serial.available() > 0) {
    char c = static_cast<char>(Serial.read());
    if (c == '\r' || c == '\n') {
      if (g_serialLen > 0) {
        g_serialBuf[g_serialLen] = '\0';
        handleSerialCommand(g_serialBuf, now);
        g_serialLen = 0;
      }
    } else if (g_serialLen < sizeof(g_serialBuf) - 1) {
      g_serialBuf[g_serialLen++] = c;
    }
  }
}

void pollFireflyCan(uint32_t now) {
  can_frame rx{};
  uint8_t count = 0;
  while (count < MAX_RX_PER_LOOP && g_fireflyCan.readMessage(&rx) == MCP2515::ERROR_OK) {
    processFireflyFrame(rx, now);
    count++;
  }
}

}  // namespace

// ============================================================================
// Hooks Required by heater_control_core.h
// ============================================================================
MCP2515& heaterCan() { return g_heaterCan; }
bool controlRoomFresh(uint32_t now) { return g_fireflyRoomValid && (now - g_fireflyRoomRxMs) <= ROOM_STALE_MS; }
uint16_t controlRoomRaw() { return g_fireflyRoomRaw; }
bool useIntakeDiagnostic() { return false; }
bool persistHeaterSetpoint(uint16_t temperature) { (void)temperature; return true; }
void addError(const char* message) {
  Serial.printf("[HEATER_ERR %lu] %s\n", static_cast<unsigned long>(millis()), message);
}
void rememberFrame(const can_frame& frame, bool tx) { (void)frame; (void)tx; }

// ============================================================================
// Setup & Loop
// ============================================================================
void setup() {
  Serial.begin(115200);
  delay(400);

  pinMode(HEATER_CAN_CS_PIN, OUTPUT);
  digitalWrite(HEATER_CAN_CS_PIN, HIGH);
  pinMode(FIREFLY_CAN_CS_PIN, OUTPUT);
  digitalWrite(FIREFLY_CAN_CS_PIN, HIGH);

  pinMode(HEATER_CAN_INT_PIN, INPUT_PULLUP);
  pinMode(FIREFLY_CAN_INT_PIN, INPUT_PULLUP);

  SPI.begin(CAN_SCK_PIN, CAN_MISO_PIN, CAN_MOSI_PIN);
  initControllerState();

  g_heaterCanReady =
      (g_heaterCan.reset() == MCP2515::ERROR_OK &&
       g_heaterCan.setBitrate(CAN_500KBPS, HEATER_CAN_CRYSTAL) == MCP2515::ERROR_OK &&
       g_heaterCan.setNormalMode() == MCP2515::ERROR_OK);
  Serial.println(g_heaterCanReady ? "[HW] Heater 500k MCP2515 OK"
                                  : "[HW] Heater 500k MCP2515 not detected (dry-run still works)");

  g_fireflyCanReady =
      (g_fireflyCan.reset() == MCP2515::ERROR_OK &&
       g_fireflyCan.setBitrate(CAN_250KBPS, FIREFLY_CAN_CRYSTAL) == MCP2515::ERROR_OK &&
       g_fireflyCan.setListenOnlyMode() == MCP2515::ERROR_OK);
  Serial.println(g_fireflyCanReady ? "[HW] Firefly 250k MCP2515 OK (Listen-Only)"
                                   : "[HW] Firefly 250k MCP2515 not detected (Serial injection still works)");

  runSelfTests();
  printHelp();
}

void loop() {
  const uint32_t now = millis();

  pollSerial(now);
  if (g_fireflyCanReady) {
    pollFireflyCan(now);
  }

  if (!g_forceDryRunSim && g_heaterCanReady) {
    receiveFrames();
    serviceFireflyBridge(now);
    serviceControl(now);
    serviceTransmit(now);
  } else {
    serviceSimHeater(now);
    serviceFireflyBridge(now);
  }

  if ((now - g_lastStatusLogMs) >= 10000UL) {
    g_lastStatusLogMs = now;
    printStatus(now);
  }
}