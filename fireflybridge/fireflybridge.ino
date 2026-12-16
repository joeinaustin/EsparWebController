#include <Arduino.h>
#include <SPI.h>
#include <mcp2515.h>

namespace {

constexpr int SPI_SCK_PIN = 4;
constexpr int SPI_MISO_PIN = 5;
constexpr int SPI_MOSI_PIN = 6;
constexpr int HEATER_CS_PIN = 10;
constexpr int CAN_CS_PIN = HEATER_CS_PIN;

// Set these only after the second interface and level shifter are wired.
constexpr int FIREFLY_CS_PIN = -1;
constexpr int LEVEL_SHIFTER_OE_PIN = -1;
constexpr int FIREFLY_CRYSTAL_MHZ = 0;  // 8 or 16
constexpr bool ENABLE_HEATER_CONTROL = false;
constexpr bool FIREFLY_MAPPING_VERIFIED = false;

constexpr CAN_CLOCK HEATER_CRYSTAL = MCP_8MHZ;
constexpr uint32_t SPI_HZ = 1000000;
constexpr uint32_t ERROR_POLL_MS = 100;
constexpr uint32_t REPORT_MS = 5000;
constexpr unsigned READ_BATCH = 8;

struct Bus {
  const char* name;
  MCP2515* controller;
  uint32_t received;
  uint32_t overflow_events;
  uint8_t last_error_flags;
  bool read_failed;
};

Bus heater = {"Heater 500k", nullptr, 0, 0, 0, false};
Bus firefly = {"Firefly 250k", nullptr, 0, 0, 0, false};
bool ready = false;
uint32_t last_bus_error_poll = 0;
uint32_t last_report = 0;
bool room_valid = false;
uint16_t room_raw = 0;
uint32_t room_updated_at = 0;

uint8_t readRegister(uint8_t address);
void modifyRegister(uint8_t address, uint8_t mask, uint8_t value);
MCP2515& heaterCan() { return *heater.controller; }
void addError(const char* message) { Serial.printf("ERROR: %s\n", message); }
void rememberFrame(const can_frame&, bool tx) { if (!tx) ++heater.received; }
bool controlRoomFresh(uint32_t now);
uint16_t controlRoomRaw();
bool useIntakeDiagnostic();
bool persistHeaterSetpoint(uint16_t temperature);

#include "../heater_control_core.h"

bool controlRoomFresh(uint32_t now) {
  return room_valid && fresh(now, room_updated_at, TEMP_STALE_MS);
}
uint16_t controlRoomRaw() { return room_raw; }
bool useIntakeDiagnostic() { return false; }
bool persistHeaterSetpoint(uint16_t) { return true; }

void invalidateFireflyRoomTemperature() {
  room_valid = false;
  if (can_ready && ((phase == Phase::Running && requested == Mode::Heat) ||
      (phase == Phase::Waking && pending == Mode::Heat) || restart_heat)) {
    failAndStop("Firefly room temperature invalid; attempting OFF");
  } else {
    addError("Firefly room temperature invalid or unavailable");
  }
}

bool updateFireflyRoomTemperature(int16_t celsius_tenths) {
  if (celsius_tenths < -200 || celsius_tenths > 600) {
    invalidateFireflyRoomTemperature();
    return false;
  }
  room_raw = static_cast<uint16_t>(celsius_tenths + 500);
  room_updated_at = millis();
  room_valid = true;
  return true;
}

RequestResult requestFireflyHeat(uint16_t setpoint_fahrenheit, uint16_t limit_minutes) {
  if (!controlRoomFresh(millis()))
    return {RequestCode::Unavailable, "A fresh Firefly room temperature is required."};
  return requestHeaterMode(Mode::Heat, setpoint_fahrenheit, limit_minutes);
}

RequestResult requestFireflyFan(uint16_t setpoint_fahrenheit, uint16_t limit_minutes) {
  return requestHeaterMode(Mode::Fan, setpoint_fahrenheit, limit_minutes);
}

RequestResult requestFireflyOff() {
  return requestHeaterOff("Firefly OFF request");
}

RequestResult fireflyInputLost() {
  room_valid = false;
  addError("Firefly control input lost; attempting OFF");
  return requestHeaterOff("Firefly control input lost");
}

bool validPins() {
  if (FIREFLY_CS_PIN < 0 || LEVEL_SHIFTER_OE_PIN < 0 ||
      FIREFLY_CS_PIN > 21 || LEVEL_SHIFTER_OE_PIN > 21) return false;
  const int pins[] = {SPI_SCK_PIN, SPI_MISO_PIN, SPI_MOSI_PIN, HEATER_CS_PIN,
                      FIREFLY_CS_PIN, LEVEL_SHIFTER_OE_PIN};
  for (size_t i = 0; i < sizeof(pins) / sizeof(pins[0]); ++i)
    for (size_t j = i + 1; j < sizeof(pins) / sizeof(pins[0]); ++j)
      if (pins[i] == pins[j]) return false;
  return true;
}

bool initializeBus(Bus& bus, CAN_SPEED speed, CAN_CLOCK crystal, bool control_heater) {
  MCP2515::ERROR result = bus.controller->reset();
  if (result == MCP2515::ERROR_OK) result = bus.controller->setBitrate(speed, crystal);
  if (result == MCP2515::ERROR_OK && control_heater) {
    bus.controller->setNormalOneShotMode();
    if ((readRegister(0x0F) & 0xE8) != 0x08 || (readRegister(0x0E) & 0xE0) != 0)
      result = MCP2515::ERROR_FAIL;
  } else if (result == MCP2515::ERROR_OK) {
    result = bus.controller->setListenOnlyMode();
  }
  if (result == MCP2515::ERROR_OK) return true;
  Serial.printf("ERROR: %s initialization or CAN mode failed (%u).\n",
                bus.name, static_cast<unsigned>(result));
  return false;
}

void receiveBatch(Bus& bus) {
  if (bus.read_failed) return;
  for (unsigned i = 0; i < READ_BATCH; ++i) {
    can_frame frame = {};
    const MCP2515::ERROR result = bus.controller->readMessage(&frame);
    if (result == MCP2515::ERROR_NOMSG) return;
    if (result != MCP2515::ERROR_OK) {
      bus.read_failed = true;
      Serial.printf("ERROR: %s CAN read failed (%u); reset after checking wiring.\n",
                    bus.name, static_cast<unsigned>(result));
      if (can_ready && phase != Phase::Idle)
        failAndStop("Firefly CAN read failed; attempting OFF");
      return;
    }
    ++bus.received;
  }
}

void checkErrors(Bus& bus) {
  const uint8_t flags = bus.controller->getErrorFlags();
  if (flags != 0 && flags != bus.last_error_flags)
    Serial.printf("ERROR: %s MCP2515 flags 0x%02X.\n", bus.name, flags);
  bus.last_error_flags = flags;
  if (flags & (MCP2515::EFLG_RX0OVR | MCP2515::EFLG_RX1OVR)) {
    ++bus.overflow_events;
    bus.controller->clearRXnOVRFlags();
    if (&bus == &firefly && can_ready && phase != Phase::Idle)
      failAndStop("Firefly CAN overflow; attempting OFF");
  }
  if (&bus == &heater && (flags & MCP2515::EFLG_TXBO)) {
    if (phase == Phase::Stopping && restart_heat) {
      restart_heat = false;
      pending = Mode::Off;
      addError("CAN bus-off; setpoint restart cancelled");
    } else if (can_ready && phase != Phase::Idle && phase != Phase::Stopping) {
      failAndStop("CAN bus-off; OFF delivery cannot be confirmed");
    }
  }
}

void report(const Bus& bus) {
  Serial.printf("%s: received=%lu, overflow_events=%lu, read_failed=%u\n",
                bus.name, static_cast<unsigned long>(bus.received),
                static_cast<unsigned long>(bus.overflow_events), bus.read_failed ? 1 : 0);
}

}  // namespace

void setup() {
  Serial.begin(115200);
  if (ENABLE_HEATER_CONTROL && !FIREFLY_MAPPING_VERIFIED) {
    Serial.println("ERROR: heater control is disabled until Firefly mapping is verified.");
    return;
  }
  if (!validPins() || (FIREFLY_CRYSTAL_MHZ != 8 && FIREFLY_CRYSTAL_MHZ != 16)) {
    Serial.println("ERROR: configure unique Firefly CS, level-shifter OE, and Firefly crystal first.");
    Serial.println("No CAN interface has been initialized; no bridge or control is active.");
    return;
  }

  pinMode(LEVEL_SHIFTER_OE_PIN, OUTPUT);
  digitalWrite(LEVEL_SHIFTER_OE_PIN, LOW);
  pinMode(HEATER_CS_PIN, OUTPUT);
  digitalWrite(HEATER_CS_PIN, HIGH);
  pinMode(FIREFLY_CS_PIN, OUTPUT);
  digitalWrite(FIREFLY_CS_PIN, HIGH);
  SPI.begin(SPI_SCK_PIN, SPI_MISO_PIN, SPI_MOSI_PIN, HEATER_CS_PIN);

  static MCP2515 heater_can(HEATER_CS_PIN, SPI_HZ, &SPI);
  static MCP2515 firefly_can(FIREFLY_CS_PIN, SPI_HZ, &SPI);
  heater.controller = &heater_can;
  firefly.controller = &firefly_can;
  digitalWrite(LEVEL_SHIFTER_OE_PIN, HIGH);

  const CAN_CLOCK firefly_crystal = FIREFLY_CRYSTAL_MHZ == 8 ? MCP_8MHZ : MCP_16MHZ;
  if (!initializeBus(firefly, CAN_250KBPS, firefly_crystal, false)) {
    digitalWrite(LEVEL_SHIFTER_OE_PIN, LOW);
    return;
  }
  if (!initializeBus(heater, CAN_500KBPS, HEATER_CRYSTAL, ENABLE_HEATER_CONTROL)) {
    digitalWrite(LEVEL_SHIFTER_OE_PIN, LOW);
    return;
  }
  can_ready = ENABLE_HEATER_CONTROL;
  ready = true;
  last_bus_error_poll = last_report = millis();
  Serial.println(ENABLE_HEATER_CONTROL
      ? "Heater control enabled; Firefly is listen-only. No Firefly mapping is implemented."
      : "Both controllers in listen-only mode. Heater control and Firefly mapping are disabled.");
}

void loop() {
  if (!ready) {
    delay(100);
    return;
  }
  receiveFrames();
  receiveBatch(firefly);
  const uint32_t now = millis();
  if (now - last_bus_error_poll >= ERROR_POLL_MS) {
    last_bus_error_poll = now;
    checkErrors(heater);
    checkErrors(firefly);
  }
  if (can_ready) {
    serviceControl(now);
    serviceTransmit(millis());
  }
  if (now - last_report >= REPORT_MS) {
    last_report = now;
    report(heater);
    report(firefly);
  }
}
