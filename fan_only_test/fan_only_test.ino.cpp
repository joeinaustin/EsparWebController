# 1 "C:\\Users\\temp.11E\\AppData\\Local\\Temp\\tmp9z57yqon"
#include <Arduino.h>
# 1 "C:/Users/temp.11E/Documents/Arduino/EsparWebController/fan_only_test/fan_only_test.ino"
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

constexpr uint8_t HEATER_STATE_STARTUP = 0x02;
constexpr uint8_t HEATER_STATE_IDLE = 0x03;
constexpr uint8_t HEATER_STATE_HEATING = 0x09;
constexpr uint8_t HEATER_STATE_FAULT = 0x0B;
constexpr uint8_t HEATER_STATE_FAN = 0x21;
constexpr uint8_t HEATER_STATE_STOPPING = 0x01;
constexpr uint8_t REQUIRED_IDLE_FRAMES = 3;
constexpr uint32_t IDLE_WAIT_TIMEOUT_MS = 30000;
constexpr uint32_t HEATER_TIMEOUT_MS = 5000;
constexpr uint32_t FAN_TEST_DURATION_MS = 60000;
constexpr uint32_t FAN_STOP_DURATION_MS = 2000;
constexpr uint32_t HEARTBEAT_INTERVAL_MS = 100;
constexpr uint32_t COMMAND_INTERVAL_MS = 200;
constexpr uint32_t STATUS_BURST_INTERVAL_MS = 10000;
constexpr uint32_t STATUS_FRAME_INTERVAL_MS = 150;
constexpr uint8_t MCP2515_SPI_READ = 0x03;
constexpr uint8_t MCP2515_REG_CANSTAT = 0x0E;
constexpr uint8_t MCP2515_REG_CANCTRL = 0x0F;

enum class TestPhase : uint8_t {
  WaitingForIdle,
  Running,
  Stopping,
  Done
};

MCP2515 canController(CAN_CS_PIN, 10000000, &SPI);
TestPhase phase = TestPhase::WaitingForIdle;
uint32_t boot_ms = 0;
uint32_t last_status_seen_ms = 0;
uint32_t fan_started_ms = 0;
uint32_t stop_started_ms = 0;
uint32_t last_heartbeat_ms = 0;
uint32_t last_command_ms = 0;
uint32_t last_status_burst_ms = 0;
uint32_t last_status_frame_ms = 0;
uint32_t rx_frame_count = 0;
uint16_t room_word = 0xFFFE;
uint8_t heater_state = 0;
uint8_t heater_substate = 0;
uint8_t heater_fault = 0;
uint8_t consecutive_idle_frames = 0;
uint8_t status_burst_index = 0;
uint8_t status_sequence = 0;
bool have_heater_status = false;

const char* errorName(MCP2515::ERROR error) {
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
uint8_t readMcp2515Register(uint8_t address);
bool enterVerifiedOneShotMode();
bool sendFrame(uint16_t id, const uint8_t* data, const char* label);
bool sendHeartbeat();
bool sendCommandGroup(bool fan_mode);
bool sendStatusFrame();
void returnToListenOnly();
void stopAfterTxFailure();
void beginStopping(const char* reason);
void startFanTest();
void updateStatus(const can_frame& frame);
void receiveFrames();
void serviceFanTest(uint32_t now);
void setup();
void loop();
#line 72 "C:/Users/temp.11E/Documents/Arduino/EsparWebController/fan_only_test/fan_only_test.ino"
uint8_t readMcp2515Register(uint8_t address) {
  SPI.beginTransaction(SPISettings(10000000, MSBFIRST, SPI_MODE0));
  digitalWrite(CAN_CS_PIN, LOW);
  SPI.transfer(MCP2515_SPI_READ);
  SPI.transfer(address);
  uint8_t value = SPI.transfer(0x00);
  digitalWrite(CAN_CS_PIN, HIGH);
  SPI.endTransaction();
  return value;
}

bool enterVerifiedOneShotMode() {
  MCP2515::ERROR result = canController.setNormalOneShotMode();
  uint8_t canctrl = readMcp2515Register(MCP2515_REG_CANCTRL);
  uint8_t canstat = readMcp2515Register(MCP2515_REG_CANSTAT);
  bool verified = (canctrl & 0xE8) == 0x08 && (canstat & 0xE0) == 0;
  Serial.printf("MCP2515 mode registers CANCTRL=0x%02X CANSTAT=0x%02X\n",
                canctrl, canstat);
  if (!verified) {
    Serial.printf("One-shot mode verification failed: %s\n", errorName(result));
  }
  return verified;
}

bool sendFrame(uint16_t id, const uint8_t* data, const char* label) {
  can_frame frame = {};
  frame.can_id = id;
  frame.can_dlc = 8;
  memcpy(frame.data, data, 8);
  MCP2515::ERROR result = canController.sendMessage(&frame);
  if (result == MCP2515::ERROR_OK) return true;

  Serial.printf("TX ERROR %s id=0x%03X: %s\n", label, id, errorName(result));
  return false;
}

bool sendHeartbeat() {
  static const uint8_t data[8] = {
      0x0D, 0x10, 0x82, 0xB6, 0x09, 0x20, 0x70, 0x00};
  return sendFrame(0x60D, data, "heartbeat");
}

bool sendCommandGroup(bool fan_mode) {
  uint8_t command[8] = {};
  if (fan_mode) {
    command[0] = 0x01;
    command[1] = 0x02;
  }
  command[2] = 0xFE;
  command[3] = 0xFF;
  command[4] = static_cast<uint8_t>(room_word & 0xFF);
  command[5] = static_cast<uint8_t>(room_word >> 8);

  static const uint8_t config_a[8] = {0x10, 0x27, 0, 0, 0, 0, 0, 0};
  static const uint8_t config_b[8] = {0x10, 0x27, 0, 0, 0, 0, 0, 0};
  static const uint8_t config_c[8] = {0, 0, 0xFE, 0xFF, 0xFE, 0xFF, 0, 0};

  return sendFrame(0x54, command, fan_mode ? "fan command" : "OFF command") &&
         sendFrame(0x55, config_a, "configuration A") &&
         sendFrame(0x56, config_b, "configuration B") &&
         sendFrame(0x57, config_c, "configuration C");
}

bool sendStatusFrame() {
  uint8_t data[8] = {
      static_cast<uint8_t>(room_word & 0xFF),
      static_cast<uint8_t>(room_word >> 8),
      static_cast<uint8_t>(status_sequence + 1),
      0, 0, 0, 0, 0};
  return sendFrame(0x65, data, "status");
}

void returnToListenOnly() {
  MCP2515::ERROR result = canController.setListenOnlyMode();
  if (result != MCP2515::ERROR_OK) {
    Serial.printf("ERROR returning to listen-only: %s\n", errorName(result));
  } else {
    Serial.println("MCP2515 is now listen-only.");
  }
  phase = TestPhase::Done;
}

void stopAfterTxFailure() {
  Serial.println("Stopping fan test after a transmit error; making one final OFF attempt.");
  sendCommandGroup(false);
  returnToListenOnly();
}

void beginStopping(const char* reason) {
  if (phase != TestPhase::Running) return;
  phase = TestPhase::Stopping;
  stop_started_ms = millis();
  last_heartbeat_ms = stop_started_ms - HEARTBEAT_INTERVAL_MS;
  last_command_ms = stop_started_ms - COMMAND_INTERVAL_MS;
  status_burst_index = 0;
  Serial.printf("Fan test stopping: %s; sending OFF for up to 2 seconds.\n", reason);
}

void startFanTest() {
  uint32_t now = millis();
  phase = TestPhase::Running;
  fan_started_ms = now;
  last_heartbeat_ms = now - HEARTBEAT_INTERVAL_MS;
  last_command_ms = now - COMMAND_INTERVAL_MS;
  last_status_burst_ms = now - STATUS_BURST_INTERVAL_MS;
  last_status_frame_ms = now - STATUS_FRAME_INTERVAL_MS;
  status_burst_index = 0;
  status_sequence = 0;
  Serial.println("Stable fault-free IDLE confirmed. Fan-only test started for 60 seconds.");
}

void updateStatus(const can_frame& frame) {
  if (frame.can_dlc < 6) return;
  heater_state = frame.data[0];
  heater_substate = frame.data[1];
  heater_fault = frame.data[2];
  room_word = static_cast<uint16_t>(frame.data[4]) |
              (static_cast<uint16_t>(frame.data[5]) << 8);
  if (room_word == 0xFFFE || room_word == 500) room_word = 0xFFFE;
  have_heater_status = true;
  last_status_seen_ms = millis();

  bool cooldown = (heater_substate & 0x08) != 0;
  if (heater_state == HEATER_STATE_IDLE && heater_fault == 0 && !cooldown) {
    if (consecutive_idle_frames < REQUIRED_IDLE_FRAMES) consecutive_idle_frames++;
  } else {
    consecutive_idle_frames = 0;
  }

  Serial.printf("STATUS state=0x%02X substate=0x%02X fault=0x%02X "
                "idleFrames=%u roomWord=0x%04X\n",
                heater_state, heater_substate, heater_fault,
                consecutive_idle_frames, room_word);
}

void receiveFrames() {
  can_frame frame = {};
  while (canController.readMessage(&frame) == MCP2515::ERROR_OK) {
    rx_frame_count++;
    uint32_t id = frame.can_id & CAN_SFF_MASK;
    if ((frame.can_id & (CAN_RTR_FLAG | CAN_EFF_FLAG)) != 0) continue;

    if (id == 0x2C4) {
      updateStatus(frame);
    }

    if (id == 0x2C4 || id == 0x625) {
      Serial.printf("+%lu ms RX 0x%03lX DLC=%u\n",
                    static_cast<unsigned long>(millis() - boot_ms),
                    static_cast<unsigned long>(id), frame.can_dlc);
      Serial.print("  DATA=");
      for (uint8_t i = 0; i < frame.can_dlc && i < 8; i++) {
        Serial.printf("%s%02X", i == 0 ? "" : " ", frame.data[i]);
      }
      Serial.println();
    }
  }
}

void serviceFanTest(uint32_t now) {
  if (phase == TestPhase::Done) return;

  if (phase == TestPhase::WaitingForIdle) {
    if (now - boot_ms >= IDLE_WAIT_TIMEOUT_MS) {
      Serial.println("No stable IDLE within 30 seconds; fan was not started.");
      returnToListenOnly();
      return;
    }
    if (now - last_heartbeat_ms >= HEARTBEAT_INTERVAL_MS) {
      last_heartbeat_ms = now;
      if (!sendHeartbeat()) {
        Serial.println("Fan was not started because heartbeat transmission failed.");
        returnToListenOnly();
        return;
      }
    }
    if (have_heater_status && consecutive_idle_frames >= REQUIRED_IDLE_FRAMES &&
        heater_state == HEATER_STATE_IDLE && heater_fault == 0 &&
        (heater_substate & 0x08) == 0 &&
        now - last_status_seen_ms < HEATER_TIMEOUT_MS) {
      startFanTest();
    }
    return;
  }

  if (phase == TestPhase::Running) {
    const char* stop_reason = nullptr;
    if (now - fan_started_ms >= FAN_TEST_DURATION_MS) {
      stop_reason = "60-second limit";
    } else if (!have_heater_status ||
               now - last_status_seen_ms >= HEATER_TIMEOUT_MS) {
      stop_reason = "heater communication lost";
    } else if (heater_state == HEATER_STATE_HEATING ||
               heater_state == HEATER_STATE_FAULT || heater_fault != 0 ||
               (heater_substate & 0x08) != 0) {
      stop_reason = "unexpected heat/fault/cooldown status";
    } else if (heater_state != HEATER_STATE_IDLE &&
               heater_state != HEATER_STATE_STARTUP &&
               heater_state != HEATER_STATE_FAN &&
               heater_state != HEATER_STATE_STOPPING) {
      stop_reason = "unexpected heater state";
    }
    if (stop_reason != nullptr) beginStopping(stop_reason);
  }

  if (now - last_heartbeat_ms >= HEARTBEAT_INTERVAL_MS) {
    last_heartbeat_ms = now;
    if (!sendHeartbeat()) {
      stopAfterTxFailure();
      return;
    }
  }

  if (now - last_command_ms >= COMMAND_INTERVAL_MS) {
    last_command_ms = now;
    if (!sendCommandGroup(phase == TestPhase::Running)) {
      stopAfterTxFailure();
      return;
    }
  }

  if (phase == TestPhase::Running) {
    if (status_burst_index == 0 &&
        now - last_status_burst_ms >= STATUS_BURST_INTERVAL_MS) {
      last_status_burst_ms = now;
      status_burst_index = 1;
    }
    if (status_burst_index > 0 &&
        now - last_status_frame_ms >= STATUS_FRAME_INTERVAL_MS) {
      last_status_frame_ms = now;
      if (!sendStatusFrame()) {
        stopAfterTxFailure();
        return;
      }
      status_burst_index++;
      if (status_burst_index > 4) {
        status_burst_index = 0;
        status_sequence++;
      }
    }
  }

  if (phase == TestPhase::Stopping &&
      now - stop_started_ms >= FAN_STOP_DURATION_MS) {
    Serial.printf("Fan test complete. Received %lu CAN frames.\n",
                  static_cast<unsigned long>(rx_frame_count));
    returnToListenOnly();
  }
}

}

void setup() {
  Serial.begin(115200);
  delay(500);
  boot_ms = millis();
  Serial.println("ESP32-C3 guarded fan-only test booting; no fan command at boot.");
  Serial.printf("SPI pins SCK=%u MISO=%u MOSI=%u CS=%u INT=%u; MCP2515 crystal=8 MHz\n",
                CAN_SCK_PIN, CAN_MISO_PIN, CAN_MOSI_PIN, CAN_CS_PIN, CAN_INT_PIN);

  pinMode(CAN_CS_PIN, OUTPUT);
  digitalWrite(CAN_CS_PIN, HIGH);
  pinMode(CAN_INT_PIN, INPUT_PULLUP);
  SPI.begin(CAN_SCK_PIN, CAN_MISO_PIN, CAN_MOSI_PIN, CAN_CS_PIN);

  MCP2515::ERROR result = canController.reset();
  if (result == MCP2515::ERROR_OK) {
    result = canController.setBitrate(CAN_500KBPS, CAN_CRYSTAL);
  }
  if (result != MCP2515::ERROR_OK) {
    Serial.printf("CAN initialization failed: %s; no fan command sent.\n",
                  errorName(result));
    phase = TestPhase::Done;
    return;
  }
  if (!enterVerifiedOneShotMode()) {
    Serial.println("CAN initialization failed: one-shot mode verification failed; no fan command sent.");
    phase = TestPhase::Done;
    return;
  }

  Serial.println("MCP2515 ready at 500 kbps in normal one-shot mode.");
  Serial.println("Waiting for three fault-free IDLE status frames before fan start.");
  last_heartbeat_ms = millis() - HEARTBEAT_INTERVAL_MS;
}

void loop() {
  if (phase == TestPhase::Done) {
    delay(10);
    return;
  }
  receiveFrames();
  serviceFanTest(millis());
  delay(1);
}