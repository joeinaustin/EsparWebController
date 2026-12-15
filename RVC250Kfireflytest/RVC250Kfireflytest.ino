#include <Arduino.h>
#include <SPI.h>
#include <mcp2515.h>

namespace {

constexpr uint8_t CAN_CS_PIN = 10;
constexpr uint8_t CAN_SCK_PIN = 4;
constexpr uint8_t CAN_MISO_PIN = 5;
constexpr uint8_t CAN_MOSI_PIN = 6;
constexpr CAN_CLOCK CAN_CRYSTAL = MCP_8MHZ;
constexpr uint32_t SPI_HZ = 10000000;
constexpr size_t CAPACITY = 4096;
constexpr uint32_t ERROR_POLL_MS = 20;

struct CaptureEntry {
  uint32_t elapsed_ms;
  can_frame frame;
};

MCP2515 can(CAN_CS_PIN, SPI_HZ, &SPI);
CaptureEntry capture[CAPACITY];
size_t count = 0;
uint32_t started_ms = 0;
uint32_t last_error_poll_ms = 0;
uint32_t overflow_events = 0;
uint8_t observed_error_flags = 0;
bool capturing = false;
bool ready = false;
bool read_failed = false;
bool full = false;

void checkErrors() {
  const uint8_t flags = can.getErrorFlags();
  observed_error_flags |= flags;
  if (flags & (MCP2515::EFLG_RX0OVR | MCP2515::EFLG_RX1OVR)) {
    ++overflow_events;
    can.clearRXnOVRFlags();
  }
}

void stopCapture() {
  if (!capturing) return;
  checkErrors();
  capturing = false;
  Serial.printf("STOPPED: %u frames%s%s. Send d to dump.\n",
                static_cast<unsigned>(count), full ? "; buffer full" : "",
                read_failed ? "; CAN read failed" : "");
}

void startCapture() {
  if (!ready) {
    Serial.println("ERROR: MCP2515 is not ready. Reset the ESP32 after checking wiring.");
    return;
  }
  if (capturing) {
    Serial.println("Already capturing.");
    return;
  }
  if (count != 0 || full || read_failed) {
    Serial.println("Previous capture retained. Send d to dump or c to clear.");
    return;
  }

  // Discard the two hardware receive buffers left over from before this capture.
  can_frame discarded;
  for (unsigned i = 0; i < 2; ++i) {
    MCP2515::ERROR result = can.readMessage(&discarded);
    if (result == MCP2515::ERROR_NOMSG) break;
    if (result != MCP2515::ERROR_OK) {
      Serial.println("ERROR: could not clear old CAN data; reset the ESP32.");
      return;
    }
  }
  can.clearRXnOVRFlags();
  overflow_events = 0;
  observed_error_flags = 0;
  Serial.println("CAPTURING. Send x to stop.");
  started_ms = millis();
  last_error_poll_ms = started_ms;
  capturing = true;
}

const char* candidateName(const can_frame& frame) {
  if ((frame.can_id & CAN_EFF_FLAG) == 0 || (frame.can_id & CAN_RTR_FLAG) != 0) return "";
  const uint32_t dgn = (frame.can_id >> 8) & 0x3FFFF;
  switch (dgn) {
    case 0x1FEF9: return "THERMOSTAT_COMMAND_1";
    case 0x1FEF8: return "THERMOSTAT_COMMAND_2";
    case 0x1FFE2: return "THERMOSTAT_STATUS_1";
    case 0x1FEFA: return "THERMOSTAT_STATUS_2";
    case 0x1FF9C: return "THERMOSTAT_AMBIENT_STATUS";
    case 0x1FFE3: return "FURNACE_COMMAND";
    case 0x1FFE4: return "FURNACE_STATUS";
    case 0x1FF9A: return "HEAT_PUMP_COMMAND";
    case 0x1FF9B: return "HEAT_PUMP_STATUS";
    default: return "";
  }
}

void dumpCapture(bool candidatesOnly) {
  if (capturing) {
    Serial.println("Stop the capture before dumping it.");
    return;
  }
  Serial.println(candidatesOnly ? "BEGIN CANDIDATES" : "BEGIN CAPTURE");
  Serial.printf("frames=%u,buffer_full=%u,read_failed=%u,overflow_events=%lu,error_flags=0x%02X\n",
                static_cast<unsigned>(count), full ? 1 : 0, read_failed ? 1 : 0,
                static_cast<unsigned long>(overflow_events), observed_error_flags);
  Serial.println("elapsed_ms,id,format,kind,dlc,data_hex,candidate");
  size_t candidates = 0;
  for (size_t i = 0; i < count; ++i) {
    const CaptureEntry& entry = capture[i];
    const char* candidate = candidateName(entry.frame);
    if (candidate[0] != '\0') ++candidates;
    if (candidatesOnly && candidate[0] == '\0') continue;
    const bool extended = (entry.frame.can_id & CAN_EFF_FLAG) != 0;
    const bool remote = (entry.frame.can_id & CAN_RTR_FLAG) != 0;
    const uint32_t id = entry.frame.can_id & (extended ? CAN_EFF_MASK : CAN_SFF_MASK);
    Serial.printf("%lu,%08lX,%s,%s,%u,",
                  static_cast<unsigned long>(entry.elapsed_ms),
                  static_cast<unsigned long>(id), extended ? "EXT" : "STD",
                  remote ? "RTR" : "DATA", entry.frame.can_dlc);
    if (!remote) {
      for (uint8_t j = 0; j < entry.frame.can_dlc; ++j) {
        if (j != 0) Serial.print(' ');
        Serial.printf("%02X", entry.frame.data[j]);
      }
    }
    Serial.print(',');
    Serial.println(candidate);
  }
  Serial.printf("candidate_frames=%u\n", static_cast<unsigned>(candidates));
  Serial.println(candidatesOnly ? "END CANDIDATES" : "END CAPTURE");
}

void handleCommand(char command) {
  switch (command) {
    case 's':
      startCapture();
      break;
    case 'x':
      stopCapture();
      break;
    case 'd':
      dumpCapture(false);
      break;
    case 'p':
      dumpCapture(true);
      break;
    case 'c':
      if (capturing) {
        Serial.println("Stop the capture before clearing it.");
      } else {
        count = 0;
        overflow_events = 0;
        observed_error_flags = 0;
        read_failed = false;
        full = false;
        Serial.println("Capture cleared.");
      }
      break;
    case '?':
      Serial.println("s=start, x=stop, p=candidates, d=all, c=clear; send lowercase letters.");
      break;
  }
}

}  // namespace

void setup() {
  Serial.begin(115200);
  pinMode(CAN_CS_PIN, OUTPUT);
  digitalWrite(CAN_CS_PIN, HIGH);
  SPI.begin(CAN_SCK_PIN, CAN_MISO_PIN, CAN_MOSI_PIN, CAN_CS_PIN);

  MCP2515::ERROR result = can.reset();
  if (result == MCP2515::ERROR_OK) result = can.setBitrate(CAN_250KBPS, CAN_CRYSTAL);
  if (result == MCP2515::ERROR_OK) result = can.setListenOnlyMode();
  ready = result == MCP2515::ERROR_OK;
  if (!ready) {
    Serial.printf("ERROR: MCP2515 initialization/listen-only mode failed (%u).\n",
                  static_cast<unsigned>(result));
    return;
  }
  Serial.println("RV-C monitor: 250 kbit/s, listen-only; no CAN transmit or ACK.");
  Serial.println("s=start, x=stop, p=candidates, d=all, c=clear; send lowercase letters.");
}

void loop() {
  if (Serial.available()) handleCommand(static_cast<char>(Serial.read()));
  if (!capturing) return;

  CaptureEntry& entry = capture[count];
  const MCP2515::ERROR result = can.readMessage(&entry.frame);
  if (result == MCP2515::ERROR_OK) {
    entry.elapsed_ms = millis() - started_ms;
    ++count;
    if (count == CAPACITY) {
      full = true;
      stopCapture();
      return;
    }
  } else if (result != MCP2515::ERROR_NOMSG) {
    read_failed = true;
    stopCapture();
    return;
  }

  const uint32_t now = millis();
  if (now - last_error_poll_ms >= ERROR_POLL_MS) {
    checkErrors();
    last_error_poll_ms = now;
  }
}
