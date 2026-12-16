#include <algorithm>
#include <cassert>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <string>
#include <vector>

#define PROGMEM
#define LOW 0
#define HIGH 1
#define OUTPUT 1
#define MSBFIRST 1
#define SPI_MODE0 0
#define WIFI_AP 1
#define HTTP_GET 0
#define HTTP_POST 1

uint32_t clock_ms = 0;
uint32_t millis() { return clock_ms; }
void delay(uint32_t ms) { clock_ms += ms; }
void pinMode(int, int) {}
void digitalWrite(int, int) {}
uint32_t esp_random() { return 1; }
using std::min;

size_t strlcpy(char* dst, const char* src, size_t size) {
  const size_t len = strlen(src);
  if (size) { const size_t n = min(len, size - 1); memcpy(dst, src, n); dst[n] = 0; }
  return len;
}
size_t strlcat(char* dst, const char* src, size_t size) {
  const size_t len = strlen(dst);
  return len + strlcpy(dst + len, src, size > len ? size - len : 0);
}

class String {
 public:
  std::string value;
  String() = default;
  String(const char* s) : value(s) {}
  String(uint32_t n) : value(std::to_string(n)) {}
  size_t length() const { return value.length(); }
  const char* c_str() const { return value.c_str(); }
  char operator[](size_t i) const { return value[i]; }
  bool operator==(const char* s) const { return value == s; }
  bool operator!=(const char* s) const { return value != s; }
  String& operator+=(const char* s) { value += s; return *this; }
  String& operator+=(char c) { value += c; return *this; }
  String& operator+=(const String& s) { value += s.value; return *this; }
  void reserve(size_t n) { value.reserve(n); }
  void replace(const char* from, const char* to) {
    size_t pos = 0;
    while ((pos = value.find(from, pos)) != std::string::npos) {
      value.replace(pos, strlen(from), to);
      pos += strlen(to);
    }
  }
};

struct SerialStub {
  void begin(int) {}
  void printf(const char*, ...) {}
  void println(const char*) {}
} Serial;

struct SPISettings { SPISettings(uint32_t, int, int) {} };
struct SPIStub {
  uint8_t regs[256] = {};
  uint8_t op = 0, address = 0, mask = 0;
  int index = 0;
  bool refuse_abort = false;
  bool stuck_abort = false;
  void begin(int, int, int, int) {}
  void beginTransaction(SPISettings) { index = 0; }
  void endTransaction() {}
  uint8_t transfer(uint8_t value) {
    if (index++ == 0) { op = value; return 0; }
    if (index == 2) { address = value; return 0; }
    if (op == 0x03) return regs[address];
    if (op == 0x05 && index == 3) { mask = value; return 0; }
    if (op == 0x05 && index == 4) {
      if (address == 0x0F && (value & 0x10) && refuse_abort) return 0;
      regs[address] = (regs[address] & ~mask) | (value & mask);
      if (address == 0x0F && (value & 0x10) && !stuck_abort) {
        regs[0x30] &= ~0x08; regs[0x40] &= ~0x08; regs[0x50] &= ~0x08;
      }
    }
    return 0;
  }
} SPI;

constexpr uint32_t CAN_EFF_FLAG = 0x80000000, CAN_RTR_FLAG = 0x40000000;
constexpr uint32_t CAN_EFF_MASK = 0x1FFFFFFF, CAN_SFF_MASK = 0x7FF;
struct can_frame { uint32_t can_id = 0; uint8_t can_dlc = 0; uint8_t data[8] = {}; };
enum CAN_CLOCK { MCP_8MHZ, MCP_16MHZ };
enum CAN_SPEED { CAN_500KBPS, CAN_250KBPS };
struct SentFrame { can_frame frame; uint32_t time; };
std::vector<SentFrame> completed;
can_frame hardware_frame;

class MCP2515 {
 public:
  enum ERROR { ERROR_OK, ERROR_FAIL, ERROR_ALLTXBUSY, ERROR_FAILINIT, ERROR_FAILTX, ERROR_NOMSG };
  enum TXBn { TXB0 };
  enum { CANINTF_TX0IF = 0x04, EFLG_RX0OVR = 0x40, EFLG_RX1OVR = 0x80, EFLG_TXBO = 0x20 };
  MCP2515(int, uint32_t, SPIStub*) {}
  ERROR sendMessage(TXBn, const can_frame* frame) {
    assert(!(SPI.regs[0x30] & 0x08));
    hardware_frame = *frame;
    SPI.regs[0x30] = 0x08;
    return ERROR_OK;
  }
  ERROR readMessage(can_frame*) { return ERROR_NOMSG; }
  ERROR reset() { return ERROR_OK; }
  ERROR setBitrate(CAN_SPEED, CAN_CLOCK) { return ERROR_OK; }
  ERROR setListenOnlyMode() { return ERROR_OK; }
  void setNormalOneShotMode() {}
  uint8_t getErrorFlags() { return SPI.regs[0x2D]; }
  void clearRXnOVRFlags() { SPI.regs[0x2D] &= ~0xC0; }
};

class WebServer {
 public:
  std::map<std::string, String> args;
  int response = 0;
  explicit WebServer(int) {}
  String arg(const char* key) { return args.count(key) ? args[key] : String(); }
  bool hasArg(const char* key) { return args.count(key) != 0; }
  void sendHeader(const char*, const char*) {}
  void send(int code, const char*, const char*) { response = code; }
  void send(int code, const char*, const String&) { response = code; }
  void send_P(int, const char*, const char*) {}
  template<class F> void on(const char*, int, F) {}
  void begin() {}
  void handleClient() {}
};

class Preferences {
 public:
  bool fail_ushort = false;
  bool begin(const char*, bool) { return true; }
  bool isKey(const char*) { return false; }
  size_t getBytesLength(const char*) { return 0; }
  size_t getBytes(const char*, void*, size_t) { return 0; }
  size_t putBytes(const char*, const void*, size_t size) { return size; }
  size_t putUShort(const char*, uint16_t) { return fail_ushort ? 0 : sizeof(uint16_t); }
  uint16_t getUShort(const char*, uint16_t fallback) { return fallback; }
};
struct IPStub { String toString() { return "127.0.0.1"; } };
struct WiFiStub {
  void mode(int) {}
  bool softAP(const char*, const char*) { return true; }
  bool softAPdisconnect(bool) { return true; }
  IPStub softAPIP() { return {}; }
} WiFi;
struct ESPStub { size_t getFreeHeap() { return 1000000; } } ESP;

#ifndef HEATER_TEST_STUBS_ONLY
#include "../heater_web/heater_web.ino"

void complete(bool success = true) {
  if (!(SPI.regs[0x30] & 0x08)) return;
  if (success) completed.push_back({hardware_frame, clock_ms});
  SPI.regs[0x30] = success ? 0 : 0x10;
  SPI.regs[0x2C] |= MCP2515::CANINTF_TX0IF;
}

void fixture() {
  clock_ms = 100000;
  memset(SPI.regs, 0, sizeof(SPI.regs));
  SPI.regs[0x0F] = 0x08;
  SPI.refuse_abort = false;
  SPI.stuck_abort = false;
  completed.clear();
  server.args.clear();
  settings.fail_ushort = false;
  can_ready = settings_ready = true;
  phase = Phase::Running;
  requested = Mode::Heat;
  pending = Mode::Off;
  setpoint_f = 70;
  timer_minutes = 0;
  timer_started = clock_ms - 10000;
  run_started = clock_ms - 10000;
  run_confirmed = true;
  run_command_transmitted = false;
  restart_heat = false;
  off_transmitted = tx_inflight = false;
  clearQueue();
  last_tx = clock_ms - TX_GAP_MS;
  last_heartbeat = last_command = last_diag = clock_ms;
  last_burst = last_burst_frame = clock_ms;
  burst_index = 0;
  diag = Diag::Idle;
  status_seen = alive_seen = intake_valid = true;
  last_status = last_alive = last_intake = clock_ms;
  state = 0x09;
  substate = fault = 0;
  intake_hundredths = 7000;
  error_count = error_head = 0;
}

void updateSetpoint() {
  server.args = {{"mode", "heat"}, {"temperature", "75"}};
  control();
  assert(server.response == 200);
  assert(phase == Phase::Stopping && restart_heat);
}

void step(bool refresh = true, bool succeed = true) {
  if (refresh) last_status = last_alive = last_intake = clock_ms;
  serviceControl(clock_ms);
  serviceTransmit(clock_ms);
  complete(succeed);
  ++clock_ms;
}

void runFor(unsigned ms) { for (unsigned i = 0; i < ms; ++i) step(); }

void test_order_and_delay() {
  fixture();
  assert(enqueueCommand(Mode::Heat));
  const can_frame old = tx_queue[tx_head];
  assert(can.sendMessage(MCP2515::TXB0, &old) == MCP2515::ERROR_OK);
  tx_inflight = true;
  SPI.regs[0x40] = SPI.regs[0x50] = 0x08;
  const uint32_t original_timer = timer_started;
  updateSetpoint();
  assert(tx_count == 0 && !tx_inflight);
  assert(((SPI.regs[0x30] | SPI.regs[0x40] | SPI.regs[0x50]) & 0x08) == 0);
  state = 0x03; substate = 0x08;
  runFor(7050);
  assert(phase == Phase::Running && !restart_heat && timer_started == original_timer);
  bool saw_off = false, saw_heat = false;
  uint32_t off_time = 0;
  for (const auto& entry : completed) {
    if (entry.frame.can_id != 0x54) continue;
    if (entry.frame.data[1] == 0 && !saw_off) { saw_off = true; off_time = entry.time; }
    if (entry.frame.data[1] == 5) {
      assert(saw_off && entry.time - off_time >= 7000);
      assert(entry.frame.data[2] == 239 && entry.frame.data[3] == 0);
      saw_heat = true;
    }
  }
  assert(saw_off && saw_heat);
}

void test_cancel_paths() {
  fixture(); updateSetpoint(); runFor(100);
  server.args = {{"mode", "off"}}; control();
  assert(!restart_heat); runFor(7200); assert(phase != Phase::Running);

  fixture(); updateSetpoint(); fault = 1; step(); assert(!restart_heat);
  fixture(); updateSetpoint(); intake_valid = false; step(); assert(!restart_heat);
  fixture(); updateSetpoint(); state = 0x21; step(); assert(!restart_heat);
  fixture(); updateSetpoint(); last_alive = clock_ms - HEATER_STALE_MS; step(false);
  assert(!restart_heat);
  fixture(); timer_minutes = 10; timer_started = clock_ms - 600000;
  updateSetpoint(); step(); assert(!restart_heat);

  fixture(); updateSetpoint();
  SPI.regs[0x2D] = MCP2515::EFLG_TXBO;
  last_error_poll = clock_ms - 250;
  loop();
  assert(!restart_heat);
}

void test_transmit_failure_and_abort() {
  fixture(); updateSetpoint();
  bool failed_off = false;
  for (unsigned i = 0; i < 300 && restart_heat; ++i) {
    last_status = last_alive = last_intake = clock_ms;
    serviceControl(clock_ms); serviceTransmit(clock_ms);
    if ((SPI.regs[0x30] & 0x08) && hardware_frame.can_id == 0x54 &&
        hardware_frame.data[1] == 0) {
      failed_off = true;
      complete(false);
    } else {
      complete();
    }
    ++clock_ms;
  }
  assert(failed_off);
  assert(!restart_heat && !off_transmitted);
  runFor(7200);
  assert(phase != Phase::Running);

  fixture(); SPI.refuse_abort = true;
  server.args = {{"mode", "heat"}, {"temperature", "75"}};
  control();
  assert(server.response == 503 && !can_ready && !restart_heat);

  fixture(); SPI.refuse_abort = true;
  server.args = {{"mode", "off"}};
  control();
  assert(server.response == 503 && !can_ready && phase == Phase::Stopping);

  fixture(); SPI.stuck_abort = true; SPI.regs[0x40] = 0x08;
  server.args = {{"mode", "heat"}, {"temperature", "75"}};
  control();
  assert(server.response == 503 && !can_ready && !restart_heat);

  fixture(); updateSetpoint();
  for (unsigned i = 0; i < 600 && restart_heat; ++i) {
    last_status = last_alive = last_intake = clock_ms;
    serviceControl(clock_ms); serviceTransmit(clock_ms); ++clock_ms;
  }
  assert(!restart_heat && !off_transmitted);
}

void test_timer_and_start() {
  fixture(); server.args = {{"mode", "heat"}, {"temperature", "75"}, {"timer", "10"}};
  control(); assert(restart_heat && timer_started == clock_ms && timer_minutes == 10);
  fixture(); server.args = {{"mode", "heat"}, {"temperature", "70"}, {"timer", "10"}};
  control(); assert(phase == Phase::Running && !restart_heat && timer_started == clock_ms);
  fixture(); const uint32_t original_timer = timer_started;
  server.args = {{"mode", "heat"}, {"temperature", "70"}};
  control(); assert(phase == Phase::Running && timer_started == original_timer);

  fixture(); phase = Phase::Idle; requested = Mode::Off;
  server.args = {{"mode", "heat"}, {"temperature", "70"}};
  control(); assert(phase == Phase::Waking);
  status_seen = alive_seen = intake_valid = true;
  state = 0x03; substate = fault = 0;
  runFor(7350);
  assert(phase == Phase::Running);
  bool off = false, heat = false;
  uint32_t off_time = 0;
  for (const auto& entry : completed) {
    if (entry.frame.can_id != 0x54) continue;
    if (!off && entry.frame.data[1] == 0) { off = true; off_time = entry.time; }
    if (entry.frame.data[1] == 5) {
      assert(off && entry.time - off_time >= 7000);
      heat = true;
    }
  }
  assert(off && heat);
}

void test_clock_wrap() {
  fixture();
  clock_ms = UINT32_MAX - 3500;
  last_status = last_alive = last_intake = clock_ms;
  last_heartbeat = last_command = last_diag = clock_ms;
  last_burst = last_burst_frame = clock_ms;
  last_tx = clock_ms - TX_GAP_MS;
  timer_started = clock_ms - 10000;
  updateSetpoint();
  runFor(7050);
  assert(phase == Phase::Running);
  bool off = false, heat = false;
  uint32_t off_time = 0;
  for (const auto& entry : completed) {
    if (entry.frame.can_id != 0x54) continue;
    if (!off && entry.frame.data[1] == 0) { off = true; off_time = entry.time; }
    if (entry.frame.data[1] == 5) {
      assert(off && entry.time - off_time >= 7000);
      heat = true;
    }
  }
  assert(off && heat);
}

void test_rejected_updates_preserve_running_state() {
  fixture();
  settings.fail_ushort = true;
  server.args = {{"mode", "heat"}, {"temperature", "75"}};
  control();
  assert(server.response == 500 && setpoint_f == 70 && phase == Phase::Running);

  fixture();
  server.args = {{"mode", "fan"}, {"temperature", "75"}};
  control();
  assert(server.response == 409 && setpoint_f == 70 && phase == Phase::Running);
}

int main() {
  test_order_and_delay();
  test_cancel_paths();
  test_transmit_failure_and_abort();
  test_timer_and_start();
  test_clock_wrap();
  test_rejected_updates_preserve_running_state();
  puts("Heater web simulator: all tests passed");
}
#endif
