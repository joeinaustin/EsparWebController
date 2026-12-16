#define HEATER_TEST_STUBS_ONLY
#include "../../tests/heater_web_sim.cpp"
#include "../fireflybridge.ino"

void completeTransmission() {
  if (!(SPI.regs[0x30] & 0x08)) return;
  completed.push_back({hardware_frame, clock_ms});
  SPI.regs[0x30] = 0;
  SPI.regs[0x2C] |= MCP2515::CANINTF_TX0IF;
}

void fixture() {
  clock_ms = 100000;
  memset(SPI.regs, 0, sizeof(SPI.regs));
  SPI.regs[0x0F] = 0x08;
  SPI.refuse_abort = SPI.stuck_abort = false;
  static MCP2515 mock(10, SPI_HZ, &SPI);
  heater.controller = &mock;
  firefly.controller = &mock;
  completed.clear();
  can_ready = true;
  phase = Phase::Running;
  requested = Mode::Heat;
  pending = Mode::Off;
  setpoint_f = 70;
  timer_minutes = 0;
  timer_started = clock_ms - 10000;
  run_started = clock_ms - 10000;
  run_confirmed = true;
  restart_heat = false;
  off_transmitted = tx_inflight = false;
  clearQueue();
  last_tx = clock_ms - TX_GAP_MS;
  last_heartbeat = last_command = last_diag = clock_ms;
  last_burst = last_burst_frame = clock_ms;
  burst_index = 0;
  diag = Diag::Idle;
  status_seen = alive_seen = true;
  last_status = last_alive = clock_ms;
  state = 0x09;
  substate = fault = 0;
  intake_hundredths = 9000;
  intake_valid = true;
  room_valid = false;
}

void step() {
  last_status = last_alive = clock_ms;
  if (clock_ms % 5000 == 0) assert(updateFireflyRoomTemperature(205));
  serviceControl(clock_ms);
  serviceTransmit(clock_ms);
  completeTransmission();
  ++clock_ms;
}

void test_disabled_defaults() {
  setup();
  assert(!ready && !can_ready && heater.controller == nullptr);
  assert(updateFireflyRoomTemperature(205));
  assert(requestFireflyHeat(70, 0).code == RequestCode::Unavailable);
  assert(tx_count == 0);
}

void test_room_and_request_validation() {
  fixture();
  assert(requestFireflyHeat(75, 0).code == RequestCode::Unavailable);
  assert(!updateFireflyRoomTemperature(601));
  assert(!room_valid && phase == Phase::Stopping);
  fixture();
  assert(updateFireflyRoomTemperature(205));
  assert(requestFireflyHeat(44, 0).code == RequestCode::Invalid);
  assert(requestFireflyFan(70, 0).code == RequestCode::Busy);
  assert(setpoint_f == 70 && phase == Phase::Running);
  assert(enqueueCommand(Mode::Heat));
  assert(tx_queue[tx_head].data[4] == 0xC1 && tx_queue[tx_head].data[5] == 0x02);

  fixture(); requested = Mode::Fan; state = 0x21;
  assert(requestFireflyFan(70, 0).code == RequestCode::Accepted);
  assert(phase == Phase::Running && !room_valid);
}

void test_setpoint_restart_and_cancel() {
  fixture();
  assert(updateFireflyRoomTemperature(205));
  assert(enqueueCommand(Mode::Heat));
  assert(requestFireflyHeat(75, 0).code == RequestCode::Accepted);
  assert(phase == Phase::Stopping && restart_heat && tx_count == 0);
  state = 0x03; substate = 0x08;
  for (unsigned i = 0; i < 7050; ++i) step();
  assert(phase == Phase::Running && !restart_heat);
  bool off = false, heat = false;
  uint32_t first_off = 0;
  for (const auto& entry : completed) {
    assert(entry.frame.can_id != 0x7A0);
    if (entry.frame.can_id != 0x54) continue;
    if (!off && entry.frame.data[1] == 0) { off = true; first_off = entry.time; }
    if (entry.frame.data[1] == 5) {
      assert(off && entry.time - first_off >= 7000);
      assert(entry.frame.data[2] == 239 && entry.frame.data[4] == 0xC1 &&
             entry.frame.data[5] == 0x02);
      heat = true;
    }
  }
  assert(off && heat);

  fixture(); assert(updateFireflyRoomTemperature(205));
  assert(requestFireflyHeat(75, 0).code == RequestCode::Accepted);
  assert(requestFireflyOff().code == RequestCode::Accepted);
  assert(!restart_heat && pending == Mode::Off);
}

void test_room_loss_stops_heat() {
  fixture(); assert(updateFireflyRoomTemperature(205));
  clock_ms += TEMP_STALE_MS;
  last_status = last_alive = clock_ms;
  serviceControl(clock_ms);
  assert(phase == Phase::Stopping && requested == Mode::Off);

  fixture(); assert(updateFireflyRoomTemperature(205));
  assert(requestFireflyHeat(75, 0).code == RequestCode::Accepted);
  assert(!updateFireflyRoomTemperature(-201));
  assert(phase == Phase::Stopping && !restart_heat);

  fixture(); assert(updateFireflyRoomTemperature(205));
  assert(requestFireflyHeat(75, 0).code == RequestCode::Accepted);
  assert(fireflyInputLost().code == RequestCode::Accepted);
  assert(!restart_heat && !room_valid);

  fixture(); phase = Phase::Idle; requested = Mode::Off;
  assert(updateFireflyRoomTemperature(205));
  assert(requestFireflyHeat(70, 0).code == RequestCode::Accepted);
  clock_ms += TEMP_STALE_MS;
  status_seen = alive_seen = true;
  last_status = last_alive = clock_ms;
  state = 0x03; substate = fault = 0;
  off_transmitted = true; off_transmitted_at = clock_ms - SETPOINT_OFF_GAP_MS;
  serviceControl(clock_ms);
  assert(phase == Phase::Waking);

  fixture(); assert(updateFireflyRoomTemperature(205));
  assert(requestFireflyHeat(75, 0).code == RequestCode::Accepted);
  SPI.regs[0x2D] = MCP2515::EFLG_RX0OVR;
  checkErrors(firefly);
  assert(!restart_heat && phase == Phase::Stopping);
}

int main() {
  test_disabled_defaults();
  test_room_and_request_validation();
  test_setpoint_restart_and_cancel();
  test_room_loss_stops_heat();
  puts("Firefly bridge simulator: all tests passed");
}
