#include <Arduino.h>
#include <SPI.h>

constexpr uint8_t SPI_CS_PIN = 10;
constexpr uint8_t SPI_SCK_PIN = 4;
constexpr uint8_t SPI_MISO_PIN = 5;
constexpr uint8_t SPI_MOSI_PIN = 6;
uint32_t activeSpiClockHz = 1000000;

constexpr uint8_t MCP2515_CMD_RESET = 0xC0;
constexpr uint8_t MCP2515_CMD_READ = 0x03;
constexpr uint8_t MCP2515_CMD_WRITE = 0x02;
constexpr uint8_t MCP2515_CANSTAT = 0x0E;
constexpr uint8_t MCP2515_CANCTRL = 0x0F;
constexpr uint8_t MCP2515_CNF1 = 0x2A;

void beginMcpTransaction() {
  SPI.beginTransaction(SPISettings(activeSpiClockHz, MSBFIRST, SPI_MODE0));
  digitalWrite(SPI_CS_PIN, LOW);
}

void endMcpTransaction() {
  digitalWrite(SPI_CS_PIN, HIGH);
  SPI.endTransaction();
}

void resetMcp2515() {
  beginMcpTransaction();
  SPI.transfer(MCP2515_CMD_RESET);
  endMcpTransaction();
  delay(10);
}

uint8_t readRegister(uint8_t address) {
  beginMcpTransaction();
  SPI.transfer(MCP2515_CMD_READ);
  SPI.transfer(address);
  uint8_t value = SPI.transfer(0x00);
  endMcpTransaction();
  return value;
}

void writeRegister(uint8_t address, uint8_t value) {
  beginMcpTransaction();
  SPI.transfer(MCP2515_CMD_WRITE);
  SPI.transfer(address);
  SPI.transfer(value);
  endMcpTransaction();
}

bool testMcp2515SpiAtClock(uint32_t spiClockHz) {
  activeSpiClockHz = spiClockHz;
  Serial.println();
  Serial.printf("MCP2515 SPI test at %lu Hz (does not transmit CAN frames)\n",
                static_cast<unsigned long>(spiClockHz));
  resetMcp2515();

  uint8_t canstat = readRegister(MCP2515_CANSTAT);
  uint8_t canctrl = readRegister(MCP2515_CANCTRL);
  Serial.printf("After reset: CANSTAT=0x%02X CANCTRL=0x%02X\n", canstat, canctrl);

  bool passed = true;
  if ((canstat & 0xE0) != 0x80 || (canctrl & 0xE0) != 0x80) {
    Serial.println("FAIL: MCP2515 did not report configuration mode after reset.");
    passed = false;
  } else {
    Serial.println("PASS: MCP2515 reset and status-register reads.");
  }

  constexpr uint8_t patterns[] = {0x00, 0x55, 0xAA, 0xFF};
  for (uint8_t pattern : patterns) {
    writeRegister(MCP2515_CNF1, pattern);
    uint8_t actual = readRegister(MCP2515_CNF1);
    if (actual != pattern) {
      Serial.printf("FAIL: CNF1 wrote 0x%02X, read 0x%02X\n", pattern, actual);
      passed = false;
      break;
    }
  }

  if (passed) {
    Serial.println("PASS: MCP2515 SPI register write/read patterns.");
  }

  resetMcp2515();
  return passed;
}

void setup() {
  Serial.begin(115200);
  pinMode(SPI_CS_PIN, OUTPUT);
  digitalWrite(SPI_CS_PIN, HIGH);
  SPI.begin(SPI_SCK_PIN, SPI_MISO_PIN, SPI_MOSI_PIN, SPI_CS_PIN);

  Serial.println("\nESP32-C3 single-MCP2515 SPI diagnostic");
  Serial.printf("Pins: SCK=%u MISO=%u MOSI=%u CS=%u\n",
                SPI_SCK_PIN, SPI_MISO_PIN, SPI_MOSI_PIN, SPI_CS_PIN);
}

void loop() {
  bool slowPassed = testMcp2515SpiAtClock(1000000);
  bool productionSpeedPassed = testMcp2515SpiAtClock(10000000);
  Serial.printf("SPI TEST 1 MHz: %s\n", slowPassed ? "PASS" : "FAIL");
  Serial.printf("SPI TEST 10 MHz: %s\n", productionSpeedPassed ? "PASS" : "FAIL");
  delay(3000);
}
