#pragma once

#include <mcp2515.h>

constexpr uint8_t CAN_CS_PIN = 5;
constexpr uint8_t CAN_SCK_PIN = 18;
constexpr uint8_t CAN_MISO_PIN = 19;
constexpr uint8_t CAN_MOSI_PIN = 23;

constexpr CAN_CLOCK CAN_CRYSTAL = MCP_16MHZ;
