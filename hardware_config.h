#pragma once

#include <mcp2515.h>

constexpr uint8_t CAN_CS_PIN = 10;
constexpr uint8_t CAN_INT_PIN = 1;
constexpr uint8_t CAN_SCK_PIN = 4;
constexpr uint8_t CAN_MISO_PIN = 5;
constexpr uint8_t CAN_MOSI_PIN = 6;

constexpr CAN_CLOCK CAN_CRYSTAL = MCP_8MHZ;
