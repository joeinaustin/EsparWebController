#pragma once

#include <mcp2515.h>

#define HEATER_CAN_CS_PIN 10
#define HEATER_CAN_INT_PIN 1
#define HEATER_CAN_CRYSTAL MCP_8MHZ

// Shared heater_control_core.h uses CAN_CS_PIN for MCP2515 TX-abort SPI register access.
#define CAN_CS_PIN HEATER_CAN_CS_PIN

#define FIREFLY_CAN_CS_PIN 7
#define FIREFLY_CAN_INT_PIN 2
#define FIREFLY_CAN_CRYSTAL MCP_8MHZ

#define CAN_SCK_PIN 4
#define CAN_MISO_PIN 5
#define CAN_MOSI_PIN 6