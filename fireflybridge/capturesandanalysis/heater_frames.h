// Heater-related RV-C frames found in firefly250kheat70heat75offheat.asc
// Bus: 250 kbit/s, 29-bit extended IDs.
// Temperatures: 16-bit little-endian, 0.03125 K per bit  ->  degC = raw*0.03125 - 273.15
#pragma once
#include <stdint.h>

// ---- 29-bit CAN IDs ----
#define ID_HEATER_CMD     0x19FEF99FUL  // panel (SA 9F) -> controller: on/off, setpoint up
#define ID_HEATER_STATUS  0x19FFE29AUL  // controller (SA 9A) -> bus: state + setpoint (2 frames per update)
#define ID_AMBIENT_TEMP   0x19FF9C9AUL  // controller (SA 9A): ambient temp, instance 01 = zone

// ---- Hardware filter (MCP2515 has 2 masks / 6 filters): exact-match, 29-bit ----
#define CAN_MASK_EXACT    0x1FFFFFFFUL

// ---- Command payloads (ID_HEATER_CMD, DLC 8) ----
static const uint8_t CMD_HEAT_ON[8]     = {0x81,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0x81};
static const uint8_t CMD_HEAT_OFF[8]    = {0x81,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0x01};
static const uint8_t CMD_SETPT_UP[8]    = {0x81,0xFF,0xFF,0xFF,0xFF,0xFA,0xFF,0xFF}; // +0.5 degC per frame (observed)

// ---- Decoders ----
static inline float rvcTempC(uint8_t lo, uint8_t hi) {
  return ((uint16_t)hi << 8 | lo) * 0.03125f - 273.15f;
}
// ID_HEATER_STATUS: frame with d[0]==0x91 -> d[1]: 0x00=OFF, 0x02=HEAT
//                   frame with d[0]==0x81 -> d[7]: 0x40=OFF, 0x01=ON
//                   setpoint = rvcTempC(d[3], d[4])  (d[5],d[6] repeat it)
static inline bool heaterOn(const uint8_t *d)       { return d[0]==0x91 && (d[1] & 0x0F)==0x02; }
static inline float heaterSetpointC(const uint8_t *d){ return rvcTempC(d[3], d[4]); }
// ID_AMBIENT_TEMP: use only d[0]==0x01 ; ambient = rvcTempC(d[1], d[2])
