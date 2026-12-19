# ESP32-C3 SuperMini Dual-CAN Wiring Guide — Direct 3.3V (No Level Shifter)
**Project:** Firefly 250k (TWAI) -> Espar Airtronic 500k (MCP2515) Bridge  
**Sketch:** `fireflybridge_twai_web.ino` (with `hardware_config.h` + `heater_control_core.h`)  
**Level Shifter:** None (all logic at native 3.3V)  
**Last updated:** 2026-12-19

> **Scope — applies repo-wide:** This direct 3.3V wiring (GPIO pin map, no level shifter) is the **standard/reusable CAN wiring for all ESP32-C3 dual-CAN projects and `.ino`/sketch files in this repository** that use the Firefly 250k (TWAI) + Espar 500k (MCP2515) architecture with 3.3V logic end to end. Use this same wiring for any such sketch unless it documents a different assignment. (The TXS0108E variant is in `WIRING_ESP32C3_TWAI_MCP2515.md`. The older `fireflybridge/fireflybridge.ino` uses the dual-MCP2515 arrangement, not this guide.)

---

## 1. 250k Firefly RV-C Bus — TI `SN65HVD230` (`VP230`) Module (ESP32 TWAI)
- **Mode:** Listen-Only (`TWAI_MODE_LISTEN_ONLY`, `250 kbps`)
- **Logic / Power:** Native **3.3V** — connects directly to ESP32-C3, no level shifter needed

| `SN65HVD230` Header Pin | Connect To | Notes |
|---|---|---|
| `3V3` | ESP32-C3 `3V3` | **3.3V ONLY — do NOT connect to 5V** |
| `GND` | ESP32-C3 `GND` | Common ground with ESP32-C3 |
| `CTX` | ESP32-C3 `GPIO 7` | `FIREFLY_TWAI_TX_PIN` — straight-through (`TX -> CTX`, not crossed) |
| `CRX` | ESP32-C3 `GPIO 3` | `FIREFLY_TWAI_RX_PIN` — straight-through (`RX -> CRX`, not crossed) |
| `CANH` | Coach Firefly 250k `CAN_H` | — |
| `CANL` | Coach Firefly 250k `CAN_L` | — |

### `SN65HVD230` Board Notes (`B0HFRVGFV4` Blue 6-Pin PCB)
1. **Remove `R2` (`121` = `120 Ω`) before connecting to coach:**  
   `R2` is permanently soldered across `CANH`–`CANL` on this PCB. Because the coach's Firefly RV-C bus already has `120 Ω` terminators at both ends (`~60 Ω` total), leaving `R2` installed drops bus impedance to `~40 Ω` and can cause bus errors. **Desolder/remove `R2` (`121`)** before tapping the live coach bus. (Only keep `R2` on if bench-testing an unterminated 2-node cable.)
2. **Keep `R1` installed:**  
   `R1` configures the `SN65HVD230` `Rs` (slope-control/enable) pin internally so the chip stays active without needing an extra GPIO wire.

---

## 2. 500k Airtronic Heater Bus — `MCP2515` Module (SPI)
- **Mode:** Normal R/W (`CAN_500KBPS`, `MCP_8MHZ`)
- **Logic / Power:** Native **3.3V** — connects directly to ESP32-C3, no level shifter needed

| `MCP2515` Pin | ESP32-C3 GPIO | Notes |
|---|---|---|
| `SCK` | `GPIO 4` | `CAN_SCK_PIN` |
| `SO` (`MISO`) | `GPIO 5` | `CAN_MISO_PIN` |
| `SI` (`MOSI`) | `GPIO 6` | `CAN_MOSI_PIN` |
| `CS` | `GPIO 10` | `HEATER_CAN_CS_PIN` / `CAN_CS_PIN` |
| `INT` | `GPIO 1` | `HEATER_CAN_INT_PIN` (`INPUT_PULLUP`) |
| `VCC` / `GND` | `3.3V` / `GND` | Module powered at 3.3V (3.3V MCP2515 only — do not power a 5V MCP2515 directly from 5V logic) |
| `CANH` / `CANL` | Espar 500k `CAN_H` / `CAN_L` | Keep your existing 500k termination setup |

> If using a **5V MCP2515 module**, add a TXS0108E level shifter between ESP32-C3 and MCP2515 SPI pins (see `WIRING_ESP32C3_TWAI_MCP2515.md` for the TXS0108E version).

---

## 3. ESP32-C3 SuperMini Full GPIO Pin Audit

| ESP32-C3 GPIO | Assignment | Status |
|---|---|---|
| `GPIO 0` | Free general I/O | Spare |
| `GPIO 1` | **MCP2515 `INT`** | In use (500k) |
| `GPIO 2` | Boot strapping pin (must stay HIGH/floating at boot) | Avoided |
| **`GPIO 3`** | **TWAI `CRX` (`FIREFLY_TWAI_RX_PIN`)** — clean I/O | **In use (250k)** |
| `GPIO 4` | **MCP2515 `SCK`** | In use (500k) |
| `GPIO 5` | **MCP2515 `MISO`** | In use (500k) |
| `GPIO 6` | **MCP2515 `MOSI`** | In use (500k) |
| **`GPIO 7`** | **TWAI `CTX` (`FIREFLY_TWAI_TX_PIN`)** — clean I/O | **In use (250k)** |
| `GPIO 8` | Boot strapping pin + onboard blue LED | Avoided |
| `GPIO 9` | Boot strapping pin (`BOOT` button; LOW enters flash mode) | Avoided |
| `GPIO 10` | **MCP2515 `CS`** | In use (500k) |
| `GPIO 18 / 19` | Native USB `D-` / `D+` (`Serial` console & flashing) | Reserved (USB) |
| `GPIO 20 / 21` | Hardware `UART0 RX / TX` (`GPIO 21` outputs ROM boot logs at reset) | Avoided (`CTX` on `21` would pulse bus at boot) |

Zero pin overlap: `MCP2515` (`4, 5, 6, 10, 1`) and `SN65HVD230` (`7, 3`) share **zero** pins.

---

## 4. Power & Bring-Up Checklist
1. Confirm `R2` (`121`) is removed from `SN65HVD230` before connecting to the live 250k Firefly bus.
2. Confirm `SN65HVD230` `3V3` -> `3.3V` (not `5V`), `GND` -> `GND`, `CTX` -> `GPIO 7`, `CRX` -> `GPIO 3`.
3. Confirm `MCP2515` `VCC` -> `3.3V`, `GND` -> `GND`, `CS` -> `GPIO 10`, `INT` -> `GPIO 1`, `SCK` -> `GPIO 4`, `MISO` -> `GPIO 5`, `MOSI` -> `GPIO 6`.
4. Flash `fireflybridge_twai_web.ino` (with `hardware_config.h` and `heater_control_core.h` in `fireflybridge_twai_web/`).
5. Note: `fireflybridge_twai_web.ino` caps Wi-Fi TX power at `15 dBm` (`WIFI_POWER_15dBm`) for ESP32-C3 SuperMini 3.3V stability. Join **`EsparFireflyBridge`** (pass: **`abcdefgh`**) and open **`http://192.168.4.1`**.
