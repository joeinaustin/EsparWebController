# ESP32-C3 SuperMini Dual-CAN Wiring Guide
**Project:** Firefly 250k (TWAI) -> Espar Airtronic 500k (MCP2515) Bridge  
**Sketch:** `fireflybridge_twai_web.ino` (with `hardware_config.h` + `heater_control_core.h`)  
**Last updated:** 2026-12-17

---

## 1. 250k Firefly RV-C Bus — TI `SN65HVD230` (`VP230`) Module (ESP32 TWAI)
- **Mode:** Listen-Only (`TWAI_MODE_LISTEN_ONLY`, `250 kbps`)
- **Logic / Power:** Native **3.3V** (no level shifter needed)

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
- **Pins:** Unchanged from `fireflybridge/hardware_config.h` (no relocation needed)

| `MCP2515` Pin | ESP32-C3 GPIO | Notes |
|---|---|---|
| `SCK` | `GPIO 4` | `CAN_SCK_PIN` |
| `SO` (`MISO`) | `GPIO 5` | `CAN_MISO_PIN` (via TXS0108E level shifter if 5V MCP2515) |
| `SI` (`MOSI`) | `GPIO 6` | `CAN_MOSI_PIN` |
| `CS` | `GPIO 10` | `HEATER_CAN_CS_PIN` / `CAN_CS_PIN` |
| `INT` | `GPIO 1` | `HEATER_CAN_INT_PIN` (`INPUT_PULLUP`) |
| `VCC` / `GND` | Existing supply | Keep your existing 5V/3.3V & level-shifter wiring |
| `CANH` / `CANL` | Espar 500k `CAN_H` / `CAN_L` | Keep your existing 500k termination setup |

---

## 3. ESP32-C3 SuperMini Full GPIO Pin Audit (Why `GPIO 7` & `GPIO 3` Are Optimal)
- **No fixed TWAI pins on ESP32-C3:** Espressif routes `TWAI_TX` and `TWAI_RX` through the **ESP32-C3 GPIO Matrix**, so any normal digital GPIO performs identically. Online examples showing `GPIO 4`/`5` or `21`/`22` are software defaults (often from classic ESP32), not fixed hardware pins.
- **Zero pin overlap:** `MCP2515` (`4, 5, 6, 10, 1`) and `SN65HVD230` (`7, 3`) share **zero** pins.

| ESP32-C3 GPIO | Assignment / Hardware Constraint | Status |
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

---

## 4. Power & Bring-Up Checklist
1. Confirm `R2` (`121`) is removed from `SN65HVD230` before connecting to the live 250k Firefly bus.
2. Confirm `SN65HVD230` `3V3` -> `3.3V` (not `5V`), `GND` -> `GND`, `CTX` -> `GPIO 7`, `CRX` -> `GPIO 3`.
3. Confirm `MCP2515` `CS` -> `GPIO 10`, `INT` -> `GPIO 1`, `SCK` -> `GPIO 4`, `MISO` -> `GPIO 5`, `MOSI` -> `GPIO 6`.
4. Flash `fireflybridge_twai_web.ino` (with `hardware_config.h` and `heater_control_core.h` in `fireflybridge_twai_web/`).
5. Note: `fireflybridge_twai_web.ino` caps Wi-Fi TX power at `15 dBm` (`WIFI_POWER_15dBm`) for ESP32-C3 SuperMini 3.3V stability. Join **`EsparFireflyBridge`** (pass: **`abcdefgh`**) and open **`http://192.168.4.1`**.