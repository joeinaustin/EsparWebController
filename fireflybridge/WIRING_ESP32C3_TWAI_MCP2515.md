# ESP32-C3 SuperMini Dual-CAN Wiring Guide
**Project:** Firefly 250k (TWAI) -> Espar Airtronic 500k (MCP2515) Bridge  
**Sketch:** `fireflybridge_twai_web.ino` (with `hardware_config.h` + `heater_control_core.h`)  
**Level Shifter:** TXS0108E 8-Channel Bi-Directional (3.3V <-> 5V) — MCP2515 ONLY  
**Last updated:** 2026-12-19

> **Scope — applies repo-wide:** This wiring (GPIO pin map, TXS0108E MCP2515 level shifting, direct 3.3V SN65HVD230 TWAI) is the **standard/reusable CAN wiring for all ESP32-C3 dual-CAN projects and `.ino`/sketch files in this repository** that use the Firefly 250k (TWAI) + Espar 500k (MCP2515) architecture. Use this same wiring for any such sketch — e.g. `fireflybridge_twai_web.ino`, `fireflybridge.ino` (TWAI variant), `firefly_bridge_test.ino`, and related bridge/sketch files — unless a specific file documents a different pin assignment. The only file that uses the older **dual-MCP2515** (no TWAI) arrangement is `fireflybridge/fireflybridge.ino` as currently written.

---

## Level Shifter — TXS0108E (MCP2515 500k SPI Only)

| TXS0108E Pin | Connect To | Notes |
|---|---|---|
| `VCCA` | ESP32-C3 `3V3` | Low-side reference (3.3V) |
| `VCCB` | `5V` | High-side reference (5V) |
| `GND` | Common `GND` | Shared ground rail |
| `OE` | `3V3` via **~10kΩ pull-up resistor** (connect directly to `3V3`) | Output Enable — must be HIGH to operate. TXS0108E has no internal pull-up on OE. |
| `A1`–`A8` | 3.3V side (ESP32-C3) | Tracks VCCA |
| `B1`–`B8` | 5V side (MCP2515) | Tracks VCCB |

> **TXS0108E notes:** Auto-direction sensing (no direction pin needed). `OE` must be held HIGH. Internal 4k7 pull-ups on both sides when enabled. Not suitable for open-drain buses (e.g. I2C) — fine for push-pull SPI logic.

---

## 1. 250k Firefly RV-C Bus — TI `SN65HVD230` (`VP230`) Module (ESP32 TWAI) — NO LEVEL SHIFTER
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

## 2. 500k Airtronic Heater Bus — `MCP2515` Module (SPI) — VIA TXS0108E LEVEL SHIFTER
- **Mode:** Normal R/W (`CAN_500KBPS`, `MCP_8MHZ`)
- **Transceiver Power:** `5V` (logic side level-shifted to 3.3V via TXS0108E)

| TXS0108E Channel | 3.3V Side (A) | 5V Side (B) | Connect To | Notes |
|---|---|---|---|---|
| `A1` / `B1` | ESP32-C3 `GPIO 4` | `MCP2515 SCK` | `CAN_SCK_PIN` | — |
| `A2` / `B2` | ESP32-C3 `GPIO 6` | `MCP2515 SI` (`MOSI`) | `CAN_MOSI_PIN` | — |
| `A3` / `B3` | ESP32-C3 `GPIO 5` | `MCP2515 SO` (`MISO`) | `CAN_MISO_PIN` | — |
| `A4` / `B4` | ESP32-C3 `GPIO 10` | `MCP2515 CS` | `HEATER_CAN_CS_PIN` / `CAN_CS_PIN` | — |
| `A5` / `B5` | ESP32-C3 `GPIO 1` | `MCP2515 INT` | `HEATER_CAN_INT_PIN` (`INPUT_PULLUP`) | — |

| `MCP2515` Pin | Connect To | Notes |
|---|---|---|
| `VCC` | `5V` | Module powered at 5V; logic shifted to 3.3V |
| `GND` | Common `GND` | — |
| `CANH` / `CANL` | Espar 500k `CAN_H` / `CAN_L` | Keep your existing 500k termination setup |

**TXS0108E channel usage:** 5 of 8 channels used (`A1`–`A5`, `B1`–`B5`). `A6`–`A8` / `B6`–`B8` spare.

---

## 3. ESP32-C3 SuperMini Full GPIO Pin Audit

| ESP32-C3 GPIO | Assignment | TXS0108E Ch | Status |
|---|---|---|---|
| `GPIO 0` | Free general I/O | — | Spare |
| `GPIO 1` | **MCP2515 `INT`** | `A5`/`B5` | In use (500k) |
| `GPIO 2` | Boot strapping pin (must stay HIGH/floating at boot) | — | Avoided |
| **`GPIO 3`** | **TWAI `CRX` (`FIREFLY_TWAI_RX_PIN`)** | — | **In use (250k)** — direct, no shifter |
| `GPIO 4` | **MCP2515 `SCK`** | `A1`/`B1` | In use (500k) |
| `GPIO 5` | **MCP2515 `MISO`** | `A3`/`B3` | In use (500k) |
| `GPIO 6` | **MCP2515 `MOSI`** | `A2`/`B2` | In use (500k) |
| **`GPIO 7`** | **TWAI `CTX` (`FIREFLY_TWAI_TX_PIN`)** | — | **In use (250k)** — direct, no shifter |
| `GPIO 8` | Boot strapping pin + onboard blue LED | — | Avoided |
| `GPIO 9` | Boot strapping pin (`BOOT` button; LOW enters flash mode) | — | Avoided |
| `GPIO 10` | **MCP2515 `CS`** | `A4`/`B4` | In use (500k) |
| `GPIO 18 / 19` | Native USB `D-` / `D+` (`Serial` console & flashing) | — | Reserved (USB) |
| `GPIO 20 / 21` | Hardware `UART0 RX / TX` (`GPIO 21` outputs ROM boot logs at reset) | — | Avoided |

Zero pin overlap: `MCP2515` (`4, 5, 6, 10, 1`) and `SN65HVD230` (`7, 3`) share **zero** pins.

---

## 4. Power & Bring-Up Checklist
1. Confirm TXS0108E `OE` is pulled HIGH to `3V3` (level shifter enabled).
2. Confirm TXS0108E `VCCA` -> `3V3`, `VCCB` -> `5V`, `GND` -> common ground.
3. Confirm `R2` (`121`) is removed from `SN65HVD230` before connecting to the live 250k Firefly bus.
4. Confirm `SN65HVD230` `3V3` -> `3.3V` (not `5V`), `GND` -> `GND`, `CTX` -> `GPIO 7`, `CRX` -> `GPIO 3` — **direct, no level shifter**.
5. Confirm `MCP2515` `VCC` -> `5V`, `GND` -> `GND`, `SCK` -> TXS0108E `B1`, `SI` -> `B2`, `SO` -> `B3`, `CS` -> `B4`, `INT` -> `B5`.
6. Flash your ESP32-C3 dual-CAN sketch using this wiring. The reference is `fireflybridge_twai_web.ino` (with `hardware_config.h` and `heater_control_core.h` in `fireflybridge_twai_web/`); the same pin map applies to other repo sketches following the Firefly 250k (TWAI) + 500k (MCP2515) architecture.
7. Note: `fireflybridge_twai_web.ino` caps Wi-Fi TX power at `15 dBm` (`WIFI_POWER_15dBm`) for ESP32-C3 SuperMini 3.3V stability. Join **`EsparFireflyBridge`** (pass: **`abcdefgh`**) and open **`http://192.168.4.1`**.
