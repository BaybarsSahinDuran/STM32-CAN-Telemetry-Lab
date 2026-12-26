# CAN & Serial Hardware Wiring (STM32F103 BluePill ↔ STM32F407 Discovery)

## 1. Two-Board CAN Bus Wiring (`500 kbit/s`)

Use two **3.3 V CAN transceivers** (recommended: **SN65HVD230** breakout modules).

```text
STM32F103 BluePill (ECU)                 STM32F407 Discovery (Gateway)
------------------------                 -----------------------------
PB9 (CAN_TX) ---> TXD   [SN65HVD230]     [SN65HVD230]   RXD ---> PD0 (CAN1_RX, P2)
PB8 (CAN_RX) <--- RXD                    TXD <------------------ PD1 (CAN1_TX, P2)
3.3V -----------> VCC                    VCC <------------------ 3V / VDD
GND ------------> GND ================== GND <------------------ GND
                         CANH ==== CANH
                         CANL ==== CANL
                       [120 Ω]  [120 Ω]
```

### Pin Selection Notes
- **BluePill (`STM32F103C6 / C8`)**: `CAN1` is remapped to **`PB8` (`CAN_RX`) / `PB9` (`CAN_TX`)** so `PA11`/`PA12` remain completely isolated for the onboard Micro-USB port.
  - Touch **`PB12` → `GND`** briefly to step through the fault cycle in the table below. Wait at least 100 ms between touches.
  - Jumper **`PB13` → `GND`** at reset to boot the F103 in single-board `SILENT_LOOPBACK` self-test mode.
- **STM32F407 Discovery**: `CAN1` uses **`PD0` (`CAN1_RX`) / `PD1` (`CAN1_TX`)** (`AF9` on the P2 header), avoiding all onboard USB OTG (`PA11/PA12`) and Audio DAC (`PB6/PB9`) conflicts.
- **Termination**: Ensure exactly two **120 Ω** resistors exist across `CANH` and `CANL` (one at each end of the bus; most SN65HVD230 modules already populate a 120 Ω resistor on the PCB — measure `~60 Ω` between `CANH` and `CANL` with power off when both modules are connected in parallel).

---

### Fault Cycle (`PB12`)

| Touch | Injected condition | Expected gateway reaction |
| ---: | --- | --- |
| 1 | One corrupted `0x100` | `CRC` |
| 2 | Rolling counter jumps by 2 | `COUNTER` |
| 3 | One `0x100` with 168 °C coolant | `RANGE`, then `SENSOR` flag in the next `0x101` |
| 4 | One `0x101` with 5.1 V battery | `RANGE`, then `SENSOR` flag in the next `0x101` |
| 5 | No transmission for 650 ms | `TIMEOUT` and `STATUS_TIMEOUT` |
| 6 | Overheat episode, 12 s, up to about 118 °C | No fault: `DERATED` state and `OVERHEAT` flag |
| 7 | Low-battery episode, 8 s, down to about 10.8 V | No fault: `LOW_BATT` flag |

---

## 2. FTDI232 Console Connection (Gateway → PC @ `115200 8N1`)

Set the voltage jumper on your **FTDI FT232** adapter to **3.3 V**:

| FTDI232 Pin | STM32F407 Discovery (P1 Header) | Direction |
| --- | --- | --- |
| `RXD` | **`PA2`** (`USART2_TX`) | F407 → PC (DMA1_Stream6 non-blocking log stream) |
| `TXD` | **`PA3`** (`USART2_RX`) | PC → F407 (Interactive CLI commands) |
| `GND` | **`GND`** | Common ground |

---

## 3. Flashing Connections

### A) STM32F407 Discovery (Gateway)
Connect the onboard **Mini-USB (`CN1` ST-LINK)** port to the PC and run:
```powershell
.\scripts\flash_f407.ps1
```

### B) STM32F103C6 / C8 BluePill (ECU) via FTDI232 ROM Bootloader
1. Move the BluePill **`BOOT0`** jumper to **`1` (`3.3V`)** (keep `BOOT1` at `0`).
2. Wire FTDI232 (`3.3V` mode):
   - FTDI `TXD` → BluePill **`PA10`** (`USART1_RX`)
   - FTDI `RXD` → BluePill **`PA9`** (`USART1_TX`)
   - FTDI `GND` → BluePill **`GND`** (and `3.3V` → `3.3V` if not powered via USB)
3. Press **RESET** on the BluePill, then run:
   ```powershell
   # Automatically detects 0x0412 (C6 32KB/10KB) vs 0x0410 (C8 64KB/20KB) and flashes!
   .\scripts\flash_f103_uart.ps1
   ```
4. Move **`BOOT0`** back to **`0` (`GND`)** and press **RESET**.

*(Alternative SWD flashing: remove the two `CN3` jumpers on the F407 Discovery and wire `CN2` SWD `SWCLK`, `SWDIO`, `GND`, `3V` to the BluePill's 4-pin SWD header, then run `.\scripts\flash_f103_swd.ps1 -Variant c6` or `c8`.)*
