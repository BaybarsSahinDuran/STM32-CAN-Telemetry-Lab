# Hardware Bring-Up & Single-Board Self-Test Guide

This repository builds bare-metal CMSIS firmware directly with `arm-none-eabi-gcc` and `CMake` — no STM32CubeMX code generation step is required.

## 1. Testing Today Without CAN Transceivers (`SILENT_LOOPBACK` Mode)

Before wiring external `SN65HVD230` transceivers, you can validate the complete `bxCAN` peripheral, hardware 32-bit acceptance filter, `CAN1_RX0_IRQHandler` ISR, lock-free SPSC ring buffer, protocol validator, and `DMA1_Stream6` UART pipeline on the **STM32F407 Discovery** alone:

1. Flash the F407 Discovery via Mini-USB (`CN1`):
   ```powershell
   cmake --preset firmware
   cmake --build --preset firmware
   .\scripts\flash_f407.ps1
   ```
2. **Enter 1-Board Self-Test Mode** (either method works):
   - **No UART needed**: Hold the blue **`PA0` User Button** while pressing `RESET` (or hold `PA0` for **1.2 seconds** at any time). The **Blue LED (`PD15`)** begins blinking at 2 Hz to confirm `SILENT_LOOPBACK` mode, and the **Green LED (`PD12`)** toggles rapidly as 50 Hz `0x100` frames pass through the real `bxCAN` silicon!
   - **Via FTDI232 Serial Console** (`PA2`/`PA3` @ `115200 8N1`):
     ```powershell
     .\scripts\serial_monitor.ps1
     ```
     Type `loopback` and press Enter.
3. **Inject Real Hardware Faults**:
   - Press **`PA0` briefly** (or type `inject crc`, `inject skip`, `inject range`, `inject battery`, `inject timeout` in the serial console):
     - **Red LED (`PD14`)** pulses for 250 ms on `CRC`, `RANGE`, or `COUNTER` faults.
     - **Orange LED (`PD13`)** lights during `TIMEOUT` (`> 250 ms` without `0x100` or `> 500 ms` without `0x101`).
   - Type `status` at any time to inspect live `CAN_ESR` silicon counters (`TEC`, `REC`, `LEC`, `BOFF`, FIFO overruns, queue drops, and `0x200` error counts).

## 2. Identifying Your BluePill (`STM32F103C6` vs `STM32F103C8`)

With `BOOT0 = 1` and your FTDI232 wired to `PA9`/`PA10`, run:

```powershell
.\scripts\flash_f103_uart.ps1 -DetectOnly
```

- `PID 0x0412` → **STM32F103C6** (Low-Density: `32 KB` Flash, `10 KB` SRAM)
- `PID 0x0410` → **STM32F103C8** (Medium-Density: `64 KB` Flash, `20 KB` SRAM)

Running `.\scripts\flash_f103_uart.ps1` (without `-DetectOnly`) automatically flashes and read-back-verifies the matching binary.

## 3. LED Diagnostic Reference

### STM32F407 Discovery (Gateway / Logger)

| LED | Meaning |
| --- | --- |
| Green (`PD12`) | Toggles on every valid `0x100` / `0x101` frame, off while telemetry is missing or CAN is down |
| Orange (`PD13`) | `0x100` or `0x101` timeout, or `bxCAN` error warning / passive |
| Red (`PD14`) | 250 ms pulse per faulty frame; solid when CAN did not start, the bus was never idle, or Bus-Off |
| Blue (`PD15`) | 80 ms pulse per queued `0x200`; steady 2 Hz blink in `SILENT_LOOPBACK` mode |

### STM32F103 BluePill (ECU Simulator, `PC13`)

For the first 3.6 s after a watchdog reset or a crash, `PC13` is on with short gaps instead: 1 gap per 1.2 s after a watchdog reset, 2 gaps after a crash (see [reliability.md](reliability.md)).

The highest matching row wins. Flash groups repeat every 1.2 s.

| Pattern | Meaning |
| --- | --- |
| 2 flashes | Bus-Off, recovers automatically |
| 3 flashes | CAN not running: init failed, bus never idle, or loopback frames do not come back |
| 1 flash | Crystal did not start; the HSI fallback is not accurate enough for a real CAN bus |
| 900 ms slow blink | No peer acknowledges the frames (`TEC`/`REC` warning) |
| 100 ms fast blink | Gateway `0x200` heartbeat received, or loopback self-test passing |
| 250 ms blink | Transmitting, no `0x200` received yet |
