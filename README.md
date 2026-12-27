# STM32 CAN Telemetry Lab

Bare-metal CMSIS C11 firmware for a two-node **500 kbit/s STM32 `bxCAN`** automotive telemetry and diagnostics bench, accompanied by host-buildable `CTest` unit test suites:

- **ECU Simulator (`STM32F103C6` & `STM32F103C8` BluePill)**: Publishes periodic powertrain telemetry (`0x100`, 20 ms) and ECU status (`0x101`, 100 ms) over remapped `CAN1` (`PB8`/`PB9`), monitors Gateway `0x200` heartbeats, and supports hardware fault injection via `PB12`.
- **Gateway / Logger (`STM32F407VGT6 Discovery`)**: Filters and receives `0x100`/`0x101` via interrupt-driven `bxCAN` (`PD0`/`PD1`) into a lock-free SPSC ring buffer, validates CRC-8 / signal bounds / rolling counters / timeouts, streams non-blocking diagnostics over `USART2` (`PA2`/`PA3`) using `DMA1_Stream6`, drives the 4 Discovery diagnostic LEDs, and publishes cumulative `0x200` bus diagnostics every 500 ms.

```mermaid
flowchart LR
  ECU["ECU Simulator\nSTM32F103C6/C8 (PB8/PB9)"] -->|0x100 20ms / 0x101 100ms| BUS[("500 kbit/s CAN\nSN65HVD230 + 2x 120 Ω")]
  BUS --> GW["Gateway / Logger\nSTM32F407VG Discovery (PD0/PD1)"]
  GW -->|0x200 500ms diagnostics| BUS
  GW -->|DMA1_Stream6 PA2/PA3| UART["FTDI232 Serial Console\n115200 8N1 + Interactive CLI"]
  GW --> LEDS["PD12..PD15 Diagnostic LEDs\n+ PA0 Self-Test / Fault Button"]
```

## Firmware Architecture Highlights

- **Direct CMSIS Bare-Metal Drivers (Zero Heap, Zero Blocking Polling)**:
  - Unified `bxCAN` driver ([bxcan_driver.c](firmware/common/bxcan_driver.c)) with `500 kbit/s` bit timing and wide resynchronization margin (SJW = BS2), `TXFP` chronological FIFO mailbox ordering, `ABOM` automatic ISO 11898-1 Bus-Off recovery, 32-bit hardware ID/mask filtering, and live `CAN_ESR` (`TEC`/`REC`/`LEC`/`BOFF`) health telemetry. A bus that is stuck at power-up is reported and joined automatically once it recovers. If the crystal does not start, the boards fall back to the internal HSI oscillator, which is only accurate enough for loopback mode; both boards report this.
  - Lock-free Single-Producer Single-Consumer ISR-to-main ring buffers ([can_ringbuf.c](shared/can_ringbuf.c), [byte_ringbuf.c](shared/byte_ringbuf.c)) with ARMv7-M `dmb` memory barriers and zero-copy contiguous DMA slice chaining.
  - Non-blocking `DMA1_Stream6` circular `USART2` transmitter + `RXNE` interrupt CLI ([uart_dma_f407.c](gateway-logger/Core/Src/uart_dma_f407.c)) — **0 µs CPU blocking** during 50 Hz UART logging.
  - Dual `STM32F103` builds: both **Low-Density `STM32F103C6` (`32 KB Flash / 10 KB SRAM`)** and **Medium-Density `STM32F103C8` (`64 KB Flash / 20 KB SRAM`)** are built side-by-side (about `5 KB` Flash each) with automatic silicon PID detection over FTDI232.
  - Built-in **1-Board `SILENT_LOOPBACK` Hardware Self-Test Mode** on `STM32F407 Discovery` (hold `PA0` for 1.2 s or send `loopback` over UART) so the entire `bxCAN` silicon path and fault scenarios can be exercised before external CAN transceivers are connected.
- **Reliability layer on both nodes** ([docs/reliability.md](docs/reliability.md)): independent watchdog that is only refreshed by a healthy main loop, reset-cause report, and a HardFault crash record that survives the reset. The gateway prints it with a ready-made `addr2line` command; `crash test` and `hang test` demonstrate it.
- **Virtual two-node bench** ([docs/virtual-bench.md](docs/virtual-bench.md)): the real ECU and gateway application code exchange frames over a simulated CAN bus with virtual time, drift, lost and corrupted frames.
- **CAN database** ([dbc/telemetry.dbc](dbc/telemetry.dbc), [docs/can-database.md](docs/can-database.md)): an automatic check compares it with the C codec frame by frame.

## CAN Message Specification

| ID | Name | Producer | Period | DLC | Payload |
| --- | --- | --- | ---: | ---: | --- |
| `0x100` | `TELEMETRY_POWERTRAIN` | F103 ECU | 20 ms | 8 | RPM, speed, coolant (`+40 °C` offset), throttle, counter, CRC-8 |
| `0x101` | `ECU_STATUS` | F103 ECU | 100 ms | 8 | ECU state, status flags, battery mV, uptime s, counter, CRC-8 |
| `0x200` | `GATEWAY_DIAGNOSTICS` | F407 Gateway | 500 ms | 8 | Active fault flags, saturating CRC/range/counter counts, RX count, counter, CRC-8 |

### `0x100` (`TELEMETRY_POWERTRAIN`)
| Byte(s) | Field | Type / scaling | Valid range |
| --- | --- | --- | --- |
| 0–1 | Engine speed | `uint16`, RPM, little-endian | 0–8000 RPM |
| 2–3 | Vehicle speed | `uint16`, 0.1 km/h, little-endian | 0–300.0 km/h |
| 4 | Coolant temperature | `uint8`, °C + 40 offset | -40–150 °C |
| 5 | Throttle position | `uint8`, percent | 0–100 % |
| 6 | Rolling counter | `uint8`, modulo 256 | increments every period, also when a frame could not be queued |
| 7 | CRC-8 | SAE J1850, bytes 0–6 | — |

### `0x101` (`ECU_STATUS`)
| Byte(s) | Field | Type / scaling | Valid range |
| --- | --- | --- | --- |
| 0 | ECU state | `uint8` (`0=INIT` for the first 1.5 s, `1=RUNNING`, `2=DERATED` while overheated, `3=FAULT` reserved) | 0–3 |
| 1 | Status flags | `uint8` bitmask (`OVERHEAT`, `LOW_BATT`, `SENSOR`, `TX_DROP`) | `0x00–0x0F` |
| 2–3 | Battery voltage | `uint16`, mV, little-endian | 6000–18000 mV |
| 4–5 | Uptime | `uint16`, seconds, little-endian | 0–65535 s |
| 6 | Rolling counter | `uint8`, modulo 256 | increments every period, also when a frame could not be queued |
| 7 | CRC-8 | SAE J1850, bytes 0–6 | — |

### `0x200` (`GATEWAY_DIAGNOSTICS`)
| Byte(s) | Field | Type / scaling | Valid range |
| --- | --- | --- | --- |
| 0 | Fault flags, active or raised since the previous `0x200` | `uint8` bitmask (`TIMEOUT`, `CRC`, `RANGE`, `COUNTER`, `STATUS_TIMEOUT`) | `0x00–0x1F` |
| 1 | CRC error count | `uint8`, saturating at 255 | 0–255 |
| 2 | Range error count | `uint8`, saturating at 255 | 0–255 |
| 3 | Counter error count | `uint8`, saturating at 255 | 0–255 |
| 4–5 | Valid RX frame count | `uint16`, modulo 65536, little-endian | 0–65535 |
| 6 | Rolling counter | `uint8`, modulo 256 | increments every period, also when a frame could not be queued |
| 7 | CRC-8 | SAE J1850, bytes 0–6 | — |

### How the gateway judges frames

- Each message has its own fault state, so a good `0x101` never hides a bad `0x100`.
- A corrupted frame counts as one CRC fault. The missing counter value behind it is not reported a second time.
- An out-of-range frame still proves that the ECU is alive, so it raises `RANGE` but not `TIMEOUT`.
- Timeouts (`0x100` after 250 ms, `0x101` after 500 ms) also run from power-up, so an ECU that was never connected is reported.
- CRC-8 is SAE J1850: polynomial `0x1D`, initial value `0xFF`, final XOR `0xFF`. The check value for `"123456789"` is `0x4B`.

## Build, Test & Flash

### 1. Cross-Compile STM32 Firmware (`.elf`, `.bin`, `.hex`, `.map`)
```powershell
cmake --preset firmware
cmake --build --preset firmware
```
Produces in `build/firmware/`:
- `gateway_logger_f407vg.elf` (`.bin` / `.hex`) — for **STM32F407 Discovery**
- `ecu_simulator_f103c6.elf` (`.bin` / `.hex`) — for **STM32F103C6** (`32 KB Flash / 10 KB SRAM`)
- `ecu_simulator_f103c8.elf` (`.bin` / `.hex`) — for **STM32F103C8** (`64 KB Flash / 20 KB SRAM`)

### 2. Run Host Unit Tests (`CTest`)
```powershell
cmake --preset default
cmake --build --preset default
ctest --preset default
```

The DBC check is part of `ctest` when Python has the packages from `tools/requirements.txt`; otherwise CMake reports that it is skipped.

To print what the gateway would log in a bench scenario, without any hardware:
```powershell
.\build\default\bench_demo.exe ecu_lost
```

### 3. Flash & Monitor Hardware
- **Flash F407 Discovery (onboard ST-LINK USB)**: `.\scripts\flash_f407.ps1` (rebuilds first if the image is older than the sources; the F103 scripts only warn)
- **Auto-detect C6 vs C8 & Flash F103 via FTDI232 (`BOOT0=1`, `PA9`/`PA10`)**: `.\scripts\flash_f103_uart.ps1`
- **Open Interactive FTDI232 Serial Console (`PA2`/`PA3` @ 115200 8N1)**: `.\scripts\serial_monitor.ps1`

> Both boards must run firmware from the same commit. Since the CRC became standard SAE J1850, a mixed pair reports a CRC fault on every frame, plus both timeouts because no valid frame arrives.

See [docs/wiring.md](docs/wiring.md) for full pinout connections and [docs/cubemx-setup.md](docs/cubemx-setup.md) for the single-board `SILENT_LOOPBACK` bring-up guide and LED diagnostic codes.

## Verification Status

| Level | Covers | Status |
| --- | --- | --- |
| Host unit tests | Codec, monitor, logger, ring buffers, ECU logic, crash record; `bxCAN` driver against simulated registers | automated |
| Virtual bench | Real ECU and gateway application code over a simulated bus, compared with golden UART logs | automated |
| DBC cross-check | `telemetry.dbc` against the C codec | automated |
| Firmware build | All 3 images, warnings as errors, Flash/RAM budget ([docs/ci.md](docs/ci.md)) | automated |
| Two boards on a real CAN bus | Transceivers, bit timing, bus-off recovery, watchdog and reset behaviour | **not done yet** |

## Repository Layout

```text
shared/             HAL-independent protocol codecs, monitor, and lock-free ring buffers
firmware/common/    Shared STM32 bxCAN register driver, watchdog and crash record, zero-heap newlib stubs
firmware/linker/    Memory linker scripts for STM32F407VG, STM32F103C6, and STM32F103C8
ecu-simulator/      STM32F103 (C6/C8) bare-metal BSP and ECU telemetry producer
gateway-logger/     STM32F407 Discovery BSP, DMA1_Stream6 UART CLI, and gateway node
scripts/            OpenOCD & AN3155 FTDI232 auto-detect flashers + serial console
tests/              Host CTest suites; tests/bench/ holds the virtual two-node bench and golden logs
dbc/                CAN database for CANdb++, SavvyCAN, cantools and similar tools
tools/              Bench demo, DBC cross-check and firmware size check
.github/workflows/  CI (host tests, sanitizers, DBC, firmware) and tagged releases
docs/               Wiring, bring-up, reliability, virtual bench, CAN database and CI guides
```

## License

[MIT](LICENSE). The CMSIS files that CMake downloads for the firmware build keep their own licenses.
