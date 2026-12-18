# STM32 CAN Telemetry Lab

A two-node STM32 CAN-bus demonstration that models a bidirectional automotive telemetry and diagnostics path:

- **ECU simulator** publishes simulated powertrain telemetry (`0x100`, 20 ms) and ECU operating status (`0x101`, 100 ms).
- **Gateway/logger** validates incoming frames, detects faults, prints a readable diagnostic stream over UART, and publishes cumulative bus diagnostics (`0x200`, 500 ms) back onto the CAN bus.

The project deliberately separates the CAN protocol and monitoring logic from the STM32 HAL code so everything can be unit-tested on a desktop machine.

```mermaid
flowchart LR
  ECU[ECU simulator\nSTM32 + CAN transceiver] -->|0x100 20ms / 0x101 100ms| BUS[(500 kbit/s\nCANH / CANL)]
  BUS --> GW[Gateway/logger\nSTM32 + CAN transceiver]
  GW -->|0x200 500ms diagnostics| BUS
  GW --> UART[USB serial terminal]
  GW --> OLED[Optional OLED / LEDs]
```

## Features

- 20 ms periodic powertrain telemetry (`0x100`) and 100 ms ECU status (`0x101`)
- 500 ms bidirectional gateway diagnostic summary frame (`0x200`) with saturating fault counters
- Explicit little-endian payload definitions and SAE J1850 CRC-8 protection on all frames
- Field-specific payload range validation (including `+40 °C` offset coolant encoding)
- Per-message rolling-counter continuity checks with modulo-256 wraparound
- Configurable telemetry (`250 ms`) and ECU status (`500 ms`) timeout detection and recovery
- Host-buildable CMake + CTest unit test suites

## CAN message specification

| ID | Name | Producer | Period | DLC | Payload |
| --- | --- | --- | ---: | ---: | --- |
| `0x100` | `TELEMETRY_POWERTRAIN` | ECU | 20 ms | 8 | RPM, speed, coolant temperature, throttle, counter, CRC |
| `0x101` | `ECU_STATUS` | ECU | 100 ms | 8 | ECU state, status flags, battery voltage, uptime, counter, CRC |
| `0x200` | `GATEWAY_DIAGNOSTICS` | Gateway | 500 ms | 8 | Active fault flags, CRC/range/counter error counts, RX count, counter, CRC |

### `0x100` (`TELEMETRY_POWERTRAIN`) payload layout

| Byte(s) | Field | Type / scaling | Valid range |
| --- | --- | --- | --- |
| 0–1 | Engine speed | `uint16`, RPM, little-endian | 0–8000 RPM |
| 2–3 | Vehicle speed | `uint16`, 0.1 km/h, little-endian | 0–300.0 km/h |
| 4 | Coolant temperature | `uint8`, °C + 40 offset | -40–150 °C |
| 5 | Throttle position | `uint8`, percent | 0–100 % |
| 6 | Rolling counter | `uint8`, modulo 256 | increments every frame |
| 7 | CRC-8 | SAE J1850, bytes 0–6 | — |

### `0x101` (`ECU_STATUS`) payload layout

| Byte(s) | Field | Type / scaling | Valid range |
| --- | --- | --- | --- |
| 0 | ECU state | `uint8` (`0=INIT`, `1=RUNNING`, `2=DERATED`, `3=FAULT`) | 0–3 |
| 1 | Status flags | `uint8` bitmask (`bit0=OVERHEAT`, `bit1=LOW_BATT`, `bit2=SENSOR`, `bit3=TX_DROP`) | `0x00–0x0F` |
| 2–3 | Battery voltage | `uint16`, mV, little-endian | 6000–18000 mV |
| 4–5 | Uptime | `uint16`, seconds, little-endian | 0–65535 s |
| 6 | Rolling counter | `uint8`, modulo 256 | increments every frame |
| 7 | CRC-8 | SAE J1850, bytes 0–6 | — |

### `0x200` (`GATEWAY_DIAGNOSTICS`) payload layout

| Byte(s) | Field | Type / scaling | Valid range |
| --- | --- | --- | --- |
| 0 | Active fault flags | `uint8` bitmask (`TIMEOUT`, `CRC`, `RANGE`, `COUNTER`, `STATUS_TIMEOUT`) | `0x00–0x1F` |
| 1 | CRC error count | `uint8`, saturating at 255 | 0–255 |
| 2 | Range error count | `uint8`, saturating at 255 | 0–255 |
| 3 | Counter error count | `uint8`, saturating at 255 | 0–255 |
| 4–5 | Valid RX frame count | `uint16`, modulo 65536, little-endian | 0–65535 |
| 6 | Rolling counter | `uint8`, modulo 256 | increments every frame |
| 7 | CRC-8 | SAE J1850, bytes 0–6 | — |

## Desktop unit tests

Build and run the host test suites (`protocol_tests` and `gateway_logger_tests`) using CMake and Ninja:

```powershell
cmake --preset default
cmake --build --preset default
ctest --preset default
```

## Hardware

You need two STM32 boards with CAN controller support and two **3.3 V CAN transceivers** (for example SN65HVD230). A CAN controller pin is not a CAN physical-layer interface: the transceiver is required.

Wire both transceivers together using `CANH`, `CANL` and a common `GND`. Place a 120 Ω resistor between CANH and CANL at each physical end of the bus. See [docs/wiring.md](docs/wiring.md) for a connection guide.

## Build and run on STM32

1. Create one STM32CubeMX project for each node and enable the appropriate `CANx` peripheral at **500 kbit/s**.
2. Enable a UART for the gateway terminal output (115200, 8N1 is a good default).
3. Copy the respective files in `ecu-simulator/` and `gateway-logger/` into the generated project, then use the integration notes in [docs/cubemx-setup.md](docs/cubemx-setup.md).
4. Build and flash both boards.
5. Open the gateway UART terminal at 115200 baud.

Example gateway output:

```text
OK      rpm=2450 speed=62.3 km/h coolant=91 C throttle=38% counter=42
STATUS  state=RUNNING battery=13.85 V flags=0x00 uptime=12s counter=5
FAULT   timeout: no telemetry received for 251 ms
FAULT   counter: expected=43 received=45
FAULT   payload: coolant temperature out of range
FAULT   crc: checksum mismatch
```

## Fault demonstrations

| Scenario | How to trigger | Expected gateway behavior |
| --- | --- | --- |
| Telemetry timeout | Stop the ECU transmitter task | `TIMEOUT` after 250 ms (`500 ms` for `0x101`) |
| Counter discontinuity | Increment the counter twice in one cycle | `COUNTER` fault + increments `0x200` counter error count |
| Invalid payload | Send temperature above 150 °C or battery outside 6–18 V | `RANGE` fault + increments `0x200` range error count |
| Corrupted frame | Change a data byte without recalculating CRC | `CRC` fault + increments `0x200` CRC error count |

## Repository layout

```text
shared/             Protocol codecs and gateway monitor, independent of HAL
ecu-simulator/      STM32/HAL adapter for the telemetry & status producer
gateway-logger/     STM32/HAL adapter for the telemetry consumer & diagnostics publisher
tests/              Desktop CMake/CTest unit tests
docs/               Wiring and STM32CubeMX setup notes
```

## Limitations and next steps

This is a teaching/demo system, not a production ECU. It has no ISO-TP, UDS, CAN FD, persistent logging or bus-off recovery yet. Good next additions are an OLED dashboard, SD-card logging, a PC CAN visualizer and a diagnostic request/response service.
