# STM32 CAN Telemetry Lab

A two-node STM32 CAN-bus demonstration that models a small automotive telemetry path:

- **ECU simulator** publishes simulated RPM, vehicle speed, coolant temperature and throttle position.
- **Gateway/logger** validates the frames, detects faults and prints a readable diagnostic stream over UART.

The project deliberately separates the CAN protocol from the STM32 HAL code so the protocol can be unit-tested on a desktop machine.

```mermaid
flowchart LR
  ECU[ECU simulator\nSTM32 + CAN transceiver] -->|500 kbit/s CAN| BUS[(CANH / CANL)]
  BUS --> GW[Gateway/logger\nSTM32 + CAN transceiver]
  GW --> UART[USB serial terminal]
  GW --> OLED[Optional OLED / LEDs]
```

## Features

- 20 ms periodic telemetry frame
- Explicit little-endian payload definition and CRC-8 protection
- Payload range validation
- Rolling-counter continuity check
- Configurable telemetry timeout detection
- Host-buildable protocol test

## CAN message specification

| ID | Name | Period | DLC | Payload |
| --- | --- | ---: | ---: | --- |
| `0x100` | `TELEMETRY_POWERTRAIN` | 20 ms | 8 | RPM, speed, coolant temperature, throttle, counter, CRC |
| `0x101` | `ECU_STATUS` | planned | 100 ms | Reserved for ECU status/fault flags |
| `0x200` | `GATEWAY_DIAGNOSTICS` | planned | 500 ms | Reserved for gateway diagnostic flags |

`0x100` payload layout:

| Byte(s) | Field | Type / scaling | Valid range |
| --- | --- | --- | --- |
| 0–1 | Engine speed | `uint16`, RPM, little-endian | 0–8000 RPM |
| 2–3 | Vehicle speed | `uint16`, 0.1 km/h, little-endian | 0–300.0 km/h |
| 4 | Coolant temperature | `int8`, °C | -40–150 °C |
| 5 | Throttle position | `uint8`, percent | 0–100 % |
| 6 | Rolling counter | `uint8`, modulo 256 | increments every frame |
| 7 | CRC-8 | SAE J1850, bytes 0–6 | — |

## Hardware

You need two STM32 boards with CAN controller support and two **3.3 V CAN transceivers** (for example SN65HVD230). A CAN controller pin is not a CAN physical-layer interface: the transceiver is required.

Wire both transceivers together using `CANH`, `CANL` and a common `GND`. Place a 120 Ω resistor between CANH and CANL at each physical end of the bus. See [docs/wiring.md](docs/wiring.md) for a connection guide.

## Build and run

1. Create one STM32CubeMX project for each node and enable the appropriate `CANx` peripheral at **500 kbit/s**.
2. Enable a UART for the gateway terminal output (115200, 8N1 is a good default).
3. Copy the respective files in `ecu-simulator/` and `gateway-logger/` into the generated project, then use the integration notes in [docs/cubemx-setup.md](docs/cubemx-setup.md).
4. Build and flash both boards.
5. Open the gateway UART terminal at 115200 baud.

Example gateway output:

```text
OK      rpm=2450 speed=62.3 km/h coolant=91 C throttle=38% counter=42
FAULT   timeout: no telemetry received for 250 ms
FAULT   counter: expected=43 received=45
FAULT   payload: coolant temperature out of range
```

## Fault demonstrations

| Scenario | How to trigger | Expected gateway behavior |
| --- | --- | --- |
| Telemetry timeout | Stop the ECU transmitter task | `TIMEOUT` after 250 ms |
| Counter discontinuity | Increment the counter twice in one cycle | `COUNTER` fault |
| Invalid payload | Send temperature above 150 °C | `RANGE` fault |
| Corrupted frame | Change a data byte without recalculating CRC | `CRC` fault |

## Repository layout

```text
shared/             Protocol codec and gateway monitor, independent of HAL
ecu-simulator/      STM32/HAL adapter for the telemetry producer
gateway-logger/     STM32/HAL adapter for the telemetry consumer
tests/               Desktop protocol test
docs/                Wiring and STM32CubeMX setup notes
```

## Limitations and next steps

This is a teaching/demo system, not a production ECU. It has no ISO-TP, UDS, CAN FD, persistent logging or bus-off recovery yet. Good next additions are an OLED dashboard, SD-card logging, a PC CAN visualizer and a diagnostic request/response service.
