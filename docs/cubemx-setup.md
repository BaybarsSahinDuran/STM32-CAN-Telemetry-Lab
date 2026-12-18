# STM32CubeMX setup

Create two separate CubeMX projects: `ecu-simulator` and `gateway-logger`.

## Common CAN setup

1. Enable the CAN peripheral wired to your transceiver (typically `CAN1`).
2. Select **Normal** mode and configure 500 kbit/s. The exact prescaler and time quanta depend on the MCU clock; CubeMX's timing calculator should report 500 kbit/s.
3. On the gateway node, set a receive filter that accepts standard IDs `0x100` (`TELEMETRY_POWERTRAIN`) and `0x101` (`ECU_STATUS`) — for example, 16-bit/32-bit mask mode with ID `0x100` and mask `0x7FE`. On the ECU node (if receiving gateway diagnostics), accept `0x200` (`GATEWAY_DIAGNOSTICS`), or use an accept-all filter during initial bring-up.
4. Generate code using STM32CubeIDE/HAL.
5. Add `shared/telemetry_protocol.c` to both projects. Add `shared/gateway_monitor.c` to the gateway project.

## ECU simulator

- Copy `ecu-simulator/Core` source files into the generated project.
- Ensure `main.h` declares the generated `hcan1` handle and initialisation functions.
- The main loop transmits `0x100` every 20 ms and `0x101` every 100 ms using `HAL_GetTick()`.

## Gateway/logger

- Enable a UART connected to your board's debug/USB serial path; 115200 baud, 8 data bits, no parity and 1 stop bit are recommended.
- Retarget `printf` to the UART. CubeIDE examples commonly implement `_write()` using `HAL_UART_Transmit()`.
- Copy `gateway-logger/Core` source files and the shared source files into the project.
- In addition to logging incoming `0x100` and `0x101` frames over UART, the gateway publishes `0x200` (`GATEWAY_DIAGNOSTICS`) back onto the CAN bus every 500 ms.

The supplied `main.c` files are intentionally integration templates, not replacement CubeMX output. Preserve your generated clock, GPIO, CAN and UART initialization routines.
