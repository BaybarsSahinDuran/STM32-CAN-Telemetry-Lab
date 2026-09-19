# STM32CubeMX setup

Create two separate CubeMX projects: `ecu-simulator` and `gateway-logger`.

## Common CAN setup

1. Enable the CAN peripheral wired to your transceiver (typically `CAN1`).
2. Select **Normal** mode and configure 500 kbit/s. The exact prescaler and time quanta depend on the MCU clock; CubeMX's timing calculator should report 500 kbit/s.
3. Set a receive filter that accepts standard ID `0x100`. During first bring-up, an accept-all filter is also reasonable; tighten it before the demo recording.
4. Generate code using STM32CubeIDE/HAL.
5. Add `shared/telemetry_protocol.c` to both projects. Add `shared/gateway_monitor.c` to the gateway project.

## ECU simulator

- Copy `ecu-simulator/Core` source files into the generated project.
- Ensure `main.h` declares the generated `hcan1` handle and initialisation functions.
- The transmit task runs every 20 ms using `HAL_GetTick()`.

## Gateway/logger

- Enable a UART connected to your board's debug/USB serial path; 115200 baud, 8 data bits, no parity and 1 stop bit are recommended.
- Retarget `printf` to the UART. CubeIDE examples commonly implement `_write()` using `HAL_UART_Transmit()`.
- Copy `gateway-logger/Core` source files and the shared source files into the project.

The supplied `main.c` files are intentionally integration templates, not replacement CubeMX output. Preserve your generated clock, GPIO, CAN and UART initialization routines.
