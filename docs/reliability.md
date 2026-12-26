# Reliability layer: watchdog, reset cause, crash record

Both nodes share `firmware/common/system_guard.c` (hardware) and
`firmware/common/crash_record.c` (pure logic, host-tested by
`tests/system_guard_tests.c`).

## Independent watchdog (IWDG)

The IWDG runs from its own LSI oscillator, so it still works when the PLL, the
SysTick or the main loop fails. The LSI is inaccurate, so the reload value is
calculated for the **fastest** LSI: 500 ms are guaranteed on every chip.

| Chip | LSI min / typ / max | Prescaler, RLR | Timeout fastest / typ / slowest LSI |
|---|---|---|---|
| STM32F407 | 17 / 32 / 47 kHz | 32, 735 | 0.50 / 0.74 / 1.39 s |
| STM32F103 | 30 / 40 / 60 kHz | 32, 938 | 0.50 / 0.75 / 1.00 s |

The longest main-loop pass must stay below 500 ms:

- `reset_and_start()` in the bxCAN driver has three handshakes. Each gives up
  after at most 26 ms, so one CAN mode switch blocks for at most 78 ms.
- One gateway pass can contain two switches (long press on PA0 and one CLI
  command): 156 ms, a margin of 3.2. The CLI therefore runs at most one command
  per pass; a pasted list of `normal` lines would otherwise block for longer.
- `crash test` waits another 50 ms. The ECU loop does not block at all.

Rules in the code:

- The IWDG starts right before the main loop, after the crystal start-up and
  the CAN handshakes. A hang before that point is **not** covered.
- It is refreshed at one place, the end of the main loop, and only if the
  millisecond tick advanced. A loop that spins with a dead SysTick is reset too.
- It is started before it is configured. This turns the LSI on, which the ROM
  bootloader may not have done; without the LSI, `IWDG_SR` stays busy. If the
  update is not confirmed within 100 ms, the reset default (at least 273 ms)
  applies and the gateway prints a warning.
- The IWDG stops while a debugger halts the core. An F103 erratum can block this
  setting from software; OpenOCD sets the same bit when it connects.

## Reset cause

`RCC->CSR` is read once at boot and cleared with `RMVF`. Several flags are often
set together, so they are checked in this order:

`CRASH` (software reset plus a valid crash record), `WATCHDOG`,
`WINDOW_WATCHDOG`, `LOW_POWER`, `SOFTWARE`, `POWER_ON`, `BROWNOUT` (F407 only),
`RESET_PIN`, `UNKNOWN`.

`RESET_PIN` is last because almost every reset also sets `PINRSTF`. A power reset
clears the other flags, so any flag next to `PORRSTF` came later and wins.

The ROM bootloader's Go command does not reset the chip. The firmware then sees
all flags since they were last cleared, and a crash record that is still pending.
After flashing the F103 over UART, the first start can therefore report a crash of
the **previous** firmware. This start method is only supported on the F103: the
F407 clock setup expects a normal reset, which `flash_f407.ps1` performs.

## Crash record

MemManage, BusFault and UsageFault are not enabled separately, so they escalate
to HardFault; all four vectors point to the same handler. It

1. starts the IWDG, in case the fault came before the normal start,
2. picks MSP or PSP from `EXC_RETURN` and moves MSP to a private 256-byte stack,
3. copies r0-r3, r12, lr, pc and xpsr, but only if the frame lies inside SRAM and
   no stacking error is flagged. Otherwise it stores the bad stack pointer,
4. adds CFSR, HFSR, MMFAR, BFAR, the uptime, a magic number and a CRC-32,
5. resets the chip.

If the handler itself faults, the core locks up and the IWDG resets it.

The record and the private stack use the last 384 bytes of SRAM (`.noinit`):

- Startup code clears only `.bss`, which lies at the start of SRAM.
- According to AN2606 the ROM bootloader uses 512 bytes (F103) or 8 to 12 KB
  (F407) from `0x20000000`, so a record at the start of SRAM would be lost.
- The main stack starts just below and grows down, away from the record.

The record survives a reset, not a power cycle. It is reported
after one boot, and until the next reset `status` shows it again. The gateway sends
it before it starts CAN and waits up to 200 ms for the UART, so a crash that
returns at once cannot cut its own report.

### Gateway output

```text
WARN    last_reset=CRASH rcc_csr=0x14000000
CRASH   fault: PRECISERR address=0x2FFFFFF0 uptime=12345 ms
CRASH   cfsr=0x00008200 hfsr=0x40000000 mmfar=0x2FFFFFF0 bfar=0x2FFFFFF0 exc_return=0xFFFFFFF9
CRASH   pc=0x08001234 lr=0x08004321 sp=0x2001FE40 xpsr=0x61000000 (main loop)
CRASH   r0=0x00000000 r1=0x00000000 r2=0x00000000 r3=0x2FFFFFF0 r12=0x00000000
CRASH   run: arm-none-eabi-addr2line -pfiae gateway_logger_f407vg.elf 0x08001234 0x0800431E
```

This is an example with made-up addresses. Run the last line in the build folder
of exactly the firmware that crashed. The second address is the caller.

Boot output is 618 bytes, or 1388 bytes with the longest crash report. The UART
ring holds 2048 bytes; the host test checks this.

### ECU LED

The ECU has no console. For the first 3.6 s after boot, PC13 is on with short
gaps: 1 gap per 1.2 s after a watchdog reset, 2 gaps after a crash. The normal
LED codes follow. With a debugger, the full record is in `g_boot`.

## Demo on the gateway

- `crash test` reads a reserved address. Expected: `last_reset=CRASH` and a report
  with `PRECISERR` and `address=0x2FFFFFF0`.
- `hang test` stops the main loop. Expected: a reset within 1.4 s and
  `last_reset=WATCHDOG`, without a crash report.

Both restart the gateway in NORMAL mode, also when it was in loopback.

## Limits

- An unexpected interrupt ends in the startup file's endless loop. The watchdog
  resets it, but there is no crash record.
- With `BOOT0 = 1` every reset enters the ROM bootloader, also after a crash. Set
  the jumper back to 0 after flashing the F103 over UART.
