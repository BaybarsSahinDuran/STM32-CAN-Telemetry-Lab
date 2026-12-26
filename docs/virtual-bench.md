# Virtual CAN Bench

The virtual bench runs the application code of **both nodes in one PC process** and connects them through a simulated 500 kbit/s CAN bus. It tests how the two boards work together before two CAN transceivers are available. Time is virtual, so a minute of bus traffic takes a fraction of a second and every run gives the same result.

```mermaid
flowchart LR
  subgraph ECU["ECU node: own clock"]
    E["ecu_simulator.c<br/>(production)"]
    EQ["can_ringbuf.c<br/>(production)"]
  end
  subgraph GW["Gateway node: own clock"]
    GQ["can_ringbuf.c<br/>(production)"]
    G["gateway_logger.c<br/>gateway_monitor.c<br/>(production)"]
  end
  E -->|bxcan_transmit_std| EM["3 TX mailboxes"]
  EM --> BUS(["Simulated bus<br/>arbitration, frame time, ACK,<br/>fault injection"])
  BUS --> GQ --> G
  G -->|bxcan_transmit_std| GM["3 TX mailboxes"]
  GM --> BUS
  BUS --> EQ --> E
  G -->|sink callback| LOG["UART log"]
  BUS --> TRACE["Bus trace"]
```

## What is real and what is simulated

| Part | On the bench |
| --- | --- |
| `ecu_simulator.c`, `gateway_logger.c`, `gateway_monitor.c`, `telemetry_protocol.c`, `can_ringbuf.c` | **Real**, unmodified production files |
| `bxcan_transmit_std()` | Fake with the same contract: three mailboxes, `BXCAN_ERR_TX_FULL` when they are full |
| RX interrupt | Modelled: ID filter, timestamp from the receiving node's tick, real `can_ringbuf_push()` |
| Main loops of both `main.c` files | **Rewritten** in `virtual_bench.c` with the same call order, one pass every 100 µs |
| CAN bus | Modelled at frame level, see below |

### Not covered

A green system test does **not** prove that the boards work on real hardware. These parts are not executed:

- both `main.c` files: LEDs, buttons, UART commands, loopback mode, start-up, watchdog. If the loop order there changes, `ecu_main_loop()` and `gateway_main_loop()` in the bench must be changed by hand.
- the bxCAN driver, its registers, bit timing and real interrupt handlers. `bxcan_driver_tests` covers the driver against a fake register block.
- interrupts that arrive in the middle of a main-loop pass. A pass takes no virtual time.
- the UART: DMA, baud rate and the 2048-byte TX ring. The bench captures everything the gateway tries to send.
- the electrical layer: transceivers, termination, wiring, noise, oscillator tolerance of the bit timing.

## Bus model

- **Time**: microsecond resolution. Each node has its own millisecond tick with a free start value, power-on time and clock error in ppm.
- **Frame length**: exact number of bits, including CAN CRC-15, stuff bits and interframe space (for example 114 to 126 bits, 228 to 252 µs, for the frames of a healthy minute).
- **Arbitration**: when the bus becomes idle, each node offers its oldest mailbox (`TXFP`) and the lowest ID wins. A running frame is never interrupted.
- **No ACK**: a node that is alone repeats its frame. Its transmit error counter stops at 128 (error passive), so it never goes Bus-Off. Its mailboxes stay full and new frames are rejected. The ACK error timing is approximate.
- **Disconnect**: a frame on the wire is aborted. Frames that wait in the mailboxes are sent after reconnection, as on the real hardware.

Injected faults act on the next frames of one ID:

| Fault | Meaning |
| --- | --- |
| Corrupt | Payload bits change **without** the CAN CRC-15 noticing, for example in RAM. This is what the CRC-8 in byte 7 is for. An ordinary bit error on the wire would be repaired by the CAN controller and never reach the application. |
| Drop | The frame is acknowledged but no node receives it, for example after a hardware FIFO overrun. |
| Delay | The frame waits in its mailbox; later frames of that node queue behind it. |
| Disconnect, reboot, power-off, stall | Applied to one node. A stalled main loop still receives frames into its ring. |

## Scenarios

`tests/system_tests.c` compares against bytes and log lines written out from the README, plus its own CRC-8. It does not use the production decoder as its reference, so an error made in the same way on both nodes is still found.

| Scenario | Main checks |
| --- | --- |
| Healthy 60 s | Exactly 3000 × `0x100`, 600 × `0x101`, 120 × `0x200`; exact periods and counters; no fault; the full UART log equals the log derived from the raw bus bytes |
| `0x200` heartbeat | Seen by the ECU with the right content, corrupted heartbeat ignored, silent after gateway power-off |
| Different start times | ECU 3 s before the gateway, and gateway 0.2 s before the ECU |
| Clock drift | ECU +1 % with gateway −1 %, and the reverse: no fault in 60 s |
| No ECU ever / ECU 10 s late | Timeouts counted from power-up, error passive, full mailboxes, clean recovery |
| ECU lost and returned | First report after 251 ms and 501 ms, then every second; one counter fault per message on return; two short losses are both reported |
| ECU reboot | One counter fault per message, no timeout, `INIT` again |
| Fault cycle, all 7 `PB12` steps | Correct log line and correct `0x200` bytes for each step; steps 6 and 7 are ECU states and not gateway faults |
| Corrupted frame | Each of the 64 bits of both messages: one CRC fault and nothing else; count saturates at 255 |
| Dropped frame | One lost frame or one burst is one counter fault |
| Delayed frame | 30 ms: no fault. 95 ms: mailboxes overflow, ECU reports `TX_DROP` |
| `0x200` not queued | The fault stays latched until a `0x200` gets a mailbox |
| Gateway stall | 0.5 s: nothing lost. 1 s: 60 frames for 32 slots, exactly 28 dropped, timeout and counter faults. On the board the watchdog, which the bench does not model, usually resets a loop that is blocked for 1 s |
| Tick wrap | Both ticks pass 2³² ms in normal traffic, during a timeout and during the ECU TX pause |
| Bench self-tests | Frame length, arbitration, mailbox limit, disconnect in the middle of a frame |

## Run it

```powershell
cmake --preset default
cmake --build --preset default
ctest --preset default -R system_tests
```

Print the gateway log of one scenario (without an argument it lists them):

```powershell
.\build\default\bench_demo.exe fault_cycle
```

## Golden logs

`tests/bench/golden/healthy.log` and `fault_cycle.log` hold the exact bytes that the gateway sends over UART, including CR LF. `.gitattributes` stops Git from converting them. On a mismatch the test prints the first different line and writes `<scenario>.actual.log` to its working directory.

After an intended change of the log format or the simulated signals:

```powershell
.\build\default\system_tests.exe --update-golden
git diff tests/bench/golden
```

Read the diff before committing: the update accepts whatever the code prints now.

## Add a scenario

```c
start_and_run_to_action();                          /* 5050 ms of normal traffic */
bench_corrupt_next(&g_bench, 0x100U, 0U, 0x01U, 1U); /* flip bit 0 of byte 0 once */
run_until_ms(6010U);
assert_logged_once("FAULT   crc: checksum mismatch");
assert_diag(5500U, FLAG_CRC, 1U, 0U, 0U);            /* 0x200 queued at 5500 ms */
```

The full API is in `tests/bench/virtual_bench.h`. Add a scenario to `tests/bench/bench_scenarios.c` to make it available in `bench_demo`.
