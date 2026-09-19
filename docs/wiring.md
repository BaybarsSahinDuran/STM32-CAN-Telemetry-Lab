# CAN wiring

Use one CAN transceiver per board. This diagram uses an SN65HVD230-style 3.3 V transceiver.

```text
STM32 ECU board                         STM32 Gateway board
--------------                          ------------------
CAN_TX ------> TXD   transceiver   RXD <------ CAN_RX
CAN_RX <------ RXD                 TXD ------> CAN_TX
3V3 ---------> VCC                 VCC <------ 3V3
GND ---------- GND ---------------- GND ------ GND
                    CANH ======== CANH
                    CANL ======== CANL
                  [120 ohm]     [120 ohm]
```

- Connect `CANH` to `CANH`, `CANL` to `CANL`, and grounds together.
- Put exactly two 120 Ω terminators on the bus: one at the ECU end and one at the gateway end.
- Keep the initial bench cable short and twisted where possible.
- Confirm the transceiver module's logic voltage before connecting it to a 3.3 V STM32. Avoid 5 V RX outputs unless they are explicitly safe for your board.
