# CAN database

[`dbc/telemetry.dbc`](../dbc/telemetry.dbc) describes `0x100`, `0x101` and `0x200` for tools such as SavvyCAN, CANalyzer, Kvaser Database Editor or `cantools`.

The C codec in [`shared/telemetry_protocol.c`](../shared/telemetry_protocol.c) stays the reference. The DBC is a second description of the same frames, and an automatic check keeps the two equal.

## Conventions

- All signals are unsigned and little-endian (`@1+`).
- Each status or fault flag is its own 1-bit signal.
- `StatusFlagsReserved` and `FaultFlagsReserved` must be 0. The C decoder rejects the frame as out of range if any of these bits is set. Their DBC range is `[0|0]`, which many tools read as "no range given".
- The C encoder sends a coolant temperature that does not fit in the byte as raw `0xFF`. This decodes to 215 °C, outside the valid range.
- A DBC cannot express a checksum. The CRC-8 SAE J1850 and rolling counter rules are in the signal comments.

| Attribute | Meaning | Values |
| --- | --- | --- |
| `GenMsgCycleTime` | Period in ms | 20, 100, 500 |
| `RxTimeoutMs` | The gateway reports a timeout after this many ms (0 = not monitored) | 250, 500, 0 |

## The check

`tools/codec_vectors.c` is linked with the real codec. It prints the constants of the C headers and about 12,800 frames: every limit and its neighbours, every value of each 8-bit field, every valid speed, random frames, and frames with one flipped bit.

`tools/check_dbc.py` then requires all of the following:

1. Ids, names, lengths, periods, timeouts, ranges, units, enum values and flag bits are the same in the DBC and the headers.
2. The DBC decodes every frame to exactly the values that the C encoder was given.
3. The DBC encodes those values to exactly the bytes that the C encoder made.
4. A signal is outside its DBC range exactly when the C decoder returns `TELEMETRY_ERROR_RANGE`.
5. A separate CRC implementation agrees with every frame, and the C decoder rejects each frame with a wrong CRC.
6. Three known frames, written down in the script, are still produced.

Node names and comments are not in the C code. The script checks the node names against its own list. Comments are not checked.

## Running it

Python 3.11 or newer is needed. Use a virtual environment:

```powershell
python -m venv build/venv
build/venv/Scripts/python -m pip install -r tools/requirements.txt
cmake --preset default "-DPython3_EXECUTABLE=$PWD/build/venv/Scripts/python.exe"
cmake --build --preset default
ctest --preset default -R dbc_matches_codec
```

CMake adds the test only if that Python can import `cantools`. Otherwise it prints that the test is skipped, and the other tests run as usual.

## Changing the protocol

1. Change the codec and its unit tests.
2. For a new signal, enum value or flag, add its name to `tools/codec_vectors.c`. A missing enum value or flag stops the build.
3. Change `dbc/telemetry.dbc` until the check passes.
4. Update the tables in the README. Nothing checks those automatically.
