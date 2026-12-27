#!/usr/bin/env python3
"""Cross-checks dbc/telemetry.dbc against the real C codec.

codec_vectors (built from tools/codec_vectors.c) prints the constants of the C
headers and thousands of frames made by the C encoder and decoder. This script
requires the DBC to describe exactly the same thing:

* ids, names, DLC, cycle times, RX timeouts, ranges, units, enums, flag bits
* DBC decode of every frame == the values given to the C encoder
* DBC encode of those values == the bytes made by the C encoder
* a signal is outside its DBC range exactly when the C decoder says RANGE
* the CRC, computed here with separate code, matches every frame, and the C
  decoder rejects every frame where it does not

Usage: check_dbc.py --vectors build/default/codec_vectors [--dbc FILE]
Exit code: 0 if everything matches, 1 on any mismatch, 2 if it cannot run.
"""

import argparse
import json
import subprocess
import sys
from collections import Counter
from fractions import Fraction
from pathlib import Path

try:
    import cantools
except ImportError:
    sys.exit("check_dbc.py: cantools is missing, "
             "run: python -m pip install -r tools/requirements.txt")

REPO = Path(__file__).resolve().parent.parent
MAX_REPORTED = 25

ECU, GATEWAY = "ECU_F103", "GATEWAY_F407"
# message -> (sender, receiver, CRC signal). The C headers do not hold node names.
MESSAGES = {
    "TELEMETRY_POWERTRAIN": (ECU, GATEWAY, "PowertrainCrc"),
    "ECU_STATUS": (ECU, GATEWAY, "StatusCrc"),
    "GATEWAY_DIAGNOSTICS": (GATEWAY, ECU, "DiagCrc"),
}
# A DBC range of [0|0] means "no range", so these are checked for zero by name.
RESERVED = {"StatusFlagsReserved", "FaultFlagsReserved"}
FLAG_CHOICES = {0: "INACTIVE", 1: "ACTIVE"}

# Known frames, written down here so that a change on both sides is noticed too.
GOLDEN = [
    (0x100, "92096F0283262A38"),
    (0x101, "01091A36100E07F4"),
    (0x200, "1F0302013412099B"),
]
CRC_CHECK_VALUE = 0x4B  # CRC-8 SAE J1850 of b"123456789"


def crc8_j1850(data):
    """CRC-8 SAE J1850 as polynomial division of one big integer.

    Deliberately not the shift-register loop of the C code. The initial value
    0xFF is the same as inverting the first message byte.
    """
    remainder = int.from_bytes(data, "big") << 8
    remainder ^= 0xFF << (8 * len(data))
    for bit in range(8 * len(data) + 7, 7, -1):
        if remainder >> bit & 1:
            remainder ^= 0x11D << (bit - 8)
    return remainder ^ 0xFF


def exact(number):
    """The decimal number that was written in the DBC, without binary error."""
    return Fraction(repr(number))


class Checker:
    def __init__(self, database):
        self.db = database
        self.errors = []
        self.counts = Counter()
        self.range_signals = {}
        self.enums = {}
        self.flags = {}
        self.compared_signals = set()

    def expect(self, what, actual, expected):
        if actual != expected:
            self.errors.append(f"{what}: DBC has {actual!r}, expected {expected!r}")

    def message(self, frame_id):
        try:
            return self.db.get_message_by_frame_id(frame_id)
        except KeyError:
            return None

    # ------------------------------------------------------------- metadata --

    def check_structure(self):
        self.expect("message names", {m.name for m in self.db.messages}, set(MESSAGES))
        self.expect("node names", {n.name for n in self.db.nodes}, {ECU, GATEWAY})
        for message in self.db.messages:
            if message.name not in MESSAGES:
                continue
            sender, receiver, crc_name = MESSAGES[message.name]
            self.expect(f"{message.name} sender", message.senders, [sender])
            self.expect(f"{message.name} extended id", message.is_extended_frame, False)
            self.expect(f"{message.name} CRC signal present",
                        crc_name in message.signal_tree, True)
            self.expect(f"{message.name} described bits",
                        sum(s.length for s in message.signals), 8 * message.length)
            for signal in message.signals:
                where = f"{message.name}.{signal.name}"
                self.expect(f"{where} receivers", signal.receivers, [receiver])
                self.expect(f"{where} byte order", signal.byte_order, "little_endian")
                self.expect(f"{where} signed", signal.is_signed, False)

    def check_message(self, rec):
        message = self.message(rec["id"])
        self.expect(f"0x{rec['id']:03X} name", message and message.name, rec["name"])
        if message is None:
            return
        self.expect(f"{message.name} DLC", message.length, rec["dlc"])
        self.expect(f"{message.name} cycle time", message.cycle_time, rec["cycle_ms"])
        attribute = message.dbc.attributes.get("RxTimeoutMs") if message.dbc else None
        self.expect(f"{message.name} RxTimeoutMs",
                    attribute.value if attribute else 0, rec["rx_timeout_ms"])

    def signal(self, rec):
        message = self.message(rec["id"])
        if message is not None and rec["signal"] in message.signal_tree:
            return message.get_signal_by_name(rec["signal"])
        self.errors.append(f"0x{rec['id']:03X}: C has {rec['signal']}, the DBC does not")
        return None

    def check_range(self, rec):
        signal = self.signal(rec)
        if signal is None:
            return
        name = signal.name
        self.range_signals[name] = signal
        for bound in ("minimum", "maximum"):
            value = getattr(signal, bound)
            self.expect(f"{name} {bound}",
                        None if value is None else str(exact(value)),
                        str(Fraction(rec[bound[:3]], rec["divisor"])))
        self.expect(f"{name} unit", signal.unit, rec["unit"])

    def check_enums_and_flags(self):
        for message in self.db.messages:
            for signal in message.signals:
                choices = {k: str(v) for k, v in (signal.choices or {}).items()}
                where = f"{message.name}.{signal.name}"
                if signal.name in RESERVED:
                    self.expect(f"{where} range",
                                (signal.minimum or 0, signal.maximum or 0), (0, 0))
                if signal.name in self.enums:
                    values = self.enums[signal.name]
                    self.expect(f"{where} values", choices, values)
                    self.expect(f"{where} range",
                                (signal.minimum, signal.maximum),
                                (min(values), max(values)))
                elif signal.name in self.flags:
                    rec = self.flags[signal.name]
                    self.expect(f"{where} bit", (signal.start % 8, signal.length),
                                (rec["bit"], 1))
                    self.expect(f"{where} values", choices, FLAG_CHOICES)
                    if not rec["valid"]:
                        self.errors.append(f"{where}: bit is outside the C valid mask")
                else:
                    self.expect(f"{where} values", choices, {})
        self.expect("enum and flag signals",
                    {s.name for m in self.db.messages for s in m.signals if s.choices},
                    set(self.enums) | set(self.flags))

    # --------------------------------------------------------------- frames --

    def out_of_range(self, message, raw):
        for signal in message.signals:
            value = raw[signal.name]
            if signal.name in RESERVED:
                if value != 0:
                    return True
                continue
            physical = value * exact(signal.scale) + exact(signal.offset)
            if signal.minimum is not None and physical < exact(signal.minimum):
                return True
            if signal.maximum is not None and physical > exact(signal.maximum):
                return True
        return False

    def check_frame(self, rec):
        message = self.message(rec["id"])
        if message is None or message.name not in MESSAGES:
            self.errors.append(f"0x{rec['id']:03X}: frame id is not in the DBC")
            return
        data = bytes.fromhex(rec["data"])
        where = f"{message.name} {data.hex(' ').upper()}"
        crc_name = MESSAGES[message.name][2]
        crc = crc8_j1850(data[:7])
        self.counts[message.name] += 1
        self.counts["result " + rec["result"]] += 1

        raw = message.decode(data, decode_choices=False, scaling=False)
        self.expect(f"{where} CRC field", raw.get(crc_name), data[7])

        if rec["result"] == "CRC" or "in" not in rec:
            if (rec["result"] == "CRC") != (crc != data[7]) or "in" in rec:
                self.errors.append(f"{where}: C says {rec['result']}, CRC is 0x{crc:02X}")
            return
        if crc != data[7]:
            self.errors.append(f"{where}: C sent CRC 0x{data[7]:02X}, expected 0x{crc:02X}")

        expected = {name: Fraction(text) for name, text in rec["in"].items()}
        # The C encoder sends 0xFF for a temperature that does not fit in the byte.
        if "CoolantTemp" in expected and not -40 <= expected["CoolantTemp"] <= 215:
            expected["CoolantTemp"] = Fraction(215)
            self.counts["coolant sent as 0xFF"] += 1

        # DBC decode == encoder input, with exact arithmetic
        decoded = {s.name: raw[s.name] * exact(s.scale) + exact(s.offset)
                   for s in message.signals if s.name != crc_name}
        self.expect(f"{where} signals", set(decoded), set(expected))
        for name in decoded.keys() & expected.keys():
            self.compared_signals.add(name)
            if decoded[name] != expected[name]:
                self.errors.append(f"{where} {name}: DBC decodes {float(decoded[name])}, "
                                   f"C encoded {float(expected[name])}")

        # DBC encode of the C values == C bytes (normal cantools float path)
        values = {name: float(value) for name, value in expected.items()}
        values[crc_name] = crc
        try:
            encoded = message.encode(values, strict=False)
        except Exception as error:  # cantools raises several unrelated types
            self.errors.append(f"{where}: DBC cannot encode the C values: {error}")
        else:
            if encoded != data:
                self.errors.append(f"{where}: DBC encodes {encoded.hex(' ').upper()}")

        # Same verdict on the valid ranges, and same values out of the C decoder
        bad = self.out_of_range(message, raw)
        if bad != (rec["result"] == "RANGE"):
            self.errors.append(f"{where}: C says {rec['result']}, "
                               f"DBC says {'RANGE' if bad else 'OK'}")
        for name, text in rec["out"].items():
            wanted = expected.get(name)
            if name == "EcuState" and wanted is not None and wanted > max(self.enums[name]):
                wanted = Fraction(max(self.enums[name]))  # C reports FAULT with RANGE
            if Fraction(text) != wanted:
                self.errors.append(f"{where} {name}: C decodes {text}, "
                                   f"C encoded {rec['in'].get(name)}")

    # ------------------------------------------------------------------ run --

    def run(self, records):
        by_type = {}
        for rec in records:
            by_type.setdefault(rec["type"], []).append(rec)

        self.check_structure()
        for rec in by_type.get("message", []):
            self.check_message(rec)
        self.expect("message count", len(self.db.messages), len(by_type.get("message", [])))
        for rec in by_type.get("range", []):
            self.check_range(rec)
        for rec in by_type.get("enum", []):
            if self.signal(rec):
                self.enums.setdefault(rec["signal"], {})[rec["value"]] = rec["name"]
        for rec in by_type.get("flag", []):
            if self.signal(rec):
                self.flags[rec["signal"]] = rec
        if "EcuState" not in self.enums:
            self.errors.append("no EcuState values received")
            return
        self.check_enums_and_flags()

        checks = by_type.get("crc_check", [])
        if [c["value"] for c in checks] != [CRC_CHECK_VALUE] or \
                crc8_j1850(b"123456789") != CRC_CHECK_VALUE:
            self.errors.append("CRC-8 check value is not 0x4B")

        frames = by_type.get("frame", [])
        for rec in frames:
            self.check_frame(rec)
        for frame_id, data in GOLDEN:
            if not any(f["id"] == frame_id and f["data"] == data and f["result"] == "OK"
                       for f in frames):
                self.errors.append(f"golden frame 0x{frame_id:03X} {data} "
                                   "was not produced by the C encoder")
        for result in ("OK", "RANGE", "CRC"):
            if not self.counts["result " + result]:
                self.errors.append(f"no frame with result {result} received")
        crc_signals = {entry[2] for entry in MESSAGES.values()}
        self.expect("compared signals", self.compared_signals,
                    {s.name for m in self.db.messages for s in m.signals} - crc_signals)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--vectors", required=True, type=Path,
                        help="codec_vectors program, or a text file with its output")
    parser.add_argument("--dbc", type=Path, default=REPO / "dbc" / "telemetry.dbc")
    args = parser.parse_args()

    try:
        if args.vectors.suffix in (".txt", ".jsonl"):
            text = args.vectors.read_text(encoding="ascii")
        else:
            text = subprocess.run([str(args.vectors.resolve())], check=True, timeout=60,
                                  stdout=subprocess.PIPE).stdout.decode("ascii")
        records = [json.loads(line) for line in text.splitlines()]
    except (OSError, ValueError, subprocess.SubprocessError) as error:
        print(f"cannot read the C vectors: {error}", file=sys.stderr)
        return 2
    try:
        database = cantools.database.load_file(str(args.dbc), strict=True)
    except Exception as error:  # cantools raises several unrelated types
        print(f"FAIL: cannot load {args.dbc}: {error}")
        return 1

    checker = Checker(database)
    checker.run(records)

    for key in sorted(checker.counts):
        print(f"  {key}: {checker.counts[key]}")
    if checker.errors:
        for error in checker.errors[:MAX_REPORTED]:
            print(f"MISMATCH: {error}")
        hidden = len(checker.errors) - MAX_REPORTED
        if hidden > 0:
            print(f"... and {hidden} more")
        print(f"FAIL: {len(checker.errors)} mismatches between {args.dbc} and the C codec")
        return 1
    print(f"PASS: {args.dbc} matches the C codec")
    return 0


if __name__ == "__main__":
    sys.exit(main())
