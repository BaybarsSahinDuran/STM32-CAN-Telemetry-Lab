#!/usr/bin/env python3
"""Checks the flash and RAM use of every firmware image against a budget.

Budgets are fixed shares of the device, not today's size plus a margin, so
normal growth passes and a runaway (printf, soft-float, big tables) fails.
Reads the ELF files directly and needs only the Python standard library.

Usage: check_size.py BUILD_DIR [--summary FILE]
With GITHUB_STEP_SUMMARY set, the table is also written to the job summary.
Exit code: 0 within budget, 1 over budget or a missing/unknown image.
"""

import argparse
import os
import struct
import sys
from pathlib import Path

KIB = 1024
FLASH_BASE = 0x08000000
RAM_BASE = 0x20000000

# image: (device, flash size, RAM size, flash budget, RAM budget)
TARGETS = {
    # 75 % of flash and 80 % of RAM.
    "ecu_simulator_f103c6": ("STM32F103C6", 32 * KIB, 10 * KIB, 24 * KIB, 8 * KIB),
    "ecu_simulator_f103c8": ("STM32F103C8", 64 * KIB, 20 * KIB, 48 * KIB, 16 * KIB),
    # 1 MB of flash would hide any growth. 128 KB is sectors 0 to 4.
    "gateway_logger_f407vg": ("STM32F407VG", 1024 * KIB, 128 * KIB, 128 * KIB, 96 * KIB),
}

SHF_ALLOC = 0x2
SHT_NOBITS = 8
PT_LOAD = 1


def read_usage(path, flash_size, ram_size):
    """Returns (flash bytes, static RAM bytes, reserved stack/heap bytes)."""
    elf = path.read_bytes()
    if elf[:6] != b"\x7fELF\x01\x01":
        raise ValueError(f"{path} is not a 32-bit little-endian ELF file")
    phoff, shoff = struct.unpack_from("<II", elf, 28)
    phentsize, phnum, shentsize, shnum, shstrndx = struct.unpack_from("<5H", elf, 42)

    flash = 0
    for i in range(phnum):
        kind, _, _, paddr, filesz = struct.unpack_from("<5I", elf, phoff + i * phentsize)
        if kind == PT_LOAD and filesz:
            if not FLASH_BASE <= paddr < FLASH_BASE + flash_size:
                raise ValueError(f"{path}: segment loaded at 0x{paddr:08X}, outside flash")
            # Up to the last byte, so alignment gaps count as in the .bin file.
            flash = max(flash, paddr + filesz - FLASH_BASE)

    sections = [struct.unpack_from("<6I", elf, shoff + i * shentsize) for i in range(shnum)]
    names = sections[shstrndx][4]
    static = reserved = 0
    for name_offset, kind, flags, addr, _, size in sections:
        if not flags & SHF_ALLOC or not size:
            continue
        name = elf[names + name_offset:elf.index(b"\0", names + name_offset)].decode()
        if RAM_BASE <= addr < RAM_BASE + ram_size:
            if name == "._user_heap_stack":
                reserved += size
            else:
                static += size
        elif not FLASH_BASE <= addr < FLASH_BASE + flash_size:
            raise ValueError(f"{path}: section {name} at 0x{addr:08X} is not budgeted")
    return flash, static, reserved


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("build_dir", type=Path)
    parser.add_argument("--summary", type=Path,
                        default=os.environ.get("GITHUB_STEP_SUMMARY") or None)
    args = parser.parse_args()

    errors = []
    unknown = {p.stem for p in args.build_dir.glob("*.elf")} - set(TARGETS)
    for name in sorted(unknown):
        errors.append(f"{name}.elf has no budget in tools/check_size.py")

    lines = [
        "### Firmware size",
        "",
        "| Image | Flash used | Flash budget | Device flash | RAM used "
        "| of which stack reserve | RAM budget | Device RAM | Result |",
        "| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- |",
    ]
    for name, (device, flash_size, ram_size, flash_max, ram_max) in TARGETS.items():
        path = args.build_dir / f"{name}.elf"
        try:
            flash, static, reserved = read_usage(path, flash_size, ram_size)
        except (OSError, ValueError, struct.error) as error:
            errors.append(str(error))
            continue
        ram = static + reserved
        over = []
        if flash > flash_max:
            over.append("flash")
            errors.append(f"{name}: flash {flash} B is over the budget of {flash_max} B")
        if ram > ram_max:
            over.append("RAM")
            errors.append(f"{name}: RAM {ram} B is over the budget of {ram_max} B")
        lines.append(
            f"| `{name}` ({device}) | {flash} B ({100 * flash / flash_max:.0f} %) "
            f"| {flash_max // KIB} KB | {flash_size // KIB} KB "
            f"| {ram} B ({100 * ram / ram_max:.0f} %) | {reserved} B "
            f"| {ram_max // KIB} KB | {ram_size // KIB} KB "
            f"| {'over: ' + ', '.join(over) if over else 'ok'} |")
    lines += ["", "Percentages are shares of the budget.", ""]
    lines += [f"- **{error}**" for error in errors]

    print("\n".join(lines))
    if args.summary:
        with open(args.summary, "a", encoding="utf-8") as summary:
            summary.write("\n".join(lines) + "\n")
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
