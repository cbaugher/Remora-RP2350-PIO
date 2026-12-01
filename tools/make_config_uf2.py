#!/usr/bin/env python3
"""
Build a UF2 that writes a Remora JSON config straight into the board's flash
config area — no SD card, network or serial tool needed.

    python3 tools/make_config_uf2.py config.txt --board RP23-SV-P
    -> config.uf2

Hold BOOTSEL (or short the BOOT jumper) while powering the board, then copy
config.uf2 onto the RP2350 drive.  The board reboots with the new config;
the firmware itself is not touched.  Copy a firmware UF2 the same way to
update the firmware; the config stays.

The config area is the top 16 KB of flash (JSON_STORAGE in
Src/remora-hal/platform_configuration.h), stored as a little-endian uint32
length followed by the JSON text.

Alternatively, with picotool:
    python3 tools/make_config_uf2.py config.txt --board RP23-SV-P --bin config.bin
    picotool load -v config.bin -o 0x101FC000      (address printed by this tool)
"""

import argparse
import json
import struct
import sys

FLASH_MB = {
    "waveshare-rp2350-plus": 4,
    "RP23-SV-P": 2,
    "RP23-ST-P": 2,
    "RP23-PP2-E": 2,
}

XIP_BASE = 0x10000000
STORAGE_SIZE = 16 * 1024

UF2_MAGIC_START0 = 0x0A324655
UF2_MAGIC_START1 = 0x9E5D5157
UF2_MAGIC_END = 0x0AB16F30
UF2_FLAG_FAMILY_ID = 0x00002000
RP2350_ABSOLUTE_FAMILY = 0xE48BFF57   # "absolute": write at the given address
PAYLOAD = 256


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("config", help="JSON config file (config.txt)")
    ap.add_argument("--board", choices=sorted(FLASH_MB), help="board profile (sets flash size)")
    ap.add_argument("--flash-mb", type=int, help="flash size in MB (instead of --board)")
    ap.add_argument("-o", "--output", default="config.uf2", help="UF2 output file")
    ap.add_argument("--bin", help="also write a raw .bin for picotool")
    args = ap.parse_args()

    flash_mb = args.flash_mb or (FLASH_MB.get(args.board) if args.board else None)
    if not flash_mb:
        ap.error("give --board or --flash-mb")

    raw = open(args.config, "rb").read()
    try:
        json.loads(raw.decode("utf-8"))
    except ValueError as e:
        sys.exit(f"{args.config}: not valid JSON: {e}")

    image = struct.pack("<I", len(raw)) + raw
    if len(image) > STORAGE_SIZE:
        sys.exit(f"config is {len(raw)} bytes; the config area holds {STORAGE_SIZE - 4}")

    # Pad to whole 256-byte pages with the erased value.
    image += b"\xff" * ((-len(image)) % PAYLOAD)

    address = XIP_BASE + flash_mb * 1024 * 1024 - STORAGE_SIZE
    blocks = [image[i:i + PAYLOAD] for i in range(0, len(image), PAYLOAD)]

    out = bytearray()
    for n, data in enumerate(blocks):
        header = struct.pack("<IIIIIIII",
                             UF2_MAGIC_START0, UF2_MAGIC_START1, UF2_FLAG_FAMILY_ID,
                             address + n * PAYLOAD, PAYLOAD, n, len(blocks),
                             RP2350_ABSOLUTE_FAMILY)
        out += header + data + b"\x00" * (476 - PAYLOAD) + struct.pack("<I", UF2_MAGIC_END)

    open(args.output, "wb").write(out)
    print(f"{args.output}: {len(raw)} bytes of JSON at 0x{address:08X} ({len(blocks)} blocks)")

    if args.bin:
        open(args.bin, "wb").write(image)
        print(f"{args.bin}: picotool load -v {args.bin} -o 0x{address:08X}")


if __name__ == "__main__":
    main()
