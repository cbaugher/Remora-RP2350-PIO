#!/usr/bin/env python3
"""Post-build check: the firmware image must end below the 32 KB JSON config
area at the top of flash (see Src/remora-hal/platform_configuration.h).

Usage: check_flash_size.py <firmware.elf> <nm> <flash size bytes expression>
"""
import re
import subprocess
import sys

XIP_BASE = 0x10000000
CONFIG_AREA = 32 * 1024


def main():
    elf, nm, size_expr = sys.argv[1], sys.argv[2], sys.argv[3]
    # PICO_FLASH_SIZE_BYTES comes from the board header, e.g. "(2 * 1024 * 1024)"
    if not re.fullmatch(r"[0-9xXa-fA-F()*+ ]+", size_expr):
        sys.exit(f"check_flash_size: unexpected flash size '{size_expr}'")
    flash_size = eval(size_expr)  # digits, spaces, parentheses and * + only

    out = subprocess.run([nm, elf], capture_output=True, text=True, check=True).stdout
    m = re.search(r"^([0-9a-fA-F]+) \w __flash_binary_end$", out, re.M)
    if not m:
        sys.exit("check_flash_size: __flash_binary_end not found")
    end = int(m.group(1), 16)
    limit = XIP_BASE + flash_size - CONFIG_AREA
    used = end - XIP_BASE
    print(f"Flash: {used / 1024:.1f} KB used of {(flash_size - CONFIG_AREA) / 1024:.0f} KB "
          f"(config area at 0x{limit:08x})")
    if end > limit:
        sys.exit(f"ERROR: firmware ends at 0x{end:08x}, overlapping the config area at 0x{limit:08x}")


if __name__ == "__main__":
    main()
