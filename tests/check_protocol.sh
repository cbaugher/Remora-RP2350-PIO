#!/bin/sh
# Checks that the firmware (remora-core/data.h) and the LinuxCNC components
# (remora_packet.h) agree on the packet layout, headers and CRC, and that the
# two copies of the shared host headers are identical, then runs the
# LinuxCNC-side unit test (tests/host_io_test.c).
# Needs: gcc, g++, python3.  Run from the repository root.
set -e
cd "$(dirname "$0")/.."
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT

for f in remora_packet.h remora_io.h; do
    cmp linuxcnc-remora-spi/$f remora-eth/$f || { echo "FAIL: linuxcnc-remora-spi/$f and remora-eth/$f differ"; exit 1; }
done

g++ -std=c++17 -I tests/stub -I Src -o "$tmp/fw" tests/protocol_firmware.cpp Src/remora-core/comms/packetCrc.cpp
gcc -std=gnu99 -I linuxcnc-remora-spi -o "$tmp/host" tests/protocol_host.c
"$tmp/fw" > "$tmp/fw.txt"
"$tmp/host" > "$tmp/host.txt"
diff "$tmp/fw.txt" "$tmp/host.txt" || { echo "FAIL: firmware and host packet definitions differ"; exit 1; }

# CRC must be the zlib/binascii CRC-32 (also used by tools and tests)
expect=$(python3 -c 'import zlib; print("%08x" % zlib.crc32(bytes((i*7+3)&0xff for i in range(124))))')
grep -q "crc $expect" "$tmp/host.txt" || { echo "FAIL: CRC is not zlib CRC-32 (expected $expect)"; exit 1; }

cat "$tmp/host.txt"
echo "OK: protocol definitions match"

gcc -std=gnu99 -Wall -I tests -I linuxcnc-remora-spi -o "$tmp/host_io_test" tests/host_io_test.c
"$tmp/host_io_test"
