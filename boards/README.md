# Board profiles

One firmware build per board.  Pick the board with `REMORA_BOARD`:

```sh
cmake -S . -B build-sv -G Ninja -DREMORA_BOARD=RP23-SV-P
ninja -C build-sv            # -> build-sv/remora_rp23_sv_p.uf2
```

| Profile | Board | Comms | Config source | Firmware files |
| --- | --- | --- | --- | --- |
| `waveshare-rp2350-plus` (default) | Waveshare RP2350-Plus 4 MB dev board | SPI, Ethernet | SD card / flash | `remora_rp2350_spi`, `remora_rp2350_spi_builtin`, `remora_rp2350_eth` |
| `RP23-SV-P` | RasPiCNC servo board, rev 6 (RP2354B, 2 MB) | SPI slave to the Pi | flash | `remora_rp23_sv_p` |
| `RP23-PP2-E` | RasPiCNC Ethernet board, rev 2 (RP2354B, 2 MB) | W5500 Ethernet | flash | `remora_rp23_pp2_e` |

Each `boards/<board>/` directory has:

- `board.cmake` — pico-sdk board header name, SPI / W5500 pins, status LED,
  W5500 SPI clock, and the list of firmware files to build.
- `config.txt` — the board's default JSON config.  It is compiled into the
  firmware and used whenever the flash config area is empty.

`boards/include/boards/raspicnc_rp2354b.h` is the pico-sdk board header for
the RP2354B boards (RP2350B package, 2 MB in-package flash, no default
UART/SPI/LED pins).

## Changing the config without rebuilding

Flash-config boards keep the JSON in the top 16 KB of flash.

- Any board, over USB: `python3 tools/make_config_uf2.py my-config.txt --board RP23-SV-P`,
  then hold BOOTSEL while powering the board and copy `config.uf2` to the
  RP2350 drive.  Firmware updates (copying a firmware UF2) leave the config alone.
- Ethernet boards, over the network: `python3 remora-config/pack_config.py my-config.txt`
  then `tftp 10.10.10.10 -m binary -c put config_packed.bin`.

To go back to the compiled-in default, write a config UF2 of the default
`config.txt`, or erase flash (`picotool erase`) and reload the firmware.
The board reports `board-status` 7 while it runs its compiled-in default.

## Adding a board

1. Copy a profile directory and edit `board.cmake` and `config.txt`.
2. If the chip/flash differs, add a board header under `boards/include/boards/`.
3. Add the board's flash size to `FLASH_MB` in `tools/make_config_uf2.py`.

## Step generation

Two module types drive step/dir outputs:

| | `PIO Stepgen` (Servo thread) | `Stepgen` (Base thread, software) |
| --- | --- | --- |
| Max rate | ≈ 1 / (2 × step length): ≈ 198 kHz at 2.5 µs | Base freq / 2: 20 kHz at 40 kHz |
| Step pulse | `"Step Length us"` (default 2.5), exact | `"Step Ticks"` × base period (default 1 = 25 µs) |
| DIR setup / hold | `"Dir Setup us"` (default 5), exact | `"Dir Setup Ticks"` × base period (default 1 = 25 µs) |
| Joints | 4 on PIO0 (Ethernet build); more on PIO1/PIO2 if no QEI uses them | any |
| Options | `"Step Invert"`, `"Dir Invert"`, `"Enable Pin"` | `"Enable Pin"` |

`PIO Stepgen` sends each servo period's steps as one burst, spread evenly
over the period.  Its feedback counts queued steps, so it leads the physical
steps by up to one servo period.  If no PIO state machine is free the module
is not created (the boot log says so) — use `Stepgen` for that joint.

In LinuxCNC, set the step-rate limit per joint (default is PRU_base_freq / 2,
the software limit):

```
setp remora.joint.0.max-freq 198000    # PIO Stepgen joints
```

## Encoders with inverted index (RP23-PP2-E)

The PP2-E input buffers invert every input, including an encoder index.  Add
`"Index Invert": "True"` so the index latches on its leading edge:

```json
{"Thread": "Servo", "Type": "QEI", "Comment": "Spindle encoder, P2 pins 10/11, index pin 12",
 "ChA Pin": "GP0", "ChB Pin": "GP1", "Index Pin": "GP2", "Enable Index": "True",
 "Index Invert": "True", "Encoder[i]": 0, "Modifier": "Pull None"}
```

ChB must be ChA + 1.  Usable pairs are listed in the PP2-E review.  A QEI and
a Digital Pin may use the same GPIOs.

## RP23-PP2-E default config

The PP2-E `config.txt` is a starter layout (SmoothStepper-style P1: X/Y/Z/A
step/dir on pins 2–9 as `PIO Stepgen`, 2.5 µs step / 5 µs dir setup; all
P1/P2 inputs inverted for the 74LVC14; output buffers enabled through GPIO26
only while the board is enabled).  Check it against your wiring and drivers
before use.
