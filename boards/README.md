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
| `RP23-ST-P` | RasPiCNC stepper board (RP2354B, 2 MB; schematic only, SPI pins to confirm) | SPI slave to the Pi | flash | `remora_rp23_st_p` |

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
| Step spacing | even at the commanded rate (within 0.1 µs), across servo periods | on the base-thread grid (25 µs at 40 kHz) |
| Step pulse | `"Step Length us"` (default 2.5), exact | `"Step Ticks"` × base period (default 1 = 25 µs) |
| DIR setup / hold | `"Dir Setup us"` (default 5), exact | `"Dir Setup Ticks"` × base period (default 1 = 25 µs) |
| Latency | one servo period | none |
| Joints | 4 on PIO0 (Ethernet build); more on PIO1/PIO2 if QEI leaves room | any |
| Options | `"Step Invert"`, `"Dir Invert"`, `"Enable Pin"` | `"Enable Pin"` |

`PIO Stepgen` plans each servo period one period ahead on a continuous
timeline in the PIO state machine: steps are spaced by the commanded rate,
not bunched per servo period.  The servo thread must run at 150 Hz or faster
(spacing field limit).

In LinuxCNC, set the step-rate limit per joint (default is PRU_base_freq / 2,
the software limit):

```
setp remora.joint.0.max-freq 198000    # PIO Stepgen joints
```

### Position feedback and E-stop

Both stepgens report only steps that have actually been output.  When a joint
is disabled, on E-stop, or when communication is lost, the PIO state machine
halts immediately and steps that were queued but not yet output are not
counted, so LinuxCNC's position matches the pulses the drivers received.

The motor itself can still lose position in an abrupt stop: the drivers are
disabled or the pulses stop mid-move, and the load's inertia can carry it
past, or a driver can miss pulses as it is disabled.  **Re-home after an
E-stop, a comms loss, or a joint disable that happened during motion.**

### PIO blocks shared with QEI

On the Ethernet build, `PIO Stepgen` joints 1–4 use PIO0.  A 5th or later
`PIO Stepgen` takes PIO2 (then PIO1); the QEI program needs a whole PIO block,
so that block can no longer hold encoders.  Modules are created in config
order, so **list QEI modules before a 5th+ `PIO Stepgen`**; the boot log
reports which block each module got and any that could not be created.

## Board reset from LinuxCNC (RP23-SV-P)

The Pi can reboot the RP2350 through Pi GPIO25 → GP15 (`Reset Pin` module,
pull-down). The host component drives GPIO25 from the HAL pin
`remora.PRU-reset` every servo period.

- The board reboots on a **rising edge** (low → high). Holding the line high
  does nothing more, and a line already high at boot must go low first, so a
  stuck output cannot cause a reboot loop.
- The edge is latched, so a pulse of one servo period is enough.
- It works in **every state**, including when SPI comms are down. That is the
  main use: recovering a board whose link has stopped.
- Before rebooting, the board puts its outputs in the safe state.

The SPI sample HAL files (`linuxcnc-configs/remora-xyz.hal`,
`remora-xy-rp.hal`) assert `PRU-reset` when the user presses E-stop reset
while `remora.SPI-status` is false. With comms up, E-stop reset does not
reboot the board. After the reboot SPI-status comes back on its own once good
packets arrive; press E-stop reset again if LinuxCNC already gave up.

A reboot zeroes the board's step and encoder counts. **Re-home after a board
reboot.**

## Drive-enable interlock and hardware watchdog (RP23-SV-P, RP23-ST-P)

The servo drives are enabled only when **both** controllers agree. The
drive-enable opto LED's anode (SV-P drive enable; ST-P J302 drive enable) is
driven from Pi GPIO17 (LinuxCNC `hal_gpio`,
machine on) and its cathode is sunk by an N-MOSFET (e.g. 2N7002) whose gate is
driven by RP2354B GP2, with a 4.7k gate pull-down to GND. The FET (rather than
the LED cathode straight on GP2) keeps the drives off when the RP2354B is
unpowered: a dead GP2 would otherwise sink the LED current through its
protection diode. Either side can turn the drives off on its own:

| Failure | What drops drive enable |
| --- | --- |
| Pi, kernel or LinuxCNC hangs (GPIO17 stuck high) | RP2354B: no valid packet for 50 ms → safe state → GP2 released |
| RP2354B hangs, resets or faults | Pi: LinuxCNC sees comms loss (3 bad packets) → `motion.enable` false → GPIO17 low, ≈3–4 ms; a reset or watchdog timeout also releases GP2 |
| Machine off / `remora.board-enable` low | Both |

GP2 is an `Output Enable` module with `"Invert": "False", "Open Drain": "True"`:
driven high only while the board is running with a live host and
`remora.board-enable` set; otherwise it is an input and the gate pull-down
turns the FET and LED off — the same state as after a reset, a watchdog
timeout or with the RP2354B unpowered. (The 4.7k pull-down also holds the pin
low against RP2350 erratum E9.) `Output Enable` now starts every
pin at its disabled level (no glitch at boot).

**Hardware watchdog (all boards).** Once the threads run, the RP2350 watchdog
(500 ms, `Config::watchdogTimeoutMs`) is fed from Core 0's main loop, and only
if the servo thread and Core 1's comms loop have both run since the last feed.
A hang in any of the three resets the chip; the boot log then reports
`Last reset was a WATCHDOG TIMEOUT`. Deliberate reboots (Reset Pin, TFTP
upload) stop the feeding so their delay isn't extended; flash erases feed
before each sector. A watchdog reset zeroes step and encoder counts → re-home.

The interlock is a second layer, not the safety function: a **hardwired
E-stop circuit** (safety relay or contactor removing drive enable or drive
power, independent of both controllers) is required.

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

The PP2-E `config.txt` uses the AvidCNC gantry pin map (also
`linuxcnc-configs/avid-gantry-pp2e/pp2e-config.txt`):

- `PIO Stepgen` joints, 2.5 µs step / 5 µs dir setup: 0 X P1-2/3, 1 Y1 P1-4/5,
  2 Y2 P1-8/9, 3 Z P1-6/7, 4 A P1-14/16.
- Outputs: data bit 0 spindle on P2-14, 1 flood P2-17, 2 mist P2-16,
  3 spare P1-1, 4 spare P1-17. Spindle speed `PWM` on P2-1 (GP33), `SP[i]` 0,
  100 Hz (`"Period us": 10000`), `"Safe Duty": 0`.
- Inputs (all inverted for the 74LVC14, so bits follow the header level):
  0 E-stop P2-15, 1 X- P2-2, 2 Y- P2-4, 3 Y+ P2-5, 4 Z+ P2-6, 5 A- P2-3,
  6 Y2- P2-7, 7 probe P2-9, 8–17 spare (P1-10..13, P1-15, P2-8, P2-10..13).
- Output buffers enabled through GPIO26 only while the board is enabled.

Other machines: put a board config next to the machine's LinuxCNC config and
load it with `tools/make_config_uf2.py` or TFTP.  Check it against your wiring
and drivers before use.
