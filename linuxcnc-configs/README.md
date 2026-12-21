# LinuxCNC configs

One starter config per RasPiCNC board, for LinuxCNC 2.9 (`axis` GUI, mm,
1 ms servo thread). Each folder holds the INI, the HAL file, a post-GUI HAL
file and a tool table. The HAL files match the board's default firmware
config in `boards/<board>/config.txt`. If you change one, change the other.

| Folder | Board | Host component | Joints |
| --- | --- | --- | --- |
| `RP23-SV-P/` | Servo board, Pi HAT | `remora-spi` | X Y Z A B analog servo, PID in LinuxCNC |
| `RP23-ST-P/` | Stepper board, Pi HAT | `remora-spi` | X Y Z A (PIO, 198 kHz) + B (software, 20 kHz) |
| `RP23-PP2-E/` | Ethernet board, any PC | `remora-eth-3.0` | Gantry X Y Y Z (PIO, 198 kHz); A on P1-14/16 in the board config |

The files at this level (`remora-xyz.*`, `remora-xy-*`) are the older generic
test configs.

Machine-specific configs (with their own board config):

| Folder | Machine | Board |
| --- | --- | --- |
| `avid-gantry-pp2e/` | AvidCNC 3-axis gantry, dual-motor Y with squaring | RP23-PP2-E |

**All machine values are placeholders:** scales, travel, speeds,
accelerations, PID gains, spindle speed scaling. Set them before first motion.

## Install

1. Build and install the host component on the LinuxCNC machine:
   `sudo halcompile --install linuxcnc-remora-spi/remora-spi.c` (Pi HAT boards)
   or `sudo halcompile --install remora-eth/remora-eth-3.0.c` (PP2-E).
2. Copy the board folder to `~/linuxcnc/configs/` and start
   `linuxcnc ~/linuxcnc/configs/RP23-xx-x/rp23-xx-x.ini`.
3. Pi 4: pin the core clock (`core_freq_min=500` in `/boot/firmware/config.txt`)
   so the SPI clock stays at about 12 MHz.

`tests/check_hal_configs.py` checks the INI/HAL/board-config set without
LinuxCNC: INI keys, pin names, function names, signal writers and board slots.

## Behaviour common to the configs

- **E-stop:** LinuxCNC can leave E-stop only while comms are up and the
  E-stop loop is closed (normally closed loop).
- **Board outputs** (step/dir, PWM, digital outputs) stay in the board's safe
  state until the machine is on (`motion.motion-enabled` → `remora.board-enable`).
- **Limits** are normally closed and double as home switches. An unwired
  limit input reads as tripped. Wire it or delete its `net` lines. Rotary
  A/B limits are commented out.
- **Re-home** after an E-stop, comms loss, joint disable during motion or a
  board reboot.
- **Board reboot (SV-P, ST-P):** pressing E-stop reset while comms are down
  pulses `remora.PRU-reset` (Pi GPIO25 → GP15) and reboots the board.

## RP23-SV-P

- Servo loop: `joint.N.motor-pos-cmd` → `pid` (volts) → `scale` → duty % →
  `remora.SP.N`; feedback from `remora.encoder.N.position`.
  `OUTPUT_SCALE` = 4.717 %/V (±10 V mode) or 9.43 (±5 V); `OUTPUT_OFFSET` =
  50 % plus the axis null measured with the drive disabled. Tune each axis
  with the motor uncoupled first.
- Homing finishes on the encoder index (`HOME_USE_INDEX = YES`).
- Spindle: `[SPINDLE_0]DUTY_PER_RPM` = 100 / max rpm × 10 / 10.2; encoder 5
  gives `spindle.0.revs` / `speed-in` / index for threading and rigid tapping.
- Pi outputs via `hal_gpio` (board V1.0 map): drive enable (GPIO17) =
  machine on, coolant (GPIO14) = flood, AUX1 (GPIO22), AUX2 (13), AUX3 (26),
  AUX4 (27), AUX5 (23) and the isolated output J49 (GPIO12) = `M64/M65 P0–P5`.
- Pendant (V1.0): MPG wheel on the MPG connector (encoder 6); axis selector
  J66 (X/Y/Z/4/5/6 → Pi GPIO21/20/19/16/6/5) and step selector J67
  (×1/×10/×100/Enable → GPIO7/24/18/4) read by `hal_gpio` (`-in-not`, the
  opto pulls the line low). The wheel jogs the selected axis only while
  Enable is held; step sizes are `[MPG]STEP_X1/X10/X100` (and
  `ANGULAR_STEP_*` for A/B). The 6th axis position is read but unused.
- **Pi boot config** (`RP23-SV-P/pi-boot-config.txt`): `enable_uart=0`
  (coolant is on the UART TX pin), `dtoverlay=spi0-1cs` if kernel SPI is on
  (GPIO7 is a pendant input), and the pendant pull-ups
  `gpio=4,5,6,7,16,18,19,20,21,24=ip,pu`. The Pi 4 SPI code in `remora-spi`
  no longer switches GPIO7 to SPI CE1.
- Hardware rev 11+: the J48 PWM output mirrors the spindle PWM (SP.5); there is
  no separate AUX PWM.
- Axis fault input = `amp-fault-in` on all joints (input on = fault; use
  `.not` for normally closed alarms in series).

## RP23-ST-P

- Firmware profile `boards/RP23-ST-P`. On SPI builds the SPI slave uses PIO0,
  so PIO2 holds four PIO Stepgens (X Y Z A) and PIO1 the two encoders
  (spindle, MPG). Joint 4 (B) is a software Stepgen: **20 kHz max**.
- Step/dir enable pins (J1–J5 pin 3) are low while the joint is enabled.
- Spindle PWM drives both the 0–10 V output (J402) and the open-collector
  PWM (J401.1) at one frequency, with 8 mA drive (`"Drive mA": 8`).
  `DUTY_PER_RPM` = 100 / max rpm. Calibrate against the VFD, J403 selects 0–5 / 0–10 V.
- Axis fault: mode 1 (normally open, parallel) by default. Mode 2 (series,
  normally closed) → use `remora.input.05.not`.
- AUX3 is Pi GPIO4, which has a pull-up during Pi boot.

## RP23-PP2-E

- Default port use is the AvidCNC gantry map (board default since 2026-12-21;
  each other machine gets its own config folder with its own board config):
  - P1-2/3 X, P1-4/5 Y1, P1-8/9 Y2, P1-6/7 Z, P1-14/16 A (step/dir, PIO Stepgen).
  - Outputs: P2-14 spindle on, P2-17 flood, P2-16 mist, P2-1 spindle speed
    PWM (100 Hz, `SP.0`), P1-1 / P1-17 spare (`M64/M65 P0–P1`).
  - Inputs: P2-15 E-stop (NC to GND), P2-2 X-, P2-4 Y-, P2-5 Y+, P2-6 Z+,
    P2-3 A-, P2-7 Y2- (limit/home), P2-9 probe; P1-10..13, P1-15, P2-8,
    P2-10..13 spare.
- The starter config is a gantry (`trivkins coordinates=XYYZ`, synchronized Y
  homing for squaring). For a single-motor Y, delete joint 2 from the board
  config, renumber Z to joint 2 and use `coordinates=XYZ` with 3 joints.
- Inputs follow the header level (`input.NN` true while the pin is high or
  open). Sensors that pull low when tripped use the `.not` pin.
- Spindle speed: duty = (rpm − min) × 100 / (max − min) via `scale`
  (`[SPINDLE_0]DUTY_PER_RPM`, `DUTY_OFFSET`), forced to 0 % while the spindle
  is off. Set the PWM frequency with `"Period us"` in the board config.
