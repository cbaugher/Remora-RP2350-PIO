# AvidCNC gantry router on the RP23-PP2-E

Machine config for a 3-axis AvidCNC gantry driven by a RasPiCNC RP23-PP2-E
over Ethernet. LinuxCNC 2.9, FlexGUI operator screen (see "Operator screen").

| File | What it is |
| --- | --- |
| `pp2e-config.txt` | Board config (JSON) for the PP2-E firmware `remora_rp23_pp2_e.uf2`. Same pin map as the firmware's built-in default, so loading it is optional |
| `avid-gantry.ini` | LinuxCNC INI (placeholder machine values) |
| `avid-gantry.hal` | LinuxCNC HAL |
| `avid-gantry.ui` | FlexGUI screen (Qt Designer file; edit it in Qt Designer) |
| `avid-gantry.qss` | Screen stylesheet (dark) |
| `avid_gantry_ui.py` | FlexGUI user module: gantry status, squareness calculator, XYYZ jog fix |
| `custom_postgui.hal` | Connects the screen's indicator pins (`flexhal.*`) to the machine signals |
| `subroutines/touch_plate_z.ngc` | Touch-plate Z routine `o<touch_plate_z>` |
| `linuxcnc.var` | Starter parameter file with the touch-plate settings #3000–#3004 |
| `tool.tbl` | Example tool table |
| `avid_offsets.py` | Editable work offsets and tool table |
| `avid_units.py` | mm or inch screen, following the loaded program; jog speed presets |
| `arrow_up.png`, `arrow_down.png` | Number box arrows, used by `avid_gantry_ui.py` |

## Pin map

| Pin | Function | Firmware | LinuxCNC |
| --- | --- | --- | --- |
| P1-2 / P1-3 | X step / dir | PIO Stepgen joint 0 | joint.0 (X) |
| P1-4 / P1-5 | Y step / dir (Y1) | PIO Stepgen joint 1 | joint.1 (Y) |
| P1-8 / P1-9 | B step / dir (Y2, gantry second motor) | PIO Stepgen joint 2 | joint.2 (Y) |
| P1-6 / P1-7 | Z step / dir | PIO Stepgen joint 3 | joint.3 (Z) |
| P1-14 / P1-16 | A step / dir (not fitted) | PIO Stepgen joint 4 | not used |
| P2-14 | Spindle on/off | output 0 | `spindle.0.on` |
| P2-17 | Flood coolant | output 1 | `iocontrol.0.coolant-flood` (M8) |
| P2-16 | Mist coolant | output 2 | `iocontrol.0.coolant-mist` (M7) |
| P2-1 | Spindle speed PWM, 100 Hz | PWM, SP 0 | `spindle.0.speed-out-abs` → duty |
| P1-1, P1-17 | Spare outputs | outputs 3–4 | M64/M65 P0–P1 |
| P2-15 | E-stop (NC to GND) | input 0 | E-stop chain |
| P2-2 | X- limit + home | input 1 | joint.0 neg limit, home |
| P2-4 | Y- limit + home (Y1) | input 2 | joint.1 neg limit, home |
| P2-5 | Y+ limit | input 3 | joint.1 and joint.2 pos limit |
| P2-6 | Z+ limit + home | input 4 | joint.3 pos limit, home |
| P2-3 | A- limit + home (not fitted) | input 5 | not used |
| P2-7 | B- limit + home (Y2) | input 6 | joint.2 neg limit, home |
| P2-9 | Probe (NO to GND) | input 7 | `motion.probe-input` |
| P1-10..13, P1-15, P2-8, P2-10..13 | Spare inputs | inputs 8–17 | free |

No drive-enable output is assigned: the drives stay enabled whenever they
have power. Step/dir stay in the safe state (outputs off) until the machine
is on, and go safe on E-stop or comms loss.

## Sensors and switches

- Inputs read the header level. Each input is pulled up to +5 V on the board;
  `remora.input.NN` is true while the pin is high.
- Prox sensors are **NPN normally open**: they pull the input low when they
  see the target, so the HAL uses `remora.input.NN.not` as "tripped". For NPN
  normally-closed sensors, drop the `.not` on the limit lines. PNP sensors
  need a divider or an NPN interface, not a direct connection.
- NPN sensors run from their own 12–24 V supply. Their output is open
  collector, so the board's 5 V pull-up is fine. Tie the sensor supply's 0 V
  to the board GND (DB25 pins 18–25).
- A normally-open sensor fails unsafe: a broken wire reads "not tripped".
  Check every limit with halshow before the first homing.
- E-stop is normally closed to GND (fail-safe). The probe is normally open to GND.

## Homing and gantry squaring

- Sequence: Z homes first (positive, Z+), then X (negative, X-), then both
  Y motors together (negative). `HOME_SEQUENCE = -2` on joints 1 and 2 makes
  them home synchronized, and each motor stops on its own switch (Y- or B-),
  which squares the gantry.
- `HOME_OFFSET` is the switch position, 3 mm outside the travel. After homing
  each joint moves to `HOME` (0) and clears the sensor. Fine-tune squareness
  with joint 2's `HOME_OFFSET`.
- Y1 and Y2 must keep identical `SCALE`, speed and acceleration. If one Y
  motor runs backwards, make that joint's `SCALE` negative.

## Install

1. Firmware: `remora_rp23_pp2_e.uf2` (board profile `RP23-PP2-E`).
2. Board config, over USB: `python3 tools/make_config_uf2.py
   linuxcnc-configs/avid-gantry-pp2e/pp2e-config.txt --board RP23-PP2-E`,
   then copy `config.uf2` to the board in BOOTSEL. Over Ethernet:
   `python3 remora-config/pack_config.py pp2e-config.txt` and
   `tftp 10.10.10.10 -m binary -c put config_packed.bin`.
3. Host: `sudo halcompile --install remora-eth/remora-eth-3.0.c`. Give the
   PC's network port a static address on 10.10.10.x. If the board uses
   another address, add `board_ip=...` to the `loadrt remora-eth-3.0` line.
4. FlexGUI (2.1 or later, Qt6): `sudo apt install flexgui` after adding its
   apt repository (https://gnipsel.com/linuxcnc/flexgui/install.html), or the
   `.deb` from https://github.com/jethornton/flexgui/releases.
5. Copy this folder to `~/linuxcnc/configs/` and run `linuxcnc avid-gantry.ini`.
   If the folder already has a `linuxcnc.var` (work offsets), don't overwrite
   it: add the five `3000`–`3004` lines from this one to it instead. FlexGUI
   refuses to start the touch-plate settings without them.

## Operator screen (FlexGUI)

Layout for a monitor and mouse: top bar (E-stop, power, Home All, file,
cycle start / hold / stop, state, PP2-E link and E-stop loop lamps), left
column (work and machine DRO with Zero and Home buttons, jog, spindle and
coolant, overrides), centre (tool path plot and G-code), and tabs on the
right. The left column needs a window about 1,000 px tall (a 1080p monitor).

The spindle and coolant panel stays visible whichever tab is open: on (CW
only, reverse disabled), off, relay lamp, speed 1,000–25,000 rpm with presets,
programmed and overridden speed, the PWM duty going to the VFD (for
calibrating `DUTY_PER_RPM`), flood and mist.

LEDs: grey = inactive, green = good or active, amber = home switch tripped or
motor not homed, red = fault (no PP2-E link, E-stop loop open, Y+ limit).

Units: the screen is in mm until a program is loaded, then in the units of
that program (its first G20 or G21; mm if it has neither). This covers the
position display, plot, offsets, tool table, touch plate, gantry values, and
jog speed and steps. When the machine is on, homed and idle, the screen also
sends G20 or G21 to LinuxCNC so that MDI commands and Set X/Y/Z use the units
shown, and does so again after each program. G20 or G21 typed in MDI switches
the screen until the next program is loaded or run. The INI, `tool.tbl` and
`linuxcnc.var` always stay in mm. Changing units keeps the jog step's place in
the list, not its size (1 mm becomes 0.1 in), so check it before you jog.

Tabs:

- **Tools & Touch Plate**, tool part: tool in spindle, change tool, and the tool
  table (length, diameter, description; the tool in the spindle is
  highlighted). Double-click a value to change it; numbers ask for
  confirmation first. The table can be edited whenever the machine is idle, and
  the edit goes to `tool.tbl`. A new length for the tool in the spindle applies
  after the next `G43`. Edit Tool Table adds or removes tools. M6 opens
  FlexGUI's built-in manual tool change prompt (`MANUAL_TOOL_CHANGE = True`; it
  wires `iocontrol.0.tool-*` itself, so don't load `hal_manualtoolchange`).
  Touch off Z on the plate after each change.
- **Tools & Touch Plate**, plate part: Enable Probing (also blocks the spindle and MDI), a
  Plate contact LED for testing the clip, the plate settings (thickness,
  search distance, search and latch feed, retract; stored in `linuxcnc.var`)
  and Touch Off Z. The routine searches down, backs off 2 mm, re-touches at
  the latch feed, sets Z so the contact point equals the plate thickness
  (overshoot after the trip is subtracted, from `#5063`), and retracts.
  `G38.2` stops with an error if the plate is already touching or no contact
  is made within the search distance. Keep the latch feed low (≤ 50 mm/min):
  the probe input reaches LinuxCNC through the 1 kHz servo thread, so the
  trip is recorded within about 1–3 ms.
- **Offsets**: G54–G59 with their X, Y and Z values (the active one is
  highlighted), and the G54–G59 and Set X/Y/Z buttons. Double-click a value to
  change it; it asks for confirmation first. Work offsets can be edited when
  the machine is on, homed and idle (they are sent as `G10 L2`). `linuxcnc.var`
  and `tool.tbl` stay in mm when the screen shows inch.
- **MDI & Messages**: MDI line and history, errors, information, Show HAL / HAL
  Meter / HAL Scope.
- **Gantry**: lamps for X-, Z+, Y1-, Y2- and Y+ switches and for Y1/Y2
  homed; Y1/Y2 following error; both `HOME_OFFSET`s from the INI; the
  racking the last Home corrected (from `joint.N.motor-offset`, which counts
  from the PP2-E power-up: Y2 ahead or behind Y1 at that time); and a
  squareness calculator. Cut a W × H rectangle, measure diagonal A (X min,
  Y min to X max, Y max) and B (X max, Y min to X min, Y max), enter the Y1
  to Y2 drive spacing and which side Y2 is on. It gives the skew and the new
  `[JOINT_2] HOME_OFFSET` (a larger value moves Y2 back toward its switch).
  Edit the INI, restart, home and cut again to confirm.

Jogging: buttons or Ctrl + arrows (X/Y) and Ctrl + PgUp/PgDn (Z), Shift for
fast; Ctrl + number picks the step. Slow, Medium and Fast set the jog speed
to 300, 1,500 and 6,000 mm/min (12, 60 and 240 in/min in inch), and the slider
sets anything up to 15,240 mm/min. To change a preset, edit the number at the
end of its object name (`speed_set_1500`) and its `inch_speed` property in Qt
Designer. Y can't be jogged before homing:
LinuxCNC refuses joint-mode jogs on joints with a negative `HOME_SEQUENCE`,
so the two Y motors only jog together after Home All. FlexGUI maps axis
letters to joints by counting unique letters, which sends Z jogs to joint 2
(Y2) on an XYYZ machine; `avid_gantry_ui.py` rebuilds the map from
`coordinates=XYYZ` so Z (joint 3) and X jog before homing. Don't add
FlexGUI's Machine > Homing menu: it has the same joint numbering issue.

To change the screen, open `avid-gantry.ui` in Qt Designer (`designer6`).
FlexGUI finds widgets by object name and dynamic properties; see
https://gnipsel.com/linuxcnc/flexgui/. To go back to AXIS, see the comment
above `[DISPLAY]` in the INI.

## Machine values

Units mm. `SCALE` 80.203937 steps/mm on X and both Y motors, 200 on Z (and
on A when fitted). Travel X 0–1552, Y 0–3150, Z −300–0 (Z zero at the top,
where it homes). X/Y 15,240 mm/min (254 mm/s) at 1,000 mm/s²; Z 5,080 mm/min
(84.667 mm/s) at 762 mm/s²; `STEPGEN_MAXACCEL` 25 % above. Peak step rates
20.4 kHz (X/Y) and 16.9 kHz (Z), well under the 198 kHz limit. Homing search
and final move at 20 % of max speed (X/Y 50.8 mm/s, Z 16.933 mm/s), latch
at 1 mm/s. Step timing 2.5 µs step / 5 µs DIR setup (fine for the drives).

Spindle: on/off on P2-14, speed PWM on P2-1 at 100 Hz (5 V from the '541),
0 % duty = 0 rpm and 100 % = 25,000 rpm (linear). The minimum recommended
speed is 1,000 rpm. The HAL file holds a running spindle between `MIN_RPM` and
`MAX_RPM` (`spindle_limit`), so a lower S word runs at 1,000 rpm even though
the screen shows the lower number. Don't add LinuxCNC's `MIN_FORWARD_VELOCITY`
or `MAX_FORWARD_VELOCITY`: FlexGUI shows an error at every start when it finds
them. The duty is forced to 0 %
while the spindle is off, and the board drops it to 0 % on E-stop or comms
loss.

## Still to fill in

- Plate thickness: measure the plate and set it on the Tools & Touch Plate tab.
- Y2 side and drive spacing for the squareness calculator (Gantry tab).
- `spindle.0.at-speed` is tied true, so a program starts cutting as soon as
  M3 is sent. Add a G4 dwell after M3 in the post, or a `timedelay` on
  at-speed, to cover the VFD's spin-up.
- A: add a joint for remora joint 4 (`SCALE` 200) and the A- home input when it is fitted.
