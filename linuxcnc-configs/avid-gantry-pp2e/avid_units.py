"""mm or inch for the whole Avid gantry FlexGUI screen.

The loaded program decides: its first G20 or G21.  With no program loaded, or a
program that has neither, the screen is in mm.

LinuxCNC's own G20/G21 state is kept the same, by sending G20 or G21 when a
program is loaded, after a program has run, and after homing.  So MDI commands
and Set X/Y/Z use the units shown on the screen.  G20 or G21 typed in the MDI
line also switches the screen, until the next program is loaded or run.

Everything is kept in mm (the machine units) and converted for display only.
"""
import math
import os
import re
from functools import partial

import linuxcnc
from PyQt6.QtCore import QTimer

MM, IN = 'MM', 'IN'          # same names as FlexGUI's program_units
INCH = 25.4

# Jog steps in inch mode; the mm steps are [FLEXGUI]JOG_INCREMENTS.
INCH_STEPS = (0.5, 0.1, 0.01, 0.001)

# Number boxes: decimals and arrow step in inch mode.  The mm ones, the range
# and the suffix are the values set in avid-gantry.ui.
INCH_BOXES = {
    'plate_thickness_dsb': (4, 0.001), 'plate_search_dist_dsb': (2, 0.1),
    'plate_search_feed_dsb': (1, 1.0), 'plate_latch_feed_dsb': (2, 0.1),
    'plate_retract_dsb': (3, 0.01),
    'sq_w_dsb': (3, 0.1), 'sq_h_dsb': (3, 0.1), 'sq_da_dsb': (3, 0.001),
    'sq_db_dsb': (3, 0.001), 'sq_l_dsb': (2, 0.1),
}
# Touch plate settings and their parameters (used by touch_plate_z.ngc, in mm)
SETTINGS = {'plate_thickness_dsb': 3000, 'plate_search_dist_dsb': 3001,
            'plate_search_feed_dsb': 3002, 'plate_latch_feed_dsb': 3003,
            'plate_retract_dsb': 3004}


# --- conversion helpers, also used by the other modules --------------------

def factor(parent):
    """mm per displayed unit."""
    return INCH if parent.av_units == IN else 1.0


def name(parent):
    return 'inch' if parent.av_units == IN else 'mm'


def text(parent, mm, sign=''):
    """A length in mm as text in the displayed units, without the unit."""
    return f'{mm / factor(parent):{sign}.{4 if parent.av_units == IN else 3}f}'


def program_units(path):
    """MM or IN from the first G20/G21 in the file, None if it has neither."""
    try:
        with open(path, errors='replace') as f:
            for line in f:
                code = re.sub(r'\([^)]*\)|;.*|<[^>]*>|\s', '', line).upper()
                m = re.search(r'(?<![A-Z])G0*2([01])(?![\d.])', code)
                if m:
                    return IN if m.group(1) == '0' else MM
    except OSError:
        pass
    return None


# --- machine state ---------------------------------------------------------

def ready(parent):
    s = parent.status
    return s.task_state == linuxcnc.STATE_ON and all(s.homed[:s.joints])


def idle(parent):
    s = parent.status
    return s.interp_state == linuxcnc.INTERP_IDLE and s.task_mode == linuxcnc.MODE_MANUAL


def mdi(parent, command):
    """Run one MDI command that does not move, save parameters, back to manual."""
    c = parent.command
    c.mode(linuxcnc.MODE_MDI)
    c.wait_complete()
    c.mdi(command)
    c.wait_complete()
    c.task_plan_synch()
    c.wait_complete()
    c.mode(linuxcnc.MODE_MANUAL)
    c.wait_complete()
    parent.status.poll()


def _modal(parent):
    return IN if 200 in parent.status.gcodes else MM


# --- startup and timer -----------------------------------------------------

def startup(parent):
    parent.av_units = MM
    parent.av_file = None          # (path, time) of the program last looked at
    parent.av_file_units = MM
    parent.av_sync = True          # G20/G21 still has to be sent
    parent.av_tries = 0
    parent.av_ran = False
    parent.av_edits = {}           # touch plate settings typed but not saved

    parent.av_boxes = {}
    for box_name in INCH_BOXES:
        box = getattr(parent, box_name)
        parent.av_boxes[box_name] = {
            'mm': box.value(), 'low': box.minimum(), 'high': box.maximum(),
            'decimals': box.decimals(), 'step': box.singleStep(), 'suffix': box.suffix()}
        box.setKeyboardTracking(False)
        box.valueChanged.connect(partial(_box_changed, parent, box_name))
    parent.av_save = QTimer()
    parent.av_save.setSingleShot(True)
    parent.av_save.timeout.connect(partial(save_settings, parent))
    # Save a setting typed just before the button is pressed
    parent.probe_z_plate_pb.pressed.connect(partial(save_settings, parent))

    # Never take a typed position in units other than those on the screen
    for axis in 'xyz':
        getattr(parent, f'touchoff_pb_{axis}').pressed.connect(partial(_before_touchoff, parent))

    combo = parent.jog_modes_cb
    mm_steps = [(combo.itemText(i), combo.itemData(i)) for i in range(combo.count())]
    parent.av_steps = {MM: mm_steps,
                       IN: mm_steps[:1] + [(f'{s:g} in', s * INCH) for s in INCH_STEPS]}
    _setup_jog(parent)
    update(parent)
    _show(parent)


def update(parent):
    """Runs first on each tick of the user timer."""
    stamp = _file_stamp(parent)
    if stamp != parent.av_file:
        parent.av_file = stamp
        parent.av_file_units = (program_units(stamp[0]) if stamp else None) or MM
        _want_program_units(parent)

    if not ready(parent):
        parent.av_sync = True             # LinuxCNC may have reset: check again
        parent.av_tries = 0
        _set(parent, parent.av_file_units)
    elif not idle(parent):
        parent.av_ran |= parent.status.task_mode == linuxcnc.MODE_AUTO
    else:
        if parent.av_ran:
            parent.av_ran = False
            _want_program_units(parent)
        if parent.av_sync:
            _sync(parent)
        else:
            _set(parent, _modal(parent))  # G20/G21 typed in MDI

    parent.program_units = parent.av_units   # FlexGUI's position display and plot
    _show_settings(parent)


def _file_stamp(parent):
    try:
        return parent.loaded_file, os.stat(parent.loaded_file).st_mtime_ns
    except (OSError, TypeError):
        return None


def _want_program_units(parent):
    parent.av_sync = True
    parent.av_tries = 0
    _set(parent, parent.av_file_units)


def _sync(parent):
    """Bring LinuxCNC's G20/G21 to the units on the screen."""
    if _modal(parent) == parent.av_units:
        parent.av_sync = False
    elif parent.av_tries >= 3:
        parent.av_sync = False            # refused: show what LinuxCNC uses
    elif parent.status.inpos and abs(parent.status.current_vel) < 1e-6:
        parent.av_tries += 1
        mdi(parent, 'G20' if parent.av_units == IN else 'G21')


def _before_touchoff(parent):
    parent.status.poll()
    if ready(parent) and idle(parent) and _modal(parent) != parent.av_units:
        mdi(parent, 'G20' if parent.av_units == IN else 'G21')


def _set(parent, units):
    if units != parent.av_units:
        old, parent.av_units = parent.av_units, units
        _show(parent, old)


# --- display ---------------------------------------------------------------

def _show(parent, old=None):
    unit = name(parent)
    parent.dro_gb.setTitle(f'Position ({unit})')
    parent.work_offsets_gb.setTitle(f'Work offsets ({unit})')
    parent.tool_table_gb.setTitle(f'Tool table ({unit})')
    parent.label_35.setText(f'Value ({unit})')
    parent.mdi_command_le.setPlaceholderText(f'MDI command ({unit})')
    for box_name in parent.av_boxes:
        _show_box(parent, box_name)
    _show_jog(parent, old)
    parent.sq_result_lb.setText('')       # was in the old units


def _show_box(parent, box_name):
    box, b = getattr(parent, box_name), parent.av_boxes[box_name]
    f = factor(parent)
    decimals, step = INCH_BOXES[box_name] if f != 1.0 else (b['decimals'], b['step'])
    scale = 10 ** decimals
    box.blockSignals(True)
    box.setDecimals(decimals)
    # round the limits inwards, so a value at a limit is still accepted
    box.setRange(math.ceil(b['low'] / f * scale - 1e-6) / scale,
                 math.floor(b['high'] / f * scale + 1e-6) / scale)
    box.setSingleStep(step)
    box.setSuffix(b['suffix'].replace('mm', 'in') if f != 1.0 else b['suffix'])
    box.setValue(b['mm'] / f)
    box.blockSignals(False)


def box_mm(parent, box_name):
    return parent.av_boxes[box_name]['mm']


def _box_changed(parent, box_name, value):
    parent.av_boxes[box_name]['mm'] = value * factor(parent)
    if box_name in SETTINGS:
        parent.av_edits[box_name] = value * factor(parent)
        parent.av_save.start(400)         # one save for several arrow clicks


# --- touch plate settings --------------------------------------------------

def save_settings(parent):
    parent.av_save.stop()
    edits, parent.av_edits = parent.av_edits, {}
    parent.status.poll()
    if edits and ready(parent) and idle(parent):
        for box_name, mm in edits.items():
            mdi(parent, f'#{SETTINGS[box_name]}={mm:.6f}')
            parent.ofs_saved[SETTINGS[box_name]] = mm   # until the file is read again


def _show_settings(parent):
    """Boxes follow linuxcnc.var; avid_offsets reads the file."""
    allowed = ready(parent) and idle(parent)
    for box_name, number in SETTINGS.items():
        box = getattr(parent, box_name)
        saved = parent.ofs_saved.get(number)
        box.setEnabled(allowed and saved is not None)
        if (saved is not None and not parent.av_edits and not box.hasFocus()
                and abs(saved - box_mm(parent, box_name)) > 1e-6):
            parent.av_boxes[box_name]['mm'] = saved
            _show_box(parent, box_name)


# --- jog speed and step ----------------------------------------------------

def _setup_jog(parent):
    parent.av_presets = []
    for child in parent.child_names:
        m = re.fullmatch(r'speed_set_(\d+)', child)
        if m:
            button = getattr(parent, child)
            mm = int(m.group(1))
            inch = float(button.property('inch_speed') or round(mm / INCH))
            preset = {'button': button, 'label': button.text().split()[0],
                      MM: (mm, mm), IN: (round(inch * INCH), inch)}
            button.clicked.connect(partial(_choose_speed, parent, preset))
            parent.av_presets.append(preset)
    # after FlexGUI's own handler, which always writes MM/min
    parent.jog_vel_sl.valueChanged.connect(lambda _value: _show_speed(parent))


def _choose_speed(parent, preset, _checked=False):
    parent.jog_vel_sl.setValue(preset[parent.av_units][0])
    _show_speed(parent)


def _show_speed(parent):
    speed = parent.jog_vel_sl.value()
    if parent.av_units == IN:
        parent.jog_vel_lb.setText(f'{speed / INCH:.1f} in/min')
    else:
        parent.jog_vel_lb.setText(f'{speed} mm/min')
    for preset in parent.av_presets:      # light the button that matches
        preset['button'].setChecked(preset[parent.av_units][0] == speed)


def _show_jog(parent, old):
    units, slider = parent.av_units, parent.jog_vel_sl
    chosen = [p for p in parent.av_presets if old and p[old][0] == slider.value()]
    for preset in parent.av_presets:
        shown = preset[units][1]
        preset['button'].setText(f'{preset["label"]} {shown:g}')
        preset['button'].setToolTip(f'Set the jog speed to {shown:g} {"in" if units == IN else "mm"}/min')
    if chosen:                            # stay on Slow, Medium or Fast
        slider.setValue(chosen[0][units][0])
    _show_speed(parent)

    combo = parent.jog_modes_cb
    row = combo.currentIndex()
    combo.blockSignals(True)
    combo.clear()
    for label, mm in parent.av_steps[units]:
        combo.addItem(label, mm)
    # Same place in the list; Continuous if the other list is shorter
    combo.setCurrentIndex(row if 0 <= row < combo.count() else 0)
    combo.blockSignals(False)
