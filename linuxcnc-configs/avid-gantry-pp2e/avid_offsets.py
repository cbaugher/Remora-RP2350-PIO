"""Avid gantry FlexGUI screen: editable G54-G59 (Offsets tab) and tool table.

Started by avid_gantry_ui.py.

Work offsets.  LinuxCNC reports only the active system live; the others are
read from the parameter file (#5221-#5223 = G54 X Y Z, +20 per system).  It
writes that file when the interpreter synchs, so a synch is requested after
each MDI command or program.  An edit is sent as G10 L2 and then read back, so
the table always shows what LinuxCNC holds.

Tool table.  An edit changes only that word of the tool's line in the tool
table file, and LinuxCNC reloads the file.  Add or remove tools with Edit Tool
Table below it.

Values are kept in mm and shown in the units of avid_units.py.
"""
import math
import os
import re
import shutil
from functools import partial

import linuxcnc
from PyQt6.QtCore import Qt, QTimer
from PyQt6.QtGui import QBrush, QColor
from PyQt6.QtWidgets import (QAbstractItemView, QApplication, QHeaderView,
                             QTableWidgetItem)

from libflexgui import actions, dialogs

import avid_units as units

SYSTEMS = ('G54', 'G55', 'G56', 'G57', 'G58', 'G59')
AXES = ('X', 'Y', 'Z')
TOOL_COLS = ('T', 'Z', 'D', ';')     # tool number, length, diameter, description
MAX_VALUE = 10000.0                  # mm; anything larger is a typing mistake
MAX_DESCRIPTION = 60
ACTIVE = QBrush(QColor('#1f5f99'))
VALUE = Qt.ItemDataRole.UserRole     # what LinuxCNC holds, at full precision
EDIT = (QAbstractItemView.EditTrigger.DoubleClicked
        | QAbstractItemView.EditTrigger.EditKeyPressed)
WORD = r'(?<![A-Za-z]){}\s*([-+]?(?:\d+\.?\d*|\.\d+))'


def startup(parent):
    work, tools = parent.work_offsets_tw, parent.tool_table_tw
    parent.ofs_var_path = os.path.join(parent.config_directory, parent.var_file)
    parent.ofs_tool_path = os.path.join(parent.config_directory, parent.tool_table)
    parent.ofs_var_time = parent.ofs_tool_time = None
    parent.ofs_saved = {}
    parent.ofs_was_busy = False
    parent.ofs_units = None
    _read_saved(parent)

    stretch, fit = QHeaderView.ResizeMode.Stretch, QHeaderView.ResizeMode.ResizeToContents
    work.horizontalHeader().setSectionResizeMode(stretch)
    work.verticalHeader().setSectionResizeMode(stretch)
    tools.horizontalHeader().setSectionResizeMode(fit)
    tools.horizontalHeader().setSectionResizeMode(3, stretch)
    tools.verticalHeader().hide()

    for row in range(len(SYSTEMS)):
        for col in range(len(AXES)):
            work.setItem(row, col, _item('', number=True))
    work.itemChanged.connect(partial(_work_edited, parent))
    tools.itemChanged.connect(partial(_tool_edited, parent))
    parent.user_timer.timeout.connect(partial(update, parent))
    update(parent)


def _item(text, number=False, editable=True):
    item = QTableWidgetItem(text)
    if number:
        item.setTextAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
    if not editable:
        item.setFlags(item.flags() & ~Qt.ItemFlag.ItemIsEditable)
    return item


def _mtime(path):
    try:
        return os.stat(path).st_mtime_ns
    except OSError:
        return None


# --- when edits are allowed ------------------------------------------------

def _idle(parent):
    s = parent.status
    return (s.interp_state == linuxcnc.INTERP_IDLE
            and s.task_mode == linuxcnc.MODE_MANUAL and not parent.probing)


def _work_ok(parent):
    s = parent.status
    return (_idle(parent) and s.task_state == linuxcnc.STATE_ON
            and all(s.homed[:s.joints]))


def _lock(parent):
    for table, ok in ((parent.work_offsets_tw, _work_ok(parent)),
                      (parent.tool_table_tw, _idle(parent))):
        triggers = EDIT if ok else QAbstractItemView.EditTrigger.NoEditTriggers
        if table.editTriggers() != triggers:
            table.setEditTriggers(triggers)
    edit, locked = 'Double-click a value to change it.', 'Locked while the machine is running or probing.'
    idle = _idle(parent)
    work = 'Work offsets are locked until the machine is on and homed.' if idle else locked
    for label, note in ((parent.offsets_note_lb, edit if _work_ok(parent) else work),
                        (parent.tools_note_lb, edit if idle else locked)):
        if label.text() != note:
            label.setText(note)


# --- display ---------------------------------------------------------------

def _editing(table):
    focus = QApplication.focusWidget()
    return focus is not None and focus is not table and table.isAncestorOf(focus)


def update(parent):
    """Runs from FlexGUI's user timer; parent.status is polled by FlexGUI."""
    _lock(parent)

    # Have LinuxCNC save the offsets once an MDI command or program is done.
    if not _idle(parent):
        parent.ofs_was_busy = True
    elif parent.ofs_was_busy and _work_ok(parent):
        parent.ofs_was_busy = False
        parent.command.task_plan_synch()

    if parent.ofs_units != parent.av_units and not (
            _editing(parent.work_offsets_tw) or _editing(parent.tool_table_tw)):
        parent.ofs_units = parent.av_units
        _new_units(parent)
    if not _editing(parent.work_offsets_tw):
        _show_work(parent)
    if not _editing(parent.tool_table_tw):
        _show_tools(parent)


def _new_units(parent):
    """Forget what the cells show, so that every number is written again."""
    table = parent.work_offsets_tw
    table.blockSignals(True)
    for row in range(len(SYSTEMS)):
        for col in range(len(AXES)):
            table.item(row, col).setData(VALUE, None)
    table.blockSignals(False)
    parent.ofs_tool_time = None


def _read_saved(parent):
    stamp = _mtime(parent.ofs_var_path)
    if stamp is None or stamp == parent.ofs_var_time:
        return
    saved = {}
    with open(parent.ofs_var_path) as f:
        for line in f:
            words = line.split()
            if len(words) >= 2:
                try:
                    saved[int(words[0])] = float(words[1])
                except ValueError:
                    pass
    parent.ofs_saved, parent.ofs_var_time = saved, stamp


def _show_work(parent):
    _read_saved(parent)
    table = parent.work_offsets_tw
    active = parent.status.g5x_index - 1
    table.blockSignals(True)
    for row in range(len(SYSTEMS)):
        for col in range(len(AXES)):
            if row == active:
                value = parent.status.g5x_offset[col]
            else:
                value = parent.ofs_saved.get(5221 + 20 * row + col, 0.0)
            _set_number(parent, table.item(row, col), value)
            table.item(row, col).setBackground(ACTIVE if row == active else QBrush())
        # * marks the active system as well as the colour
        name = SYSTEMS[row] + (' *' if row == active else '')
        header = table.verticalHeaderItem(row)
        if header.text() != name:
            header.setText(name)
    table.blockSignals(False)


def _set_number(parent, item, value):
    if item.data(VALUE) != value:
        item.setData(VALUE, value)
        item.setText(units.text(parent, value))


def _show_tools(parent):
    stamp = (_mtime(parent.ofs_tool_path), parent.status.tool_in_spindle)
    if stamp[0] is None or stamp == parent.ofs_tool_time:
        return
    rows = []
    with open(parent.ofs_tool_path) as f:
        for line in f:
            tool = _parse_tool(line)
            if tool:
                rows.append(tool)
    table = parent.tool_table_tw
    table.blockSignals(True)
    table.setRowCount(len(rows))
    for row, (number, length, diameter, text) in enumerate(rows):
        items = (_item(str(number), number=True, editable=False),
                 _item('', number=True), _item('', number=True), _item(text))
        _set_number(parent, items[1], length)
        _set_number(parent, items[2], diameter)
        items[0].setData(VALUE, number)
        items[3].setData(VALUE, text)
        for col, item in enumerate(items):
            if number == parent.status.tool_in_spindle:
                item.setBackground(ACTIVE)
            table.setItem(row, col, item)
    table.blockSignals(False)
    parent.ofs_tool_time = stamp


def _parse_tool(line):
    words, _, text = line.partition(';')
    number = re.search(WORD.format('[Tt]'), words)
    if not number:
        return None
    length = re.search(WORD.format('[Zz]'), words)
    diameter = re.search(WORD.format('[Dd]'), words)
    return (int(float(number.group(1))),
            float(length.group(1)) if length else 0.0,
            float(diameter.group(1)) if diameter else 0.0,
            text.strip())


# --- edits -----------------------------------------------------------------

def _number(parent, text):
    """The typed value in mm, or None if it is not a sensible number."""
    try:
        value = float(text.strip()) * units.factor(parent)
    except ValueError:
        return None
    return value if math.isfinite(value) and abs(value) <= MAX_VALUE else None


def _revert(table, item, text):
    table.blockSignals(True)
    item.setText(text)
    table.blockSignals(False)


def _bad_number(parent, text):
    dialogs.error_msg_ok(parent, 'Offset Not Changed',
                         f'"{text}" is not a number that fits here '
                         f'(limit {MAX_VALUE / units.factor(parent):.0f} {units.name(parent)}).')


def _work_edited(parent, item):
    # Show the old value until LinuxCNC has taken the new one.  The rest waits
    # until the cell editor has closed.
    row, col, old, text = item.row(), item.column(), item.data(VALUE), item.text()
    _revert(parent.work_offsets_tw, item, units.text(parent, old))
    QTimer.singleShot(0, lambda: _apply_work(parent, row, col, old, text))


def _apply_work(parent, row, col, old, text):
    value = _number(parent, text)
    if value is None:
        _bad_number(parent, text)
        return
    name = f'{SYSTEMS[row]} {AXES[col]}'
    show = partial(units.text, parent)
    unit = units.name(parent)
    if not dialogs.warn_msg_yes_no(
            parent, 'Change Work Offset',
            f'Change {name} from {show(old)} to {show(value)} {unit}?',
            f'That is a move of {show(value - old, sign="+")} {unit} for every program that uses {SYSTEMS[row]}.'):
        return
    parent.status.poll()
    if not _work_ok(parent):
        dialogs.error_msg_ok(parent, 'Offset Not Changed',
                             'The machine must be on, homed and idle.')
        return
    # G10 takes program units: convert when G20 (inch) is active.
    program = value / 25.4 if 200 in parent.status.gcodes else value
    units.mdi(parent, f'G10 L2 P{row + 1} {AXES[col]}{program:.6f}')
    _show_work(parent)


def _tool_edited(parent, item):
    table = parent.tool_table_tw
    number = table.item(item.row(), 0).data(VALUE)
    col, old, text = item.column(), item.data(VALUE), item.text()
    _revert(table, item, old if col == 3 else units.text(parent, old))
    QTimer.singleShot(0, lambda: _apply_tool(parent, number, col, old, text))


def _apply_tool(parent, number, col, old, text):
    if col == 3:
        value = ' '.join(text.replace(';', ' ').split())[:MAX_DESCRIPTION]
    else:
        value = _number(parent, text)
        if value is None or (col == 2 and value < 0):
            _bad_number(parent, text)
            return
        name = 'length' if col == 1 else 'diameter'
        info = None
        if number == parent.status.tool_in_spindle:
            info = f'T{number} is in the spindle. Run G43 to use the new {name} now.' \
                if col == 1 else f'T{number} is in the spindle.'
        if not dialogs.warn_msg_yes_no(
                parent, 'Change Tool Table',
                f'Change T{number} {name} from {units.text(parent, old)} to '
                f'{units.text(parent, value)} {units.name(parent)}?', info):
            return
    parent.status.poll()
    if not _idle(parent):
        dialogs.error_msg_ok(parent, 'Tool Table Not Changed', 'The machine must be idle.')
        return
    try:
        _write_tool(parent.ofs_tool_path, number, TOOL_COLS[col], value)
    except OSError as err:
        dialogs.error_msg_ok(parent, 'Tool Table Not Changed', str(err))
        return
    actions.action_reload_tool_table(parent)
    _show_tools(parent)


def _write_tool(path, number, word, value):
    """Change one word on a tool's line; every other character stays as it was."""
    with open(path, newline='') as f:
        lines = f.readlines()
    for i, line in enumerate(lines):
        tool = _parse_tool(line)
        if not tool or tool[0] != number:
            continue
        body = line.rstrip('\r\n')
        end = line[len(body):]
        words, sep, text = body.partition(';')
        if word == ';':
            words, sep, text = words.rstrip() + ' ', ';', value
        else:
            new = f'{word}{value:+.4f}'
            words, found = re.subn(WORD.format(f'[{word}{word.lower()}]'), new, words, count=1)
            if not found:
                words = f'{words.rstrip()} {new} '
        lines[i] = words + sep + text + end
        break
    tmp = path + '.tmp'
    with open(tmp, 'w', newline='') as f:
        f.writelines(lines)
    shutil.copymode(path, tmp)
    os.replace(tmp, path)
