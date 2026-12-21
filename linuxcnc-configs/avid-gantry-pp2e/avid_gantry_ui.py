"""FlexGUI user module for the Avid gantry on the RP23-PP2-E.

Loaded by [FLEXGUI] IMPORT_PYTHON = avid_gantry_ui.  FlexGUI calls startup(parent).

1. Joint jog map fix for XYYZ gantries.  FlexGUI maps axis letters to joints by
   counting unique letters (X=0, Y=1, Z=2), but here Z is joint 3 (joint 2 is
   Y2).  Before homing (joint-mode jogging) Z+/Z- would ask for joint 2, which
   LinuxCNC refuses.  The map is rebuilt from [KINS]KINEMATICS coordinates=.
2. Gantry status: INI HOME_OFFSET of Y1/Y2 and the racking that the last
   homing corrected, from joint.N.motor-offset.
3. Squareness calculator from the diagonals of a test-cut rectangle.
"""
import re
from functools import partial

import hal


def startup(parent):
    _fix_joint_map(parent)

    ini = parent.inifile
    parent.sq_ho = []
    for j in (1, 2):
        try:
            parent.sq_ho.append(float(ini.find(f'JOINT_{j}', 'HOME_OFFSET') or 0.0))
        except ValueError:
            parent.sq_ho.append(0.0)
    parent.sq_ho1_lb.setText(f'{parent.sq_ho[0]:.3f}')
    parent.sq_ho2_lb.setText(f'{parent.sq_ho[1]:.3f}')

    parent.sq_side_cb.clear()
    parent.sq_side_cb.addItem('X max side (right)', 1)
    parent.sq_side_cb.addItem('X min side (left)', -1)
    parent.sq_calc_pb.clicked.connect(partial(calc_square, parent))

    parent.user_timer.timeout.connect(partial(update_gantry, parent))
    parent.user_timer.start(250)


def _fix_joint_map(parent):
    kins = parent.inifile.find('KINS', 'KINEMATICS') or ''
    m = re.search(r'coordinates=([A-Za-z]+)', kins)
    if not m:
        return
    joints = {}
    for j, letter in enumerate(m.group(1).upper()):
        joints.setdefault(letter, j)  # first joint of each axis
    parent.axis_joints = joints


def _pin(name):
    try:
        return hal.get_value(name)
    except Exception:
        return None


def update_gantry(parent):
    homed1, homed2 = _pin('joint.1.homed'), _pin('joint.2.homed')
    off1, off2 = _pin('joint.1.motor-offset'), _pin('joint.2.motor-offset')
    if not (homed1 and homed2) or off1 is None or off2 is None:
        parent.sq_rack_lb.setText('not homed')
        return
    # motor-offset = raw motor position at the switch - HOME_OFFSET.  Raw
    # positions count from the PP2-E power-up, so the difference is how far Y2
    # was ahead (+) or behind (-) Y1 at power-up, relative to the INI squaring.
    rack = off1 - off2
    word = 'ahead of' if rack > 0 else 'behind'
    parent.sq_rack_lb.setText(f'{rack:+.3f} mm (Y2 was {word} Y1)')


def calc_square(parent):
    w = parent.sq_w_dsb.value()
    h = parent.sq_h_dsb.value()
    da = parent.sq_da_dsb.value()
    db = parent.sq_db_dsb.value()
    spacing = parent.sq_l_dsb.value()
    side = parent.sq_side_cb.currentData() or 1

    # Gantry racked by slope k: a +X move also moves +k*X in Y.
    # Corners (0,0) (W,kW) (W,H+kW) (0,H): A^2 - B^2 = 4*W*H*k.
    k = (da * da - db * db) / (4.0 * w * h)
    delta = side * k * spacing          # + = Y2 side is ahead (+Y)
    ho2 = parent.sq_ho[1]
    new_ho2 = ho2 + delta               # higher HOME_OFFSET pulls Y2 back toward its switch
    if abs(k) < 1e-6:
        verdict = 'Square within measurement resolution.'
    else:
        verdict = f'Y2 side is {"ahead (+Y)" if delta > 0 else "behind (-Y)"} by {abs(delta):.3f} mm.'
    parent.sq_result_lb.setText(
        f'Skew: {k * 1000:+.3f} mm per metre of X\n'
        f'{verdict}\n'
        f'[JOINT_2] HOME_OFFSET: {ho2:.3f} -> {new_ho2:.3f}\n'
        'Edit the INI, restart, home, cut again to confirm.')
