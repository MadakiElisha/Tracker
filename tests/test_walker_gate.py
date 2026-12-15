"""Walker profile: the forward gate starts later at the TOP of the frame (14 Dec flight).

A walker 30-80 % too far sits high in the frame; the shared gate (0.22/0.42) cut the forward
command to ~1/4 there and the drone stalled behind at < 1 m/s. Flying forward moves a target at
the top down, so the top edge can start later. Bottom edge, sides and other profiles unchanged."""
import os
import sys

import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

from pid_controller2 import TrackerPID, _ramp        # noqa: E402
from profiles import apply_profile                  # noqa: E402

CFG = yaml.safe_load(open(os.path.join(ROOT, "config.yaml")))


def pid_for(profile=None, gate=None):
    pid_cfg = dict(apply_profile(CFG, profile)['pid'] if profile else CFG['pid'])
    if gate is not None:
        pid_cfg['forward_gate'] = gate
    return TrackerPID.from_config(pid_cfg)


def test_default_gate_is_symmetric_as_before():
    p = pid_for(gate={'y_start': 0.22, 'y_full': 0.42})
    assert p.gate_y_top == p.gate_y == (0.22, 0.42)


def test_only_the_walker_profile_changes_the_top_edge():
    for name in CFG['profiles']:
        p = pid_for(name)
        if name == 'pedestrian':
            assert p.gate_y_top == (0.32, 0.48) and p.gate_y == (0.22, 0.42)
        else:
            assert p.gate_y_top == p.gate_y, name


def _vx(p, cy, area_frac=0.002):
    """Forward command for a far target (range error > 0) centred left-right at image row cy."""
    p.reset()
    w = h = (area_frac * 640 * 480) ** 0.5
    box = (320 - w / 2, cy - h / 2, 320 + w / 2, cy + h / 2)
    vx, _, _ = p.compute(box, 640, 480, class_id=0)
    return vx


def test_walker_high_in_frame_is_no_longer_held_back():
    old = pid_for('pedestrian', gate={**apply_profile(CFG, 'pedestrian')['pid']['forward_gate'],
                                       'y_top_start': 0.22, 'y_top_full': 0.42})
    new = pid_for('pedestrian')
    cy = 480 * (0.5 - 0.37)                            # err_y -0.37: where the 14 Dec walker sat
    assert _vx(new, cy) > 2.5 * _vx(old, cy) > 0.0


def test_bottom_edge_still_gated_for_the_walker():
    new = pid_for('pedestrian')
    old = pid_for('pedestrian', gate={**apply_profile(CFG, 'pedestrian')['pid']['forward_gate'],
                                       'y_top_start': 0.22, 'y_top_full': 0.42})
    cy = 480 * (0.5 + 0.37)
    assert _vx(new, cy) == _vx(old, cy)


def test_ramp_ends():
    assert _ramp(0.32, 0.32, 0.48) == 1.0 and _ramp(0.48, 0.32, 0.48) == 0.0
