"""Offline tests for shelf-board detection.

Reproduces the exact geometry that FAILED in the 2026-09-16 run, where the log
reported clusters of "width 2.41 m", "2.96 m" and "3.68 m" and rejected the
real board sitting right in front of the robot.

Run: python3 test/test_board_detect.py
"""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from navigate_behavior import board_detect as bd


N = 360
INC = 2 * math.pi / N
AMIN = -math.pi


def synth(board_dist, board_width=0.40, wall_dist=None, board_bearing=0.0):
    """Build a 360-beam scan: a flat board of given width at given distance,
    a flat wall behind it, and nothing else in view."""
    ranges = []
    half = math.atan2(board_width / 2.0, board_dist)
    for i in range(N):
        ang = bd.norm_ang(AMIN + i * INC)
        rel = bd.norm_ang(ang - board_bearing)
        if abs(rel) <= half:
            ranges.append(board_dist / math.cos(rel))       # flat panel
        elif wall_dist is not None and abs(ang) < math.pi / 2:
            ranges.append(wall_dist / math.cos(ang))        # flat wall behind
        else:
            ranges.append(float('inf'))                     # no return
    return ranges


def test_board_found_at_docking_distance():
    hit, rej = bd.find_board(synth(0.60, wall_dist=2.40), AMIN, INC, 0.12, 8.0)
    assert hit is not None, f'board at 0.60 m not found; rejects={rej}'
    bearing, rng = hit
    assert abs(rng - 0.60) < 0.05, rng
    assert abs(bearing) < 0.05, bearing


def test_board_found_from_far_when_odometry_drifted():
    """THE REGRESSION. The robot stopped ~1 m short, so the board was at
    ~1.5 m with a wall behind it. The old code merged the two and reported a
    3.68 m wide cluster, rejecting the board."""
    hit, rej = bd.find_board(synth(1.50, wall_dist=2.40), AMIN, INC, 0.12, 8.0)
    assert hit is not None, f'board at 1.50 m not found; rejects={rej}'
    bearing, rng = hit
    assert abs(rng - 1.50) < 0.08, rng


def test_board_found_off_axis():
    hit, rej = bd.find_board(synth(1.20, wall_dist=2.40, board_bearing=0.5),
                             AMIN, INC, 0.12, 8.0)
    assert hit is not None, f'off-axis board not found; rejects={rej}'
    assert abs(hit[0] - 0.5) < 0.08, hit[0]


def test_bare_wall_is_rejected():
    """A wall with nothing in front must never be accepted as the shelf."""
    hit, rej = bd.find_board(synth(0.0, board_width=0.0, wall_dist=1.20),
                             AMIN, INC, 0.12, 8.0)
    assert hit is None, f'wall wrongly accepted as board: {hit}'
    assert rej, 'expected a rejection reason for the wall'


def test_empty_scan_is_safe():
    hit, rej = bd.find_board([float('inf')] * N, AMIN, INC, 0.12, 8.0)
    assert hit is None


if __name__ == '__main__':
    fails = 0
    for name, fn in sorted(globals().items()):
        if name.startswith('test_') and callable(fn):
            try:
                fn()
                print('PASS', name)
            except Exception as exc:  # noqa: BLE001
                fails += 1
                print('FAIL', name + ':', exc)
    sys.exit(1 if fails else 0)
