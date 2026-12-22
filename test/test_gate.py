import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from diff_drive_safety.gate import AUTO, HUMAN, STOPPED, SafetyGate  # noqa: E402

N = 720
INC = 2 * math.pi / N
rng = np.random.default_rng(0)


def scan(gate, t, obstacles=(), ranges=None):
    """Obstacles are (x, y, radius) in the robot frame; default is a 4 m circle."""
    if ranges is None:
        ranges = np.full(N, 4.0)
        a = -math.pi + INC * np.arange(N)
        for x, y, rad in obstacles:
            b = x * np.cos(a) + y * np.sin(a)
            disc = b * b - (x * x + y * y - rad * rad)
            hit = (disc > 0) & (b > 0)
            ranges[hit] = np.minimum(ranges[hit], b[hit] - np.sqrt(disc[hit]))
        ranges = ranges + rng.normal(0, 0.002, N)
    gate.update_scan(ranges, -math.pi, INC, 0.05, 10.0, t)


def armed(obstacles=()):
    g = SafetyGate()
    scan(g, 0.0, obstacles)
    assert g.reset(0.0)[0]
    return g


def test_starts_stopped():
    g = SafetyGate()
    scan(g, 0.0)
    g.update_auto(0.3, 0.0, 0.0)
    d = g.step(0.0)
    assert (d.v, d.mode) == (0.0, STOPPED)


def test_safe_command_passes_unchanged():
    g = armed()
    g.update_auto(0.3, 0.2, 0.0)
    d = g.step(0.0)
    assert (d.v, d.w, d.mode) == (0.3, 0.2, AUTO)


def test_blocks_before_first_motion():
    g = armed([(0.55, 0.0, 0.1)])
    g.update_auto(0.4, 0.0, 0.0)
    d = g.step(0.0)
    assert (d.v, d.reason) == (0.0, 'obstacle_in_path')


def test_stop_is_latched_until_reset():
    g = armed([(0.55, 0.0, 0.1)])
    g.update_auto(0.4, 0.0, 0.0)
    g.step(0.0)
    scan(g, 0.1)
    g.update_auto(0.4, 0.0, 0.1)
    assert g.step(0.1).v == 0.0
    assert g.reset(0.1)[0]
    assert g.step(0.1).v == 0.0         # the old command must not restart it
    g.update_auto(0.4, 0.0, 0.12)
    assert g.step(0.12).v == 0.4


def test_reset_refused_with_obstacle_in_margin():
    g = SafetyGate()
    scan(g, 0.0, [(0.38, 0.0, 0.1)])
    assert not g.reset(0.0)[0]


def test_object_beside_path_does_not_stop_it():
    g = armed([(0.5, 0.5, 0.1)])
    g.update_auto(0.4, 0.0, 0.0)
    assert g.step(0.0).v == 0.4


def test_turning_sweep_is_checked():
    g = armed([(0.10, 0.385, 0.02)])
    g.update_auto(0.0, 1.2, 0.0)
    assert g.step(0.0).reason == 'obstacle_in_path'


def test_reverse_is_checked():
    g = armed([(-0.45, 0.0, 0.1)])
    g.update_auto(-0.4, 0.0, 0.0)
    assert g.step(0.0).v == 0.0


def test_stale_scan_stops():
    g = armed()
    g.update_auto(0.3, 0.0, 0.4)
    assert g.step(0.4).reason == 'scan_stale'


def test_repeated_old_stamp_counts_as_stale():
    g = armed()
    for t in (0.1, 0.2, 0.3, 0.4):
        scan(g, 0.0)
        g.update_auto(0.3, 0.0, t)
        d = g.step(t)
    assert d.reason == 'scan_stale'


def test_frozen_scan_stops():
    g = armed()
    frozen = np.full(N, 3.0)
    for i in range(1, 5):
        scan(g, i * 0.1, ranges=frozen)
        g.update_auto(0.3, 0.0, i * 0.1)
        d = g.step(i * 0.1)
    assert d.reason == 'scan_frozen'


@pytest.mark.parametrize('value,reason', [
    (math.nan, 'scan_invalid'), (-math.inf, 'lidar_covered'), (0.06, 'lidar_covered')])
def test_bad_scans_stop(value, reason):
    g = armed()
    scan(g, 0.1, ranges=np.full(N, value))
    g.update_auto(0.3, 0.0, 0.1)
    assert g.step(0.1).reason == reason


@pytest.mark.parametrize('bad', [math.nan, math.inf])
def test_invalid_command_stops(bad):
    g = armed()
    g.update_auto(bad, 0.0, 0.0)
    d = g.step(0.0)
    assert (d.v, d.reason) == (0.0, 'invalid_command')


def test_silent_planner_stops_without_latching():
    g = armed()
    g.update_auto(0.3, 0.0, 0.0)
    scan(g, 0.6)
    d = g.step(0.6)
    assert (d.v, d.mode) == (0.0, AUTO)


def test_overspeed_is_scaled_on_the_same_curve():
    g = armed()
    g.update_auto(1.0, 1.0, 0.0)
    d = g.step(0.0)
    assert d.v == pytest.approx(0.5) and d.w == pytest.approx(0.5)


def test_human_takes_over_and_planner_stays_out():
    g = armed()
    g.update_auto(0.4, 0.0, 0.0)
    g.update_human(-0.1, 0.0, 0.0)
    d = g.step(0.0)
    assert (d.v, d.mode) == (-0.1, HUMAN)
    scan(g, 0.6)
    g.update_auto(0.4, 0.0, 0.6)        # person lets go, planner still talking
    d = g.step(0.6)
    assert (d.v, d.mode) == (0.0, STOPPED)


def test_human_can_back_away_but_not_push_forward():
    g = armed([(0.55, 0.0, 0.1)])
    g.update_auto(0.4, 0.0, 0.0)
    g.step(0.0)
    g.update_human(0.4, 0.0, 0.0)
    assert g.step(0.0).v == 0.0
    g.update_human(-0.2, 0.0, 0.0)
    assert g.step(0.0).v == -0.2


def test_human_only_creeps_when_lidar_is_dead():
    g = armed()
    g.update_human(0.5, 0.0, 1.0)
    d = g.step(1.0)
    assert d.v == pytest.approx(0.1) and d.reason == 'human_creep:scan_stale'
