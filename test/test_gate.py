import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from diff_drive_safety.gate import AUTO, HUMAN, PAUSED, STOPPED, GateConfig, SafetyGate  # noqa: E402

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


# Judge one command at a time: no slowing down first, no resuming.
STRICT = dict(slow_headway=0.0, resume_delay=0.0)


def armed(obstacles=(), **config):
    g = SafetyGate(GateConfig(**(config or STRICT)))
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


def low_scan(gate, t, distance=None):
    r = np.full(181, np.inf)
    if distance:
        r[80:101] = distance + rng.normal(0, 0.002, 21)
    gate.update_low_scan(r, -1.5, 3.0 / 180, 0.03, 3.0, t)


def with_low(distance=None):
    g = SafetyGate(GateConfig(require_low=True, **STRICT))
    scan(g, 0.0)
    low_scan(g, 0.0, distance)
    return g


def test_low_sensor_sees_what_the_lidar_misses():
    g = with_low(0.25)
    assert g.reset(0.0)[0]
    g.update_auto(0.4, 0.0, 0.0)
    assert g.step(0.0).reason == 'low_obstacle_in_path'


def test_no_driving_without_required_low_sensor():
    g = SafetyGate(GateConfig(require_low=True))
    scan(g, 0.0)
    assert g.reset(0.0) == (False, 'refused: no_low_scan')


def test_low_sensor_dropout_stops():
    g = with_low()
    g.reset(0.0)
    for i in range(1, 6):
        scan(g, i * 0.1)
        g.update_auto(0.3, 0.0, i * 0.1)
        d = g.step(i * 0.1)
    assert d.reason == 'low_scan_stale'


def walk(gate, position, steps=6):
    for i in range(steps):
        t = i * 0.1
        gate.update_odom(0.0, 0.0, 0.0, 0.0, 0.0, t)
        scan(gate, t, [(*position(t), 0.06)])
    return t


def test_person_walking_into_path_stops_it_early():
    g = SafetyGate(GateConfig(**STRICT))
    t = walk(g, lambda t: (0.55, 1.35 - 1.4 * t))      # still 0.65 m to the side
    assert g.reset(t)[0]
    g.update_auto(0.4, 0.0, t)
    assert g.step(t).reason == 'person_approaching'


def test_person_walking_away_does_not():
    g = SafetyGate()
    t = walk(g, lambda t: (0.55, 0.45 + 1.0 * t))
    assert g.reset(t)[0]
    g.update_auto(0.4, 0.0, t)
    assert g.step(t).v == 0.4


def test_estop_also_stops_the_human():
    g = armed()
    g.update_status({'estop_pressed': True})
    g.update_human(0.1, 0.0, 0.0)
    assert g.step(0.0).v == 0.0
    g.update_status({'estop_pressed': False})
    assert g.reset(0.0) == (False, 'refused: estop')
    g.update_status({'estop_reset_valid': True})
    scan(g, 0.6)
    assert g.reset(0.6)[0]


def test_stale_odometry_stops():
    g = armed()
    g.update_odom(0.0, 0.0, 0.0, 0.0, 0.0, -1.0)
    g.update_auto(0.3, 0.0, 0.0)
    assert g.step(0.0).reason == 'odom_stale'


SMOOTH = dict(slow_headway=0.8, resume_delay=1.0)


def test_slows_down_before_it_has_to_stop():
    g = armed([(0.80, 0.0, 0.1)], **SMOOTH)
    g.update_auto(0.4, 0.2, 0.0)
    d = g.step(0.0)
    assert 0 < d.v < 0.4 and d.reason == 'slowing'
    assert d.w / d.v == pytest.approx(0.5)          # same curve


def test_pauses_and_resumes_only_after_staying_clear():
    g = armed([(0.46, 0.0, 0.1)], **SMOOTH)
    speeds = {}
    for i in range(30):
        t = i * 0.1
        if i:       # the person leaves at 0.5 s, comes back at 1.0 s, leaves at 1.2 s
            scan(g, t, [] if 5 <= i < 10 or i >= 12 else [(0.46, 0.0, 0.1)])
        g.update_auto(0.4, 0.0, t)
        d = g.step(t)
        speeds[i] = d.v
        assert d.mode in (AUTO, PAUSED)
    assert all(speeds[i] == 0 for i in range(22)) and speeds[23] == 0.4


def test_faults_do_not_resume_by_themselves():
    g = armed(**SMOOTH)
    for i in range(1, 40):
        if not 5 <= i < 12:
            scan(g, i * 0.1)
        g.update_auto(0.4, 0.0, i * 0.1)
        d = g.step(i * 0.1)
    assert (d.v, d.reason) == (0.0, 'scan_stale')


def brake(gate, decel, delay=0.05):
    """Drive at 0.4 m/s, then stop with the given brakes."""
    v = 0.4
    for i in range(40):
        t = i * 0.05
        gate.update_odom(0.0, 0.0, 0.0, v, 0.0, t)
        scan(gate, t)
        if i == 0:
            gate.mode = AUTO
        gate.update_auto(0.4 if i < 10 else 0.0, 0.0, t)
        d = gate.step(t)
        if t >= 0.5 + delay:
            v = max(0.0, v - decel * 0.05)
    return d


def test_good_brakes_are_trusted():
    g = armed(**SMOOTH)
    assert brake(g, 0.9).mode == AUTO and g.decel == g.cfg.decel


def test_weak_brakes_stop_it_and_lengthen_the_stopping_distance():
    g = armed(**SMOOTH)
    assert brake(g, 0.4).reason == 'weak_brakes'
    assert g.decel < 0.4
    assert g.reset(1.95)[0]
    scan(g, 2.0, [(1.05, 0.0, 0.1)])                # 0.75 m ahead
    g.update_auto(0.4, 0.0, 2.0)
    assert g.step(2.0).v < 0.4
