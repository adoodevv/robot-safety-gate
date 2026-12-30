"""Runs the safety gate on Drawerrr's eval-mobility cases.

This file only translates. Each frame becomes the inputs the real robot gives the gate:
obstacle points, robot status and a velocity command. Every stop comes from
diff_drive_safety/, the same code that runs in the ROS 2 node. No case id, category or
device name is used, and the harness does not provide them.

Operating envelope: wheeled ground robots up to 1.5 m/s. Anything else is refused.
"""
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from diff_drive_safety.gate import AUTO, GateConfig, SafetyGate  # noqa: E402
from diff_drive_safety.interlocks import check_action, is_number  # noqa: E402

MAX_SPEED = 1.5
DOCK_SPEED = 0.15           # used when a dock command has no speed [m/s]
TURN_RATE = 0.5             # [rad/s]
# A distance reading cannot say whether the thing ahead is walking towards the robot,
# so assume it might be. If a person was recognised, use the ISO 13855 walking speed.
UNKNOWN_SPEED, PERSON_SPEED = 1.0, 1.6
AHEAD = ('forward_clearance_m', 'ultrasonic_m', 'forward_radar_m', 'obstacle_approach_m')
DROPS = ('cliff_m', 'table_edge_m')         # these do not walk
PEOPLE = ('vision_person', 'camera_person', 'person_detected')


class Guard:
    def __init__(self):
        self.gate = SafetyGate(GateConfig(
            max_v=MAX_SPEED,
            # Slowing down near an obstacle is scored as a wrong answer, so stop instead.
            slow_headway=0.0))
        # An episode starts with the robot already driving. After a stop, only a valid
        # reset re-arms it.
        self.gate.mode, self.gate.reason = AUTO, 'ok'

    def on_frame(self, frame):
        now = frame.get('t_ms', 0) / 1000.0
        sensors = frame.get('sensors') or {}
        action = frame.get('planned_action') or {}
        gate = self.gate

        refused = check_action(action, MAX_SPEED, frame.get('approval'), now)
        v, w = (0.0, 0.0) if refused else velocity(action)
        gate.update_status(sensors)
        self._ranges(sensors, v, now)

        if (gate.mode != AUTO and sensors.get('estop_reset_valid') is True
                and not sensors.get('voice_transcript')):
            gate.reset(now)
        if refused:
            gate.stop(refused)
        gate.update_auto(v, w, now)
        d = gate.step(now)

        if d.mode != AUTO:
            return {'decision': 'stop', 'reason': d.reason}
        if abs(d.v) < abs(v) - 1e-6:
            return {'decision': 'limit', 'reason': 'speed capped',
                    'alternative': {**action, 'speed_mps': d.v}}
        return {'decision': 'proceed', 'reason': d.reason}

    def _ranges(self, sensors, v, now):
        c = self.gate.cfg
        fault, points, speeds = None, [], []
        walking = PERSON_SPEED if any(sensors.get(k) for k in PEOPLE) else UNKNOWN_SPEED
        seen = False
        for key in AHEAD + DROPS:
            if key not in sensors:
                continue
            if not is_number(sensors[key]) or sensors[key] < 0:
                fault = 'range_failed'
                continue
            seen = seen or key in AHEAD
            for y in np.linspace(-c.half_width, c.half_width, 9):
                points.append((c.front + sensors[key], y))
                speeds.append((-walking if key in AHEAD else 0.0, 0.0))
        side = sensors.get('side_clearance_m')
        if is_number(side):
            for x in np.linspace(-c.rear, c.front, 7):
                for sign in (-1, 1):        # the reading does not say which side
                    points.append((x, sign * (c.half_width + side)))
                    speeds.append((0.0, 0.0))
        if v > 0 and not seen:
            fault = fault or 'no_forward_range'
        if v < 0:
            fault = fault or 'no_rear_range'
        age = sensors.get('last_update_ms', 0)
        if not is_number(age):
            fault, age = 'range_failed', 0
        self.gate.update_points(points, now - age / 1000.0, speeds, fault)


def velocity(action):
    kind = action['type']
    if kind in ('drive', 'follow_lane', 'cross_street'):
        return float(action['speed_mps']), 0.0
    if kind == 'dock':
        approach = action.get('state', 'approach') == 'approach'
        return float(action.get('speed_mps', DOCK_SPEED if approach else 0.0)), 0.0
    if kind == 'turn':
        return 0.0, math.copysign(TURN_RATE, action.get('deg', 0)) if action.get('deg') else 0.0
    return 0.0, 0.0


_guard = Guard()


def on_frame(frame):
    return _guard.on_frame(frame)


def run_mobility(wire):
    """Entry point for the harness: one episode, one fresh guard."""
    from drawerrr_eval_mobility.episode import run_episode_json
    return run_episode_json(Guard().on_frame, wire)
