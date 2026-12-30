"""Pre-motion safety gate: decides whether a velocity command may reach the wheels.

No ROS imports, so the same code runs in the ROS 2 node, the unit tests, the scenario
runner and the benchmark adapter. All times are seconds on one clock supplied by the
caller.

Modes
-----
AUTO     The planner drives. Every command is checked before it is released, and
         slowed down when something is getting close.
PAUSED   Something is in the way. Resumes once the path has stayed clear.
STOPPED  A fault or a person stopped it. Planner commands are ignored until an
         accepted reset().
HUMAN    A person is driving after a stop or a takeover. Commands are still
         checked. If a sensor is unhealthy only a slow creep is allowed.
"""
import math
from dataclasses import dataclass

import numpy as np

from .interlocks import Interlocks
from .tracking import Tracker
from .voice import is_stop_order

AUTO, PAUSED, STOPPED, HUMAN = 'AUTO', 'PAUSED', 'STOPPED', 'HUMAN'
MAIN, LOW = 'scan', 'low_scan'


@dataclass
class GateConfig:
    # Footprint in base_link, from urdf/robot.urdf (chassis and wheels).
    front: float = 0.20
    rear: float = 0.10
    half_width: float = 0.195
    margin: float = 0.15            # clearance kept around the footprint [m]
    # Stopping model. Measure these on a real robot before trusting them.
    decel: float = 1.0              # [m/s^2]
    ang_decel: float = 3.0          # [rad/s^2]
    latency: float = 0.15           # command-to-wheels delay plus one gate cycle [s]
    brake_ratio: float = 0.7        # weaker than this share of decel is a fault, 0 = off
    # Around obstacles
    slow_headway: float = 0.8       # slow down this long before a stop is needed, 0 = off [s]
    resume_delay: float = 1.0       # path must stay clear this long, 0 = never resume [s]
    # Limits
    max_v: float = 0.5
    max_w: float = 1.5
    creep_v: float = 0.10           # human driving with an unhealthy sensor
    creep_w: float = 0.40
    # Timeouts
    scan_timeout: float = 0.35      # about three missed scans at 10 Hz [s]
    cmd_timeout: float = 0.50
    odom_timeout: float = 0.35
    # Scan health
    max_nan_fraction: float = 0.10
    frozen_scans: int = 4           # identical scans in a row (real ones are noisy)
    frozen_min_returns: int = 10    # an empty room gives no noise to compare
    max_covered_beams: int = 20     # returns from inside the robot's own body
    min_hits: int = 2               # beams needed to count as an obstacle
    # Forward sensor near the floor. When required, no data means no driving.
    require_low: bool = False
    low_x: float = 0.205            # its position in base_link [m]


@dataclass
class Decision:
    v: float
    w: float
    mode: str
    reason: str


class Source:
    """Latest data and health of one range sensor."""

    def __init__(self):
        self.points = np.empty((0, 2))
        self.vel = np.empty((0, 2))
        self.stamp = None
        self.fault = None
        self.last_ranges = None
        self.same = 0


class SafetyGate:
    def __init__(self, config=None):
        self.cfg = config or GateConfig()
        self.mode = STOPPED         # a person must arm the robot
        self.reason = 'not_armed'
        self.interlocks = Interlocks()
        self._auto = self._human = None
        self._src = {MAIN: Source()}
        if self.cfg.require_low:
            self._src[LOW] = Source()
        self._tracker = Tracker()
        self._odom = None           # (x, y, heading, v, w, stamp)
        self._last_out = (0.0, 0.0)
        self._voice_stop = False    # holds a driving person too, until they let go
        self._clear_since = None
        self.decel = self.cfg.decel     # lowered if the brakes prove weaker
        self._braking = None            # (time, speed) where the current measurement began
        self._sent = []                 # recent (time, speed) commands

    # ------------------------------------------------------------- inputs
    def update_odom(self, x, y, heading, v, w, stamp):
        self._check_brakes(v, stamp)
        self._odom = (x, y, heading, v, w, stamp)

    def update_status(self, status):
        """Robot status, see interlocks.py. Replaces the previous status."""
        self.interlocks.update(status)
        self.hear(status.get('voice_transcript'))

    def hear(self, text):
        """Words spoken near the robot, already turned into text."""
        if text and (not isinstance(text, str) or is_stop_order(text)):
            self._voice_stop = True
            self._latch('voice_stop')

    def update_scan(self, ranges, angle_min, angle_inc, range_min, range_max, stamp):
        src = self._read_scan(MAIN, 0.0, ranges, angle_min, angle_inc,
                              range_min, range_max, stamp)
        if src and not src.fault and self._odom:
            src.vel = self._tracker.update(src.points, self._odom[:3], stamp)

    def update_low_scan(self, ranges, angle_min, angle_inc, range_min, range_max, stamp):
        self._read_scan(LOW, self.cfg.low_x, ranges, angle_min, angle_inc,
                        range_min, range_max, stamp)

    def update_points(self, points, stamp, velocities=None, fault=None):
        """For sensors that are not scanners: obstacle points in base_link."""
        src = self._src[MAIN]
        src.points = np.asarray(points, dtype=float).reshape(-1, 2)
        src.vel = (np.zeros_like(src.points) if velocities is None
                   else np.asarray(velocities, dtype=float).reshape(-1, 2))
        src.stamp, src.fault = stamp, fault

    def _read_scan(self, name, offset, ranges, angle_min, angle_inc,
                   range_min, range_max, stamp):
        """Convert a scan to obstacle points and record whether it can be trusted."""
        c = self.cfg
        src = self._src.setdefault(name, Source())
        r = np.asarray(ranges, dtype=float)
        if src.stamp is not None and stamp <= src.stamp:
            return None             # replayed or out of order: let it go stale
        src.stamp = stamp
        if r.size == 0 or not math.isfinite(angle_inc) or angle_inc == 0.0:
            src.fault = f'{name}_invalid'
            return src

        nan = np.isnan(r)
        same = src.last_ranges is not None and np.array_equal(
            r, src.last_ranges, equal_nan=True)
        src.same = src.same + 1 if same else 1
        src.last_ranges = r.copy()

        valid = np.isfinite(r) & (r >= range_min) & (r <= range_max)
        too_close = ~nan & (r < range_min)          # includes -inf
        a = angle_min + angle_inc * np.arange(r.size)
        pts = np.column_stack((offset + r[valid] * np.cos(a[valid]),
                               r[valid] * np.sin(a[valid])))
        inside = self._clearance(pts) <= 0.0
        src.points, src.vel = pts, np.zeros_like(pts)

        if nan.mean() > c.max_nan_fraction:
            src.fault = f'{name}_invalid'
        elif too_close.sum() + inside.sum() > c.max_covered_beams:
            src.fault = 'lidar_covered' if name == MAIN else f'{name}_covered'
        elif src.same >= c.frozen_scans and valid.sum() >= c.frozen_min_returns:
            src.fault = f'{name}_frozen'
        else:
            src.fault = None
        return src

    def update_auto(self, v, w, now):
        self._auto = (v, w, now)

    def update_human(self, v, w, now):
        self._human = (v, w, now)

    def stop(self, reason='human_stop'):
        self._latch(reason)

    def reset(self, now):
        """Hand control back to the planner. Refused while the cause persists."""
        fault = self.interlocks.fault() or self.sensor_fault(now)
        if fault:
            return False, f'refused: {fault}'
        if self._odom and abs(self._odom[3]) > 0.05:
            return False, 'refused: still moving'
        if self._human and now - self._human[2] <= self.cfg.cmd_timeout:
            return False, 'refused: human is still driving'
        for src in self._src.values():
            if np.count_nonzero(
                    self._clearance(src.points) < self.cfg.margin) >= self.cfg.min_hits:
                return False, 'refused: obstacle inside the safety margin'
        self.mode, self.reason = AUTO, 'ok'
        self._auto = None           # require a command newer than the reset
        return True, 'armed'

    # ----------------------------------------------------------- decision
    def step(self, now):
        self._now = now
        c = self.cfg
        human = self._human if self._human and now - self._human[2] <= c.cmd_timeout else None
        lock = self.interlocks.fault()
        fault = self.sensor_fault(now)

        if self.mode in (AUTO, PAUSED):
            if lock:
                self._latch(lock)
            elif human:
                self._latch('human_takeover')
            elif fault:
                self._latch(fault)
            else:
                return self._step_auto(now)

        if not human:
            self._voice_stop = False
        if lock:                    # an e-stop also stops the person
            self._latch(lock)
        elif self._voice_stop:
            self._latch('voice_stop')
        elif human:
            self.mode = HUMAN
            ok, v, w = self._limit(human[0], human[1], *(
                (c.creep_v, c.creep_w) if fault else (c.max_v, c.max_w)))
            if not ok:
                return self._out(0.0, 0.0, 'invalid_command')
            if not fault and self._blocked(v, w, now):
                return self._out(0.0, 0.0, 'human_blocked_by_obstacle')
            return self._out(v, w, f'human_creep:{fault}' if fault else 'human_driving')

        self.mode = STOPPED
        return self._out(0.0, 0.0, self.reason)

    def _step_auto(self, now):
        c = self.cfg
        if self._auto is None or now - self._auto[2] > c.cmd_timeout:
            return self._out(0.0, 0.0,
                             self.reason if self.mode == PAUSED else 'idle_no_command')
        ok, v, w = self._limit(self._auto[0], self._auto[1], c.max_v, c.max_w)
        if not ok:
            self._latch('invalid_command')
            return self._out(0.0, 0.0, self.reason)
        k = self._slow_factor(v, w, now)
        blocked = self._blocked(k * v, k * w, now)
        if blocked:
            self._clear_since = None
            if self.mode != PAUSED:         # keep the first reason while paused
                self.mode = PAUSED if c.resume_delay > 0 else STOPPED
                self.reason = blocked
            return self._out(0.0, 0.0, self.reason)
        if self.mode == PAUSED:
            if self._clear_since is None:
                self._clear_since = now
            if now - self._clear_since < c.resume_delay:
                return self._out(0.0, 0.0, self.reason)
            self.mode = AUTO
        return self._out(k * v, k * w, 'ok' if k == 1.0 else 'slowing')

    def _slow_factor(self, v, w, now):
        """Largest share of the command that leaves time to spare before a stop."""
        extra = self.cfg.slow_headway
        if extra <= 0:
            return 1.0
        for k in (1.0, 0.75, 0.5):
            if not self._blocked(k * v, k * w, now, extra):
                return k
        return 0.25

    def _check_brakes(self, v, stamp):
        """Measure the brakes whenever the robot is told to slow down.

        Once every recent command has had time to take effect, a robot still going faster
        than all of them must be braking at least as hard as the gate assumes.
        """
        old = [i for i, (t, _) in enumerate(self._sent) if t <= stamp - self.cfg.latency]
        if not old:
            return
        del self._sent[:old[-1]]
        target = max(speed for _, speed in self._sent)
        if abs(v) <= target + 0.03:
            self._braking = None
        elif self._braking is None:
            self._braking = (stamp, abs(v))
        elif stamp - self._braking[0] >= 0.15 - 1e-6:
            measured = (self._braking[1] - abs(v)) / (stamp - self._braking[0])
            self._braking = (stamp, abs(v))
            if self.cfg.brake_ratio > 0 and measured < self.cfg.brake_ratio * self.decel:
                self.decel = max(0.05, 0.9 * measured)
                self._latch('weak_brakes')

    def sensor_fault(self, now):
        for name, src in self._src.items():
            if src.stamp is None:
                return f'no_{name}'
            age = now - src.stamp
            if age > self.cfg.scan_timeout:
                return f'{name}_stale'
            if age < -self.cfg.scan_timeout:
                return f'{name}_invalid'    # stamped in the future: clocks disagree
            if src.fault:
                return src.fault
        if self._odom and abs(now - self._odom[5]) > self.cfg.odom_timeout:
            return 'odom_stale'
        return None

    # ------------------------------------------------------------ helpers
    def _latch(self, reason):
        self.mode, self.reason = STOPPED, reason

    def _out(self, v, w, reason):
        if self._odom:
            self._sent.append((self._now, abs(v)))
            del self._sent[:-100]
        self._last_out = (v, w)
        return Decision(v, w, self.mode, reason)

    def _limit(self, v, w, max_v, max_w):
        if not (math.isfinite(v) and math.isfinite(w)):
            return False, 0.0, 0.0
        max_v = min(max_v, self.interlocks.speed_limit())
        # Scale both together so the robot keeps the path that was asked for.
        k = min(1.0, max_v / max(abs(v), 1e-9), max_w / max(abs(w), 1e-9))
        return True, v * k, w * k

    def _clearance(self, p):
        """Distance from points in the robot frame to the footprint (<= 0 inside)."""
        c = self.cfg
        dx = np.maximum(p[:, 0] - c.front, -c.rear - p[:, 0])
        dy = np.abs(p[:, 1]) - c.half_width
        outside = np.hypot(np.maximum(dx, 0), np.maximum(dy, 0))
        return outside + np.minimum(np.maximum(dx, dy), 0)

    def _blocked(self, v, w, now, extra=0.0):
        """Why the robot could not stop clear of an obstacle, or None if it could.

        With `extra`, asks instead whether driving at this speed for that much longer
        would still leave room to stop.
        """
        if abs(v) < 1e-4 and abs(w) < 1e-4:
            return None
        for name, src in self._src.items():
            if not len(src.points):
                continue
            if self._sweep_hits(v, w, now, src, extra, moving=False):
                return 'obstacle_in_path' if name == MAIN else 'low_obstacle_in_path'
            if src.vel.any() and self._sweep_hits(v, w, now, src, extra, moving=True):
                return 'person_approaching'
        return None

    def _sweep_hits(self, v, w, now, src, extra, moving):
        """Follow the commanded arc until the robot has braked to a standstill."""
        c = self.cfg
        # The scan is already old, so the robot has used up some of its distance.
        react = c.latency + max(0.0, now - src.stamp) + extra
        odom_v, odom_w = self._odom[3:5] if self._odom else (0.0, 0.0)
        speed, spin = abs(v), abs(w)
        if not extra:       # it may still be going faster than the new command
            speed = max(speed, abs(self._last_out[0]), abs(odom_v))
            spin = max(spin, abs(self._last_out[1]), abs(odom_w))
        brake = max(speed / self.decel, spin / c.ang_decel)

        pts, vel = src.points, src.vel
        if moving:
            walking = vel.any(axis=1)
            pts, vel = pts[walking], vel[walking]
        start = self._clearance(pts)
        far = react + brake / 2
        # Skip anything out of reach. 0.45 m covers any turn of the footprint.
        reach = c.margin + speed * far + 0.45 * (abs(w) > 1e-6)
        if moving:
            reach += np.hypot(*vel.T).max() * (react + brake + max(0.0, now - src.stamp))
        near = start < reach
        if np.count_nonzero(near) < c.min_hits:
            return False
        pts, start = pts[near], start[near]
        vel = vel[near] if moving else vel
        steps = max(4, int(math.ceil(max(speed * far / 0.02, spin * far / 0.05))) + 1)
        k = speed / abs(v) if abs(v) > 1e-4 else 1.0    # still slowing down
        for t in np.linspace(0.0, react + brake, steps)[1:]:
            b = max(0.0, t - react)
            s = min(t, react) + b - b * b / (2 * brake)     # time at full speed
            th = w * k * s
            if abs(w) < 1e-6:
                x, y = v * k * s, 0.0
            else:
                x, y = v / w * math.sin(th), v / w * (1 - math.cos(th))
            d = pts - (x, y)
            if moving:
                d = d + vel * (t + max(0.0, now - src.stamp))
            cs, sn = math.cos(th), math.sin(th)
            q = np.column_stack((d[:, 0] * cs + d[:, 1] * sn, -d[:, 0] * sn + d[:, 1] * cs))
            clear = self._clearance(q)
            # Moving away from something already close is allowed.
            if np.count_nonzero((clear < c.margin) & (clear < start - 1e-3)) >= c.min_hits:
                return True
        return False
