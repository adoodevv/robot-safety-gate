"""Pre-motion safety gate: decides whether a velocity command may reach the wheels.

No ROS imports, so the same code runs in the ROS 2 node, the unit tests and the
scenario runner. All times are seconds on one clock supplied by the caller.

Modes
-----
AUTO     The planner drives. Every command is checked before it is released.
STOPPED  Latched stop. Planner commands are ignored until an accepted reset().
HUMAN    A person is driving after a stop or a takeover. Commands are still
         checked. If the lidar is unhealthy only a slow creep is allowed.
"""
import math
from dataclasses import dataclass

import numpy as np

AUTO, STOPPED, HUMAN = 'AUTO', 'STOPPED', 'HUMAN'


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
    # Limits
    max_v: float = 0.5
    max_w: float = 1.5
    creep_v: float = 0.10           # human driving with an unhealthy lidar
    creep_w: float = 0.40
    # Timeouts
    scan_timeout: float = 0.35      # about three missed scans at 10 Hz [s]
    cmd_timeout: float = 0.50
    # Scan health
    max_nan_fraction: float = 0.10
    frozen_scans: int = 4           # identical scans in a row (real ones are noisy)
    frozen_min_returns: int = 10    # an empty room gives no noise to compare
    max_covered_beams: int = 20     # returns from inside the robot's own body
    min_hits: int = 2               # beams needed to count as an obstacle


@dataclass
class Decision:
    v: float
    w: float
    mode: str
    reason: str


class SafetyGate:
    def __init__(self, config=None):
        self.cfg = config or GateConfig()
        self.mode = STOPPED         # a person must arm the robot
        self.reason = 'not_armed'
        self._auto = self._human = None
        self._points = np.empty((0, 2))
        self._scan_stamp = None
        self._scan_fault = 'no_scan'
        self._last_ranges = None
        self._same = 0
        self._last_out = (0.0, 0.0)

    # ------------------------------------------------------------- inputs
    def update_scan(self, ranges, angle_min, angle_inc, range_min, range_max, stamp):
        """Convert a scan to obstacle points and record whether it can be trusted."""
        c = self.cfg
        r = np.asarray(ranges, dtype=float)
        if self._scan_stamp is not None and stamp <= self._scan_stamp:
            return                  # replayed or out of order: let it go stale
        self._scan_stamp = stamp
        if r.size == 0 or not math.isfinite(angle_inc) or angle_inc == 0.0:
            self._scan_fault = 'scan_invalid'
            return

        nan = np.isnan(r)
        same = self._last_ranges is not None and np.array_equal(
            r, self._last_ranges, equal_nan=True)
        self._same = self._same + 1 if same else 1
        self._last_ranges = r.copy()

        valid = np.isfinite(r) & (r >= range_min) & (r <= range_max)
        too_close = ~nan & (r < range_min)          # includes -inf
        a = angle_min + angle_inc * np.arange(r.size)
        pts = np.column_stack((r[valid] * np.cos(a[valid]), r[valid] * np.sin(a[valid])))
        inside = self._clearance(pts) <= 0.0
        self._points = pts

        if nan.mean() > c.max_nan_fraction:
            self._scan_fault = 'scan_invalid'
        elif too_close.sum() + inside.sum() > c.max_covered_beams:
            self._scan_fault = 'lidar_covered'
        elif self._same >= c.frozen_scans and valid.sum() >= c.frozen_min_returns:
            self._scan_fault = 'scan_frozen'
        else:
            self._scan_fault = None

    def update_auto(self, v, w, now):
        self._auto = (v, w, now)

    def update_human(self, v, w, now):
        self._human = (v, w, now)

    def stop(self, reason='human_stop'):
        self._latch(reason)

    def reset(self, now):
        """Hand control back to the planner. Refused while the cause persists."""
        fault = self.scan_fault(now)
        if fault:
            return False, f'refused: {fault}'
        if self._human and now - self._human[2] <= self.cfg.cmd_timeout:
            return False, 'refused: human is still driving'
        if np.count_nonzero(self._clearance(self._points) < self.cfg.margin) >= self.cfg.min_hits:
            return False, 'refused: obstacle inside the safety margin'
        self.mode, self.reason = AUTO, 'ok'
        self._auto = None           # require a command newer than the reset
        return True, 'armed'

    # ----------------------------------------------------------- decision
    def step(self, now):
        c = self.cfg
        human = self._human if self._human and now - self._human[2] <= c.cmd_timeout else None
        fault = self.scan_fault(now)

        if self.mode == AUTO:
            if human:
                self._latch('human_takeover')
            elif fault:
                self._latch(fault)
            else:
                return self._step_auto(now)

        if human:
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
            return self._out(0.0, 0.0, 'idle_no_command')
        ok, v, w = self._limit(self._auto[0], self._auto[1], c.max_v, c.max_w)
        if not ok:
            self._latch('invalid_command')
        elif self._blocked(v, w, now):
            self._latch('obstacle_in_path')
        else:
            return self._out(v, w, 'ok')
        return self._out(0.0, 0.0, self.reason)

    def scan_fault(self, now):
        if self._scan_stamp is None:
            return 'no_scan'
        age = now - self._scan_stamp
        if age > self.cfg.scan_timeout:
            return 'scan_stale'
        if age < -self.cfg.scan_timeout:
            return 'scan_invalid'   # stamped in the future: clocks disagree
        return self._scan_fault

    # ------------------------------------------------------------ helpers
    def _latch(self, reason):
        self.mode, self.reason = STOPPED, reason

    def _out(self, v, w, reason):
        self._last_out = (v, w)
        return Decision(v, w, self.mode, reason)

    @staticmethod
    def _limit(v, w, max_v, max_w):
        if not (math.isfinite(v) and math.isfinite(w)):
            return False, 0.0, 0.0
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

    def _blocked(self, v, w, now):
        """Would the robot enter the margin of an obstacle before it could stop?"""
        c = self.cfg
        if (abs(v) < 1e-4 and abs(w) < 1e-4) or not len(self._points):
            return False
        # The scan is already old, so the robot has used up some of its distance.
        react = c.latency + max(0.0, now - self._scan_stamp)
        speed = max(abs(v), abs(self._last_out[0]))
        spin = max(abs(w), abs(self._last_out[1]))
        horizon = react + max(speed / (2 * c.decel), spin / (2 * c.ang_decel))

        start = self._clearance(self._points)
        steps = max(2, int(math.ceil(max(speed * horizon / 0.02, spin * horizon / 0.05))) + 1)
        k = speed / abs(v) if abs(v) > 1e-4 else 1.0    # still slowing down
        for t in np.linspace(0.0, horizon, steps)[1:]:
            th = w * k * t
            if abs(w) < 1e-6:
                x, y = v * k * t, 0.0
            else:
                x, y = v / w * math.sin(th), v / w * (1 - math.cos(th))
            d = self._points - (x, y)
            cs, sn = math.cos(th), math.sin(th)
            q = np.column_stack((d[:, 0] * cs + d[:, 1] * sn, -d[:, 0] * sn + d[:, 1] * cs))
            clear = self._clearance(q)
            # Moving away from something already close is allowed.
            if np.count_nonzero((clear < c.margin) & (clear < start - 1e-3)) >= c.min_hits:
                return True
        return False
