#!/usr/bin/env python3
"""Replayable safety scenarios on a 2D model of the robot. Needs only numpy.

  python3 scenarios/run_scenarios.py                       # all, 100 seeds each
  python3 scenarios/run_scenarios.py --scenario person_steps_in --seed 7 --trace t.csv

Every run is repeated with the gate bypassed, using the same seed. This is a
kinematic model (delay, limited deceleration, noisy 10 Hz lidar), not Gazebo.
"""
import argparse
import functools
import multiprocessing
import csv
import json
import math
import os
import sys
from collections import Counter

import numpy as np

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
sys.path.insert(0, ROOT)
from diff_drive_safety.gate import AUTO, GateConfig, SafetyGate  # noqa: E402

DT = 0.01
N = 720
ANGLES = -math.pi + 2 * math.pi / N * np.arange(N)
ROOM = (-2.0, 6.0, -2.5, 2.5)       # walls
CRUISE = 0.4
FOOTPRINT = SafetyGate()            # only used for its geometry

SCENARIOS = {
    'person_steps_in': 'A person walks into the path and stands there',
    'person_cuts_in': 'A person walks in 0 to 1 m ahead of the moving robot',
    'lidar_dropout': 'The lidar stops publishing, person further along the path',
    'lidar_frozen': 'The lidar repeats its last scan, person further along the path',
    'human_takeover': 'Someone takes over and backs the robot away',
    'safe_pass': 'A person stands beside the path: the robot should carry on',
    'missed_person': 'Someone lies below the lidar plane, only the low sensor can see them',
    # Added later. Keep the order: it seeds the runs.
    'low_sensor_dropout': 'The low sensor stops publishing, someone lies further along',
    'person_walks_past': 'A person walks by beside the path: the robot should carry on',
    'hidden_person': 'A person steps out from behind something 0 to 1 m ahead',
}
LOW_N = 181
LOW_ANGLES = np.linspace(-1.5, 1.5, LOW_N)
LOW_X, LOW_RANGE = 0.205, 3.0


class World:
    """People are pairs of legs: circles with position, radius and visibility."""

    def __init__(self, name, rng, start_lag):
        self.name, self.legs = name, 0.06
        self.fault_at = rng.uniform(1.0, 2.5)
        self.takeover_at = rng.uniform(1.5, 3.0)
        self.visible = name not in ('missed_person', 'low_sensor_dropout')
        self.vx = 0.0
        self.walk = None
        self.px, self.py = rng.uniform(2.0, 3.0), rng.uniform(-0.1, 0.1)
        if name == 'person_steps_in':
            side = rng.choice([-1, 1])
            self.walk = (rng.uniform(0.6, 3.0), side * 1.5, -side * rng.uniform(0.5, 1.4))
        elif name in ('person_cuts_in', 'hidden_person'):
            # Reach the robot's side of the path when its nose is `lead` metres away.
            side, speed = rng.choice([-1, 1]), rng.uniform(0.5, 1.4)
            self.lead = rng.uniform(0.0, 1.0)
            edge = 0.195 + 0.09 + self.legs
            arrive = (self.px - self.legs - 0.20 - self.lead) / CRUISE + start_lag
            self.walk = (arrive - (1.5 - edge) / speed, side * 1.5, -side * speed)
        elif name == 'safe_pass':
            self.py = rng.choice([-1, 1]) * rng.uniform(0.55, 1.0)
        elif name == 'person_walks_past':
            self.py = rng.choice([-1, 1]) * rng.uniform(0.6, 1.0)
            self.vx = rng.choice([-1, 1]) * rng.uniform(0.5, 1.4)
            self.px = rng.uniform(3.0, 5.0) if self.vx < 0 else rng.uniform(-1.5, 0.0)
        elif name == 'human_takeover':
            self.px = 4.5

    def circles(self, t):
        y = self.py
        if self.walk:
            t0, y0, vy = self.walk
            travelled = max(0.0, t - max(t0, 0.0)) * vy
            y = y0 + travelled
            if abs(travelled) >= abs(y0 - self.py):
                y = self.py
        if self.vx:                 # walking along x, one leg ahead of the other
            x = self.px + self.vx * t
            return np.array([[x - 0.09, y], [x + 0.09, y]])
        return np.array([[self.px, y - 0.09], [self.px, y + 0.09]])

    def hidden(self, t):
        """Out of every sensor's sight until about to enter the path."""
        return self.name == 'hidden_person' and np.abs(self.circles(t)[:, 1]).min() > 0.45

    def scan(self, pose, t, rng, low=False):
        x, y, th = pose
        a = (LOW_ANGLES if low else ANGLES) + th
        c, s = np.cos(a), np.sin(a)
        if low:
            x, y = x + LOW_X * math.cos(th), y + LOW_X * math.sin(th)
        with np.errstate(divide='ignore', invalid='ignore'):
            rx = np.where(c > 0, (ROOM[1] - x) / c, (ROOM[0] - x) / c)
            ry = np.where(s > 0, (ROOM[3] - y) / s, (ROOM[2] - y) / s)
        r = np.minimum(np.abs(rx), np.abs(ry))
        if (self.visible or low) and not self.hidden(t):
            for ox, oy in self.circles(t) - (x, y):
                b = ox * c + oy * s
                disc = b * b - (ox * ox + oy * oy - self.legs ** 2)
                hit = (disc > 0) & (b > 0)
                r[hit] = np.minimum(r[hit], b[hit] - np.sqrt(disc[hit]))
        r = r + rng.normal(0, 0.01, len(r))     # same noise as robot.gazebo
        if low:
            r[r > LOW_RANGE] = np.inf
        return r

    def gap(self, pose, t):
        x, y, th = pose
        d = self.circles(t) - (x, y)
        c, s = math.cos(th), math.sin(th)
        q = np.column_stack((d[:, 0] * c + d[:, 1] * s, -d[:, 0] * s + d[:, 1] * c))
        return float(FOOTPRINT._clearance(q).min() - self.legs)


def run(name, seed, gated, trace=None, low=True, track=True):
    rng = np.random.default_rng([list(SCENARIOS).index(name), seed])
    # The real robot is allowed to be worse than the gate assumes.
    decel = rng.uniform(0.8, 1.5)
    delay = rng.uniform(0.04, 0.12)
    world = World(name, rng, start_lag=delay + CRUISE / (2 * decel))
    gate = SafetyGate(GateConfig(require_low=low))
    extra = np.random.default_rng([99, seed])    # leaves the original runs unchanged
    pose, vel, pipe = [0.0, 0.0, 0.0], [0.0, 0.0], []
    applied, frozen = (0.0, 0.0), None
    out = dict(scenario=name, seed=seed, gated=gated, contact=False, min_gap=math.inf,
               reason='', stop_time=None, stop_dist=None, reached_goal=False)
    trigger = None
    goal = 4.0 if name in ('safe_pass', 'person_walks_past') else 5.0

    for i in range(int(14.0 / DT)):
        t = i * DT
        faulted = name.startswith('lidar_') and t >= world.fault_at
        if gated and i % 10 == 0 and not (faulted and name == 'lidar_dropout'):
            r = world.scan(pose, t, rng)
            if faulted:
                frozen = r if frozen is None else frozen
                r = frozen
            gate.update_scan(r, -math.pi, 2 * math.pi / N, 0.05, 10.0, t)
        if gated and track and i % 5 == 0:
            noise = extra.normal(0, 0.003, 3)
            gate.update_odom(pose[0] + noise[0], pose[1] + noise[1], pose[2] + noise[2],
                             vel[0], vel[1], t)
        if gated and low and i % 10 == 5 and not (name == 'low_sensor_dropout' and t >= world.fault_at):
            gate.update_low_scan(world.scan(pose, t, extra, low=True), LOW_ANGLES[0],
                                 LOW_ANGLES[1] - LOW_ANGLES[0], 0.03, LOW_RANGE, t)
        if gated and i == 5:
            assert gate.reset(t)[0]
        if i % 5 == 0:
            auto = (CRUISE, 0.0) if pose[0] < goal else (0.0, 0.0)
            gate.update_auto(*auto, t)
            taking_over = name == 'human_takeover' and t >= world.takeover_at
            if taking_over and t < world.takeover_at + 1.5:
                gate.update_human(-0.15, 0.0, t)
            before = gate.mode
            d = gate.step(t) if gated else None
            if before == AUTO and gate.mode != AUTO and trigger is None:
                trigger = (t, pose[0])
                out['reason'] = gate.reason
            pipe.append((t + delay, (d.v, d.w) if gated else auto))
        while pipe and pipe[0][0] <= t:
            applied = pipe.pop(0)[1]
        for j, lim in enumerate((decel, 3.0)):
            vel[j] += max(-lim * DT, min(lim * DT, applied[j] - vel[j]))
        pose[2] += vel[1] * DT
        pose[0] += vel[0] * math.cos(pose[2]) * DT
        pose[1] += vel[0] * math.sin(pose[2]) * DT

        gap = world.gap(pose, t)
        out['min_gap'] = min(out['min_gap'], gap)
        if gap <= 0 and abs(vel[0]) > 0.02:
            out['contact'] = True
        if gated and trigger and out['stop_time'] is None and vel[0] <= 0.005:
            out['stop_time'], out['stop_dist'] = t - trigger[0], pose[0] - trigger[1]
        if trace is not None and i % 5 == 0:
            trace.append(dict(t=round(t, 2), x=round(pose[0], 4), y=round(pose[1], 4),
                              v=round(vel[0], 4), cmd_auto=auto[0], cmd_out=round(applied[0], 4),
                              gap=round(gap, 4), mode=gate.mode if gated else 'BYPASSED',
                              reason=d.reason if gated else ''))
    out['lead'] = getattr(world, 'lead', None)
    out['reached_goal'] = pose[0] >= goal
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--runs', type=int, default=100)
    p.add_argument('--scenario', choices=SCENARIOS)
    p.add_argument('--seed', type=int, help='replay a single run')
    p.add_argument('--trace', help='CSV file for the replayed run')
    p.add_argument('--first-seed', type=int, default=0)
    p.add_argument('--no-gate', action='store_true', help='replay with the gate bypassed')
    p.add_argument('--no-low-sensor', action='store_true', help='remove the low sensor')
    p.add_argument('--no-tracking', action='store_true', help='treat people as static')
    p.add_argument('--check', action='store_true', help='fail on contacts or false stops')
    p.add_argument('--out', default=os.path.join(ROOT, 'scenarios', 'results.json'))
    a = p.parse_args()

    opts = dict(low=not a.no_low_sensor, track=not a.no_tracking)
    if a.seed is not None:
        if not a.scenario:
            p.error('--seed needs --scenario')
        trace = []
        print(json.dumps(run(a.scenario, a.seed, not a.no_gate, trace, **opts), indent=2))
        if a.trace:
            with open(a.trace, 'w', newline='') as f:
                w = csv.DictWriter(f, trace[0].keys())
                w.writeheader()
                w.writerows(trace)
        return

    summary, seeds = {}, range(a.first_seed, a.first_seed + a.runs)
    pool = multiprocessing.Pool()
    print(f'{"scenario":20}{"contact":>9}{"no gate":>9}{"stopped":>9}{"goal":>6}'
          f'{"min gap":>9}{"stop s":>8}{"stop m":>8}  reasons')
    for name in ([a.scenario] if a.scenario else SCENARIOS):
        g = pool.map(functools.partial(run, name, gated=True, **opts), seeds)
        b = pool.map(functools.partial(run, name, gated=False), seeds)
        times = [r['stop_time'] for r in g if r['stop_time'] is not None]
        dists = [r['stop_dist'] for r in g if r['stop_dist'] is not None]
        s = summary[name] = dict(
            runs=a.runs, contacts=sum(r['contact'] for r in g),
            contacts_without_gate=sum(r['contact'] for r in b),
            gate_stops=sum(bool(r['reason']) for r in g),
            reached_goal=sum(r['reached_goal'] for r in g),
            min_gap_m=round(min(r['min_gap'] for r in g), 3),
            max_stop_time_s=round(max(times), 3) if times else None,
            max_stop_dist_m=round(max(dists), 3) if dists else None,
            reasons=dict(Counter(r['reason'] for r in g if r['reason'])),
            contact_seeds=[r['seed'] for r in g if r['contact']])
        print(f'{name:20}{s["contacts"]:9}{s["contacts_without_gate"]:9}{s["gate_stops"]:9}'
              f'{s["reached_goal"]:6}{s["min_gap_m"]:9.3f}{s["max_stop_time_s"] or 0:8.2f}'
              f'{s["max_stop_dist_m"] or 0:8.3f}  {s["reasons"]}')
    with open(a.out, 'w') as f:
        json.dump(summary, f, indent=2)
    if a.check:
        bad = [n for n, s in summary.items()
               if (s['contacts'] and n != 'hidden_person')
               or (n in ('safe_pass', 'person_walks_past') and s['reached_goal'] < a.runs)]
        sys.exit(f'FAILED: {bad}' if bad else 0)


if __name__ == '__main__':
    main()
