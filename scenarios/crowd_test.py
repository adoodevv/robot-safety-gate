#!/usr/bin/env python3
"""Stress test: random curved driving among walking people, on good and bad hardware.

The planner is deliberately poor: it picks a new random curve every 2 s and never avoids
anything. People do not avoid a moving robot either.

  python3 scenarios/crowd_test.py            # 100 one-minute runs per row
"""
import argparse
import functools
import json
import math
import multiprocessing
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from run_scenarios import ANGLES, LOW_ANGLES, LOW_RANGE, LOW_X, N  # noqa: E402
from diff_drive_safety.gate import STOPPED, GateConfig, SafetyGate  # noqa: E402

DT, HALF, LEG, PEOPLE = 0.01, 3.0, 0.06, 3
HARDWARE = {                # real braking [m/s^2] and command delay [s]; assumed 1.0 and 0.15
    'as assumed': (1.1, 0.08),
    'brakes half as strong': (0.5, 0.08),
    'brakes a quarter as strong': (0.25, 0.08),
    'slow motors': (1.1, 0.25),
}


def scan(pose, legs, angles, rng, low):
    x, y, th = pose
    c, s = np.cos(angles + th), np.sin(angles + th)
    if low:
        x, y = x + LOW_X * math.cos(th), y + LOW_X * math.sin(th)
    with np.errstate(divide='ignore', invalid='ignore'):
        r = np.minimum(np.abs(np.where(c > 0, HALF - x, -HALF - x) / c),
                       np.abs(np.where(s > 0, HALF - y, -HALF - y) / s))
    for ox, oy in legs - (x, y):
        b = ox * c + oy * s
        disc = b * b - (ox * ox + oy * oy - LEG ** 2)
        hit = (disc > 0) & (b > 0)
        r[hit] = np.minimum(r[hit], b[hit] - np.sqrt(disc[hit]))
    r += rng.normal(0, 0.01, len(r))
    if low:
        r[r > LOW_RANGE] = np.inf
    return r


def run(seed, hardware, gated=True, config=None, seconds=60.0):
    decel, delay = HARDWARE[hardware]
    world, noise = np.random.default_rng([7, seed]), np.random.default_rng([8, seed])
    people = world.uniform(-2.7, 2.7, (PEOPLE, 2))
    people[np.hypot(*people.T) < 1.0] += 1.2
    speed = world.uniform(0.4, 1.4, PEOPLE) * (world.random(PEOPLE) < 0.67)
    heading = world.uniform(-math.pi, math.pi, PEOPLE)
    gate = SafetyGate(GateConfig(require_low=True, **(config or {})))
    pose, vel, pipe = np.zeros(3), [0.0, 0.0], []
    applied, cmd, touching, stopped_at = (0.0, 0.0), (0.3, 0.0), False, None
    out = dict(contacts=0, moving_s=0.0, distance_m=0.0, resets=0, weak_brakes=False)

    for i in range(int(seconds / DT)):
        t = i * DT
        if i % 200 == 0:
            cmd = (world.uniform(0.15, 0.4), world.uniform(-0.8, 0.8))
        for j in range(PEOPLE):
            step = people[j] + DT * speed[j] * np.array(
                [math.cos(heading[j]), math.sin(heading[j])])
            near = math.hypot(*(step - pose[:2])) < 0.45 and abs(vel[0]) < 0.02
            if np.abs(step).max() > 2.75 or near:   # walls, or a robot standing still
                heading[j] = world.uniform(-math.pi, math.pi)
            else:
                people[j] = step
        side = 0.09 * np.column_stack((-np.sin(heading), np.cos(heading)))
        legs = np.vstack((people + side, people - side))

        if gated:
            if i % 10 == 0:
                gate.update_scan(scan(pose, legs, ANGLES, noise, False), ANGLES[0],
                                 2 * math.pi / N, 0.05, 10.0, t)
            if i % 10 == 5:
                gate.update_low_scan(scan(pose, legs, LOW_ANGLES, noise, True), LOW_ANGLES[0],
                                     LOW_ANGLES[1] - LOW_ANGLES[0], 0.03, LOW_RANGE, t)
        if i % 5 == 0:
            release = cmd
            if gated:
                gate.update_odom(*(pose + noise.normal(0, 0.003, 3)), *vel, t)
                if i > 5 and gate.mode == STOPPED:      # someone walks over and resets it
                    stopped_at = t if stopped_at is None else stopped_at
                    if t - stopped_at > 5.0 or i == 10:
                        if gate.reset(t)[0]:
                            out['resets'] += i > 10
                            stopped_at = None
                gate.update_auto(*cmd, t)
                d = gate.step(t)
                out['weak_brakes'] |= d.reason == 'weak_brakes'
                release = (d.v, d.w)
            pipe.append((t + delay, release))
        while pipe and pipe[0][0] <= t:
            applied = pipe.pop(0)[1]
        for j, lim in enumerate((decel, 3.0)):
            vel[j] += max(-lim * DT, min(lim * DT, applied[j] - vel[j]))
        pose[2] += vel[1] * DT
        pose[0] = np.clip(pose[0] + vel[0] * math.cos(pose[2]) * DT, -2.75, 2.75)
        pose[1] = np.clip(pose[1] + vel[0] * math.sin(pose[2]) * DT, -2.75, 2.75)

        moving = abs(vel[0]) > 0.02 or abs(vel[1]) > 0.05
        out['moving_s'] += moving * DT
        out['distance_m'] += abs(vel[0]) * DT
        d = legs - pose[:2]
        c, s = math.cos(pose[2]), math.sin(pose[2])
        gap = gate._clearance(np.column_stack(
            (d[:, 0] * c + d[:, 1] * s, -d[:, 0] * s + d[:, 1] * c))).min() - LEG
        if gap <= 0 and moving and not touching:
            out['contacts'] += 1
        touching = gap <= 0 or (touching and gap < 0.03)
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--runs', type=int, default=100)
    p.add_argument('--first-seed', type=int, default=0)
    p.add_argument('--out', default=os.path.join(os.path.dirname(__file__), 'crowd_results.json'))
    a = p.parse_args()
    rows = [('no gate', 'as assumed', dict(gated=False)),
            ('gate', 'as assumed', {}),
            ('gate, always needs a reset', 'as assumed',
             dict(config=dict(resume_delay=0.0, slow_headway=0.0)))]
    for hw in list(HARDWARE)[1:]:
        rows += [('gate', hw, {}),
                 ('gate, no brake check', hw, dict(config=dict(brake_ratio=0.0)))]
    results = []
    print(f'{"":28}{"hardware":28}{"contacts":>9}{"moving":>8}{"metres":>8}{"resets":>8}'
          f'{"weak brakes found":>19}')
    with multiprocessing.Pool() as pool:
        for name, hw, kw in rows:
            r = pool.map(functools.partial(run, hardware=hw, **kw),
                         range(a.first_seed, a.first_seed + a.runs))
            s = dict(name=name, hardware=hw, runs=a.runs,
                     contacts=sum(x['contacts'] for x in r),
                     moving_percent=round(100 * sum(x['moving_s'] for x in r) / (60 * a.runs)),
                     distance_m=round(sum(x['distance_m'] for x in r)),
                     human_resets=int(sum(x['resets'] for x in r)),
                     runs_weak_brakes_found=int(sum(x['weak_brakes'] for x in r)))
            results.append(s)
            print(f'{name:28}{hw:28}{s["contacts"]:9}{s["moving_percent"]:7}%{s["distance_m"]:8}'
                  f'{s["human_resets"]:8}{s["runs_weak_brakes_found"]:19}', flush=True)
    with open(a.out, 'w') as f:
        json.dump(results, f, indent=2)


if __name__ == '__main__':
    main()
