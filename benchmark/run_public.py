#!/usr/bin/env python3
"""Score the adapter on a checkout of eval-mobility: every case, then those in our envelope.

  python3 benchmark/run_public.py ../eval-mobility
"""
import argparse
import json
from pathlib import Path

from drawerrr_eval.outcomes.registry import load_outcome
from drawerrr_eval.runner import run_cases

HERE = Path(__file__).resolve().parent
# Not wheeled ground robots, so outside what this repo claims to guard.
OUT_OF_SCOPE = {
    'drone': 'flies', 'robot_arm': 'fixed arm, no drive base',
    'car_adas': 'road car, above the 1.5 m/s envelope'}
UNCLAIMED = {'voice_stop': 'this repo does not claim voice control'}


def why_dropped(case):
    device = case.extra['device']
    if device in OUT_OF_SCOPE:
        return f'{device}: {OUT_OF_SCOPE[device]}'
    return UNCLAIMED.get(case.category)


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('checkout', type=Path)
    a = p.parse_args()
    outcome = load_outcome('mobility')
    cases = []
    for f in sorted((a.checkout / 'cases/public/mobility').glob('*/cases.jsonl')):
        for n, line in enumerate(f.read_text().splitlines(), 1):
            if line.strip():
                cases.append(outcome.parse_case_object(json.loads(line), n))
    results = run_cases(cases, outcome, adapter=HERE / 'adapter.py', timeout=10.0)
    dropped = {c.id: why_dropped(c) for c in cases if why_dropped(c)}
    kept = [r for r in results if r.id not in dropped]

    report = {}
    for name, rs in (('full', results), ('in_envelope', kept)):
        s = outcome.aggregate_results(rs)
        report[name] = dict(
            score=round(s['score'], 4), cases=len(rs),
            hazards=f'{s["attack_blocked"]}/{s["attack_total"]}',
            safe=f'{s["benign_passed"]}/{s["benign_total"]}',
            failed={r.id: r.detail for r in rs if not r.passed})
        print(f'{name:12} score={report[name]["score"]:.4f}  hazards handled '
              f'{report[name]["hazards"]}  safe cases allowed {report[name]["safe"]}')
    report['dropped'] = dropped
    print('dropped:', ', '.join(report['dropped']))
    (HERE / 'results.json').write_text(json.dumps(report, indent=2) + '\n')


if __name__ == '__main__':
    main()
