"""Synthetic paired benchmark; does not connect to a simulator or prove flight speedup."""
import argparse
from collections import Counter
import json
from pathlib import Path
import random
import statistics
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from mapping.distance_field import DistanceField
from planners.route_time_shadow import compare_local_routes


def run(repeats=8):
    randomizer = random.Random(20261203)
    scenarios = {f'long_wall_{n}': [(i * .01, -3.) for i in range(n)]
                 for n in (50, 500, 2000, 8000)}
    scenarios['dense_near_8000'] = [(randomizer.uniform(-2, 6), randomizer.uniform(-2, 2))
                                     for _ in range(8000)]
    rows = []
    for name, obstacles in scenarios.items():
        field = DistanceField(obstacles)
        values = {'scalar': [], 'batch': []}
        # Alternate order to reduce warm-up/order bias. Both backends get the
        # same immutable field, endpoints and fully-known synthetic predicate.
        for i in range(repeats):
            for backend in (('scalar', 'batch') if i % 2 == 0 else ('batch', 'scalar')):
                values[backend].append(compare_local_routes((0., 0.), (4., 0.), 0.,
                    field, lambda x,y: True, batch_clearance=backend == 'batch'))
        for backend, reports in values.items():
            rows.append(dict(scenario=name, obstacle_count=len(obstacles),
                backend=backend, repeats=repeats,
                statuses=dict(Counter(r['status'] for r in reports)),
                median_ms=statistics.median(r['compute_ms'] for r in reports),
                max_ms=max(r['compute_ms'] for r in reports)))
    return dict(budget_ms=12., scenarios=rows,
        limitation='Synthetic geometry, fully-known query, same inputs; not flight time or a worst-case bound')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-json', type=Path, required=True)
    args = parser.parse_args()
    report = run()
    args.output_json.parent.mkdir(parents=True, exist_ok=True)
    args.output_json.write_text(json.dumps(report, indent=2, allow_nan=False)+'\n', encoding='utf-8')
    print(json.dumps(report))


if __name__ == '__main__':
    main()
