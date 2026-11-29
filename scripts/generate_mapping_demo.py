"""Generate an explicitly SYNTHETIC scan replay. Does not connect to AirSim."""
import argparse
import json
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from mapping.pointcloud_stream import validate_scan


def generate(path, frames=48):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(7)
    floor = np.column_stack((rng.uniform(-4, 24, 3200), rng.uniform(-13, 13, 3200), np.zeros(3200)))
    surfaces = [floor]
    for x, y, radius in ((6, -3, 1.2), (12, 4, 1.5), (19, -2, 1.8)):
        angle = rng.uniform(0, 2 * np.pi, 1800)
        surfaces.append(np.column_stack((x+radius*np.cos(angle), y+radius*np.sin(angle), rng.uniform(-7, 0, 1800))))
    wall = np.column_stack((rng.uniform(0, 24, 2400), np.full(2400, 11.), rng.uniform(-7, 0, 2400)))
    world = np.vstack((*surfaces, wall))
    with path.open('x', encoding='utf-8', newline='\n') as output:
        for i in range(frames):
            t = i / max(1, frames-1)
            origin = np.array([t*18-2, -7+2*np.sin(t*3), -2.])
            points = world[np.linalg.norm(world-origin, axis=1) < 9.]
            points = points[rng.choice(len(points), min(2800, len(points)), replace=False)]
            scan = dict(type='mapping.scan', version=1, frame='world_ned', source_kind='synthetic',
                        vehicle_name='Drone1', stream_id='synthetic-cylinders-v1', sequence=i,
                        captured_unix_ms=1795910400000+i*500, sim_timestamp_ns=str((i+1)*500_000_000),
                        origin_ned_m=origin.tolist(), points_ned_m=points.astype('float32').ravel().tolist())
            validate_scan(scan)
            output.write(json.dumps(scan, separators=(',', ':'))+'\n')
    return path


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', default='runs/mapping/synthetic_demo.jsonl')
    args = parser.parse_args()
    print(generate(args.output))
