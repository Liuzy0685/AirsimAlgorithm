"""Replay bounded JSON snapshots without connecting to AirSim."""
import argparse
import json
from pathlib import Path
import sys

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from planners.route_replay import read_snapshot, replay_snapshot


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--snapshot',type=Path,nargs='+',required=True)
    parser.add_argument('--output-json',type=Path,required=True)
    parser.add_argument('--timed',action='store_true',help='Apply the runtime 12ms deadline')
    args = parser.parse_args()
    if len(args.snapshot) > 32:
        parser.error('At most 32 snapshots per invocation')
    outputs = []
    for path in args.snapshot:
        data = read_snapshot(path)
        result = replay_snapshot(data,functional=not args.timed)
        result['input_file'] = str(path)
        outputs.append(result)
    args.output_json.parent.mkdir(parents=True,exist_ok=True)
    args.output_json.write_text(json.dumps(outputs,indent=2,allow_nan=False)+'\n',encoding='utf-8')
    print(json.dumps([dict(file=r['input_file'],runtime_status=r['runtime_status'],
        replay_status=r['comparison']['status'],source_code_changed=r['source_code_changed'],
        deadline_disabled=r['deadline_disabled'],wall_compute_ms=r['wall_compute_ms']) for r in outputs]))


if __name__ == '__main__':
    main()
