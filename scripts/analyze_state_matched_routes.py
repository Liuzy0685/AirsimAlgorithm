"""Evaluate state-matched curves on frozen snapshots; never connects to AirSim."""
import argparse
from collections import Counter
import json
from pathlib import Path
import sys
import time

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from planners.route_replay import read_snapshot,replay_snapshot,restore_snapshot
from planners.state_matched_trajectory import propose_state_matched


def analyze(path,bound_refinement_depth=4):
    data=read_snapshot(path)
    replay=replay_snapshot(data,functional=True)
    target=replay['comparison'].get('preview_target_xy')
    velocity=data['request'].get('velocity_xy')
    if target is None or velocity is None:
        return dict(file=Path(path).name,status='insufficient_preview_or_velocity',
                    execution_changed=False,online_permission=False)
    grid,field=restore_snapshot(data)
    began=time.perf_counter()
    report=propose_state_matched(data['request']['drone_position_ned'][:2],
        velocity,target,grid,field,bound_refinement_depth=bound_refinement_depth,**data['limits'])
    report.update(file=Path(path).name,analysis_ms=(time.perf_counter()-began)*1000,
        status='candidate_found' if report['selected'] is not None else 'not_certified',
        initial_velocity=velocity,target=target,
        model_reference=replay['comparison'].get('reference'),
        source_snapshot_changed=replay['source_code_changed'])
    return report


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--snapshot',type=Path,nargs='+',required=True)
    parser.add_argument('--output-json',type=Path,required=True)
    parser.add_argument('--bound-refinement-depth',type=int,choices=range(7),default=4)
    args=parser.parse_args()
    if len(args.snapshot)>32:parser.error('At most 32 snapshots')
    rows=[analyze(path,args.bound_refinement_depth) for path in args.snapshot]
    output=dict(offline_only=True,execution_changed=False,online_permission=False,
        statuses=dict(Counter(row['status'] for row in rows)),cases=rows,
        limitation='Sufficient frozen 2D bounds with assumed zero initial acceleration; not a live safety or speedup result')
    args.output_json.parent.mkdir(parents=True,exist_ok=True)
    args.output_json.write_text(json.dumps(output,indent=2,allow_nan=False)+'\n',encoding='utf-8')
    print(json.dumps([dict(file=r['file'],status=r['status'],selected=r.get('selected'),
        reasons=[t['reason'] for t in r.get('trials',[])],analysis_ms=r.get('analysis_ms')) for r in rows]))


if __name__=='__main__':main()
