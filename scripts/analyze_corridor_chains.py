"""Offline route-preserving C2 chain replay; no AirSim connection."""
import argparse
from collections import Counter
import json
from pathlib import Path
import sys
import time
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from planners.route_replay import read_snapshot,replay_snapshot,restore_snapshot
from planners.corridor_chain import compact_route,propose_corridor_chain


def analyze(path,assume_zero_acceleration=False):
    data=read_snapshot(path)
    replay=replay_snapshot(data,functional=True)
    route=replay['comparison'].get('routes',{}).get('reference')
    result=dict(file=path.name,online_permission=False,execution_changed=False)
    if not route or data['request'].get('velocity_xy') is None:
        return dict(result,status='insufficient_preview_or_velocity')
    try:
        points=compact_route(route)
    except ValueError as exc:
        return dict(result,status='route_budget_rejected',reason=str(exc))
    grid,field=restore_snapshot(data)
    started=time.perf_counter()
    recorded_acceleration=data['request'].get('acceleration_xy')
    acceleration=None if assume_zero_acceleration else recorded_acceleration
    report=propose_corridor_chain(points,data['request']['velocity_xy'],grid,field,
        acceleration=acceleration if acceleration is not None else (0.,0.),**data['limits'])
    result.update(report,status=report['reason'],route=points,
                  initial_acceleration_assumed_zero=acceleration is None,
                  recorded_acceleration_xy=recorded_acceleration,
                  acceleration_source=('diagnostic_zero_override' if assume_zero_acceleration
                    else 'snapshot_reported_estimate' if acceleration is not None else 'explicit_zero_assumption'),
                  source_snapshot_changed=replay['source_code_changed'],
                  analysis_ms=(time.perf_counter()-started)*1000)
    return result


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--snapshot',type=Path,nargs='+',required=True)
    p.add_argument('--output-json',type=Path,required=True)
    p.add_argument('--assume-zero-acceleration',action='store_true',
                   help='Diagnostic counterfactual only; never discard recorded measurements for flight')
    args=p.parse_args()
    if len(args.snapshot)>32:p.error('At most 32 snapshots')
    rows=[analyze(path,args.assume_zero_acceleration) for path in args.snapshot]
    output=dict(offline_only=True,online_permission=False,execution_changed=False,
                diagnostic_zero_override=args.assume_zero_acceleration,
                statuses=dict(Counter(r['status'] for r in rows)),cases=rows)
    args.output_json.parent.mkdir(parents=True,exist_ok=True)
    args.output_json.write_text(json.dumps(output,indent=2,allow_nan=False)+'\n',encoding='utf-8')
    print(json.dumps([dict(file=r['file'],status=r['status'],legs=len(r.get('route',[]))-1,
        selected=r.get('selected'),analysis_ms=r.get('analysis_ms'),
        reasons=r.get('check_reason_counts',{})) for r in rows]))


if __name__=='__main__':main()
