"""Join same-run host-monotonic perception/dispatch audits. No simulator calls."""
import argparse
from collections import defaultdict
import hashlib
import json
from pathlib import Path


def correlate(perception, dispatch):
    if perception.get('version') != 1 or dispatch.get('version') != 1:
        raise ValueError('unsupported audit version')
    if perception['vehicle'] != dispatch['vehicle']:
        raise ValueError('vehicle mismatch')
    index=defaultdict(list)
    counts=dict(advanced=0,repeated=0,regressed=0,invalid_or_missing=0)
    newest=None;updates=[]
    for row in perception['rows']:
        stamp=row['scan_timestamp_ns']
        if not row['frame_valid'] or stamp is None:
            counts['invalid_or_missing']+=1
        elif newest is None or int(stamp)>newest:
            counts['advanced']+=1;newest=int(stamp)
        elif int(stamp)==newest:counts['repeated']+=1
        else:counts['regressed']+=1
        if row['frame_valid'] and row['raw_replaced']:
            index[row['scan_timestamp_ns']].append(row)
            if row['raw_published_s'] is not None:updates.append(row['raw_published_s'])
    gaps=[(b-a)*1000 for a,b in zip(updates,updates[1:])]
    if any(g<0 for g in gaps):raise ValueError('raw publication time regressed')
    joined=[];missing=0
    for sample in dispatch['samples']:
        row=dict(zip(dispatch['sample_columns'],sample))
        if row['outcome']!='client_submit_returned':continue
        at=row['client_call_monotonic_s']
        request=at-row['lidar_request_age_ms']/1000
        matches=[r for r in index[row['scan_timestamp_ns']]
            if r['request_started_s'] is not None and r['raw_published_s'] is not None
            and abs(r['request_started_s']-request)<1e-6 and r['raw_published_s']<=at]
        if len(matches)!=1:
            missing+=1;continue
        r=matches[0];received=r['received_s']
        if received is None:
            missing+=1;continue
        joined.append(dict(client_call_monotonic_s=at,scan_timestamp_ns=row['scan_timestamp_ns'],
            request_to_receive_ms=(received-request)*1000,
            receive_to_raw_publish_ms=(r['raw_published_s']-received)*1000,
            raw_publish_to_dispatch_ms=(at-r['raw_published_s'])*1000,
            processing_after_raw_publish_ms=None if r['processing_done_s'] is None else
                (r['processing_done_s']-r['raw_published_s'])*1000,
            processing_completed_before_dispatch=r['processing_done_s'] is not None and r['processing_done_s']<=at,
            lidar_request_age_ms=row['lidar_request_age_ms'],budget_after_duration_ms=row['budget_after_duration_ms']))
    return dict(vehicle=dispatch['vehicle'],matched=len(joined),unmatched=missing,
        timestamp_observations=counts,
        observed_raw_publication_gaps_ms=dict(count=len(gaps),maximum=max(gaps)) if gaps else None,
        perception_overwritten=perception['overwritten'],perception_invalid_contexts=perception['invalid_contexts'],
        dispatch_overwritten=dispatch['overwritten'],dispatch_invalid_contexts=dispatch['invalid_contexts'],
        scope='Same-host, same-run monotonic times required. No proof of scan generation time, server ACK or causal root cause.',
        tightest_budget_samples=sorted(joined,key=lambda r:r['budget_after_duration_ms'])[:20])


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--perception',type=Path,required=True)
    parser.add_argument('--dispatch',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    report=correlate(json.loads(args.perception.read_text(encoding='utf-8')),
                     json.loads(args.dispatch.read_text(encoding='utf-8')))
    report['input_sha256']={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in (args.perception,args.dispatch)}
    args.output.parent.mkdir(parents=True,exist_ok=True)
    with args.output.open('x',encoding='utf-8') as stream:json.dump(report,stream,indent=2,allow_nan=False)
    print(json.dumps({k:report[k] for k in ('vehicle','matched','unmatched')}))


if __name__=='__main__':main()
