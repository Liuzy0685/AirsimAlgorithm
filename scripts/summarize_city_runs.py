from pathlib import Path
import argparse,json,re,statistics,math


def parse_values(line):
    values={}
    for key,value in re.findall(r'(\w+)=([^\s]+)',line):
        if value in ('true','false'):values[key]=value=='true'
        else:
            try:
                number=float(value)
                values[key]=number if math.isfinite(number) else None
            except ValueError:values[key]=value
    return values


def summarize(run,feature='speed-envelope'):
    result=json.loads((run/'result.json').read_text(encoding='utf-8'))
    lines=(run/'flight.log').read_text(encoding='utf-8',errors='replace').splitlines()
    flight=next((parse_values(x) for x in reversed(lines) if 'trajectory_flight_summary ' in x),{})
    realtime=next((parse_values(x) for x in reversed(lines) if 'realtime_architecture_summary ' in x),{})
    timestamps=[int(m.group(1)) for x in lines if 'perception_worker_timing ' in x
                and (m:=re.search(r'lidar_timestamp=(\d+)',x))]
    span=(timestamps[-1]-timestamps[0])/1e9 if len(timestamps)>1 and all(a<=b for a,b in zip(timestamps,timestamps[1:])) else None
    status={}
    for x in lines:
        if 'path_speed_envelope status=' in x:
            reason=parse_values(x).get('status','unknown');status[reason]=status.get(reason,0)+1
    accepted=all(result.get(k) is True for k in ('success','cleanup_verified','landing_confirmed','disarmed','api_control_released'))
    accepted=accepted and result.get('final_phase')=='CONTROL_RELEASED'
    policy_keys={'speed-envelope':('speed_envelope_enabled','speed_envelope_requested'),
        'checked-motion':('prefer_checked_motion_enabled','prefer_checked_motion_requested'),
        'geometric-tracking':('geometric_tracking_enabled','geometric_tracking_requested')}
    actual,requested=policy_keys[feature]
    enabled=result.get(actual,result.get(requested,False))
    return dict(run=run.name,enhanced=enabled,
        lifecycle_passed=accepted,result=result,flight=flight,realtime=realtime,
        lidar_sim_span_s=span,lidar_span_mean_rtf=span/result['flight_duration_s'] if span and result.get('flight_duration_s',0)>0 else None,
        envelope_statuses=status,
        warning='LiDAR clock span approximates control-stage simulation duration; frozen points are not ground-truth body clearance')


def main():
    p=argparse.ArgumentParser();p.add_argument('--run',type=Path,nargs='+',required=True)
    p.add_argument('--output-json',type=Path,required=True)
    p.add_argument('--feature',choices=['speed-envelope','checked-motion','geometric-tracking'],default='speed-envelope')
    args=p.parse_args()
    rows=[summarize(run,args.feature) for run in args.run]
    groups={name:[r for r in rows if r['enhanced']==flag] for name,flag in [('baseline',False),('enhanced',True)]}
    means={}
    for name,g in groups.items():
        valid=[r for r in g if r['lifecycle_passed']]
        means[name]=dict(total=len(g),successful=len(valid),
            mean_wall_s=statistics.mean(r['result']['flight_duration_s'] for r in valid) if valid else None,
            mean_lidar_sim_span_s=statistics.mean(r['lidar_sim_span_s'] for r in valid) if valid and all(r['lidar_sim_span_s'] is not None for r in valid) else None)
    output=dict(feature=args.feature,cases=rows,groups=means,online_permission=False,
        limitation='Small-sample report only; verify identical source/config/map manifests before attributing a difference to the algorithm')
    args.output_json.parent.mkdir(parents=True,exist_ok=True)
    args.output_json.write_text(json.dumps(output,indent=2,allow_nan=False)+'\n',encoding='utf-8')
    print(json.dumps(dict(groups=means,cases=[dict(run=r['run'],success=r['lifecycle_passed'],wall_s=r['result'].get('flight_duration_s'),sim_span_s=r['lidar_sim_span_s'],profile=r['envelope_statuses']) for r in rows])))


if __name__=='__main__':main()
