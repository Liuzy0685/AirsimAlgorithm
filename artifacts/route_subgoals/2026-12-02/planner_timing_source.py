from pathlib import Path
import sys,json,time,statistics,math
from dataclasses import replace
import numpy as np,yaml
root=Path(r'D:\30817\Adrone\AirsimAlgorithm-git');sys.path.insert(0,str(root))
from mapping.distance_field import DistanceField
from planners.local_trajectory_planner import LocalTrajectoryPlanner
from planners.route_subgoals import RouteSubgoalSelector
from flight_modes.automatic_mode import _build_trajectory_params
p=_build_trajectory_params(yaml.safe_load((root/'configs/city/modular_low_poly_city/trajectory_1.yaml').read_text(encoding='utf-8')))
wall=[(float(x),-1.5) for x in np.arange(-2,5.01,.1)]
# Same observed point set for both variants; no sensor RPC or ground-truth map.
points=wall+[(8*math.cos(i*.01),8*math.sin(i*.01)) for i in range(629)]
field=DistanceField(points);route=[(0,0),(6,0),(6,-8)]
rows={'baseline':[],'route_subgoals':[]}
for iteration in range(45):
 for name in (('baseline','route_subgoals') if iteration%2==0 else ('route_subgoals','baseline')):
  params=replace(p,route_subgoals_enabled=(name=='route_subgoals'))
  planner=LocalTrajectoryPlanner(params)
  start=time.perf_counter()
  result=planner.plan((0,0,-2),0,(6,-8),route,field,global_path_version=1,known_free_query=lambda x,y:True,speed_mps=1.)
  rows[name].append(dict(wall_ms=(time.perf_counter()-start)*1000,selected=result.selected is not None,budget=result.budget_exhausted,
   guide_valid=result.route_guidance.valid if result.route_guidance else None,fallback=result.fallback_reason))
summary={}
for name,samples in rows.items():
 values=[r['wall_ms'] for r in samples]
 summary[name]=dict(count=len(samples),median_ms=statistics.median(values),p95_ms=float(np.percentile(values,95)),max_ms=max(values),
  selected=sum(r['selected'] for r in samples),budget_exhausted=sum(r['budget'] for r in samples),route_invalid=sum(r['guide_valid'] is False for r in samples))
report=dict(kind='offline planner wall time; not flight time',obstacle_point_count=len(points),budget_ms=p.max_compute_ms,summary=summary,samples=rows)
out=Path(r'D:\30817\Adrone\AirsimAlgorithm-feature-wang\tmp\route_subgoals\benchmark.json');out.write_text(json.dumps(report,indent=2),encoding='utf-8');print(json.dumps(summary,indent=2))
