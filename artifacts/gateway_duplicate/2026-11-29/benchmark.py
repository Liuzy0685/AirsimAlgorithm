"""ABBA duplicate geometry microbenchmark; no simulator, RPC or flight."""
import ast,hashlib,json,subprocess,sys,textwrap,time,types
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[2];sys.path[:0]=[str(ROOT),str(ROOT/'tests')]
from test_swarm_wiring import bridge_fixture
from test_gateway_freshness import scan
import control.swarm_flight_bridge as module
OUT=Path(__file__).resolve().parent
baseline=subprocess.check_output(['git','show','73ba0d2:control/swarm_flight_bridge.py'],cwd=ROOT,text=True)
tree=ast.parse(baseline)
cls=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='SwarmFlightBridge')
method=next(n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name=='update_lidar')
namespace=dict(module.__dict__);exec(compile(ast.Module(body=[method],type_ignores=[]),'<baseline>','exec'),namespace)
old=namespace['update_lidar'];new=module.SwarmFlightBridge.update_lidar
frame=scan(2_000_000_000)
frame.point_cloud_sensor=np.random.default_rng(1).uniform(-20,20,(8000,3)).astype(np.float32)
frame.point_count=8000
rows=[];reference=None
for version in ('baseline','candidate','candidate','baseline'):
 b,_,_=bridge_fixture();b.update_lidar=types.MethodType(old if version=='baseline' else new,b)
 b.update_lidar(frame,navigation=False)
 if reference is None:reference=b.points_world.copy()
 else:np.testing.assert_array_equal(reference,b.points_world)
 original_at=b.points_at
 for _ in range(20):b.update_lidar(frame,navigation=False)
 samples=[]
 for _ in range(500):
  started=time.perf_counter();b.update_lidar(frame,navigation=False);samples.append((time.perf_counter()-started)*1000)
 np.testing.assert_array_equal(reference,b.points_world);assert b.points_at==original_at
 rows.append(dict(version=version,calls=len(samples),median_ms=float(np.median(samples)),p95_ms=float(np.percentile(samples,95))))
report=dict(scope='duplicate update_lidar geometry microbenchmark only; no RPC, full gateway, simulator or flight',
 baseline_commit='73ba0d2',points=8000,order='ABBA',geometry_and_original_age_unchanged=True,rows=rows,
 candidate_source_sha256=hashlib.sha256((ROOT/'control/swarm_flight_bridge.py').read_bytes()).hexdigest())
(OUT/'benchmark.json').write_text(json.dumps(report,indent=2)+'\n',encoding='utf-8');print(json.dumps(report,indent=2))
