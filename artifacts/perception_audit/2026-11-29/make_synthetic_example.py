"""Deterministic synthetic timing example; no flight, simulator or sensor IO."""
import json,sys
from pathlib import Path
from types import SimpleNamespace as NS
ROOT=Path(__file__).resolve().parents[2];sys.path.insert(0,str(ROOT))
from control.perception_audit import PerceptionAudit
from control.dispatch_audit import DispatchAudit
OUT=Path(__file__).resolve().parent/'synthetic_example';OUT.mkdir(exist_ok=False)
p=PerceptionAudit(OUT/'Drone1.perception.json','Drone1')
for stamp,start,replaced in ((1,10.,True),(1,10.1,False),(2,10.6,True)):
 p.record(NS(raw_timestamp_ns=stamp,frame_valid=True,
  request_started_monotonic_seconds=start,received_monotonic_seconds=start+.01),
  loop_started=start,reader_returned=start+.011,raw_published=start+.012,
  processing_done=start+.21,finished=start+.215,raw_replaced=replaced,error=None)
p.save()
d=DispatchAudit(OUT/'Drone1.dispatch.json','Drone1')
for start,receive,stamp,call,duration in ((10.,10.01,1,10.15,.1),(10.,10.01,1,10.5,.08),
                                       (10.6,10.61,2,10.9,.1),(10.9,10.91,99,11.,.1)):
 d.record((start,receive,call-.02,.6,stamp),call,call+.001,duration,'client_submit_returned')
d.save()
(OUT/'SYNTHETIC_EXAMPLE.json').write_text(json.dumps(dict(
 evidence='deterministic synthetic test fixture only; not measured or live flight',
 expected_matched=3,expected_unmatched=1,flight_authorized=False),indent=2)+'\n')
