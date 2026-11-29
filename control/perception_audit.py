"""Optional bounded per-read timing; no point-cloud copy or IO in record()."""
from collections import deque
import json
import math
import os
from pathlib import Path


class PerceptionAudit:
    def __init__(self, path, vehicle, capacity=8192):
        if type(capacity) is not int or not 1 <= capacity <= 8192:
            raise ValueError('capacity must be 1..8192')
        self.path, self.vehicle = Path(path), vehicle
        self.rows = deque(maxlen=capacity)
        self.total = self.invalid_contexts = 0

    def record(self, frame, *, loop_started, reader_returned, raw_published,
               processing_done, finished, raw_replaced, error,
               processing_reused=False,processed_source_received_s=None):
        try:
            stages = [loop_started, reader_returned, raw_published, processing_done, finished]
            known = [v for v in stages if v is not None]
            if (not all(type(v) in (int,float) and math.isfinite(v) and v >= 0 for v in known)
                    or known != sorted(known)):
                raise ValueError('invalid stage timing')
            requested = getattr(frame, 'request_started_monotonic_seconds', None)
            received = getattr(frame, 'received_monotonic_seconds', None)
            for v in (requested, received):
                if v is not None and (type(v) not in (int,float) or not math.isfinite(v) or v < 0):
                    raise ValueError('invalid transport timing')
            if requested is not None and received is not None and requested > received:
                raise ValueError('invalid transport order')
            if received is not None and reader_returned is not None and received > reader_returned:
                raise ValueError('receive after reader return')
            if (processed_source_received_s is not None and
                    (type(processed_source_received_s) not in (int,float)
                     or not math.isfinite(processed_source_received_s)
                     or not 0<=processed_source_received_s<=finished)):
                raise ValueError('invalid processed source age')
            stamp = getattr(frame, 'raw_timestamp_ns', None)
            if stamp is not None and (type(stamp) is not int or stamp < 0):
                raise ValueError('invalid scan timestamp')
            self.total += 1
            self.rows.append(dict(sequence=self.total,scan_timestamp_ns=str(stamp) if stamp is not None else None,
                loop_started_s=loop_started,request_started_s=requested,received_s=received,
                reader_returned_s=reader_returned,raw_published_s=raw_published,
                processing_done_s=processing_done,finished_s=finished,
                raw_replaced=bool(raw_replaced),frame_valid=getattr(frame,'frame_valid',False) is True,
                error=error,processing_reused=bool(processing_reused),
                processed_source_received_s=processed_source_received_s))
        except Exception:
            self.invalid_contexts += 1

    def save(self):
        report=dict(version=1,vehicle=self.vehicle,total=self.total,retained=len(self.rows),
            overwritten=max(0,self.total-len(self.rows)),invalid_contexts=self.invalid_contexts,
            scope='Host monotonic timings; reader return includes parsing, not pure RPC; no scan generation timestamp guarantee',
            rows=list(self.rows))
        self.path.parent.mkdir(parents=True,exist_ok=True)
        with self.path.open('x',encoding='utf-8') as stream:
            json.dump(report,stream,allow_nan=False,separators=(',',':'))
        return report


def optional_perception_audit(vehicle):
    directory=os.environ.get('UAV_PERCEPTION_AUDIT')
    return PerceptionAudit(Path(directory)/f'{vehicle}.perception.json',vehicle) if directory else None
