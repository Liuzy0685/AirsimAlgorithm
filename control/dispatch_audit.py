"""Opt-in client RPC-boundary measurements; no file IO in flight callbacks."""
from collections import deque
import json
import math
import os
from pathlib import Path

import numpy as np


class DispatchAudit:
    def __init__(self, path, vehicle, capacity=8192):
        self.path, self.vehicle = Path(path), vehicle
        self.rows = deque(maxlen=capacity)
        self.total, self.invalid_contexts = 0, 0

    def record(self, context, started, returned, duration, outcome):
        try:
            requested, received, state_at, limit, scan_id = context
            values = (requested, received, state_at, limit, started, returned, duration)
            if not all(type(v) in (int,float) and math.isfinite(v) for v in values):
                raise ValueError('invalid timing')
            if not 0 <= requested <= received <= started <= returned or state_at > started or limit <= 0:
                raise ValueError('inconsistent timing')
            self.total += 1
            self.rows.append((started, (returned-started)*1000, (started-requested)*1000,
                             (started-received)*1000, (started-state_at)*1000, duration*1000,
                             (min(requested+limit,state_at+limit)-started-duration)*1000,
                             str(scan_id), outcome))
        except Exception:
            self.invalid_contexts += 1

    def save(self):
        rows = list(self.rows)
        keys = ('rpc_submit_ms','lidar_request_age_ms','lidar_receive_age_ms','state_age_ms',
                'command_duration_ms','budget_after_duration_ms')
        summary = {}
        for i,key in enumerate(keys,1):
            values = [row[i] for row in rows if row[-1] == 'client_submit_returned']
            summary[key] = dict(count=len(values), median=float(np.median(values)),
                p95=float(np.percentile(values,95)), minimum=min(values), maximum=max(values)) if values else None
        report = dict(version=1, vehicle=self.vehicle, total=self.total, retained=len(rows),
                      overwritten=max(0,self.total-len(rows)), invalid_contexts=self.invalid_contexts,
                      summary=summary, samples=rows,
                      sample_columns=['client_call_monotonic_s',*keys,'scan_timestamp_ns','outcome'],
                      scope='client RPC invocation boundary, not server acknowledgement or actuator execution',
                      server_acknowledged=False)
        self.path.parent.mkdir(parents=True,exist_ok=True)
        self.path.write_text(json.dumps(report,indent=2,allow_nan=False)+'\n',encoding='utf-8')
        return report


def optional_dispatch_audit(vehicle):
    directory=os.environ.get('UAV_GATEWAY_AUDIT')
    return DispatchAudit(Path(directory)/f'{vehicle}.dispatch.json',vehicle) if directory else None
