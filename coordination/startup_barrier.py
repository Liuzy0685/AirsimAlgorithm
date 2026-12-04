"""Per-run preflight barrier. Ready files never substitute for fresh state."""
import json,time,math
from pathlib import Path
from coordination.operator_common import atomic_json
from control.local_simulator_identity import local_simulator_identity

class StartupBarrier:
    def __init__(self,directory,task_id,names,name,timeout):
        self.directory=Path(directory);self.task_id=task_id;self.names=tuple(names);self.name=name;self.timeout=timeout
        self.identity=local_simulator_identity();self.released=False
        self.read_error_count=0;self.diagnostic=dict(reason="not_checked")
    def publish(self):
        self.directory.mkdir(parents=True,exist_ok=True)
        path=self.directory/(self.name+'.json')
        if path.exists():raise RuntimeError('startup barrier refuses stale/duplicate ready marker')
        atomic_json(path,dict(task_id=self.task_id,vehicle=self.name,identity=self.identity,ready_at=time.monotonic()))
    def ready(self):
        if any(self.directory.glob('*.abort')):raise RuntimeError('fleet preflight aborted')
        records=[]
        for name in self.names:
            try:r=json.loads((self.directory/(name+'.json')).read_text())
            except FileNotFoundError:
                self.diagnostic=dict(reason='marker_missing',vehicle=name,read_error_count=self.read_error_count)
                return False
            except PermissionError as exc:
                # Unreadable is not ready. Let the existing startup deadline
                # bound retries; never infer that a marker passed preflight.
                self.read_error_count+=1
                self.diagnostic=dict(reason='marker_unreadable',vehicle=name,errno=exc.errno,
                    winerror=getattr(exc,'winerror',None),read_error_count=self.read_error_count)
                return False
            records.append((name,r))
        # A peer can publish its marker while this reader traverses the files.
        # Compare every marker with time sampled AFTER observation, not before.
        if any(self.directory.glob('*.abort')):raise RuntimeError('fleet preflight aborted')
        now=time.monotonic()
        for name,r in records:
            stamp=r.get('ready_at') if isinstance(r,dict) else None
            valid_stamp=type(stamp) in (int,float) and math.isfinite(stamp)
            age=now-stamp if valid_stamp else None
            reason=('invalid_timestamp' if not valid_stamp else
                    'task_mismatch' if r.get('task_id')!=self.task_id else
                    'vehicle_mismatch' if r.get('vehicle')!=name else
                    'identity_mismatch' if r.get('identity')!=self.identity else
                    'future_timestamp' if age<0 else
                    'expired' if age>=self.timeout else 'ready')
            if reason!='ready':
                raise RuntimeError(f'startup ready marker expired or mismatched vehicle={name} reason={reason} age_s={age} timeout_s={self.timeout}')
        self.diagnostic=dict(reason='ready',read_error_count=self.read_error_count)
        return True
    def abort(self):
        if not self.released:
            self.directory.mkdir(parents=True,exist_ok=True);(self.directory/(self.name+'.abort')).touch()
