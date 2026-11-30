"""Per-run preflight barrier. Ready files never substitute for fresh state."""
import json,time
from pathlib import Path
from coordination.operator_common import atomic_json
from control.local_simulator_identity import local_simulator_identity

class StartupBarrier:
    def __init__(self,directory,task_id,names,name,timeout):
        self.directory=Path(directory);self.task_id=task_id;self.names=tuple(names);self.name=name;self.timeout=timeout
        self.identity=local_simulator_identity();self.released=False
    def publish(self):
        self.directory.mkdir(parents=True,exist_ok=True)
        path=self.directory/(self.name+'.json')
        if path.exists():raise RuntimeError('startup barrier refuses stale/duplicate ready marker')
        atomic_json(path,dict(task_id=self.task_id,vehicle=self.name,identity=self.identity,ready_at=time.monotonic()))
    def ready(self):
        if any(self.directory.glob('*.abort')):raise RuntimeError('fleet preflight aborted')
        now=time.monotonic()
        for name in self.names:
            try:r=json.loads((self.directory/(name+'.json')).read_text())
            except FileNotFoundError:return False
            if (r.get('task_id')!=self.task_id or r.get('vehicle')!=name or r.get('identity')!=self.identity
                    or not 0<=now-r['ready_at']<self.timeout):raise RuntimeError('startup ready marker expired or mismatched')
        return True
    def abort(self):
        if not self.released:
            self.directory.mkdir(parents=True,exist_ok=True);(self.directory/(self.name+'.abort')).touch()
