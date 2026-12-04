"""Durable server-side lifecycle intents/receipts. Missing proof never means disarmed."""
import hashlib,json,math,os
from pathlib import Path
from control.local_simulator_identity import local_simulator_identity,valid_identity

def vehicles_digest(settings):
    return hashlib.sha256(json.dumps(settings['Vehicles'],sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()

class LifecycleJournal:
    APIS=frozenset({'enableApiControl','armDisarm','takeoffAsync','landAsync','cancelLastTask'})
    def __init__(self,path,*,task_id,name,settings,raw,role='flight'):
        self.path=Path(path);self.path.parent.mkdir(parents=True,exist_ok=True);self.sequence=0
        s=raw.getMultirotorState(vehicle_name=name);v=s.kinematics_estimated.linear_velocity
        header=dict(kind='header',version=1,role=role,task_id=task_id,vehicle=name,vehicles_sha256=vehicles_digest(settings),
            simulator_identity=local_simulator_identity(),sim_timestamp_ns=s.timestamp,
            initial_released=(s.landed_state==0 and math.sqrt(v.x_val*v.x_val+v.y_val*v.y_val+v.z_val*v.z_val)<.05
                              and raw.isApiControlEnabled(vehicle_name=name) is False))
        with self.path.open('x',encoding='utf-8') as f:self._write(f,header)
    @staticmethod
    def _write(f,value):
        f.write(json.dumps(value,allow_nan=False)+'\n');f.flush();os.fsync(f.fileno())
    def begin(self,api,args,kwargs):
        if api not in self.APIS:return None
        self.sequence+=1
        value=args[0] if args and api in {'armDisarm','enableApiControl'} else None
        row=dict(kind='intent',sequence=self.sequence,api=api,value=value)
        with self.path.open('a',encoding='utf-8') as f:self._write(f,row)
        return row
    def finish(self,intent,value,*,outcome='returned'):
        if intent is None:return
        row=dict(kind='receipt',sequence=intent['sequence'],outcome=outcome,
                 value=value if type(value) is bool else None)
        with self.path.open('a',encoding='utf-8') as f:self._write(f,row)

def read_journals(directory,names):
    result={}
    for name in names:
        path=Path(directory)/(name+'.lifecycle.jsonl')
        try:
            if path.stat().st_size>1024*1024:continue
            result[name]=[json.loads(s) for s in path.read_text(encoding='utf-8').splitlines()]
        except (OSError,ValueError):continue
    return result

def disarm_proof(rows,*,task_id,name,settings,reference,prior=None,strict=False):
    """Accept only this task/instance's complete write-ahead journal."""
    try:
        h=rows[0];identity=reference['reference_simulator_identity']
        if (not isinstance(task_id,str) or not task_id or h['kind']!='header' or type(h['version']) is not int or h['version']!=1 or h['task_id']!=task_id or h['vehicle']!=name
                or not valid_identity(identity) or h['simulator_identity']!=identity
                or h['vehicles_sha256']!=vehicles_digest(settings) or type(h['initial_released']) is not bool
                or type(h['sim_timestamp_ns']) is not int or h['sim_timestamp_ns']<reference['sim_timestamp_ns']):raise ValueError('journal binding mismatch')
        if settings['Vehicles'][name].get('DefaultVehicleState')!='Disarmed':raise ValueError('unknown initial motor state')
        if h.get('role') not in {'flight','recovery'}:raise ValueError('unknown journal role')
        proof=prior or ('never_submitted' if h['initial_released'] and h['role']=='flight' else None);pending=None;sequence=0
        for row in rows[1:]:
            if row['kind']=='intent':
                if pending is not None or type(row['sequence']) is not int or row['sequence']!=sequence+1:raise ValueError('journal intent sequence')
                sequence+=1;pending=row
                if row['api'] not in LifecycleJournal.APIS:raise ValueError('unknown lifecycle API')
                if row['api'] in {'armDisarm','enableApiControl'} and type(row['value']) is not bool:raise ValueError('invalid lifecycle argument')
                if proof=='never_submitted':proof=None
                # Any control acquisition or arming attempt ends the no-write proof.
                if row['api']=='takeoffAsync' or (row['api']=='armDisarm' and row['value'] is not False):proof=None
                elif row['api']=='enableApiControl' and row['value'] is not False and proof=='never_submitted':proof=None
            elif row['kind']=='receipt':
                if pending is None or type(row['sequence']) is not int or row['sequence']!=pending['sequence'] or row['outcome']!='returned':raise ValueError('uncertain lifecycle receipt')
                if pending['api']=='armDisarm' and pending['value'] is False and row['value'] is True:proof='disarm_receipt'
                pending=None
            else:raise ValueError('unknown journal event')
        if pending is not None:raise ValueError('pending lifecycle intent')
        return proof
    except (KeyError,IndexError,TypeError,ValueError):
        if strict:raise
        return None
