"""Obstacle-aware goal deformation around B's existing three nominal shapes.

Consumes A feedback only. This module has no simulator or actuator access.
"""
import math
import numpy as np
from coordination.navigation import validate_navigation_feedback
from coordination.navigation import segment_clear


def _routing_separated(distance, required):
    # Only account for final-bit arithmetic at the routing buffer boundary.
    # Actual collision prediction and final flight safety gates are unchanged.
    return distance >= required or math.isclose(distance, required, rel_tol=0., abs_tol=1e-12)


class FormationNavigation:
    def __init__(self,config,*,task_id,vehicle_names,safety_distance_m,spacing_m=3.,
                 max_speed_mps=.35,prediction_horizon_s=3.):
        if any(type(v) not in (int,float) or not math.isfinite(v) or v<=0
               for v in (safety_distance_m,spacing_m,max_speed_mps,prediction_horizon_s)):
            raise ValueError('formation navigation limits must be finite and positive')
        self.cfg=config;self.task_id=task_id;self.names=frozenset(vehicle_names)
        # Leave room for A's temporary stopped-peer routing buffer and grid
        # quantization, instead of handing A goals inside that planning buffer.
        self.separation=safety_distance_m+.7
        self.feedback={};self.previous={};self.obstacles={}
        # A stopped leader at 3 m and a 0.35 m/s follower are already close to
        # the 3 s CPA envelope (2+0.35*3=3.05 m). Leave additional trail room
        # for stop-and-go and corners, while retaining nominal shape spacing.
        self.nominal_spacing_m=spacing_m
        self.spacing=max(spacing_m,self.separation+.3,
            safety_distance_m+2*max_speed_mps*prediction_horizon_s+.5)
        self.history=[];self.trailing=False;self.clear_since=None;self.join_holds={}
        self.mode='nominal'
        self.passage_phase='CLEAR';self.passage_reason=''
        self.blocked_since={};self.status_reasons={}

    def reset(self):
        self.feedback.clear();self.previous.clear();self.obstacles.clear()
        self.history.clear();self.trailing=False;self.clear_since=None;self.join_holds.clear();self.mode='nominal'
        self.passage_phase='CLEAR';self.passage_reason=''
        self.blocked_since.clear();self.status_reasons.clear()

    def _trail_goals(self,snapshot,nominal,leader,points,clearance,now):
        position=tuple(snapshot.states[leader].position_ned_m)
        if not self.history or math.dist(position[:2],self.history[-1][:2])>=.08:
            self.history.append(position)
            self.history=self.history[-2500:]
        end_clear=all(segment_clear(p,p,points,clearance) for p in nominal.values())
        direct_clear=end_clear and all(segment_clear(snapshot.states[n].position_ned_m,p,points,clearance)
            for n,p in nominal.items())
        blocked_names=[name for name in nominal if (
            self.feedback[name][0]['goal_blocked'] or
            (not self.feedback[name][0]['path_available'] and
             self.feedback[name][0]['tracking_error_m']>1.))]
        blocked=bool(blocked_names)
        for name in nominal:
            if name in blocked_names:self.blocked_since.setdefault(name,now)
            else:self.blocked_since.pop(name,None)
        if not direct_clear or blocked:
            if not self.trailing:
                self.join_holds={name:tuple(snapshot.states[name].position_ned_m) for name in nominal}
            self.trailing=True;self.clear_since=None
        elif self.trailing:
            if direct_clear and not blocked:
                if self.clear_since is None:self.clear_since=now
                if now-self.clear_since>=2.:
                    self.trailing=False;self.join_holds.clear()
            else:self.clear_since=None
        self.mode='trail' if self.trailing else 'nominal'
        if not self.trailing:
            if 'leader_wait' in self.status_reasons.get(leader,'').lower():
                self.passage_phase='LEADER_WAITING'
                self.passage_reason='leader_waiting_for_formation'
            else:
                self.passage_phase='CLEAR';self.passage_reason=''
        elif blocked_names:
            yielding=[name for name in blocked_names if any(
                token in self.status_reasons.get(name,'').lower()
                for token in ('passage_wait','passage_retreat','inter_uav_yield','orca_fallback_hold'))]
            timed_out=[name for name in blocked_names
                if now-self.blocked_since[name]>=8.]
            self.passage_phase=('BLOCKED_TIMEOUT' if timed_out else
                                'YIELDING' if yielding else 'OCCUPYING')
            self.passage_reason=('blocked_timeout:' if timed_out else
                                 'peer_yielding:' if yielding else 'route_unavailable:') + (
                                 timed_out or yielding or blocked_names)[0]
        elif self.clear_since is not None:
            self.passage_phase='EXITING';self.passage_reason='verifying_clearance'
        else:
            self.passage_phase='ENTERING';self.passage_reason='obstacle_constrained'
        if not self.trailing:return nominal
        # Follow arc length along actual leader history, not a straight offset
        # behind its current yaw. Unavailable history stages later joins at
        # their own verified starting positions instead of stacking goals.
        goals={}
        for rank,name in enumerate(nominal,1):
            distance=rank*self.spacing;accumulated=0.;target=None
            for a,b in zip(reversed(self.history[1:]),reversed(self.history[:-1])):
                length=math.dist(a[:2],b[:2])
                if accumulated+length>=distance:
                    t=(distance-accumulated)/length if length>1e-9 else 0.
                    target=(a[0]+t*(b[0]-a[0]),a[1]+t*(b[1]-a[1]),position[2]);break
                accumulated+=length
            goals[name]=target or self.join_holds[name]
        return goals

    def ingest(self,payload,*,received_at):
        name=payload.get('vehicle_name')
        if name not in self.names or payload.get('task_id')!=self.task_id:return False
        nav=validate_navigation_feedback(payload.get('navigation'))
        if nav is None:return False
        previous=self.feedback.get(name)
        # Repeated status frames must never refresh the age of an old scan.
        if previous is not None and nav['observation_id']<=previous[0]['observation_id']:return False
        if previous is not None and received_at-previous[1]>=self.cfg.feedback_max_age_s:
            self.blocked_since.pop(name,None)
            self.clear_since=None
        self.feedback[name]=(nav,received_at)
        reason=payload.get('reason','')
        self.status_reasons[name]=reason[:128] if isinstance(reason,str) else ''
        h=nav.get('obstacle_resolution_m',.6)
        for p in nav['obstacle_points_xy_m']:self.obstacles[(*p,h)]=received_at
        self.obstacles={p:at for p,at in self.obstacles.items() if 0<=received_at-at<self.cfg.obstacle_ttl_s}
        if len(self.obstacles)>12000:self.obstacles=dict(sorted(self.obstacles.items(),key=lambda kv:kv[1],reverse=True)[:12000])
        return True

    def observed_clearance(self,now):
        """Fresh observed surfaces with the same quantization margin as slots."""
        self.obstacles={p:at for p,at in self.obstacles.items() if 0<=now-at<self.cfg.obstacle_ttl_s}
        points=np.asarray([(p[0],p[1]) for p in self.obstacles],float).reshape(-1,2)
        resolution=max((p[2] for p in self.obstacles),default=self.cfg.resolution_m)
        return points,self.cfg.clearance_m+resolution/math.sqrt(2.)

    def targets(self,snapshot,nominal,*,leader,now):
        if not self.cfg.adaptive_slots:return nominal
        if (set(self.feedback)!=self.names or
                any(not 0<=now-at<self.cfg.feedback_max_age_s for _,at in self.feedback.values())):
            self.blocked_since.clear()
            self.clear_since=None
            self.passage_phase='HOLDING'
            self.passage_reason='navigation_feedback_unavailable'
            return None
        sim_time=max(s.timestamp for s in snapshot.states.values())
        if any(abs(nav['observation_id']-sim_time)>int(self.cfg.feedback_max_age_s*1e9)
               for nav,_ in self.feedback.values()):
            self.blocked_since.clear()
            self.clear_since=None
            self.passage_phase='HOLDING'
            self.passage_reason='navigation_feedback_unavailable'
            return None
        self.obstacles={p:at for p,at in self.obstacles.items() if 0<=now-at<self.cfg.obstacle_ttl_s}
        points=np.asarray([(p[0],p[1]) for p in self.obstacles],float).reshape(-1,2)
        # Include the maximum reported cell displacement, not an exact-surface
        # displacement instead of presenting quantized surfaces as exact ones.
        resolution=max((p[2] for p in self.obstacles),default=max(nav.get('obstacle_resolution_m',.6) for nav,_ in self.feedback.values()))
        clearance=self.cfg.clearance_m+resolution/math.sqrt(2.)
        if self.cfg.trail_fallback:
            nominal=self._trail_goals(snapshot,nominal,leader,points,clearance,now)
        leader_xy=tuple(snapshot.states[leader].position_ned_m[:2])
        def free(xy):return not len(points) or bool(np.all(np.linalg.norm(points-np.asarray(xy),axis=1)>=clearance))
        values=list(nominal.values())
        if (all(free(p[:2]) and _routing_separated(math.dist(p[:2],leader_xy),self.separation) for p in values)
                and all(_routing_separated(math.dist(a,b),self.separation) for i,a in enumerate(values) for b in values[i+1:])):
            self.previous=dict(nominal)
            return dict(nominal)
        candidates={}
        for name,target in nominal.items():
            if free(target[:2]):
                # Nominal is preferred, while alternatives permit a joint
                # assignment when another slot must move around an obstacle.
                locations=[tuple(target)]
            else:locations=[]
            for radius in np.arange(.5,self.cfg.max_slot_shift_m+.01,.5):
                radius=float(radius)
                for i in range(16):
                    a=i*math.pi/8
                    p=(target[0]+radius*math.cos(a),target[1]+radius*math.sin(a),target[2])
                    if free(p[:2]) and _routing_separated(math.dist(p[:2],leader_xy),self.separation):locations.append(p)
            own=snapshot.states[name].position_ned_m
            previous=self.previous.get(name,target)
            ranked=sorted(locations,key=lambda p:math.dist(p,target)**2+.08*math.dist(p,own)+.15*math.dist(p,previous))
            candidates[name]=ranked[:16]
            if not candidates[name]:return None
        # A small bounded beam prevents two independently projected slots from
        # collapsing into one safe cell. All four follower assignments are joint.
        beam=[(0.,{})]
        for name,target in nominal.items():
            options=[]
            for score,chosen in beam:
                for p in candidates[name]:
                    if (not _routing_separated(math.dist(p[:2],leader_xy),self.separation) or
                            any(not _routing_separated(math.dist(p,q),self.separation) for q in chosen.values())):continue
                    own=snapshot.states[name].position_ned_m
                    previous=self.previous.get(name,target)
                    cost=math.dist(p,target)**2+.08*math.dist(p,own)+.15*math.dist(p,previous)
                    options.append((score+cost,dict(chosen,**{name:p})))
            if not options:return None
            beam=sorted(options,key=lambda x:x[0])[:32]
        self.previous=beam[0][1] if beam else {}
        return dict(self.previous)
