"""Validated constant-curvature reference and a holonomic geometric tracker.

Own analytic geometry; curvature feedforward follows omega = v * kappa.
No RPC or dispatcher. The planner must separately admit clearance/known space.
"""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class ArcReference:
    points: tuple
    curvature: float
    theta0: float
    length_m: float
    chord_margin_m: float

    def point_at(self,s):
        x,y=self.points[0];k=self.curvature;theta=self.theta0
        if abs(k)<1e-6:return (x+s*math.cos(theta),y+s*math.sin(theta))
        return (x+(math.sin(theta+k*s)-math.sin(theta))/k,
                y+(math.cos(theta)-math.cos(theta+k*s))/k)

    def project(self,position):
        x,y=position[:2];k=self.curvature
        if abs(k)<1e-6:
            s=max(0.,min(self.length_m,(x-self.points[0][0])*math.cos(self.theta0)+(y-self.points[0][1])*math.sin(self.theta0)))
        else:
            center=(self.points[0][0]-math.sin(self.theta0)/k,
                    self.points[0][1]+math.cos(self.theta0)/k)
            first=math.atan2(self.points[0][1]-center[1],self.points[0][0]-center[0])
            angle=math.atan2(y-center[1],x-center[0])-first
            angle=math.atan2(math.sin(angle),math.cos(angle))
            candidates=[0.,self.length_m]
            candidates.extend(max(0.,min(self.length_m,(angle+2*math.pi*i)/k)) for i in (-1,0,1))
            s=min(candidates,key=lambda q:math.dist((x,y),self.point_at(q)))
        point=self.point_at(s);theta=self.theta0+k*s
        error=(x-point[0])*(-math.sin(theta))+(y-point[1])*math.cos(theta)
        return s,point,theta,error,math.dist((x,y),point)


def make_arc_reference(points,curvature):
    points=tuple(tuple(float(v) for v in p) for p in points)
    if (not 2<=len(points)<=129 or any(len(p)!=2 for p in points)
            or not all(math.isfinite(v) for p in points for v in p)
            or not math.isfinite(curvature) or abs(curvature)>1.):
        raise ValueError('invalid_arc_reference')
    lengths=[math.dist(a,b) for a,b in zip(points,points[1:])]
    if min(lengths)<1e-8:raise ValueError('duplicate_arc_sample')
    if abs(curvature)<1e-6:
        steps=lengths;margin=0.
    else:
        args=[abs(curvature)*d/2 for d in lengths]
        if max(args)>=1.:raise ValueError('ambiguous_arc_segment')
        steps=[2*math.asin(v)/abs(curvature) for v in args]
        margin=max((1-math.sqrt(1-v*v))/abs(curvature) for v in args)
    total=sum(steps)
    if total>8. or abs(curvature)*total>=2*math.pi-.05:raise ValueError('arc_size_budget')
    theta0=math.atan2(points[1][1]-points[0][1],points[1][0]-points[0][0])-curvature*steps[0]/2
    ref=ArcReference(points,float(curvature),theta0,total,margin)
    s=0.
    for p,step in zip(points[1:],steps):
        s+=step
        if math.dist(p,ref.point_at(s))>.001:raise ValueError('nonconstant_curvature_geometry')
    return ref


def geometric_command(ref,position,yaw,speed,*,lateral_limit,yaw_gain,max_yaw_rate,
                      velocity_xy=None,cross_gain=1.):
    """World tangent velocity plus normal error feedback; independent yaw feedforward."""
    values=(*position[:2],yaw,speed,lateral_limit,yaw_gain,max_yaw_rate,cross_gain)
    if (not all(math.isfinite(v) for v in values)
            or min(speed,lateral_limit,yaw_gain,max_yaw_rate,cross_gain)<0):
        raise ValueError('invalid_geometric_state')
    progress,point,theta,error,distance=ref.project(position)
    if distance>.5:return None
    ux,uy=math.cos(theta),math.sin(theta)
    wx=speed*ux+cross_gain*error*uy
    wy=speed*uy-cross_gain*error*ux
    magnitude=math.hypot(wx,wy)
    if magnitude>speed and magnitude>0:wx*=speed/magnitude;wy*=speed/magnitude
    cos_y,sin_y=math.cos(yaw),math.sin(yaw)
    vx,vy=wx*cos_y+wy*sin_y,-wx*sin_y+wy*cos_y
    if abs(vy)>lateral_limit and abs(vy)>0:
        scale=lateral_limit/abs(vy);vx*=scale;vy*=scale
    along=max(0.,wx*ux+wy*uy)
    if velocity_xy is not None:
        if len(velocity_xy)<2 or not all(math.isfinite(v) for v in velocity_xy[:2]):raise ValueError('invalid_measured_velocity')
        along=max(0.,min(speed,velocity_xy[0]*ux+velocity_xy[1]*uy))
    heading=math.atan2(math.sin(theta-yaw),math.cos(theta-yaw))
    yaw_rate=max(-max_yaw_rate,min(max_yaw_rate,along*ref.curvature+yaw_gain*heading))
    hold=vx<0 or progress>=ref.length_m-.03 or speed<=0
    if hold:vx=vy=0.
    return dict(vx=vx,vy=vy,yaw_rate=yaw_rate,cross_track_error=error,
                reference_s=progress,hold=hold)
