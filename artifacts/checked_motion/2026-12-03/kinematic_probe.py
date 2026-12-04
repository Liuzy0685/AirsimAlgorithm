from pathlib import Path
import math,json,sys
sys.path[:0]=[str(Path.cwd()),str(Path.cwd()/'tests')]
from types import SimpleNamespace as NS
from test_city_alignment_lifecycle import city_mode
from planners.local_trajectory_planner import LocalTrajectoryPlanner
from mapping.distance_field import DistanceField

def simulate(prefer):
    mode=city_mode();mode._prefer_checked_motion_enabled=prefer
    now=[0.];last_plan=-1.;last_speed=0.
    planner=LocalTrajectoryPlanner(mode._traj_params,clock=lambda:now[0],compute_clock=lambda:0.)
    field=DistanceField([(i/5.,-1.5) for i in range(-5,26)])
    route=[(0.,0.),(6.,0.),(6.,-8.)];goal=(6.,-8.,-2.)
    state=NS(position_ned_m=(0.,0.,-2.),yaw_rad=0.)
    mode._traj_cached_points=[];min_clear=float('inf');turns=0
    for tick in range(1400):
        now[0]=tick*.05
        if not mode._runtime_heading_alignment_active and (now[0]-last_plan>=.125 or not mode._traj_cached_points):
            r=planner.plan(state.position_ned_m,state.yaw_rad,goal[:2],route,field,known_free_query=lambda x,y:True,
                global_path_version=1,speed_mps=last_speed)
            mode._traj_route_guidance=r.route_guidance;last_plan=now[0]
            mode._traj_cached_points=list(r.selected.points) if r.selected else []
            mode._traj_cached_family=r.selected.family if r.selected else None
            mode._traj_cached_speed_limit=r.speed_limit_mps
            mode._traj_cached_checked_route_version=r.route_guidance.route_version if r.selected else None
            mode._traj_last_apply_time=now[0]
        vx=vy=rate=0.
        if mode._traj_cached_points:
            visible=mode._traj_route_guidance.terminal_visible
            cmd=mode._traj_tracker.compute_command(mode._traj_cached_points,state.position_ned_m,state.yaw_rad,
                speed_limit_mps=mode._traj_cached_speed_limit,goal_ned=goal if visible else None)
            vx,vy,rate=cmd.vx,cmd.vy,cmd.yaw_rate_radps
        active,done,yaw=mode._navigation_heading_alignment_command(state,goal,now[0],translation_command=(vx,vy))
        if active or done:
            vx=vy=0.;rate=yaw or 0.;turns+=1
        p=state.position_ned_m
        following=(p[0]+.05*(vx*math.cos(state.yaw_rad)-vy*math.sin(state.yaw_rad)),
                   p[1]+.05*(vx*math.sin(state.yaw_rad)+vy*math.cos(state.yaw_rad)),-2.)
        clearance=field.trajectory_clearances([p[:2],following[:2]])[0]
        min_clear=min(min_clear,clearance)
        state.position_ned_m=following;state.yaw_rad+=.05*rate;last_speed=math.hypot(vx,vy)
        if math.dist(following[:2],goal[:2])<.25:
            return dict(reached=True,model_time_s=now[0],min_point_clearance=min_clear,turn_frames=turns,
                        continued_frames=mode._checked_motion_continued_frames)
    return dict(reached=False,position=state.position_ned_m,min_point_clearance=min_clear,turn_frames=turns,
                continued_frames=mode._checked_motion_continued_frames)
print(json.dumps(dict(offline_kinematic_only=True,baseline=simulate(False),candidate=simulate(True))))
