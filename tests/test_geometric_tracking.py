import math
import pytest
from planners.geometric_path_tracker import make_arc_reference,geometric_command
from planners.local_trajectory_planner import _arc_points,_body_to_world
from mapping.distance_field import DistanceField


@pytest.mark.parametrize('k',[-.9,-.45,-.15,0.,.15,.45,.9])
@pytest.mark.parametrize('rotation',[0.,1.1])
def test_exact_arc_projection_and_curvature_feedforward(k,rotation):
    points=_body_to_world(_arc_points(k,4.,.3),5.,-4.,rotation)
    ref=make_arc_reference(points,k)
    for progress in (0.,.19,1.2,3.1):
        position=ref.point_at(progress);heading=rotation+k*progress
        s,q,theta,error,distance=ref.project(position)
        assert s==pytest.approx(progress,abs=1e-8)
        assert error==pytest.approx(0.,abs=1e-8)
        result=geometric_command(ref,position,heading,.6,lateral_limit=.6,yaw_gain=1.8,max_yaw_rate=.8,
            velocity_xy=(.6*math.cos(heading),.6*math.sin(heading)))
        assert result['vx']==pytest.approx(.6,abs=1e-8)
        assert result['vy']==pytest.approx(0.,abs=1e-8)
        assert result['yaw_rate']==pytest.approx(.6*k,abs=1e-8)


def test_normal_error_feedback_preserves_speed_and_lateral_limits():
    ref=make_arc_reference(_arc_points(0.,4.,.25),0.)
    result=geometric_command(ref,(1.,.2),0.,.6,lateral_limit=.1,yaw_gain=1.8,max_yaw_rate=.8)
    assert result['vy']<0 and abs(result['vy'])<=.1+1e-12
    assert math.hypot(result['vx'],result['vy'])<=.6+1e-12
    assert result['yaw_rate']==0.


def test_curve_deviation_margin_catches_obstacle_missed_by_polyline_only_check():
    ref=make_arc_reference(_arc_points(.9,3.,.3),.9)
    s=.15;point=ref.point_at(s);theta=ref.theta0+ref.curvature*s
    obstacle=(point[0]+.895*math.sin(theta),point[1]-.895*math.cos(theta))
    polyline=DistanceField([obstacle]).trajectory_clearances(ref.points)[0]
    assert polyline>.9
    assert polyline-ref.chord_margin_m<.9
    curve_min=min(math.dist(obstacle,ref.point_at(i*ref.length_m/2000)) for i in range(2001))
    assert curve_min>=polyline-ref.chord_margin_m-1e-9
    assert curve_min<.9


def test_endpoint_and_backward_direction_cannot_create_forward_overrun():
    ref=make_arc_reference(_arc_points(0.,3.,.25),0.)
    end=geometric_command(ref,(3.,0.),0.,1.,lateral_limit=.6,yaw_gain=1.8,max_yaw_rate=.8)
    assert end['hold'] and end['vx']==end['vy']==0.
    backward=geometric_command(ref,(1.,0.),math.pi,1.,lateral_limit=.6,yaw_gain=1.8,max_yaw_rate=.8)
    assert backward['hold'] and backward['vx']==backward['vy']==0.


@pytest.mark.parametrize('points,k',[([(0,0),(0,0)],0.), ([(0,0),(1,0),(2,1)],0.),
                                     ([(0,0),(1,0)],math.nan), ([(0,0),(1,0)],2.)])
def test_non_arc_or_invalid_geometry_is_rejected(points,k):
    with pytest.raises(ValueError):make_arc_reference(points,k)


def test_tracker_uses_reference_not_duplicate_lateral_turn_and_keeps_terminal_legacy():
    from planners.trajectory_tracker import TrajectoryTracker
    points=_arc_points(.45,4.,.3);ref=make_arc_reference(points,.45)
    tracker=TrajectoryTracker(forward_speed_mps=1.,lateral_speed_mps=.6,yaw_gain=1.8,
        max_yaw_rate_radps=.8,geometric_tracking_enabled=True)
    cmd=tracker.compute_command(points,(0.,0.,-2.),0.,speed_limit_mps=.8,arc_reference=ref,velocity_xy=(.6,0.))
    assert cmd.tracking_mode=='geometric'
    assert cmd.vx==pytest.approx(.8) and cmd.vy==pytest.approx(0.,abs=1e-10)
    assert cmd.yaw_rate_radps==pytest.approx(.27,abs=1e-10)
    near=tracker.compute_command(points,(0.,0.,-2.),0.,goal_ned=(.2,0.,-2.),arc_reference=ref)
    assert near.tracking_mode=='legacy'


def test_replanning_does_not_erase_curvature_feedforward():
    from planners.trajectory_tracker import TrajectoryTracker
    def model(enabled):
        tracker=TrajectoryTracker(forward_speed_mps=1.,lateral_speed_mps=.6,yaw_gain=1.8,
            max_yaw_rate_radps=.8,geometric_tracking_enabled=enabled)
        pos=(0.,0.,-2.);yaw=0.;velocity=(0.,0.);k=.45
        for tick in range(200):
            if tick%3==0:
                points=_body_to_world(_arc_points(k,4.,.3),pos[0],pos[1],yaw)
                ref=make_arc_reference(points,k)
            cmd=tracker.compute_command(points,pos,yaw,speed_limit_mps=1.,arc_reference=ref,velocity_xy=velocity)
            velocity=(cmd.vx*math.cos(yaw)-cmd.vy*math.sin(yaw),cmd.vx*math.sin(yaw)+cmd.vy*math.cos(yaw))
            pos=(pos[0]+.05*velocity[0],pos[1]+.05*velocity[1],-2.)
            yaw+=.05*cmd.yaw_rate_radps
        radial_error=abs(math.hypot(pos[0],pos[1]-1/k)-1/k)
        return radial_error,abs(yaw-4.5)
    previous=model(False);geometric=model(True)
    assert geometric[0]<.2 and geometric[1]<.2
    assert previous[1]>1.


def test_planner_applies_continuous_arc_margin_before_admission():
    from planners.local_trajectory_planner import LocalTrajectoryPlanner,TrajectoryPlannerParams,RIGHT
    points=_arc_points(.9,3.,.3);ref=make_arc_reference(points,.9)
    point=ref.point_at(.15);theta=.9*.15
    field=DistanceField([(point[0]+.895*math.sin(theta),point[1]-.895*math.cos(theta))])
    def evaluate(geometry):
        p=TrajectoryPlannerParams(adaptive_candidates_enabled=True,route_subgoals_enabled=True,
            geometric_tracking_enabled=geometry,hard_clearance_m=.9)
        return LocalTrajectoryPlanner(p).evaluate_candidate(RIGHT,points,.9,False,(0,0,-2),0.,(1.,0.),
            [(0,0),(4,0)],field,lambda x,y:False,[],0)
    assert evaluate(False).valid
    assert not evaluate(True).valid
    assert evaluate(True).invalid_reason=='clearance'
