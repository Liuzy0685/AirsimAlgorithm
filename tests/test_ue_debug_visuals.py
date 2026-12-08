import time
from types import SimpleNamespace as NS
import numpy as np
import pytest
from flight_modes import airsim_debug_draw as module
from flight_modes.airsim_debug_draw import AirSimDebugDrawer,make_debug_scan
from mapping.detection_overlay import DetectionOverlay


@pytest.fixture
def visuals(monkeypatch):
    clock=[10.]
    monkeypatch.setattr(module.time,'monotonic',lambda:clock[0])
    monkeypatch.setattr(module,'_v3',lambda x,y,z:(float(x),float(y),float(z)))
    class Client:
        def __init__(self):self.calls=[]
        def simPlotPoints(self,*args):self.calls.append(('points',args))
        def simPlotLineList(self,*args):self.calls.append(('line',args))
        def simPrintLogMessage(self,*args):self.calls.append(('hud',args))
    client=Client();adapter=NS(vehicle_name='Drone1',get_raw_client=lambda:client)
    drawer=AirSimDebugDrawer(adapter,async_mode=False,display_mode='clean',duration_s=.5,point_size=5.)
    f=NS(frame_valid=True,raw_timestamp_ns=100,request_started_monotonic_seconds=9.9,
        point_cloud_sensor=np.array([[.7,0.,0.],[1.5,0.,1.],[3.,0.,2.],[3.3,.2,1.],[3.6,-.2,0.]]),
        sensor_pose=dict(position=dict(x=10.,y=20.,z=-2.),orientation=dict(x=0.,y=0.,z=0.,w=1.)))
    dd=DetectionOverlay().preview(f)
    return NS(clock=clock,client=client,drawer=drawer,frame=f,dd=dd)


def test_scan_preserves_height_and_colors_by_measured_distance(visuals):
    h=visuals;scan=make_debug_scan(h.frame,h.frame.point_cloud_sensor,h.dd)
    h.drawer.submit_frame(scan=scan,z=-2.)
    points=[args for name,args in h.client.calls if name=='points']
    assert len(points)==3
    assert points[0][1]==[1.,.2,.25,1.]
    assert points[1][1]==[1.,.65,.2,1.]
    assert points[2][1]==[.2,.85,.95,.8]
    zs={p[2] for args in points for p in args[0]}
    assert len(zs)>1 and 0. in zs and -2. in zs
    assert all(args[3]<=.5 for args in points)


def test_stale_scan_is_not_redrawn_and_lifetime_never_renews(visuals):
    h=visuals;scan=make_debug_scan(h.frame,h.frame.point_cloud_sensor,h.dd)
    h.clock[0]=10.45
    h.drawer.submit_frame(scan=scan)
    assert all(args[3]<=.051 for name,args in h.client.calls if name in ('points','line'))
    h.client.calls.clear();h.clock[0]=10.51
    h.drawer.submit_frame(scan=scan)
    assert not h.client.calls


def test_debug_copy_is_bounded_detached_and_requires_same_frame(visuals):
    h=visuals;points=np.tile(h.frame.point_cloud_sensor,(2000,1))
    scan=make_debug_scan(h.frame,points,h.dd)
    assert len(scan['points'])<=200 and not scan['points'].flags.writeable
    saved=scan['points'].copy();points[:]=100
    assert np.array_equal(saved,scan['points'])
    h.dd.raw_timestamp_ns+=1
    assert make_debug_scan(h.frame,points,h.dd) is None


def test_clean_routes_continuous_subtle_reference_and_no_yellow_goal_line(visuals):
    h=visuals
    h.drawer.submit_frame(global_path=[(0,0),(1,0),(1,1)],selected_trajectory=[(0,0),(0,1),(1,1)],
        goal_line=((0,0),(100,100)),actual_position=(0,0,-2),z=-2)
    lines=[args for name,args in h.client.calls if name=='line']
    assert len(lines)==2
    assert lines[0][0]==[(0.,0.,-2.),(0.,1.,-2.),(0.,1.,-2.),(1.,1.,-2.)]
    assert lines[0][1]==[.1,.9,1.,1.] and lines[1][1]==[.25,.45,.8,.55]
    assert not any(args[1]==[1.,1.,0.,1.] for args in lines)


def test_actual_trace_and_frame_rpc_budget(visuals):
    h=visuals
    h.drawer.submit_frame(actual_position=(0.,0.,-2.))
    h.client.calls.clear()
    h.drawer.submit_frame(actual_position=(1.,0.,-1.))
    assert h.client.calls[0][1][0]==[(0.,0.,-2.),(1.,0.,-1.)]
    h.drawer.max_draw_rpcs=2;h.client.calls.clear()
    scan=make_debug_scan(h.frame,h.frame.point_cloud_sensor,h.dd)
    h.drawer.submit_frame(scan=scan,global_path=[(0,0),(1,1)],selected_trajectory=[(0,0),(1,0)],mission_goal=(3,3))
    assert len(h.client.calls)<=2


def test_history_gray_points_expire_and_do_not_exceed_budget(visuals):
    h=visuals
    h.drawer.submit_frame(scan=make_debug_scan(h.frame,h.frame.point_cloud_sensor,h.dd))
    h.clock[0]=10.5;h.frame.request_started_monotonic_seconds=10.4
    h.client.calls.clear()
    h.drawer.submit_frame(scan=make_debug_scan(h.frame,h.frame.point_cloud_sensor,h.dd))
    gray=[args for name,args in h.client.calls if name=='points' and args[1]==[.45,.5,.6,.3]]
    assert gray and len(gray[0][0])<=400
    h.clock[0]=12.5;h.client.calls.clear()
    h.drawer.submit_frame()
    assert not h.client.calls


def test_legacy_fallback_counts_toward_rpc_budget(visuals):
    h=visuals;calls=[]
    def old(*args):
        calls.append(args)
        if len(args)==5:raise RuntimeError('argument count mismatch')
    h.client.simPlotPoints=old;h.drawer.max_draw_rpcs=2
    h.drawer.submit_frame(scan=make_debug_scan(h.frame,h.frame.point_cloud_sensor,h.dd))
    assert len(calls)==2


def test_delayed_queue_frame_is_discarded_and_legacy_mode_remains(visuals):
    h=visuals
    h.drawer._draw_frame(dict(submitted_at=1.))
    assert not h.client.calls
    h.drawer.display_mode='legacy'
    h.drawer.draw_global_path([(0,0),(1,1)],-2.)
    assert h.client.calls[0][1][1]==[0.,1.,0.,1.]


def test_async_draw_uses_observer_connection_and_one_latest_frame(visuals):
    import threading
    h=visuals;entered=threading.Event();release=threading.Event()
    def points(*args):entered.set();release.wait(1.)
    clone=NS(connect=lambda:None,close=lambda:None,get_raw_client=lambda:NS(simPlotPoints=points,simPlotLineList=lambda *a:None))
    original=NS(vehicle_name='Drone1',clone_readonly=lambda:clone,
        get_raw_client=lambda:(_ for _ in ()).throw(AssertionError('control RPC client used for drawing')))
    drawer=AirSimDebugDrawer(original,async_mode=True,display_mode='clean')
    try:
        assert drawer.submit_frame(scan=make_debug_scan(h.frame,h.frame.point_cloud_sensor,h.dd))
        assert entered.wait(1.)
        assert drawer.submit_frame(actual_position=(1.,0.,-2.))
        assert drawer.submit_frame(actual_position=(2.,0.,-2.))
        assert drawer._draw_queue.qsize()==1
        assert drawer._draw_queue.get_nowait()['actual_position']==(2.,0.,-2.)
    finally:
        release.set();drawer.close()
