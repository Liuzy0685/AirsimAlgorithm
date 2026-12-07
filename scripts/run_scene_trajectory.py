"""Run the current trajectory avoidance algorithm with an admitted city mission."""
import argparse,json,logging,socket,sys
from dataclasses import asdict
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from control.scene_mission import SceneMission
from flight_modes.automatic_mode import AutomaticMode,AutomaticModeParams
from flight_modes.shared_flight_session import SharedFlightSession
from scripts.flight_mode import _configure_logging

def _write_result(path, result):
    if not path:
        return
    output=Path(path);output.parent.mkdir(parents=True,exist_ok=True)
    temporary=output.with_suffix(output.suffix+'.tmp')
    temporary.write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
    temporary.replace(output)


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__)
    for name in ('settings-json','mission-profile','blocks-project','flight-config'):p.add_argument('--'+name,required=True)
    p.add_argument('--geometric-tracking',action='store_true',help='Experimental arc-aligned world velocity and curvature feedforward')
    p.add_argument('--prefer-checked-motion',action='store_true',help='Experimental continuation of a fresh checked forward trajectory')
    p.add_argument('--speed-envelope',action='store_true',help='Experimental path-progress speed caps, with legacy fallback')
    p.add_argument('--fly',action='store_true');p.add_argument('--confirm-simulation-clearance',action='store_true')
    p.add_argument('--log-file');p.add_argument('--result-json');p.add_argument('--stop-file')
    p.add_argument('--lifecycle-json',help='Optional task API cleanup progress; no control changes')
    args=p.parse_args(argv);_configure_logging(log_file=args.log_file)
    if sum((args.speed_envelope,args.prefer_checked_motion,args.geometric_tracking))>1:p.error('Evaluate city motion experiments separately')
    if args.fly and not args.confirm_simulation_clearance:p.error('--fly requires --confirm-simulation-clearance')
    mission=SceneMission.load(args.mission_profile,args.blocks_project,args.settings_json)
    params=AutomaticModeParams.from_yaml(args.flight_config,geofence_limit_m=mission.radius)
    if params.geofence_radius_m!=mission.radius:raise ValueError('mission and flight geofence must agree')
    session=SharedFlightSession(settings_json=args.settings_json,mode='auto',target_z_ned=params.target_z_ned,
        takeoff_timeout_s=params.takeoff_timeout_s,max_vertical_speed_mps=params.max_vertical_speed_mps,
        vehicle_name_override='Drone1',lidar_name_override='LidarSensor1')
    lock=SharedFlightSession.acquire_lock('city-trajectory','Drone1')
    if lock is None:raise RuntimeError('Drone1 already has a controller')
    session._lock_fh=lock;session._owns_lock=True
    if args.stop_file:session.stop_file=Path(args.stop_file)
    result=dict(success=False,termination_reason='scene_preflight_not_completed')
    scene_export=None
    try:
        with socket.create_connection(('127.0.0.1',41451),timeout=2):pass
        session.initialize()
        checked=mission.verify(session.client)
        session._ground_object_names=checked['ground_names'];session._scene_bounds=checked['bounds']
        if checked.get('landing_meshes'):
            from control.scene_landing import LandingSurfaces, SceneLandingPreparation
            session._scene_landing_surfaces=LandingSurfaces(checked['landing_meshes'])
            session._scene_landing_prepare=SceneLandingPreparation(session,session._scene_landing_surfaces)
        goal=checked['goal_xy']
        logging.info('scene_mission_admitted algorithm=trajectory goal_xy=%s radius_m=%.1f exact_ground_count=%d',goal,mission.radius,len(checked['ground_names']))
        if args.fly and args.stop_file and Path(args.stop_file).exists():
            result=dict(success=False,termination_reason='coordinated_stop',control_never_acquired=True,
                landing_required=False,scene_preflight_passed=True)
        elif not args.fly:
            result=dict(success=True,termination_reason='scene_preflight_passed_no_flight',goal_xy=goal,geofence_radius_m=mission.radius)
        else:
            # If the operator kills the terminal, retain an explicit incomplete
            # result instead of leaving no lifecycle evidence at all.
            _write_result(args.result_json, dict(success=False,termination_reason='running_cleanup_unverified',
                flight_in_progress=True,cleanup_verified=False))
            cli=dict(local_navigation_mode='trajectory',planner_mode='apf',guided_apf_control=False,
                mission_start_actor='PlayerStart',mission_end_actor='MissionEnd',goal_x=goal[0],goal_y=goal[1],
                trajectory_config_path=str(ROOT/'configs/city/modular_low_poly_city/trajectory_1.yaml'))
            if args.speed_envelope:cli['trajectory_speed_envelope_enabled']=True
            if args.prefer_checked_motion:cli['trajectory_prefer_checked_motion']=True
            if args.geometric_tracking:cli['trajectory_geometric_tracking']=True
            auto=AutomaticMode(session,perception_config_path=str(ROOT/'configs/perception.yaml'),
                flight_config_path=args.flight_config,params=params,cli_overrides=cli)
            from mapping.pointcloud_stream import optional_spool_writer
            from mapping.scene_display import SceneScanExport
            writer=optional_spool_writer('Drone1')
            if writer is not None:
                scene_export=SceneScanExport(writer);auto._scene_display=scene_export
            result=asdict(auto.run())
            result['geometric_tracking_enabled']=getattr(auto,'_geometric_tracking_enabled',False)
            result['geometric_tracking_frames']=getattr(auto,'_geometric_tracking_frames',0)
            result['geometric_fallback_frames']=getattr(auto,'_geometric_fallback_frames',0)
            result['checked_motion_continued_frames']=getattr(auto,'_checked_motion_continued_frames',0)
            result['prefer_checked_motion_enabled']=getattr(auto,'_prefer_checked_motion_enabled',False)
            result['speed_envelope_enabled']=getattr(getattr(auto,'_traj_params',None),'speed_envelope_enabled',False)
    except Exception as exc:
        result=dict(success=False,termination_reason='scene_mission_error',error=str(exc))
        logging.exception('Scene mission rejected or failed')
    finally:
        if args.fly and args.lifecycle_json:
            _write_result(args.lifecycle_json,dict(phase='CLEANING_UP'))
        session.cleanup()
        if scene_export is not None:scene_export.close()
        prepare=getattr(session,'_scene_landing_prepare',None)
        if prepare is not None:result['landing_site']=prepare.result
        result['geometric_tracking_requested']=args.geometric_tracking
        result['speed_envelope_requested']=args.speed_envelope
        result['prefer_checked_motion_requested']=args.prefer_checked_motion
        result['flight_in_progress']=False
        result['final_phase']=session.state.phase.name
        if args.fly and result.get('control_never_acquired') is True and result['final_phase']=='INITIALIZED':
            result['cleanup_verified']=True
        elif args.fly and result['final_phase']!='CONTROL_RELEASED':
            result['success']=False
            result['cleanup_verified']=False
        elif args.fly:
            result['cleanup_verified']=True
            if result.get('takeoff_completed'):
                result.update(landing_confirmed=True,disarmed=True,api_control_released=True,final_airborne=False)
        _write_result(args.result_json,result)
        print(json.dumps(result,ensure_ascii=False))
    return 0 if result.get('success') else 1

if __name__=='__main__':raise SystemExit(main())
