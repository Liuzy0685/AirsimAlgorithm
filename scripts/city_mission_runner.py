"""Own a city task subprocess; stop cooperatively and preserve cleanup evidence."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import threading
import time
import uuid

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from coordination.city_operator import CITY
from coordination.operator_common import atomic_json, read_json


def summarize(result, code):
    never_acquired = (result.get('control_never_acquired') is True and result.get('scene_preflight_passed') is True
        and result.get('landing_required') is False and result.get('final_phase') == 'INITIALIZED'
        and result.get('termination_reason') == 'coordinated_stop')
    cleanup = (result.get('cleanup_verified') is True and (never_acquired or (result.get('final_phase') == 'CONTROL_RELEASED'
        and all(result.get(key) is True for key in ('landing_confirmed','disarmed','api_control_released'))
        and result.get('final_airborne') is False)))
    completed = bool(cleanup and code == 0 and result.get('success') is True
                     and result.get('termination_reason') == 'mission_complete')
    stopped = bool(cleanup and result.get('termination_reason') == 'coordinated_stop')
    return dict(vehicle_results={'Drone1':result}, launcher_returncode=code, cleanup_verified=cleanup,
        mission_completed=completed, coordinated_stop_verified=stopped,
        reason='mission_complete' if completed else ('coordinated_stop' if stopped else result.get('termination_reason','cleanup_unverified')))


def observe(directory, stopped):
    """One-Hz state-only observer; never collect another LiDAR or send controls."""
    from adapters.airsim_client import AirSimClientAdapter
    adapter = None
    try:
        adapter = AirSimClientAdapter(readonly=True)
        adapter.connect()
        raw = adapter.get_raw_client()
        while not stopped.is_set():
            before = time.monotonic()
            state = raw.getMultirotorState(vehicle_name='Drone1')
            k = state.kinematics_estimated
            if time.monotonic()-before <= .6:
                atomic_json(directory/'runtime.json', dict(timestamp_unix_ms=int(time.time()*1000),
                    snapshot_id=state.timestamp, collection_complete=True, coordination={},
                    vehicles={'Drone1':dict(valid=True, landed_state=int(state.landed_state),
                        position_ned_m=[k.position.x_val,k.position.y_val,k.position.z_val],
                        linear_velocity_ned_mps=[k.linear_velocity.x_val,k.linear_velocity.y_val,k.linear_velocity.z_val])}))
            stopped.wait(1.)
    except Exception:
        pass  # Absent/stale runtime is displayed as unknown, never fresh success.
    finally:
        if adapter:
            adapter.close()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--job-dir', required=True)
    directory = Path(parser.parse_args(argv).job_dir).resolve()
    job = read_json(directory/'mission.json')
    result, code = {}, -1
    marker = Path(job['spool'])/'flight.active'
    owner = uuid.uuid4().hex
    owns_marker = False
    stopped = threading.Event()
    observer = None
    child = None
    try:
        for path, digest in job['config_digests'].items():
            if hashlib.sha256(Path(path).read_bytes()).hexdigest() != digest:
                raise ValueError('city_config_changed_before_launch')
        if (directory/'stop.requested').exists():
            # No subprocess or control call has been made in this worker.
            atomic_json(directory/'runner.result.json', dict(vehicle_results={'Drone1':dict(
                control_never_acquired=True,cleanup_verified=True,landing_required=False,
                termination_reason='cancelled_before_controller_launch')}, cleanup_verified=True,
                mission_completed=False, coordinated_stop_verified=True, reason='cancelled_before_controller_launch'))
            return 0
        marker.parent.mkdir(parents=True, exist_ok=True)
        with marker.open('x', encoding='utf-8') as handle:
            json.dump(dict(owner=owner, mission_id=job['mission_id']), handle)
        owns_marker = True
        env = dict(os.environ, UAV_MAPPING_SPOOL=job['spool'])
        command = [sys.executable, str(ROOT/'scripts/run_scene_trajectory.py'),
            '--settings-json', str(CITY/'settings_1.json'), '--mission-profile', str(CITY/'mission.json'),
            '--blocks-project', job['project'], '--flight-config', str(CITY/'flight_1.yaml'),
            '--fly', '--confirm-simulation-clearance', '--log-file', str(directory/'flight.log'),
            '--result-json', str(directory/'scene.result.json'), '--stop-file', str(directory/'stop.requested'),
            '--lifecycle-json', str(directory/'lifecycle.json')]
        with (directory/'flight.console.log').open('ab') as log:
            child = subprocess.Popen(command, cwd=ROOT, env=env, stdout=log, stderr=log)
            observer = threading.Thread(target=observe, args=(directory,stopped), daemon=True)
            observer.start()
            while True:
                try:
                    code = child.wait(timeout=.5)
                    break
                except subprocess.TimeoutExpired:
                    continue
                except KeyboardInterrupt:
                    (directory/'stop.requested').touch()
            result = read_json(directory/'scene.result.json')
    except Exception as exc:
        if child is not None and child.poll() is None:
            (directory/'stop.requested').touch()
            # Preserve ownership until the real controller completes its cleanup.
            while child.poll() is None:
                try:
                    child.wait(timeout=1.)
                except (subprocess.TimeoutExpired, KeyboardInterrupt):
                    continue
        result = dict(termination_reason='city_runner_error', error=str(exc), cleanup_verified=False)
    finally:
        stopped.set()
        if observer:
            observer.join(timeout=2.)
        # The early cancellation result above is already durable and made no control calls.
        if not (directory/'runner.result.json').exists():
            report = summarize(result, code)
            atomic_json(directory/'runner.result.json', report)
            if owns_marker and report['cleanup_verified']:
                try:
                    if read_json(marker).get('owner') == owner:
                        marker.unlink()
                except (OSError, ValueError):
                    pass
    return code


if __name__ == '__main__':
    raise SystemExit(main())
