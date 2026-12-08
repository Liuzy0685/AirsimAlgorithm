"""Loopback task API for the admitted ModularLowPolyCity single-vehicle mission."""
import argparse
from pathlib import Path
import secrets
import signal
import sys
import threading

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from coordination.city_operator import CityProfile, CityPreflight, CityMissionManager, CityBackend
from coordination.operator_common import RuntimeDirectoryLock, atomic_json
from coordination.operator_http import OperatorHTTPServer


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--blocks-project', required=True)
    parser.add_argument('--runtime-dir', default=str(ROOT/'runs/city_operator'))
    parser.add_argument('--spool', default=str(ROOT/'runs/city_display/live'))
    parser.add_argument('--port', type=int, default=8790)
    parser.add_argument('--allow-flight', action='store_true')
    parser.add_argument('--stop-file')
    args = parser.parse_args()
    directory = Path(args.runtime_dir).resolve()
    lock = RuntimeDirectoryLock(directory)
    manager = server = None
    try:
        profile = CityProfile(args.blocks_project, allow_flight=args.allow_flight)
        probe = CityPreflight(profile)
        probe()  # Read-only admission; no takeoff on service startup.
        manager = CityMissionManager(profile, directory, probe, CityBackend(profile,args.spool))
        token_path = directory/'operator.token'
        if not token_path.exists():
            token_path.write_text(secrets.token_urlsafe(32), encoding='utf-8')
        token = token_path.read_text(encoding='utf-8').strip()
        server = OperatorHTTPServer(('127.0.0.1', args.port), manager, token,
            ['http://127.0.0.1:8000','http://localhost:8000'])
        atomic_json(directory/'service.json', dict(mode='city_single', api_url=manager.url,
            map_revision=profile.map.revision, project=str(profile.blocks_project), flight_enabled=args.allow_flight, credential_file=str(token_path)))
        threading.Thread(target=manager.monitor, daemon=True).start()
        if args.stop_file:
            def watch():
                while not manager.closed.wait(.2):
                    if Path(args.stop_file).exists():
                        server.shutdown()
                        return
            threading.Thread(target=watch,daemon=True).start()
        print(f'City task API: {manager.url}; credential file: {token_path}', flush=True)
        server.serve_forever(poll_interval=.2)
    except KeyboardInterrupt:
        pass
    finally:
        if manager and not manager.shutdown():
            print('Cleanup still running; controllers left alive. Inspect task results before another flight.', flush=True)
        if server:
            server.server_close()
        lock.close()


if __name__ == '__main__':
    if hasattr(signal,'SIGBREAK'):
        signal.signal(signal.SIGBREAK,signal.default_int_handler)
    main()
