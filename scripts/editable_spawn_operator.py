"""FlyingExampleMap five-aircraft task API with versioned editable starts."""
import argparse
import logging
from pathlib import Path
import secrets
import sys
import threading

ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from coordination.editable_spawns import EditableSpawnProfile,EditableSpawnManager
from coordination.spawn_simulator import ManagedSpawnSimulator
from coordination.operator_common import RuntimeDirectoryLock
from coordination.operator_http import OperatorHTTPServer


def main():
    logging.basicConfig(format='%(asctime)s %(levelname)s %(name)s %(message)s')
    logging.getLogger('coordination.editable_spawns').setLevel(logging.INFO)
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--blocks-project',required=True)
    parser.add_argument('--editor-exe',required=True)
    parser.add_argument('--runtime-dir',default=str(ROOT/'runs/operator_open_5'))
    parser.add_argument('--port',type=int,default=8790)
    parser.add_argument('--allow-flight',action='store_true')
    parser.add_argument('--stop-file')
    args=parser.parse_args();directory=Path(args.runtime_dir).resolve()
    lock=RuntimeDirectoryLock(directory);manager=server=None
    try:
        p=EditableSpawnProfile(ROOT/'configs/acceptance/settings_5.json',ROOT/'configs/acceptance/swarm_5_navigation.yaml',
            ROOT/'configs/acceptance/formation_5.yaml',blocks_project=args.blocks_project,allow_flight=args.allow_flight)
        simulator=ManagedSpawnSimulator(args.editor_exe,args.blocks_project,directory)
        manager=EditableSpawnManager(p,directory,simulator)
        token_path=directory/'operator.token'
        if not token_path.exists():token_path.write_text(secrets.token_urlsafe(32),encoding='utf-8')
        server=OperatorHTTPServer(('127.0.0.1',args.port),manager,token_path.read_text(encoding='utf-8').strip(),
            ['http://127.0.0.1:8000','http://localhost:8000'])
        threading.Thread(target=manager.monitor,daemon=True).start()
        if args.stop_file:
            def stop():
                while not manager.closed.wait(.2):
                    if Path(args.stop_file).exists():server.shutdown();return
            threading.Thread(target=stop,daemon=True).start()
        print(f'Five-aircraft editable-spawn API: {manager.url}; credential file: {token_path}',flush=True)
        server.serve_forever(poll_interval=.2)
    except KeyboardInterrupt:pass
    finally:
        if manager and not manager.shutdown():print('Controllers still cleaning up; no force kill was attempted.',flush=True)
        if server:server.server_close()
        lock.close()


if __name__=='__main__':main()
