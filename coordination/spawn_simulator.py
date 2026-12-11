"""Own only simulators created for editable spawn configurations. Never force kill."""
from pathlib import Path
import socket
import subprocess
import time

from coordination.operator_common import atomic_json,read_json,require,OperatorError
from control.local_simulator_identity import local_simulator_identity


class ManagedSpawnSimulator:
    def __init__(self,editor_exe,project,directory):
        self.editor=Path(editor_exe).resolve();self.project=Path(project).resolve()
        self.directory=Path(directory).resolve();self.directory.mkdir(parents=True,exist_ok=True)

    def listening(self):
        try:
            with socket.create_connection(('127.0.0.1',41451),timeout=.3):return True
        except OSError:return False

    def apply(self,profile,directory,manager):
        from coordination.operator_runtime import AirSimPreflight
        require(self.editor.is_file() and self.project.is_file(),'simulator_executable_missing','Need a valid UE executable and project',503)
        identity=local_simulator_identity()
        if self.listening():
            try:owned=read_json(self.directory/'owned_simulator.json')
            except (OSError,ValueError):owned={}
            require(identity is not None and identity==owned.get('identity'),'unmanaged_simulator',
                'Existing AirSim instance is not owned by this service. Stop it safely, then Apply again or restart with the generated settings and Verify.',409)
            # Existing cleanup guards were checked by the manager. Re-read the
            # old instance using its actual old profile before a graceful quit.
            old_id=owned.get('spawn_configuration_id')
            require(old_id in manager.data['spawn_configurations'],'unmanaged_simulator','Owned process has no matching immutable configuration record',409)
            old_profile=manager._profile(manager.data['spawn_configurations'][old_id])
            require(str(old_profile.settings_path)==owned.get('settings_json'),'unmanaged_simulator','Owned settings identity differs',409)
            AirSimPreflight(old_profile)()
            require(local_simulator_identity()==identity,'simulator_identity_changed','Listener changed before restart',409)
            from adapters.airsim_client import AirSimClientAdapter
            AirSimClientAdapter._ensure_airsim_importable()
            import airsim
            client=airsim.MultirotorClient(timeout_value=2)
            try:client.simRunConsoleCommand('quit')
            except Exception:
                pass  # A disconnect is not shutdown proof; require the port to close.
            finally:client.client.close()
            deadline=time.monotonic()+20
            while self.listening():
                require(local_simulator_identity() in (identity,None),'simulator_identity_changed','Another simulator took the port',409)
                require(time.monotonic()<deadline,'simulator_shutdown_unconfirmed','Owned simulator did not exit; no force kill was attempted',409)
                time.sleep(.2)
        log=Path(directory)/'Blocks.log'
        command=[str(self.editor),str(self.project),profile.map.asset_path,'-game','-windowed','-ResX=1280','-ResY=720',
            '-settings='+str(profile.settings_path),'-abslog='+str(log)]
        with (Path(directory)/'engine.stdout.log').open('ab') as stdout,(Path(directory)/'engine.stderr.log').open('ab') as stderr:
            options={}
            if __import__('os').name=='nt':
                startup=subprocess.STARTUPINFO();startup.dwFlags|=subprocess.STARTF_USESHOWWINDOW;startup.wShowWindow=0
                options.update(startupinfo=startup,creationflags=subprocess.CREATE_NEW_PROCESS_GROUP)
            proc=subprocess.Popen(command,stdout=stdout,stderr=stderr,cwd=self.project.parent,**options)
        atomic_json(self.directory/'pending_simulator.json',dict(pid=proc.pid,command=command,spawn_configuration_id=profile.binding_id))
        deadline=time.monotonic()+100
        while not self.listening():
            require(proc.poll() is None,'simulator_start_failed','UE exited before RPC became ready',503)
            require(time.monotonic()<deadline,'simulator_start_timeout','UE did not become ready; process was left intact',503)
            time.sleep(.3)
        actual=local_simulator_identity()
        require(actual is not None and actual['pid']==proc.pid,'simulator_identity_changed','RPC listener is not the process started by this service',409)
        atomic_json(self.directory/'owned_simulator.json',dict(identity=actual,command=command,
            spawn_configuration_id=profile.binding_id,settings_json=str(profile.settings_path),engine_log=str(log)))
        return log
