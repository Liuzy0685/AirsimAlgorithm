"""Prepare a separate AirSim build with const-reference ray parameters only."""
import argparse,hashlib,json,shutil
from pathlib import Path

def prepare(project,destination,*,by_reference=True):
    project=Path(project).resolve();src=project.parent;dst=Path(destination).resolve()
    if project.suffix!='.uproject' or not project.is_file():raise ValueError('Existing Unreal project required')
    if dst.exists() or dst==src or src in dst.parents or dst in src.parents:
        raise ValueError('A new independent destination is required')
    paths=[Path('Plugins/AirSim/Source/UnrealSensors')/('UnrealLidarSensor'+ext) for ext in ('.h','.cpp')]
    anchor='const msr::airlib::LidarSimpleParams params, Vector3r& point, int& segmentationID)'
    original={p.as_posix():(src/p).read_bytes() for p in paths}
    changed={}
    for p,data in original.items():
        text=data.decode('utf-8')
        if text.count(anchor)!=1:raise ValueError('Unsupported source signature: '+p)
        changed[p]=text.replace(anchor,anchor.replace('Params params,','Params& params,')) if by_reference else text
    dst.mkdir(parents=True)
    shutil.copy2(project,dst/project.name)
    for name in ('Source','Config','Content'):shutil.copytree(src/name,dst/name)
    for name in ('Source','Content','Resources'):
        path=src/'Plugins/AirSim'/name
        if path.exists():shutil.copytree(path,dst/'Plugins/AirSim'/name)
    shutil.copy2(src/'Plugins/AirSim/AirSim.uplugin',dst/'Plugins/AirSim/AirSim.uplugin')
    for p,text in changed.items():(dst/p).write_text(text,encoding='utf-8',newline='')
    assert all((src/p).read_bytes()==data for p,data in original.items())
    maps={p.relative_to(src).as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in (src/'Content').rglob('*.umap')}
    assert all(hashlib.sha256((dst/p).read_bytes()).hexdigest()==value for p,value in maps.items())
    manifest=dict(scope='isolated_lidar_parameter_experiment_not_flight_accepted',parameter_passing='const_reference' if by_reference else 'original_value_copy',original_project=str(project),sandbox_project=str(dst/project.name),original_sources_sha256={p:hashlib.sha256(data).hexdigest() for p,data in original.items()},patched_sources_sha256={p:hashlib.sha256((dst/p).read_bytes()).hexdigest() for p in original},map_assets_sha256=maps,settings_changed=False,ray_generation_changed=False,collision_checks_changed=False)
    (dst/'param_ref_manifest.json').write_text(json.dumps(manifest,indent=2)+'\n',encoding='utf-8')
    return manifest

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--project',required=True);parser.add_argument('--destination',required=True)
    parser.add_argument('--baseline-value-copy',action='store_true')
    args=parser.parse_args();print(json.dumps(prepare(args.project,args.destination,by_reference=not args.baseline_value_copy)))
