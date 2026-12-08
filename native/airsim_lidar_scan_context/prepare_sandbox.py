"""Prepare an independent AirSim project that hoists scan-invariant poses."""
import argparse,hashlib,json,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2];sys.path.insert(0,str(ROOT))
from native.airsim_lidar_param_ref.prepare_sandbox import prepare as copy_project

HEADER=Path('Plugins/AirSim/Source/UnrealSensors/UnrealLidarSensor.h')
CPP=HEADER.with_suffix('.cpp')

def once(text,old,new):
    if text.count(old)!=1:raise ValueError('Unsupported source anchor: '+old[:90])
    return text.replace(old,new)

def patch_sources(header,cpp):
    h=header.decode('utf-8');c=cpp.decode('utf-8')
    hn='\r\n' if b'\r\n' in header else '\n';cn='\r\n' if b'\r\n' in cpp else '\n'
    h=once(h,'    using VectorMath = msr::airlib::VectorMath;',
        '    using VectorMath = msr::airlib::VectorMath;'+hn+hn+
        hn.join(['    struct ScanContext {','        msr::airlib::Pose world_lidar_pose;',
                 '        Vector3r start;','        FVector start_unreal;','    };']))
    sig='const msr::airlib::LidarSimpleParams params, Vector3r& point, int& segmentationID)'
    h=once(h,sig+';',sig[:-1]+', const ScanContext& scan_context);')
    marker='// returns a point-cloud for the tick'
    if c.count(marker)!=1:raise ValueError('Unsupported point-cloud function')
    before,tail=c.split(marker)
    tail=once(tail,'    msr::airlib::LidarSimpleParams params = getParams();',
        '    msr::airlib::LidarSimpleParams params = getParams();'+cn+
        cn.join(['    // Inputs are fixed for this synchronous scan; preserve the original operations.',
            '    ScanContext scan_context;',
            '    scan_context.start = VectorMath::add(lidar_pose, vehicle_pose).position;',
            '    scan_context.start_unreal = ned_transform_->fromLocalNed(scan_context.start);',
            '    scan_context.world_lidar_pose = lidar_pose + vehicle_pose;']))
    tail=once(tail,'params, point, segmentationID)) {','params, point, segmentationID, scan_context)) {')
    tail=once(tail,sig,sig[:-1]+', const ScanContext& scan_context)')
    tail=once(tail,'Vector3r start = VectorMath::add(lidar_pose, vehicle_pose).position;',
        'const Vector3r& start = scan_context.start;')
    tail=once(tail,'ned_transform_->fromLocalNed(start), ned_transform_->fromLocalNed(end)',
        'scan_context.start_unreal, ned_transform_->fromLocalNed(end)')
    tail=once(tail,'VectorMath::transformToBodyFrame(point_v_i, lidar_pose + vehicle_pose, true);',
        'VectorMath::transformToBodyFrame(point_v_i, scan_context.world_lidar_pose, true);')
    return h.encode('utf-8'),(before+marker+tail).encode('utf-8')

def prepare(project,destination):
    src=Path(project).resolve().parent;dst=Path(destination).resolve()
    original={p:(src/p).read_bytes() for p in (HEADER,CPP)}
    patched=patch_sources(original[HEADER],original[CPP]) # Validate all anchors before creating anything.
    manifest=copy_project(project,destination,by_reference=False)
    for p,data in zip((HEADER,CPP),patched):(dst/p).write_bytes(data)
    assert all((src/p).read_bytes()==data for p,data in original.items())
    manifest.update(scope='isolated_scan_context_experiment_not_flight_accepted',
        patched_sources_sha256={p.as_posix():hashlib.sha256((dst/p).read_bytes()).hexdigest() for p in original},
        parameter_passing='original_value_copy',scan_inputs_snapshotted_once=True,
        trace_parameters_changed=False,timestamp_handling_changed=False)
    (dst/'scan_context_manifest.json').write_text(json.dumps(manifest,indent=2)+'\n',encoding='utf-8')
    (dst/'param_ref_manifest.json').unlink()
    return manifest

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--project',required=True);p.add_argument('--destination',required=True)
    a=p.parse_args();print(json.dumps(prepare(a.project,a.destination)))
