from pathlib import Path
import pytest
from native.airsim_lidar_scan_context.prepare_sandbox import patch_sources,prepare

SIG='const msr::airlib::LidarSimpleParams params, Vector3r& point, int& segmentationID)'
HEADER='    using VectorMath = msr::airlib::VectorMath;\n'+SIG+';\n'
CPP='''void createLasers() {
    msr::airlib::LidarSimpleParams params = getParams();
}
// returns a point-cloud for the tick
void getPointCloud() {
    msr::airlib::LidarSimpleParams params = getParams();
    if (shootLaser(lidar_pose, vehicle_pose, laser, horizontal_angle, vertical_angle, params, point, segmentationID)) {
        point_cloud.emplace_back(point.x());
    }
}
bool shootLaser('''+SIG+''' {
    Vector3r start = VectorMath::add(lidar_pose, vehicle_pose).position;
    bool is_hit = UAirBlueprintLib::GetObstacle(actor_, ned_transform_->fromLocalNed(start), ned_transform_->fromLocalNed(end), hit_result, actor_, ECC_Visibility);
    point = VectorMath::transformToBodyFrame(point_v_i, lidar_pose + vehicle_pose, true);
}
'''

def project(tmp_path):
    src=tmp_path/'original';src.mkdir();(src/'Blocks.uproject').write_text('{}')
    for name in ['Source','Config','Content','Plugins/AirSim/Content','Plugins/AirSim/Source/UnrealSensors']:
        (src/name).mkdir(parents=True,exist_ok=True)
    (src/'Content/map.umap').write_bytes(b'unchanged map')
    (src/'Plugins/AirSim/AirSim.uplugin').write_text('{}')
    folder=src/'Plugins/AirSim/Source/UnrealSensors'
    (folder/'UnrealLidarSensor.h').write_bytes(HEADER.encode())
    (folder/'UnrealLidarSensor.cpp').write_bytes(CPP.encode())
    return src/'Blocks.uproject'

@pytest.mark.parametrize('eol',['\n','\r\n'])
def test_patch_retains_trace_channel_ignore_actor_value_parameters_and_line_endings(eol):
    header,cpp=patch_sources(HEADER.replace('\n',eol).encode(),CPP.replace('\n',eol).encode())
    text=cpp.decode()
    assert text.split('// returns')[0]==CPP.split('// returns')[0].replace('\n',eol)
    assert 'scan_context.start = VectorMath::add(lidar_pose, vehicle_pose).position;' in text
    assert 'scan_context.world_lidar_pose = lidar_pose + vehicle_pose;' in text
    assert 'UAirBlueprintLib::GetObstacle(actor_, scan_context.start_unreal, ned_transform_->fromLocalNed(end), hit_result, actor_, ECC_Visibility);' in text
    assert 'const msr::airlib::LidarSimpleParams params,' in text
    assert 'Params& params' not in text
    assert b'\r\r\n' not in header+cpp
    if eol=='\r\n':assert b'\n' not in (header+cpp).replace(b'\r\n',b'')

@pytest.mark.parametrize('bad',['// returns a point-cloud for the tick','params, point, segmentationID)) {',
    'Vector3r start = VectorMath::add(lidar_pose, vehicle_pose).position;',
    'ned_transform_->fromLocalNed(start), ned_transform_->fromLocalNed(end)',
    'VectorMath::transformToBodyFrame(point_v_i, lidar_pose + vehicle_pose, true);'])
def test_unknown_native_version_rejected_before_copy(tmp_path,bad):
    path=project(tmp_path);cpp=path.parent/'Plugins/AirSim/Source/UnrealSensors/UnrealLidarSensor.cpp'
    cpp.write_bytes(CPP.replace(bad,'unknown_revision').encode())
    dst=tmp_path/'candidate'
    with pytest.raises(ValueError,match='Unsupported'):prepare(path,dst)
    assert not dst.exists()

def test_isolated_copy_keeps_original_sources_and_all_map_bytes(tmp_path):
    path=project(tmp_path);src=path.parent;dst=tmp_path/'candidate'
    before={p.relative_to(src):p.read_bytes() for p in src.rglob('*') if p.is_file()}
    report=prepare(path,dst)
    assert all((src/p).read_bytes()==value for p,value in before.items())
    assert (dst/'Content/map.umap').read_bytes()==b'unchanged map'
    assert report['trace_parameters_changed'] is False and report['timestamp_handling_changed'] is False
    assert report['parameter_passing']=='original_value_copy'
    assert not (dst/'param_ref_manifest.json').exists()
    assert (dst/'scan_context_manifest.json').exists()

@pytest.mark.parametrize('target',['original','original/inside','existing'])
def test_existing_or_original_project_never_overwritten(tmp_path,target):
    path=project(tmp_path)
    if target=='existing':(tmp_path/target).mkdir()
    with pytest.raises(ValueError,match='independent destination'):prepare(path,tmp_path/target)
    assert (path.parent/'Content/map.umap').read_bytes()==b'unchanged map'
