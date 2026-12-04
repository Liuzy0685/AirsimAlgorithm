from pathlib import Path
import hashlib
import pytest
from native.airsim_lidar_param_ref.prepare_sandbox import prepare

SIGNATURE=b'const msr::airlib::LidarSimpleParams params, Vector3r& point, int& segmentationID)'

def project(tmp_path,newline=b'\n'):
    src=tmp_path/'original';src.mkdir()
    (src/'Blocks.uproject').write_text('{}')
    for name in ('Source','Config','Content','Plugins/AirSim/Source/UnrealSensors','Plugins/AirSim/Content'):
        (src/name).mkdir(parents=True,exist_ok=True)
    (src/'Content/map.umap').write_bytes(b'opaque map asset')
    (src/'Plugins/AirSim/AirSim.uplugin').write_text('{}')
    for ext in ('.h','.cpp'):
        (src/('Plugins/AirSim/Source/UnrealSensors/UnrealLidarSensor'+ext)).write_bytes(b'prefix'+newline+SIGNATURE+newline+b'suffix'+newline)
    return src/'Blocks.uproject'

@pytest.mark.parametrize('newline',[b'\n',b'\r\n'])
def test_only_ray_parameter_signature_changes_and_original_assets_remain_identical(tmp_path,newline):
    path=project(tmp_path,newline);src=path.parent
    before={p.relative_to(src):p.read_bytes() for p in src.rglob('*') if p.is_file()}
    dst=tmp_path/'sandbox';report=prepare(path,dst)
    assert before=={p.relative_to(src):p.read_bytes() for p in src.rglob('*') if p.is_file()}
    for rel,data in before.items():
        expected=data.replace(SIGNATURE,SIGNATURE.replace(b'Params params,',b'Params& params,'))
        assert (dst/rel).read_bytes()==expected
    assert report['map_assets_sha256']['Content/map.umap']==hashlib.sha256(b'opaque map asset').hexdigest()
    assert report['collision_checks_changed'] is False

def test_unrecognized_source_rejected_before_any_copy(tmp_path):
    path=project(tmp_path)
    (path.parent/'Plugins/AirSim/Source/UnrealSensors/UnrealLidarSensor.cpp').write_bytes(b'unknown revision')
    dst=tmp_path/'sandbox'
    with pytest.raises(ValueError,match='Unsupported source'):prepare(path,dst)
    assert not dst.exists()

def test_matching_baseline_copy_preserves_all_native_source_bytes(tmp_path):
    path=project(tmp_path);dst=tmp_path/'baseline'
    before={p.relative_to(path.parent):p.read_bytes() for p in path.parent.rglob('*') if p.is_file()}
    report=prepare(path,dst,by_reference=False)
    assert report['parameter_passing']=='original_value_copy'
    assert all((dst/p).read_bytes()==data for p,data in before.items())

@pytest.mark.parametrize('target',['original','original/inside','existing'])
def test_original_nested_or_existing_destination_never_overwritten(tmp_path,target):
    path=project(tmp_path)
    if target=='existing':(tmp_path/target).mkdir()
    with pytest.raises(ValueError,match='independent destination'):prepare(path,tmp_path/target)
    assert path.read_text()=='{}'
