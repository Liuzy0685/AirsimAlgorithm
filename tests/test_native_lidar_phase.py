"""Validate isolated experiment preparation; this does not certify a compiled UE plugin."""
import importlib.util
from pathlib import Path
import sys
import pytest

ROOT=Path(__file__).resolve().parents[1]
def load(name):
    spec=importlib.util.spec_from_file_location('native_'+name,ROOT/'native/airsim_lidar_phase'/(name+'.py'))
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module);return module

def test_plan_is_deterministic_and_retains_original_settings():
    import copy
    s={'Vehicles':{'B':{'Sensors':{'L2':{'SensorType':6},'camera':{'SensorType':0}}},
                   'A':{'Sensors':{'L1':{'SensorType':6},'unused':{'SensorType':6,'Enabled':False}}}}}
    before=copy.deepcopy(s)
    assert load('make_plan').make_plan(s)=='L1=0.000000000;L2=0.050000000'
    assert s==before

@pytest.mark.parametrize('s',[
    {'Vehicles':{}},
    {'Vehicles':{'A':{'Sensors':{'L':{'SensorType':6}}},'B':{'Sensors':{'L':{'SensorType':6}}}}},
    {'Vehicles':{'A':{'Sensors':{'bad;name':{'SensorType':6}}}}},
    {'Vehicles':{'A':{'Sensors':{f'L{i}':{'SensorType':6} for i in range(33)}}}},
])
def test_invalid_or_ambiguous_plan_is_rejected(s):
    with pytest.raises(ValueError):load('make_plan').make_plan(s)

def test_shared_five_settings_generate_explicit_phases():
    import json
    s=json.loads((ROOT/'configs/acceptance/settings_5.json').read_text())
    assert load('make_plan').make_plan(s)==';'.join(f'LidarSensor{i}={(i-1)*.02:.9f}' for i in range(1,6))

def test_prepare_rejects_existing_destination_before_copy(tmp_path,monkeypatch):
    source=tmp_path/'original';source.mkdir();project=source/'Blocks.uproject';project.write_text('{}')
    target=tmp_path/'existing';target.mkdir();keep=target/'keep';keep.write_bytes(b'keep')
    monkeypatch.setattr(sys,'argv',['prepare','--project',str(project),'--destination',str(target)])
    with pytest.raises(SystemExit):load('prepare_sandbox').main()
    assert keep.read_bytes()==b'keep' and list(source.iterdir())==[project]

def test_unsupported_native_source_does_not_create_destination(tmp_path,monkeypatch):
    source=tmp_path/'original';source.mkdir();project=source/'Blocks.uproject';project.write_text('{}')
    for name in ('AirLib/include/sensors/lidar/LidarSimple.hpp','UnrealSensors/UnrealLidarSensor.cpp'):
        f=source/'Plugins/AirSim/Source'/name;f.parent.mkdir(parents=True,exist_ok=True);f.write_bytes(b'unknown version')
    target=tmp_path/'copy'
    monkeypatch.setattr(sys,'argv',['prepare','--project',str(project),'--destination',str(target)])
    with pytest.raises(RuntimeError,match='unsupported'):load('prepare_sandbox').main()
    assert not target.exists()
