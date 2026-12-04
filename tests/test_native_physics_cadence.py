from pathlib import Path
import pytest
from native.airsim_physics_cadence.prepare_sandbox import make_sources,prepare,WORLD,SCHEDULER,COMMON
from test_native_lidar_scan_context import project

W='''#include "common/common_utils/ScheduledExecutor.hpp"
class World {
    void update() { ClockFactory::get()->step(); unchanged_physics(); }
        common_utils::ScheduledExecutor executor_;
};
'''
S='''#include <cstdint>
class ScheduledExecutor {
void executorLoop() {
        TTimePoint call_end = nanos();
        while (started_) {
            TTimePoint period_start = nanos();
                    bool result = callback_(since_last_call);
            //moving average of how much we are sleeping
            sleep_time_avg_ = 0.25f * sleep_time_avg_ + 0.75f * delay_nanos;
            if (delay_nanos > 0 && started_) sleep_for(delay_nanos);
        }
}
};
'''

@pytest.mark.parametrize('eol',['\n','\r\n'])
def test_physics_only_executor_keeps_clock_steps_and_legacy_wait_path(eol):
    w,s=make_sources(W.replace('\n',eol).encode(),S.replace('\n',eol).encode())
    assert b'ClockFactory::get()->step(); unchanged_physics();' in w
    assert b'common_utils::PhysicsScheduledExecutor executor_;' in w
    assert b'#include "common/common_utils/ScheduledExecutor.hpp"' in w
    assert b'Utils::getEnv("AIRSIM_BOUNDED_PHYSICS_CADENCE") == "1"' in s
    assert b'if (bounded_physics)' in s and b'callback_executed && !paused_' in s
    assert b'if (active) delay_nanos = candidate_delay;' in s
    assert b'if (delay_nanos > 0 && started_) sleep_for(delay_nanos);' in s
    assert b'\r\r\n' not in w+s
    if eol=='\r\n':assert b'\n' not in (w+s).replace(b'\r\n',b'')

def native_project(tmp_path):
    path=project(tmp_path);src=path.parent
    for p,text in [(WORLD,W),(SCHEDULER,S)]:
        (src/p).parent.mkdir(parents=True,exist_ok=True);(src/p).write_bytes(text.encode())
    return path

@pytest.mark.parametrize('which,anchor',[('world','        common_utils::ScheduledExecutor executor_;'),
    ('world','#include "common/common_utils/ScheduledExecutor.hpp"'),
    ('scheduler','        TTimePoint call_end = nanos();'),
    ('scheduler','                    bool result = callback_(since_last_call);')])
def test_unrecognized_source_refused_before_copy(tmp_path,which,anchor):
    path=native_project(tmp_path);target=path.parent/(WORLD if which=='world' else SCHEDULER)
    target.write_bytes(target.read_bytes().replace(anchor.encode(),b'unknown_revision'))
    dst=tmp_path/'candidate'
    with pytest.raises(ValueError,match='Unsupported'):prepare(path,dst)
    assert not dst.exists()

def test_original_executor_and_sensor_sources_and_maps_never_modified(tmp_path):
    path=native_project(tmp_path);src=path.parent;dst=tmp_path/'candidate'
    before={p.relative_to(src):p.read_bytes() for p in src.rglob('*') if p.is_file()}
    report=prepare(path,dst)
    assert all((src/p).read_bytes()==data for p,data in before.items())
    assert (dst/SCHEDULER).read_bytes()==before[SCHEDULER]
    for p,data in before.items():
        if p!=WORLD:assert (dst/p).read_bytes()==data
    assert (dst/COMMON/'PhysicsScheduledExecutor.hpp').is_file()
    assert (dst/COMMON/'PhysicsCadence.hpp').is_file()
    assert report['original_executor_unchanged'] and report['physics_step_and_clock_unchanged']
    assert report['python_control_scheduler_unchanged'] and report['reader_and_gateway_limits_unchanged']

@pytest.mark.parametrize('limit',[8,16,32])
def test_burst_limit_is_explicit_and_matches_runtime_proof(limit):
    w,s=make_sources(W.encode(),S.encode(),limit)
    assert ('max_skipped_waits='+str(limit)+' physics_only=1').encode() in s
    assert (b'PhysicsCadence cadence(period_nanos_);' if limit==32 else
        ('PhysicsCadence cadence(period_nanos_, '+str(limit)+');').encode()) in s

@pytest.mark.parametrize('limit',[True,0,33,'16',None])
def test_invalid_limits_rejected(limit):
    with pytest.raises(ValueError,match='burst limit'):make_sources(W.encode(),S.encode(),limit)
