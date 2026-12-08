"""Isolated physics-world wait experiment; original executor stays untouched."""
import argparse,hashlib,json,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2];sys.path.insert(0,str(ROOT))
from native.airsim_lidar_param_ref.prepare_sandbox import prepare as copy_project
WORLD=Path('Plugins/AirSim/Source/AirLib/include/physics/World.hpp')
COMMON=WORLD.parent.parent/'common/common_utils'
SCHEDULER=COMMON/'ScheduledExecutor.hpp'

def once(text,old,new):
    if text.count(old)!=1:raise ValueError('Unsupported native anchor: '+old[:80])
    return text.replace(old,new)

def make_sources(world,scheduler,max_skipped_waits=32):
    if type(max_skipped_waits) is not int or max_skipped_waits not in (8,16,32):
        raise ValueError('Unsupported bounded physics burst limit')
    w=world.decode('utf-8');s=scheduler.decode('utf-8')
    wn='\r\n' if b'\r\n' in world else '\n';sn='\r\n' if b'\r\n' in scheduler else '\n'
    w=w.replace('\r\n','\n');s=s.replace('\r\n','\n')
    if '\r' in w+s:raise ValueError('Unsupported native newline revision')
    clone=s.replace('ScheduledExecutor','PhysicsScheduledExecutor')
    clone=once(clone,'#include <cstdint>', '#include <cstdint>\n#include "PhysicsCadence.hpp"')
    clone=once(clone,'        TTimePoint call_end = nanos();', '''        const bool bounded_physics = Utils::getEnv("AIRSIM_BOUNDED_PHYSICS_CADENCE") == "1";
        PhysicsCadence cadence(period_nanos_);
        uint64_t callbacks = 0, altered_waits = 0, compensated_waits = 0;
        TTimePoint last_report = nanos();
        Utils::log(std::string("AirSimPhysicsCadence mode=") + (bounded_physics ? "1" : "0") + " max_skipped_waits=32 physics_only=1");
        TTimePoint call_end = nanos();''')
    clone=once(clone,'            TTimePoint period_start = nanos();',
        '            TTimePoint period_start = nanos();\n            bool callback_executed = false;')
    clone=once(clone,'                    bool result = callback_(since_last_call);',
        '                    bool result = callback_(since_last_call);\n                    callback_executed = true;\n                    ++callbacks;')
    anchor='            //moving average of how much we are sleeping'
    clone=once(clone,anchor,'''            const uint64_t legacy_delay = delay_nanos;
            if (bounded_physics) {
                const bool active = callback_executed && !paused_;
                const uint64_t candidate_delay = cadence.delay_after(period_start, call_end, active);
                if (active) delay_nanos = candidate_delay;
            }
            altered_waits += delay_nanos != legacy_delay;
            compensated_waits += delay_nanos == 0 && legacy_delay > 0;
            if (call_end - last_report >= 5000000000ULL) {
                Utils::log(std::string("AirSimPhysicsCadenceStats mode=") + (bounded_physics ? "1" : "0")
                    + " callbacks=" + std::to_string(callbacks)
                    + " altered_waits=" + std::to_string(altered_waits)
                    + " compensated_waits=" + std::to_string(compensated_waits));
                last_report = call_end;
            }
'''+anchor)
    w=once(w,'#include "common/common_utils/ScheduledExecutor.hpp"',
        '#include "common/common_utils/ScheduledExecutor.hpp"\n#include "common/common_utils/PhysicsScheduledExecutor.hpp"\n'
        'static_assert(sizeof(common_utils::ScheduledExecutor) == sizeof(common_utils::PhysicsScheduledExecutor), "Executor layout size mismatch");\n'
        'static_assert(alignof(common_utils::ScheduledExecutor) == alignof(common_utils::PhysicsScheduledExecutor), "Executor alignment mismatch");')
    w=once(w,'        common_utils::ScheduledExecutor executor_;','        common_utils::PhysicsScheduledExecutor executor_;')
    if max_skipped_waits!=32:
        clone=once(clone,'PhysicsCadence cadence(period_nanos_);',
            'PhysicsCadence cadence(period_nanos_, '+str(max_skipped_waits)+');')
        clone=once(clone,'max_skipped_waits=32 physics_only=1',
            'max_skipped_waits='+str(max_skipped_waits)+' physics_only=1')
    return w.replace('\n',wn).encode(),clone.replace('\n',sn).encode()

def prepare(project,destination,*,max_skipped_waits=32):
    src=Path(project).resolve().parent;dst=Path(destination).resolve()
    original={p:(src/p).read_bytes() for p in [WORLD,SCHEDULER]}
    world,executor=make_sources(original[WORLD],original[SCHEDULER],max_skipped_waits)
    manifest=copy_project(project,destination,by_reference=False)
    (dst/WORLD).write_bytes(world)
    new_executor=COMMON/'PhysicsScheduledExecutor.hpp';policy=COMMON/'PhysicsCadence.hpp'
    (dst/new_executor).write_bytes(executor)
    (dst/policy).write_bytes(Path(__file__).with_name('PhysicsCadence.hpp').read_bytes())
    assert all((src/p).read_bytes()==data for p,data in original.items())
    assert (dst/SCHEDULER).read_bytes()==original[SCHEDULER]
    manifest.update(scope='isolated_bounded_physics_wait_experiment_not_flight_accepted',
        opt_in='AIRSIM_BOUNDED_PHYSICS_CADENCE=1',max_skipped_waits=max_skipped_waits,
        default='original waits; separate physics-only executor',
        original_executor_unchanged=True,physics_step_and_clock_unchanged=True,
        python_control_scheduler_unchanged=True,reader_and_gateway_limits_unchanged=True,
        extra_original_sources_sha256={p.as_posix():hashlib.sha256(data).hexdigest() for p,data in original.items()},
        experiment_sources_sha256={p.as_posix():hashlib.sha256((dst/p).read_bytes()).hexdigest() for p in [WORLD,new_executor,policy]})
    (dst/'physics_cadence_manifest.json').write_text(json.dumps(manifest,indent=2)+'\n',encoding='utf-8')
    (dst/'param_ref_manifest.json').unlink()
    return manifest

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--project',required=True);p.add_argument('--destination',required=True)
    p.add_argument('--max-skipped-waits',type=int,choices=[8,16,32],default=32)
    a=p.parse_args();print(json.dumps(prepare(a.project,a.destination,max_skipped_waits=a.max_skipped_waits)))
