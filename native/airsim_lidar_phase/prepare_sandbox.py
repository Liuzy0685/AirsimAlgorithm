"""Copy an AirSim project to a new path and patch only that copy. No builds/runs."""
import argparse,hashlib,json,shutil
from pathlib import Path

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--project',required=True);p.add_argument('--destination',required=True)
    args=p.parse_args();project=Path(args.project).resolve();dst=Path(args.destination).resolve()
    if not project.is_file() or project.suffix!='.uproject':p.error('project must be an existing .uproject')
    src=project.parent
    if dst.exists() or dst==src or src in dst.parents:p.error('destination must be a new directory outside the original project')
    plugin=src/'Plugins/AirSim';here=Path(__file__).resolve().parent
    header_rel=Path('Plugins/AirSim/Source/AirLib/include/sensors/lidar/LidarSimple.hpp')
    cpp_rel=Path('Plugins/AirSim/Source/UnrealSensors/UnrealLidarSensor.cpp')
    original={str(rel):hashlib.sha256((src/rel).read_bytes()).hexdigest() for rel in (header_rel,cpp_rel)}
    header=(src/header_rel).read_text(encoding='utf-8')
    anchor='    protected:\n        virtual void getPointCloud'
    if header.count(anchor)!=1:raise RuntimeError('unsupported LidarSimple source; no copy patched')
    cpp=(src/cpp_rel).read_text(encoding='utf-8')
    if cpp.count('    createLasers();')!=1:raise RuntimeError('unsupported UnrealLidarSensor constructor')
    dst.mkdir()
    shutil.copy2(project,dst/project.name)
    for name in ('Source','Config','Content'):
        shutil.copytree(src/name,dst/name)
    for name in ('Source','Content','Resources'):
        if (plugin/name).exists():shutil.copytree(plugin/name,dst/'Plugins/AirSim'/name)
    shutil.copy2(plugin/'AirSim.uplugin',dst/'Plugins/AirSim/AirSim.uplugin')
    header=header.replace(anchor,'''    protected:
        // Configure before reset only; zero preserves the original limiter.
        void setScanStartupDelay(real_T delay)
        {
            params_.startup_delay = delay;
            freq_limiter_.initialize(params_.update_frequency, delay);
        }
        virtual void getPointCloud''')
    cpp=cpp.replace('#include "UnrealLidarSensor.h"','#include "UnrealLidarSensor.h"\n#include "LidarPhaseSchedule.hpp"')
    cpp=cpp.replace('    createLasers();','''    // Experimental opt-in schedule; settings, ray density and clocks unchanged.
    const FString phase_plan = FPlatformMisc::GetEnvironmentVariable(TEXT("AIRSIM_LIDAR_PHASE_OFFSETS"));
    const double period = 1.0 / getParams().update_frequency;
    const double phase = airsim_lidar_phase::offset(TCHAR_TO_UTF8(*phase_plan), setting.sensor_name, period);
    setScanStartupDelay(static_cast<msr::airlib::real_T>(airsim_lidar_phase::first_wait(phase, period)));
    UE_LOG(LogTemp, Log, TEXT("AirSimLidarPhase sensor=%s offset_s=%.6f period_s=%.6f opt_in=%d"),
        UTF8_TO_TCHAR(setting.sensor_name.c_str()), phase, period, phase_plan.IsEmpty() ? 0 : 1);
    createLasers();''')
    (dst/header_rel).write_text(header,encoding='utf-8')
    (dst/cpp_rel).write_text(cpp,encoding='utf-8')
    shutil.copy2(here/'LidarPhaseSchedule.hpp',dst/cpp_rel.parent/'LidarPhaseSchedule.hpp')
    assert original=={str(rel):hashlib.sha256((src/rel).read_bytes()).hexdigest() for rel in (header_rel,cpp_rel)}
    (dst/'phase_patch_manifest.json').write_text(json.dumps(dict(original_project=str(project),sandbox=str(dst),
        original_sources_sha256=original,patched_sources_sha256={str(rel):hashlib.sha256((dst/rel).read_bytes()).hexdigest() for rel in (header_rel,cpp_rel)},
        default='legacy schedule when AIRSIM_LIDAR_PHASE_OFFSETS is unset',flight_accepted=False),indent=2)+'\n',encoding='utf-8')
    print(str(dst/project.name))
if __name__=='__main__':main()
