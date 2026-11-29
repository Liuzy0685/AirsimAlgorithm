"""Preserve original trials, including failures. No flight or simulator calls."""
import hashlib
import json
import shutil
import subprocess
import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / 'artifacts/mapping_latency/2026-11-29'


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def copy(source, target):
    target.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(source, target)


def archive(source, target):
    target.parent.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(target, 'x', compression=zipfile.ZIP_DEFLATED, compresslevel=6) as z:
        for path in sorted(source.rglob('*')):
            if path.is_file() and '__pycache__' not in path.parts and path.suffix != '.pyc':
                z.write(path, path.relative_to(source).as_posix())
    with zipfile.ZipFile(target) as z:
        assert z.testzip() is None


OUT.mkdir(parents=True, exist_ok=False)
(OUT / '.gitattributes').write_text('* -text -whitespace\n', encoding='utf-8')
old_runtime = ROOT / 'runs/mapping_latency_flight_20261129_02/runtime_source_before_fixes'
env = json.loads((ROOT / 'runs/mapping_latency_flight_20261129_01/candidate/flight/environment.json').read_text())
for name in ('control/swarm_flight_bridge.py', 'control/vehicle_command_gateway.py'):
    expected = env['source_manifest']['files'][name]
    raw = subprocess.check_output(['git', 'show', f'd7d287c:{name}'], cwd=ROOT)
    options = (raw, raw.replace(b'\n', b'\r\n'))
    data = next(value for value in options if hashlib.sha256(value).hexdigest() == expected)
    path = old_runtime / name
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(data)
for path in old_runtime.rglob('*.py'):
    assert digest(path) == env['source_manifest']['files'][path.relative_to(old_runtime).as_posix()]
    copy(path, OUT / 'runtime_source_before_fixes' / path.relative_to(old_runtime))

trials = []
for index in (1, 2):
    source = ROOT / f'runs/mapping_latency_flight_20261129_{index:02}'
    dest = OUT / f'pair_{index:02}'
    for name in ('comparison.json', 'report.json'):
        copy(source / name, dest / name)
    for name in ('run_pair.py', 'map_observer.py', 'analyze_pair.py'):
        copy(source / name, dest / 'helpers' / name)
    for path in (source / 'backends').rglob('*.py'):
        copy(path, dest / 'backends' / path.relative_to(source / 'backends'))
    for name in ('baseline', 'candidate'):
        folder = source / name
        for item in ('browser_render.json', 'ownership.json'):
            copy(folder / item, dest / name / item)
        for item in ('environment.json', 'summary.json'):
            copy(folder / 'flight' / item, dest / name / item)
        archive(folder, dest / name / 'raw_evidence.zip')
        summary = json.loads((folder / 'flight/summary.json').read_text())
        trials.append(dict(pair=index, version=name, passed=summary['flight_acceptance_passed'],
                           runtime_source_manifest_sha256=json.loads((folder / 'flight/environment.json').read_text())['source_manifest']['sha256']))
    if index == 2:
        for path in source.glob('recover_failed_baseline*.py'):
            copy(path, dest / 'helpers' / path.name)
        for path in (source / 'baseline').glob('*recovery*.json'):
            copy(path, dest / 'baseline' / path.name)
        for item in ('current_read_only_state.json', 'ground_identity_read_only.json'):
            copy(source / 'baseline' / item, dest / 'baseline' / item)

offline = ROOT / 'runs/mapping_latency_20261129_01'
archive(offline, OUT / 'offline_transport/raw_evidence.zip')
copy(offline / 'report.json', OUT / 'offline_transport/report.json')

archive(ROOT / 'runs/mapping_final_flight_20261129_01', OUT / 'final_setup_no_flight/raw_evidence.zip')
copy(ROOT / 'runs/mapping_final_flight_20261129_01/report.json', OUT / 'final_setup_no_flight/report.json')
archive(ROOT / 'runs/mapping_final_flight_20261129_02', OUT / 'final_browser_absent_no_flight/raw_evidence.zip')
copy(ROOT / 'runs/mapping_final_flight_20261129_02/report.json', OUT / 'final_browser_absent_no_flight/report.json')
failed = ROOT / 'runs/mapping_final_flight_20261129_03'
archive(failed, OUT / 'immediate_retry_failed/raw_evidence.zip')
for name in ('report.json','final_candidate/flight/summary.json','final_candidate/explicit_recovery.json',
             'final_candidate/final_ground_after_recovery.json'):
    copy(failed / name, OUT / 'immediate_retry_failed' / Path(name).name)
final = ROOT / 'runs/mapping_final_flight_20261129_04'
assert json.loads((final / 'report.json').read_text())['cases'][0]['cleanup_verified']
archive(final, OUT / 'final_source_validation/raw_evidence.zip')
for source, name in ((final / 'report.json', 'report.json'),
                     (final / 'validation.json', 'validation.json'),
                     (final / 'final_candidate/ownership.json', 'ownership.json'),
                     (final / 'final_candidate/browser_render.json', 'browser_render.json'),
                     (final / 'final_candidate/flight/environment.json', 'environment.json'),
                     (final / 'final_candidate/flight/summary.json', 'summary.json')):
    copy(source, OUT / 'final_source_validation' / name)
for path in (ROOT / 'runs/mapping_final_20261129').glob('regression*.xml'):
    copy(path, OUT / path.name)
copy(Path(__file__), OUT / 'helpers/archive_latency.py')
copy(Path(__file__).with_name('analyze_final.py'), OUT / 'helpers/analyze_final.py')
copy(Path(__file__).with_name('artifact_readme.md'), OUT / 'README.md')
copy(Path(__file__).with_name('node_tests.txt'), OUT / 'node_tests.txt')
copy(Path(__file__).with_name('safe_endpoint.json'), OUT / 'safe_endpoint.json')
copy(ROOT / 'runs/mapping_final_20261129/prepare_validation.py', OUT / 'helpers/prepare_validation.py')
for name in ('prepare_headless_validation.py','headless_map_observer.py','prepare_paced_validation.py'):
    copy(ROOT / 'runs/mapping_final_20261129' / name, OUT / 'helpers' / name)

final_env = json.loads((final / 'final_candidate/flight/environment.json').read_text())
verified = 0
for name, expected in final_env['source_manifest']['files'].items():
    assert digest(ROOT / name) == expected, name
    verified += 1
provenance = dict(comparison_trials=trials, comparison_controller_sources_equal=len({r['runtime_source_manifest_sha256'] for r in trials}) == 1,
    failed_baseline_is_still_failed=True, recovered_baseline_cleanup_verified=True,
    immediate_retry_validation_failed_and_safely_recovered=True,
    immediate_retry_failed_ownership_browser_preview_is_a_template_not_actual_browser_evidence=True,
    final_source_validation_is_separate_from_comparison=True, final_source_verified_python_files=verified,
    final_source_implementation_commit=json.loads((final/'final_candidate/ownership.json').read_text())['source_parent'],
    frontend_current_source_sha256={name:digest(ROOT/name) for name in ('frontend/index.html','frontend/static/map3d.js','frontend/static/map3d_protocol.mjs')},
    browser_measurement='Existing user-visible browser application self-reports, not independently measured GPU/presentation timing',
    new_optional_client_latency_stage_metrics_empirically_verified=False,
    rpc_measurement='Client call invocation, not server ACK or physical execution',
    not_five_uav_camera_maze_close_encounter_acceptance=True)
(OUT / 'provenance.json').write_text(json.dumps(provenance, indent=2)+'\n', encoding='utf-8')
print(json.dumps(dict(artifact=str(OUT), comparison_trials=trials, verified_final_source_files=verified), indent=2))
