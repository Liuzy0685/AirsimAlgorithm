# B formation flight evidence (2026-12-19)

Reference baseline: 77c8c45; three public shapes only.
Final demonstrated order: line -> vee -> column, five vehicles, requested
spacing 2.7 m, flight speed caps unchanged.

The recording_finish run passed both APPLIED and revision-matched physical
settlement for both runtime changes, then COMPLETED with five-aircraft cleanup.
Minimum sampled distance: 2.408736111802753 m.

Included failed attempts remain failed: live_watch timed out on column;
tracking_budget had a dispatch deadline failure, with a separate recovery
result confirming subsequent cleanup. A successful later run does not erase
these failures. Evidence reflects one map and workload, not a general proof.

Each .trace.json.gz contains the original sampled trace JSON compressed
without modifying its data. index.json records the uncompressed SHA256.
Reports include the source hash manifest of the tested working tree. No
operator credentials or controller logs are included. Video capture was done
by the user, and no recorded video file is claimed here.

Regression command:
```powershell
python -m pytest -q tests/test_formation_controller.py tests/test_formation_transition.py tests/test_obstacle_navigation.py tests/test_formation_runtime.py tests/test_formation_operator_link.py tests/test_swarm_wiring.py tests/test_blocks_runtime_regressions.py
```
Most recent result: 166 passed.

A must review the separate execution-layer companion commit before merging.
No faster flight configuration or diamond/ring publication is included.
