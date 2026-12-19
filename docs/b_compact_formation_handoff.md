# B compact formation validation checkpoint

Date: 2026-12-19. Working branch: codex/formation-console-v2-b.
Review basis: 77c8c45 and docs/formation_console_v2_contract.md.

## Implemented in this working tree

- Live observer accepts --spacing and checks capabilities before creating a task.
- Unpublished shapes fail before flight; constants and public YAML remain unchanged.
- --require-initial-settled prevents switching away before the initial physical formation settles.
- --change-timeout records physical convergence timeout and requests cooperative stop.
- Stage changes and actual leader position at each request are printed.
- Terminal failures and incomplete changes now have explicit report reasons.
- Transition completion no longer snaps residual target offsets to final slots.

## Offline evidence

Command:

```powershell
python -m pytest -q tests/test_formation_transition.py tests/test_obstacle_navigation.py tests/test_formation_controller.py tests/test_formation_operator_link.py
```

Result after staging fix: 92 passed, 0 failed. The additional replay uses 2.7 m slots,
2 m separation, 0.35 m/s target-offset speed, and ideal position tracking.
It checks V -> line -> column -> diamond -> ring for 2 through 5 aircraft.
This is an ideal-tracking simulation, not a physical flight or timing guarantee.

Reproduced and fixed failure:
`test_compact_all_shapes_sequence_at_production_target_speed[5]`: diamond -> ring
previously remained switching with target_slot_blocked. Two rear destinations conflict with
currently occupied positions; the transition now retains a temporary staging destination until it frees
the peer slot, with the same rate, separation, obstacle and boundary checks. Separation gates remain active.
Offline replay now passes; physical flight and A/C integration gates remain open.

## Actual flight evidence and route limitation

Previous raw records: runs/b_v2_five_all_shapes_20261219_live01/report.json
and trace.json. That flight used 3 m spacing, not 2.7 m.
Its line configuration was APPLIED, but physical convergence was never observed.
Column was not issued. Near (19.5, 7.0), runtime reported obstacle_constrained.
A cooperative stop ended in STOPPED; all five landed, disarmed and released API
control. Sampled minimum distance was approximately 2.6405 m.
Endpoint preflight is not route certification. The previous (21,8,-2) goal
is withdrawn as an open-area demonstration route.
Compact-spacing flight was attempted after this checkpoint:
`runs/b_compact_open_20261219_01/report.json` and `trace.json`.
Goal (15,-6,-2), initial line, spacing 2.7 m, require initial physical settlement.
At observer t~151 s revision remained 1 and initial settlement was not achieved;
effective mode repeatedly alternated trail/recovering. Cooperative stop requested
through A API. No V or column runtime request was sent. See report for cleanup
and sampled distances. This is a failed initial-formation test, not five-shape
flight acceptance.

Additional regression command:
`python -m pytest -q tests/test_formation_runtime.py tests/test_formation_convergence.py tests/test_editable_spawns.py tests/test_spawn_simulator.py tests/test_operator_api.py`
Result: 98 passed in 73.47 s.

## A integration request (draft; not sent)

Please retain the public three-shape capability set for now. B reproduced and
fixed a five-aircraft compact diamond-to-ring staging deadlock; 92 related
tests pass. Please review this patch and use the contract's temporary
integration-branch publication step and run A regression before joint flight.
For the open-area demonstration, please provide a shared five-aircraft map
profile whose route and all rotating formation footprints remain clear of
obstacles and inside map bounds. Current FlyingExampleMap has a column field
from X~23.1 m and the attempted long diagonal route entered avoidance.
Do not reduce safety distance, disable obstacle feedback or bypass physical
convergence to obtain a video.

Next acceptance order: staging fix and compact replay completed -> verify
shared open-area route -> three-shape compact flight -> temporary five-shape
A/C capability integration -> five-shape physical flight -> A release decision.


## Follow-up requested from A

Please jointly inspect mission 547b795d7f2840299fde5a9cd79f5058 in
`runs/b_v2_spawn_fixed_20261219`. Compare A path_available/goal_blocked and
peer yielding with B passage and transition phases. The 2.7 m spacing request
is within capabilities, but physical line did not stabilize on the shorter
west-side route. Determine whether peer routing buffers, static observations,
feedback freshness or target motion drive the repeated trail/recovering cycle;
root cause has not yet been assigned to A or B. Preserve every safety gate.
Raw per-aircraft logs: mission directory runtime/Drone1.log through Drone5.log;
B log: runtime/formation.log. These files may be large and are local, not
automatically attached to the repository.

This document is a handoff draft; no message has been sent to teammates.


## Confirmed B defect after watch_02 (2026-12-19)

The watch_02 flight also failed initial physical convergence and stopped
cooperatively; all five landed, disarmed and released API control.
Minimum sampled distance: 2.682324704661332 m.
Records: runs/b_compact_open_20261219_watch_02/report.json and trace.json.

A deterministic B-only regression now reproduces an unnecessary 0.5 m slot
deformation with no obstacle and healthy path feedback: at leader (0.5,-6),
a requested 2.7 m line contains a computed distance slightly below 2.7 due to
floating arithmetic. FormationNavigation compared this strictly against its
2.7 m routing buffer and displaced Drone3 from (0.5,-8.7) to (1.0,-8.7).
The same defect reproduces at leader X=6 and X=15.
This is a confirmed B defect; whether it explains the entire physical failure
requires a fresh post-fix live trace. It is not evidence of an A defect.

Fix: final-bit equality handling (absolute tolerance 1e-12 m) only at B routing
buffer comparisons, consistently in nominal checks and joint candidate checks.
The 2 m collision threshold, sensing clearance, YAML, public settings and final
flight gateway are unchanged. A regression verifies a genuine 1e-6 m buffer
shortfall still triggers deformation.

Focused regression command remains the four-suite command above.
Updated result: 96 passed in 5.60 s.
This patch has not yet been live-flight validated. Earlier replay tests used
ideal target tracking and cannot establish physical convergence or flight time.

Documentation consulted:
- https://microsoft.github.io/AirSim/apis/ (retrieved HTTP 200)
- https://docs.px4.io/main/en/flight_modes_mc/follow_me.html (retrieved HTTP 200)
These are implementation references, not evidence that this application works.
The root-cause evidence is the local failing-before/passing-after regression.


## Moving-slot and transition timing changes (local, pending flight result)

The baseline roundoff-fixed flight passed at
`runs/b_compact_roundoff_fix_20261219_160721`, but only after the leader
reached its goal. Approximate observer times: initial line 147 s, V 199 s,
column 267 s. Cruise following error was approximately 0.7-0.9 m.

B now estimates commanded slot velocity from simulation-time target samples,
adds it to bounded recovery guidance, and preserves the existing speed cap.
Held trail goals do not inherit leader motion. A new dynamic replay integrates
follower positions rather than teleporting them directly onto each target.
B status no longer equates velocity-mode guidance with physical recovery: A
still independently checks actual position, relative speed and stable dwell.

The B transition now permits concurrent legs only when each path passes the
existing gates plus conservative inter-leg segment separation. Blocked or
intersecting paths still wait or stage.

A-owned LOCAL COMPANION CHANGE requiring A review:
`control/swarm_flight_bridge.py::_navigation_velocity` preserves B preferred
velocity projected along A's checked route within both existing speed caps.
Previously the distance-only slowdown erased feed-forward near a moving slot.
Blocked-route, zero-preference, detour direction and final gateway checks stay
active. No direct AirSim calls were added to B. This is not an approved or
merged A change, and must be split for A review before integration.

Regression command: seven suites (formation_controller, formation_transition,
obstacle_navigation, formation_runtime, formation_operator_link, swarm_wiring,
blocks_runtime_regressions). Result: 165 passed in 6.99 s.
Public capabilities, YAML, map manifest and safety thresholds remain unchanged.


## Latest physical evidence and remaining dispatch blocker

`runs/b_tracking_budget_20261219_163344/report.json` and trace.json:
- Initial line physically settled before the goal. V requested at leader X~4.816 m.
- V physically settled in flight; column requested at leader X~9.886 m.
- This verifies an improvement from endpoint-only switching to en-route switching.
- The full task FAILED during column: Drone3 rejected dispatch_deadline_elapsed,
  then velocity_send_error; automatic cleanup was not verified for Drone3.
- Other four vehicles completed landing, disarm and API release.
- Sampled minimum distance ~2.4246 m; no continuous separation guarantee.
- Recovery landing was explicitly requested through A API after task failure.
  Its result is stored separately in the mission recovery directory; the failed
  flight report is retained unchanged.

A companion patch: docs/b_A_moving_slot_companion.patch (local, not sent).
The final leader pacing uses the existing physical tolerance divided by worst
tracking error when error exceeds tolerance, reserving follower catch-up budget.
The existing stop/resume conditions and all final safety gates remain active.
A must review the shared execution patch and the dispatch deadline failure.
Do not widen dispatch deadlines or sensing freshness to turn this failure green.
Public diamond/ring capability remains closed. This is partial physical success,
not completed three-shape or five-shape moving-flight acceptance.

Revision-matched physical settlements: `{"1": {"settled_t": 92.594, "leader_at_settlement": [4.815838813781738, -5.999999400707281, -1.9971317052841187]}, "2": {"settled_t": 150.282, "leader_at_settlement": [9.886488914489746, -5.999990521535437, -1.9973464012145996]}, "3": null}`

Recovery outcome: request 5a3b79489d534f40837c38cb0ad00236 completed
with reason recovery_landed. The mission is now STOPPED and
manual_intervention_required=false. All five aircraft are confirmed landed,
disarmed, and API released. Recovery evidence is in the separate directory
runs/b_v2_spawn_fixed_20261219/d36d6ed504a043bdbfdcad6b16a7245e/recovery/5a3b79489d534f40837c38cb0ad00236/result.json.
The original column-flight failure remains unchanged in its report.


## Recording validation: single-scene three-shape pass (2026-12-19)

Small follow-up change: preserve half the existing tracking tolerance as
leader pacing reserve for actuation/feedback lag. Physical acceptance tolerance
is still 0.25 m; all safety caps and public configuration remain unchanged.
The associated A companion patch above has been refreshed and requires A review.
Regression result: 166 passed in 3.64 s.

The Blocks window was brought to the foreground; a recording notification
preceded a 10-second preparation delay before launching the flight test.
Recording itself was handled by the user; no video-file capture is claimed.

Raw evidence: runs/b_recording_finish_20261219_170230/report.json and trace.json.
Result: passed=true, final mission COMPLETED, two runtime changes both APPLIED
and physically settled. Minimum sampled separation 2.408736111802753 m.
All five vehicles landed, disarmed, released API control and completed cleanup.
This is one real AirSim scene, not continuous-time safety proof or validation
of every map, load condition or unpublished diamond/ring capability. Earlier
failures remain recorded above; public capability set is still three shapes.

Revision-matched measured settlements: `{"1": {"settled_t": 44.891, "leader_at_settlement": [0.7793768048286438, -6.000000001376863, -1.9947348833084106]}, "2": {"settled_t": 102.641, "leader_at_settlement": [4.3942625522613525, -5.999998556335072, -1.9973477125167847]}, "3": {"settled_t": 177.219, "leader_at_settlement": [6.208198070526123, -5.9999941917831165, -1.997963786125183]}}`


## Repository evidence snapshot

Shareable successful and failed run reports, compressed original sampled traces,
SHA256 index and the separate dispatch-failure recovery result are included in
`docs/evidence/b_formation_20261219/`. This supersedes earlier notes that all
raw records are local only. Detailed controller logs remain local. The A-owned
execution changes are a separate companion commit for A review, not a speed
increase. No public capability or shared YAML change is proposed.
