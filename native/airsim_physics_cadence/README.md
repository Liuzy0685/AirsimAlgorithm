# Isolated physics waiting experiment

Experimental, opt-in, ground-tested only; not enabled in the formal Blocks project.
The preparer clones the original project, preserves its ScheduledExecutor and ray
implementation, and uses a separate executor only for physics World. The process
flag AIRSIM_BOUNDED_PHYSICS_CADENCE=1 enables bounded skipped waits after expensive
callbacks. Fixed physics steps and clock advancement remain unchanged. Caps of
8, 16 and 32 can be built separately; unset flag uses original waits.

Ground ABBA tests improved scan progress but reduced StateProvider throughput.
No flight acceptance or overall performance improvement is claimed. See
artifacts/native_physics_cadence/2026-12-04/comparison.json and the A experiment note.
The first perception on_B1 was interrupted and has no final cleanup proof; it is
excluded from completed trials. Later resumed trials are separate runs.

The preparer targets the validated positive 3ms physics period. It does not support
zero/invalid periods. Do not promote to a different scheduler configuration without
validation. No changes to reader .5s, gateway/state .6s, shared settings or YAML.
