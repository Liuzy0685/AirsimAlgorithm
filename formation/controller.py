"""Position-slot formation planning. AirSim control remains with A."""

from __future__ import annotations

import math
import time
import uuid
from dataclasses import dataclass, replace
from pathlib import Path

import yaml

from common.constants import MAX_DRONES, MIN_DRONES
from common.models import CommandLifecycle, FormationCommand, VehicleState
from coordination.state_provider import SwarmStateSnapshot


FORMATION_SHAPES = frozenset({"line", "column", "vee", "diamond", "ring"})


@dataclass(frozen=True)
class FormationConfig:
    leader: str
    followers: tuple[str, ...]
    shape: str
    spacing_m: float
    max_snapshot_age_s: float
    max_sim_skew_s: float
    command_ttl_s: float
    command_sim_lifetime_s: float
    recovery_gain: float
    max_recovery_speed_mps: float
    recovery_tolerance_m: float
    allow_legacy_readiness: bool = False
    transition_dwell_s: float = 1.0
    min_switch_interval_s: float = 2.0

    def __post_init__(self) -> None:
        if type(self.allow_legacy_readiness) is not bool:
            raise ValueError("allow_legacy_readiness must be boolean")
        names = (self.leader, *self.followers)
        if not MIN_DRONES <= len(names) <= MAX_DRONES or len(set(names)) != len(names):
            raise ValueError("formation requires 1..5 distinct vehicles")
        if any(not isinstance(name, str) or not name.strip() for name in names):
            raise ValueError("vehicle names must be nonempty strings")
        if self.shape not in FORMATION_SHAPES:
            raise ValueError("unsupported formation shape")
        for label in ("spacing_m", "max_snapshot_age_s", "max_sim_skew_s",
                      "command_ttl_s", "command_sim_lifetime_s", "recovery_gain",
                      "max_recovery_speed_mps", "recovery_tolerance_m",
                      "transition_dwell_s", "min_switch_interval_s"):
            value = getattr(self, label)
            if not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
                raise ValueError(f"{label} must be finite and positive")

    @property
    def vehicle_names(self) -> tuple[str, ...]:
        return (self.leader, *self.followers)


def load_formation_config(path: str | Path) -> FormationConfig:
    with Path(path).open(encoding="utf-8") as stream:
        data = yaml.safe_load(stream)
    if not isinstance(data, dict) or not isinstance(data.get("formation"), dict):
        raise ValueError("formation config must contain a formation mapping")
    values = data["formation"]
    if not isinstance(values.get("followers"), list):
        raise ValueError("formation.followers must be a list")
    return FormationConfig(followers=tuple(values["followers"]), **{
        key: value for key, value in values.items() if key != "followers"
    })


class FormationController:
    """Emit follower targets only from a complete, recently received snapshot.

    ``received_at_monotonic_s`` is recorded by B when it receives the snapshot;
    A's per-state monotonic timestamps cannot be compared across processes.
    A remains responsible for command acceptance and safety arbitration.
    """

    def __init__(self, config: FormationConfig, *, task_id: str,
                 stream_id: str | None = None) -> None:
        if not isinstance(task_id, str) or not task_id.strip():
            raise ValueError("task_id must be nonempty")
        self.config = config
        self.task_id = task_id
        self.stream_id = stream_id or str(uuid.uuid4())
        self._sequence = 0
        self._last_snapshot: tuple[str, int] | None = None
        self._recovering = False
        self._target_sample = None

    def switch_shape(self, shape: str) -> None:
        if shape not in FORMATION_SHAPES:
            raise ValueError("unsupported formation shape")
        self.config = replace(self.config, shape=shape)

    def slot_targets(self, leader: VehicleState) -> dict[str, tuple[float, float, float]]:
        """Pure targets for measured tracking error, without emitting commands."""
        return {name:self._slot(leader,index) for index,name in enumerate(self.config.followers)}

    def plan(self, snapshot: SwarmStateSnapshot, *, received_at_monotonic_s: float,
             now_monotonic_s: float | None = None, coordination_state: str = "NORMAL",
             snapshot_stream_id: str = "local", target_overrides=None) -> dict[str, FormationCommand]:
        now = time.monotonic() if now_monotonic_s is None else now_monotonic_s
        if coordination_state in ("CONFLICT_DETECTED", "AVOIDING", "EMERGENCY"):
            self._recovering = True
            return {}
        if coordination_state not in ("NORMAL", "CONFLICT_CLEARED", "FORMATION_RECOVERING"):
            raise ValueError("unknown coordination state")
        if self._recovering and coordination_state == "NORMAL":
            return {}
        if coordination_state == "CONFLICT_CLEARED":
            self._recovering = True
        if not self._valid_snapshot(snapshot, received_at_monotonic_s, now):
            return {}
        if not isinstance(snapshot_stream_id, str) or not snapshot_stream_id.strip():
            raise ValueError("snapshot_stream_id must be nonempty")
        identity = (snapshot_stream_id, snapshot.sequence_id)
        if self._last_snapshot == identity:
            return {}
        if self._last_snapshot and self._last_snapshot[0] == snapshot_stream_id and snapshot.sequence_id <= self._last_snapshot[1]:
            return {}
        self._last_snapshot = identity

        leader = snapshot.states[self.config.leader]
        targets=self.slot_targets(leader)
        if target_overrides is not None:
            if set(target_overrides)!=set(self.config.followers):raise ValueError('formation target names differ')
            for target in target_overrides.values():
                if len(target)!=3 or not all(type(v) in (int,float) and math.isfinite(v) for v in target):
                    raise ValueError('formation targets must be finite World NED vectors')
            targets={name:tuple(target) for name,target in target_overrides.items()}
        issued_at = max(state.timestamp for state in snapshot.states.values())
        # Estimate actual commanded slot motion in simulation time. A held
        # trail/join target therefore has zero feed-forward even if the leader
        # moves. Do not differentiate across streams, gaps or shape jumps.
        motion = {name: (0., 0., 0.) for name in targets}
        previous = self._target_sample
        if previous is not None:
            old_stream, old_shape, old_stamp, old_targets = previous
            dt = (issued_at-old_stamp)/1e9
            if (old_stream == snapshot_stream_id and old_shape == self.config.shape
                    and 0 < dt <= self.config.max_sim_skew_s):
                motion = {name: tuple((targets[name][i]-old_targets[name][i])/dt
                                     for i in range(3)) for name in targets}
        elif target_overrides is None:
            motion = {name: tuple(leader.linear_velocity_ned_mps) for name in targets}
        self._target_sample = (snapshot_stream_id, self.config.shape, issued_at, dict(targets))
        commands: dict[str, FormationCommand] = {}
        converged = all(
            math.dist(snapshot.states[name].position_ned_m, targets[name])
            <= self.config.recovery_tolerance_m
            for index, name in enumerate(self.config.followers)
        )
        recovering = self._recovering and not converged
        for index, name in enumerate(self.config.followers):
            target = targets[name]
            moving = math.sqrt(sum(v*v for v in motion[name])) > .01
            if recovering or moving:
                position = snapshot.states[name].position_ned_m
                error = tuple(target[i] - position[i] for i in range(3))
                correction = tuple(self.config.recovery_gain*v for v in error)
                velocity = tuple(motion[name][i]+correction[i] for i in range(3))
                speed = math.sqrt(sum(v*v for v in velocity))
                if speed > self.config.max_recovery_speed_mps:
                    velocity = tuple(v*self.config.max_recovery_speed_mps/speed for v in velocity)
                mode = "velocity"
            else:
                velocity = (0.0, 0.0, 0.0)
                mode = "position"
            self._sequence += 1
            lifecycle = CommandLifecycle(
                command_id=str(uuid.uuid4()), sequence_id=self._sequence,
                issued_at=issued_at,
                expires_at=issued_at + int(self.config.command_sim_lifetime_s * 1e9),
                source="formation", task_id=self.task_id,
                stream_id=self.stream_id, ttl_s=self.config.command_ttl_s,
            )
            commands[name] = FormationCommand(
                vehicle_name=name, mode=mode, target_position_ned_m=target,
                desired_velocity_ned_mps=velocity, formation_id=self.config.shape,
                lifecycle=lifecycle,
                recovery_target_ned_m=target if mode == "velocity" else None,
            )
        if converged:
            self._recovering = False
        return commands

    def _valid_snapshot(self, snapshot: SwarmStateSnapshot, received_at: float,
                        now: float) -> bool:
        if (not isinstance(snapshot, SwarmStateSnapshot)
                or not snapshot.collection_complete
                or set(snapshot.states) != set(self.config.vehicle_names)
                or snapshot.errors
                or not all(math.isfinite(v) for v in (received_at, now))
                or not 0 <= now - received_at <= self.config.max_snapshot_age_s
                or not math.isfinite(snapshot.max_sim_timestamp_skew)
                or snapshot.max_sim_timestamp_skew > self.config.max_sim_skew_s):
            return False
        for state in snapshot.states.values():
            if (not isinstance(state, VehicleState)
                    or (not state.ready and (state.readiness_available or not self.config.allow_legacy_readiness))
                    or type(state.timestamp) is not int or state.timestamp <= 0):
                return False
            for vector in (state.position_ned_m, state.linear_velocity_ned_mps):
                if len(vector) != 3 or not all(math.isfinite(value) for value in vector):
                    return False
            if not math.isfinite(state.yaw_rad):
                return False
        timestamps = [state.timestamp for state in snapshot.states.values()]
        return (max(timestamps) - min(timestamps)) / 1e9 <= self.config.max_sim_skew_s

    def _slot(self, leader: VehicleState, index: int) -> tuple[float, float, float]:
        spacing = self.config.spacing_m
        if self.config.shape == "line":
            lateral = (index // 2 + 1) * spacing * (1 if index % 2 == 0 else -1)
            forward = 0.0
        elif self.config.shape == "column":
            forward, lateral = -(index + 1) * spacing, 0.0
        elif self.config.shape == "vee":
            rank = index // 2 + 1
            forward = -rank * spacing
            lateral = rank * spacing * (1 if index % 2 == 0 else -1)
        elif self.config.shape == "diamond":
            # Front vertex is the leader; the fifth vehicle fills the center.
            offsets = ((-spacing, spacing), (-spacing, -spacing),
                       (-2 * spacing, 0.0), (-spacing, 0.0))
            forward, lateral = ((-spacing, 0.0) if len(self.config.vehicle_names) == 2
                                else offsets[index])
        else:
            count = len(self.config.vehicle_names)
            radius = spacing / (2 * math.sin(math.pi / count))
            rank = index // 2 + 1
            direction = 1 if index % 2 == 0 else -1
            angle = direction * 2 * math.pi * rank / count
            forward = radius * (math.cos(angle) - 1)
            lateral = radius * math.sin(angle)
        yaw = leader.yaw_rad
        x, y, z = leader.position_ned_m
        return (x + forward * math.cos(yaw) - lateral * math.sin(yaw),
                y + forward * math.sin(yaw) + lateral * math.cos(yaw), z)
