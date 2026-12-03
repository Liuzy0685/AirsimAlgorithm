"""
Local trajectory-centric planner — deterministic receding-horizon baseline.

This module realises the "trajectory-centric" idea from Beyond Waypoints /
DreamFly **without** a learned diffusion generator:

    global reference path
        ↓
    generate K short executable trajectories (deterministic arcs)
        ↓
    evaluate each (whole-trajectory clearance, alignment, smoothness, …)
        ↓
    select one trajectory
        ↓
    execute ONLY the first segment (tracked at high rate by a separate Tracker)
        ↓
    replan on a slower cadence (closed-loop)

CBMBA stays the **global** planner.  This module only decides *how to move
the next few metres*.  It is a pure-computation module: no AirSim RPC, no
velocity dispatch — it returns a selected trajectory and the caller (or a
``TrajectoryTracker``) turns that into a body-frame velocity command.

Trajectory representation
-------------------------
Every candidate is a **continuous path** (a list of world-NED XY samples), not
an endpoint.  Collision checking therefore validates the whole path, not just
the destination — the key problem this layer solves.

Frame & sign contract
---------------------
Body frame is FRD:  +X forward, +Y right, +Z down.

    LEFT   → negative body Y  (curvature < 0)
    RIGHT  → positive body Y  (curvature > 0)

This sign is preserved through every stage (generator → world transform →
command extraction → AirSim ``moveByVelocityBodyFrameAsync``).  The single
conversion is ``planner_to_body_frame`` below; do **not** scatter ad-hoc
``-y`` flips anywhere else.

Candidate families
------------------
STRAIGHT, SOFT_LEFT, LEFT, HARD_LEFT, SOFT_RIGHT, RIGHT, HARD_RIGHT,
REVERSE_LEFT, REVERSE_RIGHT, and (when a global path exists and the lateral
error exceeds a trigger) REJOIN / REJOIN_SOFT / REJOIN_MEDIUM.
Deterministic generation uses constant-curvature arcs (circles), the
simplest dependency-free smooth primitive.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from typing import Callable, Dict, Iterable, List, Optional, Tuple

# ── candidate families ──

STRAIGHT = "STRAIGHT"
SOFT_LEFT = "SOFT_LEFT"
LEFT = "LEFT"
HARD_LEFT = "HARD_LEFT"
SOFT_RIGHT = "SOFT_RIGHT"
RIGHT = "RIGHT"
HARD_RIGHT = "HARD_RIGHT"
REVERSE_LEFT = "REVERSE_LEFT"
REVERSE_RIGHT = "REVERSE_RIGHT"
REJOIN = "REJOIN"
REJOIN_SOFT = "REJOIN_SOFT"
REJOIN_MEDIUM = "REJOIN_MEDIUM"

# Forward families: (family, curvature 1/m).  curvature > 0 → right, < 0 → left.
_FORWARD_FAMILIES: Tuple[Tuple[str, float], ...] = (
    (STRAIGHT, 0.0),
    (SOFT_LEFT, -0.20),
    (LEFT, -0.45),
    (HARD_LEFT, -0.90),
    (SOFT_RIGHT, 0.20),
    (RIGHT, 0.45),
    (HARD_RIGHT, 0.90),
)

# Reverse families: (family, base curvature) — the arc shape mirrors the
# corresponding forward family across the body Y axis (backs up).
_REVERSE_FAMILIES: Tuple[Tuple[str, float], ...] = (
    (REVERSE_LEFT, -0.45),
    (REVERSE_RIGHT, 0.45),
)

# Rejoin variants: (family, curvature magnitude) — curvature sign is chosen
# toward the global path.  These are constant-curvature arcs (smooth, not a
# straight cut), so a rejoin cannot skim along an obstacle face.
_REJOIN_VARIANTS: Tuple[Tuple[str, float], ...] = (
    (REJOIN_SOFT, 0.15),
    (REJOIN_MEDIUM, 0.35),
)

_CURVATURE_MAX = 0.90  # matches the hardest family; used for normalisation

# Lateral sign per family: -1 = left, +1 = right, 0 = neutral.
_FAMILY_SIDE: Dict[str, int] = {
    STRAIGHT: 0,
    SOFT_LEFT: -1, LEFT: -1, HARD_LEFT: -1,
    SOFT_RIGHT: +1, RIGHT: +1, HARD_RIGHT: +1,
    REVERSE_LEFT: -1, REVERSE_RIGHT: +1,
    REJOIN: 0, REJOIN_SOFT: 0, REJOIN_MEDIUM: 0,
}


def family_side(family: str) -> int:
    """Lateral sign of a family: -1 left, +1 right, 0 neutral."""
    return _FAMILY_SIDE.get(family, 0)


def planner_to_body_frame(curvature: float, is_reverse: bool) -> Tuple[float, float]:
    """Convert a planner curvature to a body-frame (vx, vy) *direction*.

    Body FRD: +X forward, +Y right.  ``curvature`` is signed 1/m (>0 right).
    This is the ONE canonical conversion — the sign contract is:  LEFT →
    negative body Y, RIGHT → positive body Y.
    """
    vx = -1.0 if is_reverse else 1.0
    vy = curvature  # sign directly: >0 → +Y (right), <0 → -Y (left)
    mag = math.hypot(vx, vy)
    if mag < 1e-9:
        return (vx, 0.0)
    return (vx / mag, vy / mag)


# ── parameters ──


@dataclass
class TrajectoryPlannerParams:
    """Configuration for the local trajectory planner."""

    enabled: bool = True
    num_candidates: int = 9            # base geometric candidates (7 fwd + 2 rev)
    horizon_m: float = 4.0
    sample_spacing_m: float = 0.25
    planning_hz: float = 8.0
    max_compute_ms: float = 20.0

    # Bounded, deterministic adaptation; disabled for legacy programmatic callers.
    adaptive_candidates_enabled: bool = False
    adaptive_max_candidates: int = 18  # fixed + rejoin + adaptive + fine search
    adaptive_proposals: int = 4
    adaptive_refinements: int = 2
    adaptive_curvature_step: float = 0.10
    adaptive_braking_accel_mps2: float = 0.35
    adaptive_lateral_accel_mps2: float = 0.40

    geometric_tracking_enabled: bool = False
    speed_envelope_enabled: bool = False
    route_subgoals_enabled: bool = False
    route_time_shadow_enabled: bool = False
    route_time_replay_enabled: bool = False
    route_lookahead_min_m: float = 2.0
    route_lookahead_max_m: float = 4.0
    route_lookahead_time_s: float = 2.5
    route_max_deviation_m: float = 2.0

    hard_clearance_m: float = 1.0
    preferred_clearance_m: float = 1.8

    enable_distance_field_refinement: bool = False
    refinement_gain: float = 0.2

    forward_speed_mps: float = 0.25
    lateral_speed_mps: float = 0.20
    command_lookahead_m: float = 1.0

    alignment_scale_m: float = 3.0          # exp decay scale for whole-path alignment
    consistency_scale_m: float = 0.5        # exp decay scale for geometric consistency
    side_consistency_bonus: float = 0.3     # small bonus for keeping the last side

    # REJOIN gating
    rejoin_trigger_lateral_error_m: float = 0.75
    rejoin_completion_lateral_error_m: float = 0.30
    # Dynamic rejoin bonus (sec 6): reward alignment, but only offer a rejoin
    # when the front is clear for this many metres (never into a wall).
    rejoin_alignment_bonus_weight: float = 1.0
    rejoin_clear_front_required_m: float = 3.0

    # Family-switch hysteresis (sec 4): a *soft* gate, never a hard side lock.
    # A switch away from the current family is suppressed unless (a) the family
    # has been held for ``family_switch_min_hold_time_s`` and (b) the challenger
    # beats the incumbent score by ``family_switch_min_score_improvement``.
    family_switch_min_score_improvement: float = 0.15
    family_switch_min_hold_time_s: float = 0.5
    # Direct LEFT↔RIGHT switch penalty (sec 5) — a direct opposite flip is
    # discouraged (oscillation) but not forbidden.
    direct_opposite_switch_penalty: float = 1.0

    # Side lock (sec 5b): while the front corridor is blocked, suppress a
    # direct LEFT↔RIGHT lateral flip.  Symmetric left/right obstacles score
    # in a near-tie, so the incumbent side flips on every small noise update
    # and the vehicle oscillates in place.  Keeping the current side until the
    # symmetry actually breaks (front clears) breaks that feedback loop.
    side_lock_enabled: bool = True
    side_lock_front_clearance_m: float = 2.5

    # U-shaped/dead-end escape. Once a reverse family is selected, keep
    # backing out until the forward corridor is genuinely open.
    reverse_hold_enabled: bool = True
    reverse_release_front_clearance_m: float = 4.0
    # Hard bounds on that hold.  They turn a prolonged reverse into the
    # RecoveryStateMachine's climb/wall strategy instead of allowing the
    # local planner to keep backing toward the map boundary.
    reverse_hold_max_duration_s: float = 2.0
    reverse_hold_max_distance_m: float = 1.0

    # If hysteresis keeps a STRAIGHT trajectory while its direction has
    # diverged from the remaining goal direction, prefer a safe arc that
    # starts bringing the vehicle back toward MissionEnd.
    straight_goal_rejoin_enabled: bool = True
    straight_goal_alignment_trigger: float = 0.82
    straight_goal_alignment_min_gain: float = 0.10
    straight_goal_rejoin_max_score_loss: float = 1.5

    # Keep a clear, narrow corridor centered instead of alternating side arcs
    # around two nearby pillars.
    narrow_passage_enabled: bool = True
    narrow_passage_side_probe_m: float = 1.0
    narrow_passage_side_obstacle_max_distance_m: float = 2.5
    narrow_passage_max_center_clearance_m: float = 1.6
    # Keep the centerline briefly after entering a confirmed gap. This avoids
    # a last-second side arc when one pillar leaves the local scan.
    narrow_passage_hold_enabled: bool = True
    narrow_passage_hold_max_duration_s: float = 6.0
    narrow_passage_hold_max_distance_m: float = 4.5

    # Adaptive horizon (sec 8): shorten the planning horizon near obstacles.
    adaptive_horizon_enabled: bool = True
    min_horizon_m: float = 2.0
    mid_horizon_m: float = 3.0
    max_horizon_m: float = 4.0
    adaptive_near_threshold_m: float = 3.0
    adaptive_mid_threshold_m: float = 4.0

    # APF safety-filter limits (consumed by automatic_mode, kept here so the
    # trajectory layer owns its own safety budget).
    apf_max_lateral_correction_mps: float = 0.25
    apf_max_speed_reduction_ratio: float = 0.8

    # Tracker (high-rate pure-pursuit) lookahead.
    tracker_lookahead_m: float = 1.0

    weights: Dict[str, float] = field(default_factory=lambda: {
        "goal_progress": 2.0,
        "goal_heading_alignment": 6.0,
        "global_path_alignment": 3.0,
        "clearance": 3.0,
        "smoothness": 1.0,
        "trajectory_consistency": 1.5,
        "curvature_penalty": 0.5,
        "reverse_penalty": 2.0,
        "unknown_penalty": 0.5,
    })

    def __post_init__(self):
        if self.route_subgoals_enabled and self.enable_distance_field_refinement:
            raise ValueError("route mode requires the segment-checked candidate backend; legacy point refinement is unsupported")
        if type(self.route_time_replay_enabled) is not bool:
            raise ValueError("route_time_replay_enabled must be boolean")
        if type(self.route_time_shadow_enabled) is not bool:
            raise ValueError("route_time_shadow_enabled must be boolean")
        if type(self.geometric_tracking_enabled) is not bool:
            raise ValueError("geometric_tracking_enabled must be boolean")
        if self.geometric_tracking_enabled and (not self.adaptive_candidates_enabled or not self.route_subgoals_enabled
                or self.enable_distance_field_refinement or self.speed_envelope_enabled):
            raise ValueError("geometric tracking requires observed adaptive arcs without refinement or speed experiment")
        if type(self.speed_envelope_enabled) is not bool:
            raise ValueError("speed_envelope_enabled must be boolean")
        if self.speed_envelope_enabled and not (self.adaptive_candidates_enabled and self.route_subgoals_enabled):
            raise ValueError("speed envelope requires adaptive candidates and observed route subgoals")
        if type(self.route_subgoals_enabled) is not bool:
            raise ValueError("route_subgoals_enabled must be boolean")
        for name in ("route_lookahead_min_m", "route_lookahead_max_m", "route_lookahead_time_s", "route_max_deviation_m"):
            value = getattr(self, name)
            if type(value) not in (int,float) or not math.isfinite(value) or not .1 <= value <= 8:
                raise ValueError("invalid " + name)
        if self.route_lookahead_min_m > self.route_lookahead_max_m:
            raise ValueError("route lookahead bounds reversed")
        for name, upper in (("adaptive_max_candidates", 32), ("adaptive_proposals", 8),
                            ("adaptive_refinements", 4)):
            value = getattr(self, name)
            if type(value) is not int or not 0 <= value <= upper:
                raise ValueError(f"invalid {name}")
        if self.adaptive_max_candidates < 11:
            raise ValueError("adaptive_max_candidates must leave room for fixed/rejoin candidates")
        for name in ("adaptive_curvature_step", "adaptive_braking_accel_mps2",
                     "adaptive_lateral_accel_mps2"):
            value = getattr(self, name)
            if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
                raise ValueError(f"invalid {name}")
        if self.adaptive_curvature_step > .45:
            raise ValueError("adaptive_curvature_step exceeds curvature search range")
        if (self.adaptive_candidates_enabled or self.route_subgoals_enabled) and (
            not math.isfinite(self.max_compute_ms) or not 0 < self.max_compute_ms <= 1000
            or not math.isfinite(self.sample_spacing_m) or not .05 <= self.sample_spacing_m <= 1.
        ):
            raise ValueError("adaptive planning needs finite positive time and sampling budgets")
        if type(self.adaptive_candidates_enabled) is not bool:
            raise ValueError("adaptive_candidates_enabled must be a boolean")
        if self.adaptive_candidates_enabled:
            for name in ("horizon_m", "min_horizon_m", "mid_horizon_m", "max_horizon_m"):
                value = getattr(self, name)
                if not math.isfinite(value) or not .2 <= value <= 20.:
                    raise ValueError(f"invalid {name} for bounded adaptive sampling")


# ── candidate ──


@dataclass
class TrajectoryCandidate:
    """One evaluated trajectory candidate."""

    family: str = STRAIGHT
    points: List[Tuple[float, float]] = field(default_factory=list)  # world NED XY
    curvature: float = 0.0            # signed curvature (1/m)
    is_reverse: bool = False
    valid: bool = True
    invalid_reason: str = ""

    min_clearance_m: float = float("inf")
    mean_clearance_m: float = float("inf")

    # scoring breakdown (for detailed logs)
    goal_progress: float = 0.0
    # Alignment of the trajectory's terminal direction with the remaining
    # direction to MissionEnd.  This is intentionally separate from
    # ``goal_progress``: a candidate may make forward progress while its nose
    # keeps pointing away from the goal after an obstacle bypass.
    goal_heading_alignment: float = 0.0
    global_path_alignment: float = 0.0
    clearance: float = 0.0
    smoothness: float = 0.0
    consistency: float = 0.0
    curvature_penalty: float = 0.0
    reverse_penalty: float = 0.0
    unknown_penalty: float = 0.0
    path_deviation_m: float = float("inf")
    total_score: float = -float("inf")
    direct_opposite_switch: bool = False  # penalised LEFT↔RIGHT flip (sec 5)
    generation_source: str = "fixed"

    # body-frame command direction of the first segment
    command_vx_body: float = 0.0
    command_vy_body: float = 0.0
    traversal_efficiency: float = 0.0  # ranking heuristic only; never a command speed cap
    arc_reference: object = None  # appended to preserve positional constructor compatibility


# ── memory ──


@dataclass
class TrajectoryMemory:
    """Limited history so trajectory choice has temporal continuity.

    Continuity is now *geometric* (overlap of the previous trajectory with
    the new one) rather than a coarse same-family flag.  ``previous_points``
    holds the last selected trajectory's world-XY samples.
    """

    previous_family: Optional[str] = None
    previous_score: float = -float("inf")
    previous_curvature: float = 0.0
    previous_global_path_version: int = 0
    previous_points: List[Tuple[float, float]] = field(default_factory=list)
    history: List[str] = field(default_factory=list)
    history_length: int = 10
    # Monotonic time the current family was first selected (hysteresis, sec 4).
    current_family_held_since: float = -float("inf")
    reverse_hold_started_at: float = -float("inf")
    reverse_hold_start_position: Optional[Tuple[float, float]] = None
    narrow_passage_active: bool = False
    narrow_passage_started_at: float = -float("inf")
    narrow_passage_start_position: Optional[Tuple[float, float]] = None

    def record(self, family: str, score: float, path_version: int,
               points: Optional[List[Tuple[float, float]]] = None) -> None:
        self.previous_family = family
        self.previous_score = score
        self.previous_global_path_version = path_version
        self.previous_points = list(points) if points else []
        self.history.append(family)
        if len(self.history) > self.history_length:
            self.history = self.history[-self.history_length:]

    def reset(self) -> None:
        """Forget the last trajectory (used on Recovery exit)."""
        self.previous_family = None
        self.previous_score = -float("inf")
        self.previous_curvature = 0.0
        self.previous_points = []
        self.history = []
        self.current_family_held_since = -float("inf")
        self.reverse_hold_started_at = -float("inf")
        self.reverse_hold_start_position = None
        self.narrow_passage_active = False
        self.narrow_passage_started_at = -float("inf")
        self.narrow_passage_start_position = None


# ── plan result ──


@dataclass
class TrajectoryPlanResult:
    """Output of one ``LocalTrajectoryPlanner.plan()`` call."""

    selected: Optional[TrajectoryCandidate] = None
    candidates: List[TrajectoryCandidate] = field(default_factory=list)
    generated: int = 0
    valid_count: int = 0
    valid_ratio: float = 0.0
    best_clearance_m: float = float("inf")
    family_switch: Optional[Tuple[str, str, str]] = None  # (from, to, reason)
    compute_ms: float = 0.0
    command_vx: float = 0.0
    command_vy: float = 0.0
    command_vz: float = 0.0
    # Spatial hint for Recovery when every candidate is infeasible.
    escape_hint: Optional[Dict[str, object]] = None
    # Invalid-reason histogram (sec 7): why candidates were rejected.
    invalid_reason_counts: Dict[str, int] = field(default_factory=dict)
    # The (possibly adaptive) horizon actually used this tick (sec 8).
    horizon_m: float = 0.0
    # Nearest-obstacle distance driving the adaptive horizon.
    min_distance_m: float = float("inf")
    # Whether the selected straight command is protected by the passage hold.
    narrow_passage_active: bool = False
    budget_exhausted: bool = False
    evaluated_count: int = 0
    adaptive_generated: int = 0
    refinement_count: int = 0
    fallback_reason: str = ""
    speed_limit_mps: Optional[float] = None
    speed_envelope: object = None
    speed_envelope_status: str = "disabled"
    route_guidance: object = None


class _PlanningDeadline(Exception):
    """Cooperative cancellation; never publish a partially evaluated candidate."""


# ── generator backend (deterministic now; diffusion later) ──


class TrajectoryGeneratorBackend:
    """Interface for trajectory generation.

    Future learned backends (e.g. a diffusion generator) implement the same
    ``generate`` contract: local map + goal direction + global path + history
    → K candidate trajectories.  The deterministic backend ignores most inputs.
    """

    def generate(self, params: TrajectoryPlannerParams, **ctx) -> List[Tuple[str, List[Tuple[float, float]], float, bool]]:
        raise NotImplementedError


class DeterministicTrajectoryGenerator(TrajectoryGeneratorBackend):
    """Constant-curvature arc generator (world-NED XY samples)."""

    def generate(self, params: TrajectoryPlannerParams, **ctx) -> List[Tuple[str, List[Tuple[float, float]], float, bool]]:
        yaw_rad = ctx["yaw_rad"]
        px = ctx["drone_position_ned"][0]
        py = ctx["drone_position_ned"][1]
        global_path = ctx.get("global_path") or []
        horizon_m = ctx.get("horizon_m", params.horizon_m)
        front_clear_m = ctx.get("front_clear_m", float("inf"))

        out: List[Tuple[str, List[Tuple[float, float]], float, bool]] = []

        # ── forward families ──
        for family, curv in _FORWARD_FAMILIES:
            body_pts = _arc_points(curv, horizon_m, params.sample_spacing_m)
            out.append((family, _body_to_world(body_pts, px, py, yaw_rad), curv, False))

        # ── reverse families (mirror of the corresponding forward arc) ──
        for family, curv in _REVERSE_FAMILIES:
            body_pts = _arc_points(curv, horizon_m, params.sample_spacing_m)
            mirrored = [(-bx, by) for (bx, by) in body_pts]  # back up, same lateral sense
            out.append((family, _body_to_world(mirrored, px, py, yaw_rad), curv, True))

        # ── rejoin variants (only when displaced AND the front is clear) ──
        for family, curv in _rejoin_variants(
            px, py, yaw_rad, global_path, params, front_clear_m,
        ):
            body_pts = _arc_points(curv, horizon_m, params.sample_spacing_m)
            out.append((family, _body_to_world(body_pts, px, py, yaw_rad), curv, False))

        return out


# ── planner ──


class LocalTrajectoryPlanner:
    """Generate, evaluate, and select a local trajectory.

    Pure computation.  Returns a ``TrajectoryPlanResult``; the selected
    trajectory's ``command_*`` fields give a body-FRD velocity for the
    current tick, and the full ``points`` list is the plan that a separate
    ``TrajectoryTracker`` can follow at higher rate.
    """

    def __init__(
        self,
        params: Optional[TrajectoryPlannerParams] = None,
        memory: Optional[TrajectoryMemory] = None,
        generator: Optional[TrajectoryGeneratorBackend] = None,
        clock: Optional[Callable[[], float]] = None,
        compute_clock: Optional[Callable[[], float]] = None,
    ) -> None:
        self.params = params or TrajectoryPlannerParams()
        self._memory = memory or TrajectoryMemory()
        self._generator = generator or DeterministicTrajectoryGenerator()
        self._clock = clock if clock is not None else time.monotonic
        self._compute_clock = compute_clock if compute_clock is not None else time.perf_counter
        from planners.route_subgoals import RouteSubgoalSelector
        self._route_selector = RouteSubgoalSelector()
        self._route_memory_version = None

    # ── public API ──

    def plan(
        self,
        drone_position_ned: Tuple[float, float, float],
        yaw_rad: float,
        goal_xy: Tuple[float, float],
        global_path: Optional[List[List[float]]],
        distance_field,
        unknown_query: Optional[Callable[[float, float], bool]] = None,
        global_path_version: int = 0,
        side_hint: int = 0,
        known_free_query=None,
        speed_mps: float = 0.0,
    ) -> TrajectoryPlanResult:
        """Plan one receding-horizon step.

        Args:
            drone_position_ned: ``(x, y, z)`` world NED.
            yaw_rad: drone yaw (0 = North, π/2 = East).
            goal_xy: world-NED XY of the mission goal.
            global_path: CBMBA reference path (list of ``[x, y, z]`` or ``(x, y)``).
            distance_field: ``DistanceField`` over merged map + LiDAR obstacles.
            unknown_query: optional ``(x, y) -> bool`` returning True if UNKNOWN.
            global_path_version: integer that increments when the global path
                changes, used for memory / hysteresis bookkeeping.
            side_hint: optional preferred lateral side (-1/0/+1) — a *soft*
                bonus only, never a hard constraint.
        """
        t0 = self._compute_clock()
        p = self.params
        result = TrajectoryPlanResult()
        deadline = t0 + p.max_compute_ms / 1000. if (p.adaptive_candidates_enabled or p.route_subgoals_enabled) else math.inf

        def check_budget():
            if self._compute_clock() >= deadline:
                raise _PlanningDeadline()

        if p.route_subgoals_enabled:
            # A new street route must not inherit the old route's committed
            # side, held trajectory, or reverse episode.
            if self._route_memory_version != global_path_version:
                self._memory.reset()
                self._route_selector.reset()
                self._route_memory_version = global_path_version
            from planners.route_subgoals import RouteGuidance
            if not math.isfinite(speed_mps) or speed_mps < 0:
                result.route_guidance = RouteGuidance(reason="invalid_speed")
                return result
            lookahead = min(p.route_lookahead_max_m, max(p.route_lookahead_min_m,
                speed_mps * p.route_lookahead_time_s))
            try:
                guide = self._route_selector.select(drone_position_ned, global_path,
                    goal_xy, global_path_version, distance_field, known_free_query,
                    clearance=p.hard_clearance_m, lookahead=lookahead,
                    max_deviation=p.route_max_deviation_m, check_budget=check_budget)
            except _PlanningDeadline:
                guide = RouteGuidance(reason="route_budget_exhausted", route_version=global_path_version)
                result.budget_exhausted = True
            result.route_guidance = guide
            if not guide.valid:
                result.fallback_reason = guide.reason
                result.compute_ms = (self._compute_clock() - t0) * 1000.
                return result
            goal_xy = guide.target_xy
            global_path = list(guide.keypoints)

        # ── adaptive horizon + front clearance (sec 6/8) ──
        min_distance = distance_field.distance_at(
            drone_position_ned[0], drone_position_ned[1],
        )
        horizon_m = self._adaptive_horizon(min_distance)
        if p.route_subgoals_enabled:
            horizon_m = min(horizon_m, max(.3, math.dist(drone_position_ned[:2], goal_xy)))
        front_clear_m = self._front_clearance(drone_position_ned, yaw_rad, distance_field)
        result.horizon_m = horizon_m
        result.min_distance_m = min_distance

        ctx = {
            "drone_position_ned": drone_position_ned,
            "yaw_rad": yaw_rad,
            "goal_xy": goal_xy,
            "global_path": global_path or [],
            "horizon_m": horizon_m,
            "front_clear_m": front_clear_m,
        }
        try:
            raw = self._generator.generate(p, **ctx)
        except (ArithmeticError, ValueError, RuntimeError):
            if not p.adaptive_candidates_enabled:
                raise
            raw = DeterministicTrajectoryGenerator().generate(p, **ctx)
            result.fallback_reason = "generator_error_fixed"
        if p.adaptive_candidates_enabled:
            raw = raw[:p.adaptive_max_candidates]
            # Prefer a safe incumbent / straight route before spending time on
            # optional alternatives. Every incumbent is regenerated and checked.
            raw.sort(key=lambda c: (c[0] != self._memory.previous_family,
                                    c[0] != STRAIGHT))
        result.generated = len(raw)

        path_xy = _path_to_xy(global_path)
        goal_unit = _unit_xy((goal_xy[0] - drone_position_ned[0], goal_xy[1] - drone_position_ned[1]))
        prev_points = self._memory.previous_points

        # Resolve the side hint: explicit hint wins, else the last family's side.
        if side_hint == 0 and self._memory.previous_family:
            side_hint = family_side(self._memory.previous_family)

        candidates: List[TrajectoryCandidate] = []
        def evaluate(item, source="fixed"):
            family, points, curv, is_reverse = item
            if p.adaptive_candidates_enabled:
                check_budget()
            cand = self.evaluate_candidate(
                family, points, curv, is_reverse, drone_position_ned, yaw_rad,
                goal_unit, path_xy, distance_field, unknown_query, prev_points,
                side_hint, check_budget=check_budget if p.adaptive_candidates_enabled else None,
                previous_clearance_checked=p.adaptive_candidates_enabled,
            )
            if p.adaptive_candidates_enabled:
                check_budget()
            if p.route_subgoals_enabled and cand.valid:
                from planners.route_subgoals import known_segment
                if not all(known_segment(a, b, known_free_query, .125, check_budget)
                           for a, b in zip(cand.points, cand.points[1:])):
                    cand.valid = False
                    cand.invalid_reason = "route_unknown_candidate"
            if p.geometric_tracking_enabled and cand.valid and cand.arc_reference is not None:
                ref=cand.arc_reference
                for i in range(math.ceil(ref.length_m/.1)+1):
                    check_budget()
                    if not known_free_query(*ref.point_at(min(ref.length_m,i*.1))):
                        cand.valid=False;cand.invalid_reason="route_unknown_arc";break
            cand.generation_source = source
            candidates.append(cand)

        try:
            if p.adaptive_candidates_enabled and prev_points:
                check_budget()
                if hasattr(distance_field, "trajectory_clearances"):
                    previous_clearance = distance_field.trajectory_clearances(
                        prev_points, check_budget=check_budget)[0]
                else:
                    previous_clearance = distance_field.trajectory_min_clearance(prev_points)
                if not previous_clearance >= p.hard_clearance_m:
                    prev_points = []
                check_budget()
            for item in raw:
                evaluate(item)
            if p.adaptive_candidates_enabled:
                # Fixed candidates always run first. Optional work cannot erase
                # an already checked fallback, and is capped in count and time.
                adaptive_available = True
                try:
                    seeds = self._adaptive_curvatures(ctx, candidates, distance_field, check_budget)
                except (ArithmeticError, ValueError, TypeError, RuntimeError):
                    # A proposal-generation failure must not erase the fixed
                    # candidates that already passed this frame's checks.
                    seeds = []
                    adaptive_available = False
                    result.fallback_reason = "adaptive_seed_error_fixed"
                seen = {round(c.curvature, 6) for c in candidates if not c.is_reverse}
                for curvature, source in seeds[:p.adaptive_proposals]:
                    if result.generated >= p.adaptive_max_candidates:
                        break
                    if round(curvature, 6) in seen:
                        continue
                    check_budget()
                    seen.add(round(curvature, 6))
                    result.generated += 1
                    result.adaptive_generated += 1
                    evaluate(self._curved_candidate(curvature, ctx), source)
                valid_forward = [c for c in candidates if c.valid and not c.is_reverse]
                if valid_forward and adaptive_available:
                    seed = max(valid_forward, key=lambda c: c.total_score).curvature
                    for i in range(p.adaptive_refinements):
                        if result.generated >= p.adaptive_max_candidates:
                            break
                        step = p.adaptive_curvature_step / (1 + i // 2)
                        curvature = max(-_CURVATURE_MAX, min(_CURVATURE_MAX,
                            seed + step * (-1 if i % 2 == 0 else 1)))
                        if round(curvature, 6) in seen:
                            continue
                        check_budget()
                        seen.add(round(curvature, 6))
                        result.generated += 1
                        result.refinement_count += 1
                        evaluate(self._curved_candidate(curvature, ctx), "refined")
        except _PlanningDeadline:
            result.budget_exhausted = True
        result.evaluated_count = len(candidates)
        if p.adaptive_candidates_enabled:
            if result.budget_exhausted:
                result.fallback_reason = "budget_best_checked" if any(c.valid for c in candidates) else "budget_no_feasible_candidate"
            elif not any(c.valid for c in candidates):
                result.fallback_reason = "no_feasible_candidate"
            elif not result.fallback_reason and not any(c.valid and c.generation_source != "fixed" for c in candidates):
                result.fallback_reason = "fixed_candidates"

        # ── distance-field refinement (optional, default off) ──
        if p.enable_distance_field_refinement and not p.adaptive_candidates_enabled:
            for cand in candidates:
                if cand.valid:
                    self._refine_candidate(cand, distance_field)

        # ── direct opposite-switch penalty (sec 5): discourage LEFT↔RIGHT flips ──
        prev = self._memory.previous_family
        prev_side = family_side(prev) if prev else 0
        if prev_side != 0:
            for cand in candidates:
                cs = family_side(cand.family)
                if cs != 0 and cs == -prev_side:
                    cand.total_score -= p.direct_opposite_switch_penalty
                    cand.direct_opposite_switch = True

        # ── validity stats + invalid-reason histogram (sec 7) ──
        valid_cands = [c for c in candidates if c.valid]
        result.candidates = candidates
        result.valid_count = len(valid_cands)
        result.valid_ratio = len(valid_cands) / len(candidates) if candidates else 0.0
        result.best_clearance_m = max((c.min_clearance_m for c in valid_cands), default=float("inf"))
        result.invalid_reason_counts = _histogram(
            c.invalid_reason for c in candidates if not c.valid
        )

        if not valid_cands:
            result.escape_hint = self._build_escape_hint(candidates)
            result.compute_ms = (self._compute_clock() - t0) * 1000.0
            return result  # no feasible trajectory → dispatcher falls back

        best = max(valid_cands, key=lambda c: c.total_score)

        # A short forward arc can be locally valid inside a U-shaped obstacle
        # while still driving deeper into the dead end. Once a safe reverse
        # arc is selected, hold that escape direction until the front opens.
        reverse_hold = (
            p.reverse_hold_enabled
            and not p.route_subgoals_enabled
            and prev is not None
            and prev.startswith("REVERSE_")
            and front_clear_m < p.reverse_release_front_clearance_m
        )
        reverse_hold_exhausted = False
        if reverse_hold:
            now = self._clock()
            if self._memory.reverse_hold_started_at == -float("inf"):
                self._memory.reverse_hold_started_at = now
                self._memory.reverse_hold_start_position = (
                    drone_position_ned[0], drone_position_ned[1],
                )
            reverse_elapsed = now - self._memory.reverse_hold_started_at
            start_xy = self._memory.reverse_hold_start_position
            reverse_distance = 0.0
            if start_xy is not None:
                reverse_distance = math.hypot(
                    drone_position_ned[0] - start_xy[0],
                    drone_position_ned[1] - start_xy[1],
                )
            reverse_hold_exhausted = (
                reverse_elapsed >= max(0.0, p.reverse_hold_max_duration_s)
                or reverse_distance >= max(0.0, p.reverse_hold_max_distance_m)
            )

        # The reverse corridor has been tried long enough.  Invalidate this
        # planning result so automatic_mode requests the bounded recovery
        # maneuver (climb if clear, otherwise fixed-side wall following).
        # Never replace it with a forward candidate here: that is precisely
        # the short-cut that can drive deeper into a U-shaped obstacle.
        if reverse_hold_exhausted:
            result.escape_hint = self._build_escape_hint(candidates)
            result.compute_ms = (self._compute_clock() - t0) * 1000.0
            return result

        if reverse_hold:
            reverse_cands = [
                c for c in valid_cands if c.family.startswith("REVERSE_")
            ]
            if reverse_cands:
                best = max(reverse_cands, key=lambda c: c.total_score)

        # A direct path through two nearby side surfaces is safer and more
        # stable than repeatedly choosing left/right bypass arcs. The direct
        # candidate has already passed the whole-trajectory clearance gate.
        narrow_passage_detected = (
            not reverse_hold
            and p.narrow_passage_enabled
            and _candidate_is_narrow_passage(
                _candidate_by_family(valid_cands, STRAIGHT),
                drone_position_ned, yaw_rad, distance_field, p,
            )
        )
        narrow_passage = narrow_passage_detected
        if (
            not narrow_passage
            and p.narrow_passage_hold_enabled
            and self._memory.narrow_passage_active
            and prev == STRAIGHT
        ):
            straight = _candidate_by_family(valid_cands, STRAIGHT)
            if straight is not None and straight.valid:
                now_hold = self._clock()
                start_xy = self._memory.narrow_passage_start_position
                held_distance = 0.0
                if start_xy is not None:
                    held_distance = math.hypot(
                        drone_position_ned[0] - start_xy[0],
                        drone_position_ned[1] - start_xy[1],
                    )
                held_duration = now_hold - self._memory.narrow_passage_started_at
                narrow_passage = (
                    held_duration < max(0.0, p.narrow_passage_hold_max_duration_s)
                    and held_distance < max(0.0, p.narrow_passage_hold_max_distance_m)
                )
        if narrow_passage:
            best = _candidate_by_family(valid_cands, STRAIGHT)

        # ── family-switch hysteresis (sec 4) — a *soft* gate, never a hard lock ──
        now = self._clock()
        switch_reason = "score_exceeded"
        if narrow_passage:
            switch_reason = "narrow_passage"
        if not narrow_passage and prev is not None and prev != best.family:
            held_for = now - self._memory.current_family_held_since
            if reverse_hold:
                switch_reason = "reverse_dead_end_hold"
            elif (
                p.side_lock_enabled
                and not p.route_subgoals_enabled
                and family_side(prev) != 0
                and family_side(best.family) == -family_side(prev)
                and front_clear_m < p.side_lock_front_clearance_m
            ):
                switch_reason = "side_lock_front_blocked"
            elif held_for < p.family_switch_min_hold_time_s:
                switch_reason = "hold_time"
            elif best.total_score - self._memory.previous_score < p.family_switch_min_score_improvement:
                switch_reason = "insufficient_improvement"
            if switch_reason != "score_exceeded":
                incumbent = _candidate_by_family(valid_cands, prev)
                if incumbent is not None:
                    best = incumbent

        # A stale straight family is a special case for hysteresis.  It is
        # safe geometrically, so ordinary family persistence can keep it
        # alive even after the nose has diverged from the yellow goal line.
        # Prefer a non-reverse candidate with a materially better terminal
        # heading toward MissionEnd, but only if it remains within the
        # configured score-loss budget.  Candidate validity/clearance was
        # checked above and therefore remains the hard safety gate.
        if (
            not narrow_passage
            and
            p.straight_goal_rejoin_enabled
            and best.family == STRAIGHT
            and best.goal_heading_alignment < p.straight_goal_alignment_trigger
        ):
            rejoin_cands = [
                c for c in valid_cands
                if not c.is_reverse
                and c.family != STRAIGHT
                and c.goal_heading_alignment
                    >= best.goal_heading_alignment + p.straight_goal_alignment_min_gain
                and c.total_score
                    >= best.total_score - p.straight_goal_rejoin_max_score_loss
            ]
            if rejoin_cands:
                best = max(
                    rejoin_cands,
                    key=lambda c: (c.goal_heading_alignment, c.total_score),
                )
                switch_reason = "straight_goal_rejoin"

        # ── command derivation (execute first segment) ──
        cmd_vx, cmd_vy = self._command_from_candidate(best)
        if p.adaptive_candidates_enabled:
            clearance_speed = math.sqrt(2 * p.adaptive_braking_accel_mps2 *
                                        max(0., best.min_clearance_m - p.hard_clearance_m))
            turn_speed = math.sqrt(p.adaptive_lateral_accel_mps2 / max(abs(best.curvature), 1e-9))
            result.speed_limit_mps = min(p.forward_speed_mps, clearance_speed, turn_speed)
            if p.speed_envelope_enabled:
                result.speed_envelope_status = "legacy_not_eligible"
                nominal_cap = min(p.forward_speed_mps,turn_speed)
                if (not best.is_reverse and result.speed_limit_mps < nominal_cap-1e-6
                        and abs(best.curvature)*horizon_m < math.pi/2
                        and speed_mps <= p.forward_speed_mps+1e-6):
                    try:
                        from planners.path_speed_envelope import build_envelope,cap_at_position
                        optional_deadline = min(deadline,self._compute_clock()+.002)
                        def envelope_budget():
                            if self._compute_clock() >= optional_deadline:
                                raise _PlanningDeadline()
                        envelope = build_envelope(best.points,distance_field,
                            legacy_cap=result.speed_limit_mps,nominal_cap=nominal_cap,
                            hard_clearance=p.hard_clearance_m,
                            braking_accel=p.adaptive_braking_accel_mps2,check_budget=envelope_budget)
                        updated_cap = cap_at_position(envelope,drone_position_ned)
                        envelope_budget()
                        # Publish enhancement atomically only after ALL optional
                        # computation succeeds; errors retain the legacy cap.
                        result.speed_envelope = envelope
                        result.speed_limit_mps = updated_cap
                        result.speed_envelope_status = "active"
                    except _PlanningDeadline:
                        result.speed_envelope_status = "budget_fallback_legacy"
                    except (ValueError,TypeError,AttributeError,ArithmeticError,RuntimeError):
                        result.speed_envelope_status = "invalid_fallback_legacy"
            magnitude = math.hypot(cmd_vx, cmd_vy)
            if magnitude > result.speed_limit_mps:
                scale = result.speed_limit_mps / magnitude
                cmd_vx, cmd_vy = cmd_vx * scale, cmd_vy * scale
        result.selected = best
        if p.adaptive_candidates_enabled and best.generation_source == "fixed" and not result.fallback_reason:
            result.fallback_reason = "fixed_best_checked"
        result.command_vx = cmd_vx
        result.command_vy = cmd_vy
        result.command_vz = 0.0
        result.narrow_passage_active = narrow_passage and best.family == STRAIGHT

        # ── family switch detection (for logs) ──
        if prev is not None and prev != best.family:
            result.family_switch = (prev, best.family, switch_reason)
            self._memory.current_family_held_since = now
        elif self._memory.current_family_held_since == -float("inf"):
            self._memory.current_family_held_since = now
        self._memory.record(best.family, best.total_score, global_path_version, best.points)
        self._memory.previous_curvature = best.curvature
        if result.narrow_passage_active:
            if not self._memory.narrow_passage_active:
                self._memory.narrow_passage_started_at = now
                self._memory.narrow_passage_start_position = (
                    drone_position_ned[0], drone_position_ned[1],
                )
            self._memory.narrow_passage_active = True
        else:
            self._memory.narrow_passage_active = False
            self._memory.narrow_passage_started_at = -float("inf")
            self._memory.narrow_passage_start_position = None
        if best.family.startswith("REVERSE_") and front_clear_m < p.reverse_release_front_clearance_m:
            # Keep the reverse budget across planning cycles.  Once the front
            # opens or a non-reverse family is selected, forget the episode.
            pass
        else:
            self._memory.reverse_hold_started_at = -float("inf")
            self._memory.reverse_hold_start_position = None

        result.compute_ms = (self._compute_clock() - t0) * 1000.0
        return result

    def _curved_candidate(self, curvature, ctx):
        # Keep the established family protocol used by recovery / telemetry.
        # The family describes a band; its curvature is no longer fixed.
        if abs(curvature) < 1e-7:
            family = STRAIGHT
        elif abs(curvature) < .325:
            family = SOFT_LEFT if curvature < 0 else SOFT_RIGHT
        elif abs(curvature) < .675:
            family = LEFT if curvature < 0 else RIGHT
        else:
            family = HARD_LEFT if curvature < 0 else HARD_RIGHT
        px, py = ctx["drone_position_ned"][:2]
        points = _body_to_world(_arc_points(curvature, ctx["horizon_m"],
            self.params.sample_spacing_m), px, py, ctx["yaw_rad"])
        return family, points, curvature, False

    def _adaptive_curvatures(self, ctx, candidates, distance_field, check_budget):
        """Goal, observed obstacle gradient and last chosen curve seed the search.

        These are proposals, never clearance certificates. No unseen layout or
        simulator map is queried, and no free-space assumption is introduced.
        """
        check_budget()
        px, py = ctx["drone_position_ned"][:2]
        dx, dy = ctx["goal_xy"][0] - px, ctx["goal_xy"][1] - py
        angle = math.atan2(dy, dx) - ctx["yaw_rad"]
        angle = math.atan2(math.sin(angle), math.cos(angle))
        goal = max(-_CURVATURE_MAX, min(_CURVATURE_MAX, angle / ctx["horizon_m"]))
        forward = [c for c in candidates if c.valid and not c.is_reverse]
        seed = max(forward, key=lambda c: c.total_score).curvature if forward else goal
        seeds = [(goal, "adaptive_goal"), ((goal + seed) / 2, "adaptive_goal"),
                 (self._memory.previous_curvature, "adaptive_history")]
        if hasattr(distance_field, "gradient_at"):
            c, s = math.cos(ctx["yaw_rad"]), math.sin(ctx["yaw_rad"])
            probe = min(1.5, ctx["horizon_m"] / 2)
            check_budget()
            gx, gy = distance_field.gradient_at(px + probe * c, py + probe * s)
            check_budget()
            if math.isfinite(gx) and math.isfinite(gy):
                seeds.insert(0, (max(-_CURVATURE_MAX, min(_CURVATURE_MAX,
                    goal + .45 * (gy * c - gx * s))), "adaptive_obstacle"))
        return seeds

    # ── evaluation ──

    def evaluate_candidate(
        self,
        family: str,
        points: List[Tuple[float, float]],
        curvature: float,
        is_reverse: bool,
        drone_position_ned: Tuple[float, float, float],
        yaw_rad: float,
        goal_unit: Tuple[float, float],
        global_path_xy: List[Tuple[float, float]],
        distance_field,
        unknown_query: Optional[Callable[[float, float], bool]] = None,
        previous_points: Optional[List[Tuple[float, float]]] = None,
        side_hint: int = 0,
        check_budget=None,
        previous_clearance_checked=False,
    ) -> TrajectoryCandidate:
        """Score one candidate.  Returns a ``TrajectoryCandidate`` (possibly invalid)."""
        p = self.params
        cand = TrajectoryCandidate(
            family=family,
            points=points,
            curvature=curvature,
            is_reverse=is_reverse,
        )
        if not points or len(points) < 2:
            cand.valid = False
            cand.invalid_reason = "empty_trajectory"
            return cand
        if not math.isfinite(curvature) or any(not math.isfinite(v) for point in points for v in point):
            cand.valid = False
            cand.invalid_reason = "nonfinite_trajectory"
            return cand

        # ── whole-trajectory clearance ──
        if p.adaptive_candidates_enabled and hasattr(distance_field, "trajectory_clearances"):
            cand.min_clearance_m, cand.mean_clearance_m = distance_field.trajectory_clearances(
                points, check_budget=check_budget)
        else:
            cand.min_clearance_m = distance_field.trajectory_min_clearance(points)
            cand.mean_clearance_m = distance_field.trajectory_mean_clearance(points)
            if p.adaptive_candidates_enabled:
                # Distance to a set is 1-Lipschitz: this lower bound covers
                # each entire segment even for custom distance-field backends.
                for a, b in zip(points, points[1:]):
                    if check_budget is not None:
                        check_budget()
                    lower = min(distance_field.distance_at(*a), distance_field.distance_at(*b)) - math.dist(a, b) / 2
                    cand.min_clearance_m = min(cand.min_clearance_m, lower)
        if check_budget is not None:
            check_budget()

        if p.geometric_tracking_enabled and not is_reverse:
            try:
                from planners.geometric_path_tracker import make_arc_reference
                cand.arc_reference=make_arc_reference(points,curvature)
                # Continuous arc can bow away from its collision-checked chords.
                cand.min_clearance_m-=cand.arc_reference.chord_margin_m
                cand.mean_clearance_m-=cand.arc_reference.chord_margin_m
            except (ValueError,TypeError,ArithmeticError):
                cand.valid=False;cand.invalid_reason="invalid_arc_geometry";return cand
        if not cand.min_clearance_m >= p.hard_clearance_m or not cand.mean_clearance_m >= 0:
            cand.valid = False
            cand.invalid_reason = "clearance"
            return cand

        px0, py0 = drone_position_ned[0], drone_position_ned[1]

        # ── goal progress: endpoint + mean forward-arc (not endpoint only) ──
        endpoint = points[-1]
        endpoint_progress = (endpoint[0] - px0) * goal_unit[0] + (endpoint[1] - py0) * goal_unit[1]
        arc_progress = sum((pt[0] - px0) * goal_unit[0] + (pt[1] - py0) * goal_unit[1] for pt in points) / len(points)
        cand.goal_progress = _clamp01(0.5 * (endpoint_progress + arc_progress) / p.horizon_m)

        # Terminal heading alignment: after bypassing an obstacle, prefer a
        # safe arc whose direction at the end points toward MissionEnd from
        # the drone's current position.  Do not use the candidate endpoint to
        # form this vector: near the goal the planning horizon is often longer
        # than the remaining distance, which would make every candidate look
        # like it is pointing away after it geometrically overshoots the goal.
        tx = points[-1][0] - points[-2][0]
        ty = points[-1][1] - points[-2][1]
        tangent_norm = math.hypot(tx, ty)
        if tangent_norm > 1e-9:
            tx /= tangent_norm
            ty /= tangent_norm
            cand.goal_heading_alignment = _clamp01(
                max(0.0, tx * goal_unit[0] + ty * goal_unit[1])
            )
        else:
            cand.goal_heading_alignment = 0.0

        # ── whole-path alignment (mean error over ALL points, exp decay) ──
        if global_path_xy:
            mean_err = sum(_point_to_path_distance_xy(pt, global_path_xy) for pt in points) / len(points)
            cand.path_deviation_m = mean_err
            cand.global_path_alignment = math.exp(-mean_err / p.alignment_scale_m)
        else:
            cand.path_deviation_m = float("inf")
            cand.global_path_alignment = 0.0

        cand.clearance = _clamp01(cand.min_clearance_m / p.preferred_clearance_m)
        cand.smoothness = _clamp01(1.0 - abs(curvature) / _CURVATURE_MAX)
        cand.consistency = self._geometric_consistency(points, previous_points, distance_field,
                                                      previous_clearance_checked)
        if check_budget is not None:
            check_budget()

        cand.curvature_penalty = _clamp01(abs(curvature) / _CURVATURE_MAX)
        cand.reverse_penalty = 1.0 if is_reverse else 0.0

        if unknown_query is not None:
            unknown_count = sum(1 for (qx, qy) in points if unknown_query(qx, qy))
            cand.unknown_penalty = unknown_count / len(points)
        else:
            cand.unknown_penalty = 0.0

        # Rank safe routes by an approximate forward progress rate. A wider
        # corridor can become faster after moving away from a wall; using only
        # the minimum (which includes the current pose) hides that benefit.
        # Execution STILL uses the original whole-curve minimum braking cap.
        if p.route_subgoals_enabled and p.weights.get("traversal_efficiency",0.) > 0:
            length=sum(math.dist(a,b) for a,b in zip(points,points[1:]))
            mean_speed=min(p.forward_speed_mps,
                math.sqrt(2*p.adaptive_braking_accel_mps2*max(0.,cand.mean_clearance_m-p.hard_clearance_m)),
                math.sqrt(p.adaptive_lateral_accel_mps2/max(abs(curvature),1e-9)))
            cand.traversal_efficiency=_clamp01(mean_speed/max(p.forward_speed_mps,1e-9)
                *max(0.,endpoint_progress)/max(length,1e-9))
        w = p.weights
        cand.total_score = (
            w.get("traversal_efficiency",0.) * cand.traversal_efficiency
            +
            w.get("goal_progress", 0.0) * cand.goal_progress
            + w.get("goal_heading_alignment", 0.0) * cand.goal_heading_alignment
            + w.get("global_path_alignment", 0.0) * cand.global_path_alignment
            + w.get("clearance", 0.0) * cand.clearance
            + w.get("smoothness", 0.0) * cand.smoothness
            + w.get("trajectory_consistency", 0.0) * cand.consistency
            - w.get("curvature_penalty", 0.0) * cand.curvature_penalty
            - w.get("reverse_penalty", 0.0) * cand.reverse_penalty
            - w.get("unknown_penalty", 0.0) * cand.unknown_penalty
        )

        # ── soft side-consistency bonus (never a hard sign override) ──
        if side_hint != 0 and family_side(family) == side_hint:
            cand.total_score += p.side_consistency_bonus

        # ── dynamic rejoin bonus (sec 6): reward alignment when rejoining ──
        if family in (REJOIN, REJOIN_SOFT, REJOIN_MEDIUM):
            cand.total_score += p.rejoin_alignment_bonus_weight * cand.global_path_alignment

        # ── command direction (body frame, first segment) ──
        cand.command_vx_body, cand.command_vy_body = self._command_direction(
            points, curvature, is_reverse, drone_position_ned, yaw_rad,
        )
        return cand

    def _geometric_consistency(
        self,
        points: List[Tuple[float, float]],
        previous_points: Optional[List[Tuple[float, float]]],
        distance_field,
        previous_clearance_checked=False,
    ) -> float:
        """Overlap consistency: how similar the first ~2 m are to the previous plan.

        Returns 0 if there is no previous trajectory, or if the previous
        trajectory is now blocked (its clearance fell below hard clearance) —
        a stale plan must not bias the drone back into a wall.
        """
        p = self.params
        if not previous_points or len(previous_points) < 2:
            return 0.0
        # Previous plan blocked by a new obstacle → no consistency bonus.
        if not previous_clearance_checked and distance_field.trajectory_min_clearance(previous_points) < p.hard_clearance_m:
            return 0.0
        n = min(len(points), len(previous_points))
        mean_dist = sum(
            math.hypot(points[i][0] - previous_points[i][0], points[i][1] - previous_points[i][1])
            for i in range(n)
        ) / n
        return math.exp(-mean_dist / p.consistency_scale_m)

    def _build_escape_hint(self, candidates: List[TrajectoryCandidate]) -> Dict[str, object]:
        """Best infeasible direction (for Recovery)."""
        best = max(
            candidates,
            key=lambda c: c.min_clearance_m if math.isfinite(c.min_clearance_m) else -1e9,
            default=None,
        )
        if best is None:
            return {}
        side = family_side(best.family)
        return {
            "side": side,
            "side_label": { -1: "LEFT", 1: "RIGHT", 0: "NONE" }[side],
            "clearance_m": best.min_clearance_m,
            "family": best.family,
        }

    # ── helpers ──

    def _command_direction(
        self,
        points: List[Tuple[float, float]],
        curvature: float,
        is_reverse: bool,
        drone_position_ned: Tuple[float, float, float],
        yaw_rad: float,
    ) -> Tuple[float, float]:
        """Body-frame unit direction of the first segment (vx, vy).

        Uses the canonical ``planner_to_body_frame`` conversion so the sign
        contract (LEFT → negative body Y) is enforced in one place.
        """
        return planner_to_body_frame(curvature * self.params.command_lookahead_m, is_reverse)

    def _command_from_candidate(self, cand: TrajectoryCandidate) -> Tuple[float, float]:
        p = self.params
        vx = cand.command_vx_body * p.forward_speed_mps
        vy = cand.command_vy_body * p.forward_speed_mps
        # Clamp lateral velocity to the configured lateral speed.
        vy = max(-p.lateral_speed_mps, min(p.lateral_speed_mps, vy))
        return vx, vy

    def _refine_candidate(self, cand: TrajectoryCandidate, distance_field) -> None:
        """Optional distance-gradient refinement (pushes points away from obstacles).

        Only nudge points that are below preferred clearance, then re-check
        clearance.  If the refined path still violates hard clearance, mark invalid.
        """
        p = self.params
        refined: List[Tuple[float, float]] = []
        for (x, y) in cand.points:
            d = distance_field.distance_at(x, y)
            if d < p.preferred_clearance_m:
                gx, gy = distance_field.gradient_at(x, y)
                push = (p.preferred_clearance_m - d) * p.refinement_gain
                x = x + gx * push
                y = y + gy * push
            refined.append((x, y))
        cand.points = refined
        cand.min_clearance_m = distance_field.trajectory_min_clearance(refined)
        cand.mean_clearance_m = distance_field.trajectory_mean_clearance(refined)
        if cand.min_clearance_m < p.hard_clearance_m:
            cand.valid = False
            cand.invalid_reason = "clearance_after_refinement"

    def _adaptive_horizon(self, min_distance_m: float) -> float:
        """Shrink the planning horizon near obstacles (sec 8).

        Hard clearance is unchanged — only the look-ahead length shortens, so a
        close obstacle yields tighter, more conservative trajectories.
        """
        p = self.params
        if not p.adaptive_horizon_enabled:
            return p.horizon_m
        if math.isinf(min_distance_m):
            return p.max_horizon_m
        if min_distance_m < p.adaptive_near_threshold_m:
            return p.min_horizon_m
        if min_distance_m < p.adaptive_mid_threshold_m:
            return p.mid_horizon_m
        return p.max_horizon_m

    def _front_clearance(
        self,
        drone_position_ned: Tuple[float, float, float],
        yaw_rad: float,
        distance_field,
    ) -> float:
        """Min clearance along a forward ray of ``rejoin_clear_front_required_m``.

        Used to gate rejoin candidates (sec 6) so a rejoin is never offered
        into the face of an obstacle.
        """
        p = self.params
        px = drone_position_ned[0]
        py = drone_position_ned[1]
        cos_y = math.cos(yaw_rad)
        sin_y = math.sin(yaw_rad)
        best = float("inf")
        d = 0.0
        step = max(0.25, p.sample_spacing_m)
        lookahead_m = max(
            p.rejoin_clear_front_required_m,
            p.reverse_release_front_clearance_m if p.reverse_hold_enabled else 0.0,
        )
        while d <= lookahead_m + 1e-9:
            best = min(best, distance_field.distance_at(
                px + cos_y * d, py + sin_y * d,
            ))
            d += step
        return best


# ── geometry helpers ──


def _histogram(items: Iterable[str]) -> Dict[str, int]:
    out: Dict[str, int] = {}
    for it in items:
        out[it] = out.get(it, 0) + 1
    return out


def _candidate_by_family(
    candidates: List[TrajectoryCandidate], family: str,
) -> Optional[TrajectoryCandidate]:
    # Adaptive curves can share a family band with a fixed curve. Keeping the
    # first match would discard a better checked curve during hysteresis.
    return max((c for c in candidates if c.family == family),
               key=lambda c: c.total_score, default=None)


def _candidate_is_narrow_passage(
    straight: Optional[TrajectoryCandidate],
    drone_position_ned: Tuple[float, float, float],
    yaw_rad: float,
    distance_field,
    params: TrajectoryPlannerParams,
) -> bool:
    """Return true when a valid straight path is centered between side surfaces."""
    if straight is None or not straight.valid:
        return False
    if straight.min_clearance_m > params.narrow_passage_max_center_clearance_m:
        return False

    px, py = drone_position_ned[0], drone_position_ned[1]
    cos_y, sin_y = math.cos(yaw_rad), math.sin(yaw_rad)
    probe_y = max(0.1, params.narrow_passage_side_probe_m)
    side_limit = max(probe_y, params.narrow_passage_side_obstacle_max_distance_m)
    side_samples = (0.75, 1.5, 2.25)
    left_near = False
    right_near = False
    for forward in side_samples:
        wx = px + forward * cos_y
        wy = py + forward * sin_y
        left_x = wx + probe_y * sin_y
        left_y = wy - probe_y * cos_y
        right_x = wx - probe_y * sin_y
        right_y = wy + probe_y * cos_y
        if params.route_subgoals_enabled:
            directional=getattr(distance_field,"lateral_probe_distance",None)
            if directional is None:return False  # no two-sided evidence
            left_near = left_near or directional(wx,wy,yaw_rad,-1,probe_y)<=side_limit
            right_near = right_near or directional(wx,wy,yaw_rad,1,probe_y)<=side_limit
        else:
            left_near = left_near or distance_field.distance_at(left_x,left_y)<=side_limit
            right_near = right_near or distance_field.distance_at(right_x,right_y)<=side_limit
    return left_near and right_near


def _arc_points(curvature: float, horizon_m: float, spacing_m: float) -> List[Tuple[float, float]]:
    """Constant-curvature arc in body frame (forward +X, right +Y).

    curvature > 0 turns right (+Y), curvature < 0 turns left (-Y).
    Returns points from s=0 to horizon inclusive at ``spacing_m`` steps.
    """
    points: List[Tuple[float, float]] = []
    s = 0.0
    while s <= horizon_m + 1e-9:
        if abs(curvature) < 1e-9:
            x, y = s, 0.0
        else:
            x = math.sin(curvature * s) / curvature
            y = (1.0 - math.cos(curvature * s)) / curvature
        points.append((x, y))
        s += spacing_m
    return points


def _body_to_world(
    body_pts: Iterable[Tuple[float, float]],
    px: float, py: float, yaw_rad: float,
) -> List[Tuple[float, float]]:
    """Body (forward, right) → world NED XY (forward=(cos,sin), right=(-sin,cos))."""
    cos_y = math.cos(yaw_rad)
    sin_y = math.sin(yaw_rad)
    return [
        (px + bx * cos_y - by * sin_y, py + bx * sin_y + by * cos_y)
        for (bx, by) in body_pts
    ]


def _rejoin_variants(
    px: float, py: float, yaw_rad: float,
    global_path: List[List[float]], params: TrajectoryPlannerParams,
    front_clear_m: float = float("inf"),
) -> List[Tuple[str, float]]:
    """Return (family, curvature) rejoin variants, or [] when not needed.

    Rejoin candidates are generated only when the drone is laterally displaced
    from the global path by more than ``rejoin_trigger_lateral_error_m`` AND
    the front is clear for at least ``rejoin_clear_front_required_m`` (sec 6) —
    a rejoin must never steer the drone into the face of an obstacle.
    Each variant is a constant-curvature arc curving toward the path (never a
    straight cut that could skim an obstacle face).
    """
    if front_clear_m < params.rejoin_clear_front_required_m:
        return []
    path_xy = _path_to_xy(global_path)
    if len(path_xy) < 2:
        return []

    _, nearest_pt, _ = _nearest_on_path((px, py), path_xy)
    ox = nearest_pt[0] - px
    oy = nearest_pt[1] - py
    cos_y = math.cos(yaw_rad)
    sin_y = math.sin(yaw_rad)
    # Body-frame lateral error: + = path to the right, - = path to the left.
    lateral_error = -ox * sin_y + oy * cos_y

    if abs(lateral_error) < params.rejoin_trigger_lateral_error_m:
        return []

    curv_sign = 1.0 if lateral_error >= 0 else -1.0
    return [(family, curv_sign * mag) for (family, mag) in _REJOIN_VARIANTS]


def _path_to_xy(path: Optional[List[List[float]]]) -> List[Tuple[float, float]]:
    if not path:
        return []
    out: List[Tuple[float, float]] = []
    for wp in path:
        if wp is None or len(wp) < 2:
            continue
        out.append((float(wp[0]), float(wp[1])))
    return out


def _point_to_path_distance_xy(point: Tuple[float, float], path_xy: List[Tuple[float, float]]) -> float:
    if not path_xy:
        return float("inf")
    best = float("inf")
    for i in range(len(path_xy) - 1):
        d = _point_segment_dist(point, path_xy[i], path_xy[i + 1])
        if d < best:
            best = d
    if len(path_xy) == 1:
        best = math.hypot(point[0] - path_xy[0][0], point[1] - path_xy[0][1])
    return best


def _point_segment_dist(p: Tuple[float, float], a: Tuple[float, float], b: Tuple[float, float]) -> float:
    dx = b[0] - a[0]
    dy = b[1] - a[1]
    seg_len_sq = dx * dx + dy * dy
    if seg_len_sq < 1e-12:
        return math.hypot(p[0] - a[0], p[1] - a[1])
    t = max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / seg_len_sq))
    proj_x = a[0] + t * dx
    proj_y = a[1] + t * dy
    return math.hypot(p[0] - proj_x, p[1] - proj_y)


def _nearest_on_path(
    point: Tuple[float, float], path_xy: List[Tuple[float, float]],
) -> Tuple[int, Tuple[float, float], float]:
    best_idx = 0
    best_pt = path_xy[0]
    best_d = math.hypot(point[0] - path_xy[0][0], point[1] - path_xy[0][1])
    for i in range(len(path_xy) - 1):
        d = _point_segment_dist(point, path_xy[i], path_xy[i + 1])
        a, b = path_xy[i], path_xy[i + 1]
        dx, dy = b[0] - a[0], b[1] - a[1]
        seg_len_sq = dx * dx + dy * dy
        if seg_len_sq < 1e-12:
            proj = a
        else:
            t = max(0.0, min(1.0, ((point[0] - a[0]) * dx + (point[1] - a[1]) * dy) / seg_len_sq))
            proj = (a[0] + t * dx, a[1] + t * dy)
        if d < best_d:
            best_d = d
            best_pt = proj
            best_idx = i
    return best_idx, best_pt, best_d


def _path_lookahead(
    path_xy: List[Tuple[float, float]], start_idx: int, distance_m: float,
) -> Optional[Tuple[float, float]]:
    """Walk forward along path from start_idx until distance_m is accumulated."""
    if distance_m <= 0:
        return path_xy[start_idx]
    acc = 0.0
    for i in range(start_idx, len(path_xy) - 1):
        seg_len = math.hypot(
            path_xy[i + 1][0] - path_xy[i][0],
            path_xy[i + 1][1] - path_xy[i][1],
        )
        if acc + seg_len >= distance_m:
            remain = distance_m - acc
            t = remain / seg_len if seg_len > 1e-9 else 0.0
            return (
                path_xy[i][0] + t * (path_xy[i + 1][0] - path_xy[i][0]),
                path_xy[i][1] + t * (path_xy[i + 1][1] - path_xy[i][1]),
            )
        acc += seg_len
    return path_xy[-1]


def _unit_xy(v: Tuple[float, float]) -> Tuple[float, float]:
    mag = math.hypot(v[0], v[1])
    if mag < 1e-9:
        return (1.0, 0.0)
    return (v[0] / mag, v[1] / mag)


def _clamp01(v: float) -> float:
    return max(0.0, min(1.0, v))
