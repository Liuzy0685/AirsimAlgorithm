"""Bounded route progress and checked local keypoints; no RPC or flight writes.

The global route may extend through unknown space. Only its locally observed,
clear prefix can guide flight. This is not the Subgoal Graphs search algorithm.
"""
from dataclasses import dataclass
import bisect
import math


@dataclass(frozen=True)
class RouteGuidance:
    valid: bool = False
    reason: str = 'route_unavailable'
    target_xy: tuple | None = None
    keypoints: tuple = ()
    progress_m: float = 0.0
    remaining_m: float = float("inf")
    route_version: int = 0
    terminal_visible: bool = False
    replan_required: bool = False


def known_segment(a, b, known_free, spacing, check_budget):
    """Sample observed free-space membership; never interpret missing data as free."""
    if known_free is None:
        return False
    n = max(1, math.ceil(math.dist(a, b) / spacing))
    for i in range(n + 1):
        check_budget()
        t = i / n
        if not known_free(a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])):
            return False
    return True


class RouteSubgoalSelector:
    def __init__(self):
        self.reset()

    def reset(self):
        self._identity = None
        self._progress = 0.0
        self._last_position = None

    def select(self, position, route, goal, version, field, known_free, *,
               clearance, lookahead, max_deviation, spacing=.125,
               check_budget=lambda: None):
        pos = tuple(float(x) for x in position[:2])
        remaining_m = float("inf")
        def reject(reason, replan=False):
            return RouteGuidance(reason=reason, progress_m=self._progress,
                                 route_version=version, remaining_m=remaining_m, replan_required=replan)
        if not route:
            return reject('route_unavailable', True)
        if len(route) > 1024:
            return reject('route_too_large', True)
        points = []
        try:
            for p in route:
                check_budget()
                xy = (float(p[0]), float(p[1]))
                if not all(math.isfinite(v) for v in xy):
                    return reject('route_nonfinite', True)
                if not points or math.dist(points[-1], xy) > 1e-6:
                    points.append(xy)
        except (TypeError, ValueError, IndexError):
            return reject('route_invalid', True)
        if len(points) < 2 or not all(math.isfinite(v) for v in (*pos, *goal)):
            return reject('route_invalid', True)
        # A projected/alternative-height A* endpoint cannot certify arrival.
        if math.dist(points[-1], goal) > .25:
            return reject('route_endpoint_mismatch', True)
        identity = (version, tuple(points))
        if identity != self._identity:
            self.reset()
            self._identity = identity
        lengths = [0.0]
        for a, b in zip(points, points[1:]):
            lengths.append(lengths[-1] + math.dist(a, b))

        remaining_m = max(0., lengths[-1] - self._progress)

        def at(s):
            i = max(0, min(len(points) - 2, bisect.bisect_right(lengths, s) - 1))
            t = max(0., min(1., (s - lengths[i]) / (lengths[i + 1] - lengths[i])))
            return (points[i][0] + t * (points[i + 1][0] - points[i][0]),
                    points[i][1] + t * (points[i + 1][1] - points[i][1]))

        # Search only a physically reachable arc window, never the globally
        # nearest branch (which can jump across a wall on a U-shaped route).
        movement = math.dist(pos, self._last_position) if self._last_position else max_deviation
        lo = self._progress
        hi = min(lengths[-1], lo + movement + .75)
        best = None
        for i, (a, b) in enumerate(zip(points, points[1:])):
            check_budget()
            if lengths[i + 1] < lo or lengths[i] > hi:
                continue
            dx, dy = b[0] - a[0], b[1] - a[1]
            t = ((pos[0] - a[0]) * dx + (pos[1] - a[1]) * dy) / (dx * dx + dy * dy)
            s = max(lo, min(hi, lengths[i] + max(0., min(1., t)) * math.dist(a, b)))
            q = at(s)
            item = (math.dist(pos, q), s, q)
            if best is None or item[:2] < best[:2]:
                best = item
        if best is None or best[0] > max_deviation:
            return reject('tracking_deviation', True)

        def safe(a, b):
            check_budget()
            d = field.trajectory_clearances([a, b], check_budget=check_budget)[0]
            return d >= clearance and known_segment(a, b, known_free, spacing, check_budget)

        if not field.trajectory_clearances([pos, best[2]], check_budget=check_budget)[0] >= clearance:
            return reject('route_connector_blocked', True)
        if not known_segment(pos, best[2], known_free, spacing, check_budget):
            return reject('map_unknown')
        self._progress = best[1]
        self._last_position = pos
        remaining = lengths[-1] - self._progress
        limit = min(lengths[-1], self._progress + lookahead)
        # Build only a bounded local prefix, preserving every original corner.
        samples = [pos]
        if math.dist(pos, best[2]) > 1e-6:
            samples.append(best[2])
        ends = [s for s in lengths[1:] if self._progress < s < limit] + [limit]
        previous_s = self._progress
        stopped = ''
        for end in ends:
            n = max(1, math.ceil((end - previous_s) / .25))
            for j in range(1, n + 1):
                check_budget()
                q = at(previous_s + (end - previous_s) * j / n)
                a = samples[-1]
                d = field.trajectory_clearances([a, q], check_budget=check_budget)[0]
                if not d >= clearance:
                    stopped = 'route_blocked'
                    break
                if not known_segment(a, q, known_free, spacing, check_budget):
                    stopped = 'map_unknown'
                    break
                if math.dist(a, q) > 1e-6:
                    samples.append(q)
            if stopped:
                break
            previous_s = end
        if stopped == 'route_blocked':
            return reject(stopped, True)
        if len(samples) < 2 or math.dist(pos, samples[-1]) < .15:
            # At the real terminal point, heading is unimportant but the normal
            # final-goal checker still owns arrival/dwell and landing.
            if remaining <= .15 and safe(pos, goal):
                return RouteGuidance(True, 'terminal_visible', tuple(goal), (pos, tuple(goal)),
                                     self._progress, remaining, version, True)
            return reject(stopped or 'route_prefix_too_short')

        # Bounded string pulling: every shortcut is checked against both the
        # observed obstacle field and known-space samples. Unknown suffixes
        # are not simplified or used to certify free space.
        keys = [samples[0]]
        i = 0
        while i < len(samples) - 1:
            chosen = i + 1
            for j in range(len(samples) - 1, i, -1):
                if safe(samples[i], samples[j]):
                    chosen = j
                    break
            keys.append(samples[chosen])
            i = chosen
        target = keys[1]
        terminal = remaining <= lookahead and safe(pos, goal)
        if terminal:
            target = tuple(goal)
        return RouteGuidance(True, 'terminal_visible' if terminal else 'route_subgoal', target,
                             tuple(keys), self._progress, remaining, version, terminal)
