"""Measurements computed from a trajectory log, used by scenario assertions.

Every metric takes the evaluation context and the actor ids named in the assertion, and
returns a number, a boolean, or None when the measurement does not apply to this run
(for example a reaction time when the two actors never came close).
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Callable

from .expr import resolve
from .geometry import dist, line_of_sight
from .logs import Log

STOPPED_MPS = 0.05


@dataclass
class Context:
    scenario: dict[str, Any]
    log: Log
    params: dict[str, float]

    @property
    def occluders(self) -> list[list[list[float]]]:
        return [o["polygon"] for o in self.scenario.get("world", {}).get("occluders", [])]

    def radius(self, actor_id: str) -> float:
        for a in self.scenario["actors"]:
            if a["id"] == actor_id:
                return float(resolve(a.get("radius_m", 0.3), self.params))
        raise KeyError(actor_id)

    def track(self, actor_id: str):
        if actor_id not in self.log.tracks:
            raise KeyError(f"the log has no states for actor '{actor_id}'")
        return self.log.tracks[actor_id]


def min_separation_m(ctx: Context, a: str, b: str) -> float:
    """Smallest gap between the two actors' footprints (negative means overlap)."""
    ta, tb = ctx.track(a), ctx.track(b)
    ra, rb = ctx.radius(a), ctx.radius(b)
    best = float("inf")
    for t in sorted(set(ta.t) | set(tb.t)):
        best = min(best, dist(ta.at(t), tb.at(t)) - ra - rb)
    return best


def collision(ctx: Context, a: str, b: str) -> bool:
    return min_separation_m(ctx, a, b) <= 0.0


def first_line_of_sight_s(ctx: Context, a: str, b: str) -> float | None:
    """First time a straight, unblocked line connects a and b (geometry only, no sensor model)."""
    ta, tb = ctx.track(a), ctx.track(b)
    for t in sorted(set(ta.t) | set(tb.t)):
        if line_of_sight(ta.at(t), tb.at(t), ctx.occluders):
            return t
    return None


def _heading_at(tr, t: float) -> float | None:
    """Direction of travel at time t, from the positions around it (last known if stopped)."""
    import bisect
    import math

    i = bisect.bisect_right(tr.t, t) - 1
    i = max(0, min(i, len(tr.t) - 1))
    for j in range(i, 0, -1):
        dx, dy = tr.x[j] - tr.x[j - 1], tr.y[j] - tr.y[j - 1]
        if dx * dx + dy * dy > 1e-10:
            return math.atan2(dy, dx)
    for j in range(i, len(tr.t) - 1):
        dx, dy = tr.x[j + 1] - tr.x[j], tr.y[j + 1] - tr.y[j]
        if dx * dx + dy * dy > 1e-10:
            return math.atan2(dy, dx)
    return None


def conflict_onset_s(ctx: Context, a: str, b: str, horizon_s: float = 2.0, margin_m: float = 0.3) -> float | None:
    """First time b is visible to a AND predicted to enter a's path within `horizon_s`.

    Uses only the log: a's direction of travel, both speeds, and b's velocity from its
    positions. This is the moment a competent system should start reacting.
    """
    from .geometry import to_local

    ta, tb = ctx.track(a), ctx.track(b)
    half = ctx.radius(a) + ctx.radius(b) + margin_m
    times = sorted(set(ta.t) | set(tb.t))
    for k, t in enumerate(times):
        pa, pb = ta.at(t), tb.at(t)
        if not line_of_sight(pa, pb, ctx.occluders):
            continue
        heading = _heading_at(ta, t)
        if heading is None:
            continue
        prev_t = times[k - 1] if k > 0 else t
        if t > prev_t:
            qb = tb.at(prev_t)
            vbx, vby = (pb[0] - qb[0]) / (t - prev_t), (pb[1] - qb[1]) / (t - prev_t)
        else:
            vbx = vby = 0.0
        speed_a = max(_speed_at(ta, t), 0.0)
        reach = speed_a * horizon_s + half
        step = 0.1
        h = 0.0
        while h <= horizon_s + 1e-9:
            ahead, left = to_local(pa, heading, (pb[0] + vbx * h, pb[1] + vby * h))
            if 0.0 < ahead <= reach and abs(left) <= half:
                return t
            h += step
    return None


def reaction_time_s(ctx: Context, a: str, b: str, applies_within_m: float = 1.5, horizon_s: float = 2.0) -> float | None:
    """Seconds from the visible conflict onset (see conflict_onset_s) to a's first protective stop.

    Not applicable when there was no visible conflict, or when a never stopped and the two
    never came within `applies_within_m`. Infinite when they came that close and a never stopped.
    """
    onset = conflict_onset_s(ctx, a, b, horizon_s=horizon_s)
    if onset is None:
        return None
    stop = ctx.log.first_event("protective_stop", a, b, after=onset - 5.0)
    if stop is not None:
        return max(0.0, stop - onset)
    if min_separation_m(ctx, a, b) > applies_within_m:
        return None
    return float("inf")


def max_decel_mps2(ctx: Context, a: str) -> float:
    tr = ctx.track(a)
    worst = 0.0
    for i in range(1, len(tr.t)):
        dt = tr.t[i] - tr.t[i - 1]
        if dt > 1e-9:
            worst = max(worst, (tr.speed[i - 1] - tr.speed[i]) / dt)
    return worst


def stopping_distance_m(ctx: Context, a: str) -> float | None:
    """Distance travelled from the first protective stop until the actor is stationary."""
    start = ctx.log.first_event("protective_stop", a)
    if start is None:
        return None
    tr = ctx.track(a)
    travelled, prev = 0.0, None
    for i, t in enumerate(tr.t):
        if t < start:
            continue
        p = (tr.x[i], tr.y[i])
        if prev is not None:
            travelled += dist(prev, p)
        prev = p
        if tr.speed[i] <= STOPPED_MPS:
            return travelled
    return travelled


def deadlock_duration_s(ctx: Context, *actors: str) -> float:
    """Longest time all the actors were stopped together, after each had moved and before any finished."""
    tracks = {a: ctx.track(a) for a in actors}
    goals = {a: ctx.log.first_event("goal_reached", a) for a in actors}
    moved_at: dict[str, float] = {}
    for a, tr in tracks.items():
        for t, v in zip(tr.t, tr.speed):
            if v > STOPPED_MPS:
                moved_at[a] = t
                break
    if len(moved_at) < len(actors):
        return 0.0
    since = max(moved_at.values())
    longest, run_start = 0.0, None
    for t in ctx.log.times():
        if t < since:
            continue
        finished = any(g is not None and t >= g for g in goals.values())
        all_stopped = all(_speed_at(tracks[a], t) <= STOPPED_MPS for a in actors)
        if all_stopped and not finished:
            run_start = t if run_start is None else run_start
            longest = max(longest, t - run_start)
        else:
            run_start = None
    return longest


def _speed_at(tr, t: float) -> float:
    import bisect

    i = bisect.bisect_right(tr.t, t) - 1
    return tr.speed[max(0, min(i, len(tr.speed) - 1))]


def mission_complete(ctx: Context, *actors: str) -> bool:
    return all(ctx.log.first_event("goal_reached", a) is not None for a in actors)


def time_to_goal_s(ctx: Context, a: str) -> float | None:
    return ctx.log.first_event("goal_reached", a)


METRICS: dict[str, Callable[..., Any]] = {
    "min_separation_m": min_separation_m,
    "collision": collision,
    "first_line_of_sight_s": first_line_of_sight_s,
    "conflict_onset_s": conflict_onset_s,
    "reaction_time_s": reaction_time_s,
    "max_decel_mps2": max_decel_mps2,
    "stopping_distance_m": stopping_distance_m,
    "deadlock_duration_s": deadlock_duration_s,
    "mission_complete": mission_complete,
    "time_to_goal_s": time_to_goal_s,
}
