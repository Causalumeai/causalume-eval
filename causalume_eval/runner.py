"""A small 2D reference simulator, so scenarios can be tried without Isaac Sim or Gazebo.

It is deliberately simple and is NOT a substitute for a customer's own simulator or
robot stack. It models what matters for these failure mechanisms: line of sight past
racks, a sensor range and field of view, detection latency, a protective-stop corridor,
braking limits (including a load-safe limit) and intersection right-of-way policies.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any

from .expr import resolve
from .geometry import dist, line_of_sight, point_along, polyline_length, to_local
from .logs import Log
from .scenario import defaults, require_valid

ROBOT_DEFAULTS: dict[str, Any] = {
    "name": "reference",
    "max_speed_mps": 2.0,
    "accel_mps2": 1.0,
    "decel_mps2": 2.5,
    "sensor_range_m": 12.0,
    "fov_deg": 270.0,
    "latency_s": 0.3,
    "safety_margin_m": 0.3,
    "prediction_horizon_s": 1.5,
    "corridor_includes_load": True,
    "respect_load_decel_limit": True,
    "intersection_policy": "reservation",  # or "naive_yield"
    "yield_radius_m": 6.0,
    "resume_after_s": 1.0,
}


@dataclass
class _Agent:
    spec: dict[str, Any]
    route: list[list[float]]
    length: float
    speed: float
    start: float
    radius: float
    s: float = 0.0
    v: float = 0.0
    x: float = 0.0
    y: float = 0.0
    heading: float = 0.0
    done: bool = False
    prev: tuple[float, float] | None = None
    # robot-only state
    visible_since: dict[str, float] = field(default_factory=dict)
    detected: set[str] = field(default_factory=set)
    protective: bool = False
    clear_since: float | None = None
    passed: set[str] = field(default_factory=set)

    @property
    def id(self) -> str:
        return self.spec["id"]

    @property
    def kind(self) -> str:
        return self.spec["kind"]


def simulate(scenario: dict[str, Any], robot_config: dict[str, Any] | None = None, params: dict[str, float] | None = None, dt: float = 0.05) -> Log:
    require_valid(scenario)
    cfg = {**ROBOT_DEFAULTS, **(robot_config or {})}
    p = {**defaults(scenario), **(params or {})}
    occluders = [o["polygon"] for o in scenario.get("world", {}).get("occluders", [])]
    intersections = scenario.get("world", {}).get("intersections", [])
    duration = float(scenario.get("duration_s", 60))

    agents: list[_Agent] = []
    for a in scenario["actors"]:
        route = a["route"]
        speed_default = cfg["max_speed_mps"] if a["kind"] == "robot" else 1.2
        speed = float(resolve(a.get("speed", speed_default), p))
        if a["kind"] == "robot":
            speed = min(speed, float(cfg["max_speed_mps"]))
        ag = _Agent(a, route, polyline_length(route), speed, max(0.0, float(resolve(a.get("start_time_s", 0), p))), float(resolve(a.get("radius_m", 0.3), p)))
        ag.x, ag.y, ag.heading = point_along(route, 0.0)
        agents.append(ag)

    load_limit = p.get("load_safe_decel_mps2")
    brake = float(cfg["decel_mps2"])
    if load_limit is not None and cfg["respect_load_decel_limit"]:
        brake = min(brake, float(load_limit))

    log = Log(meta={"simulator": "causalume-reference", "robot_config": cfg["name"], "scenario": scenario["id"], "dt": dt, "params": p})
    reservations: dict[str, str] = {}
    t = 0.0
    steps = int(round(duration / dt))
    for step in range(steps + 1):
        t = round(step * dt, 6)
        # 1. Scripted actors move along their routes.
        for ag in agents:
            ag.prev = (ag.x, ag.y)
            if ag.kind == "robot":
                continue
            if ag.kind == "pedestrian" and t >= ag.start and not ag.done and step > 0:
                ag.v = ag.speed
                ag.s += ag.v * dt
                if ag.s >= ag.length:
                    ag.s, ag.v, ag.done = ag.length, 0.0, True
            else:
                ag.v = 0.0
            ag.x, ag.y, ag.heading = point_along(ag.route, ag.s)

        # 2. Robots perceive, decide and move.
        for ag in sorted((a for a in agents if a.kind == "robot"), key=lambda a: a.id):
            if ag.done or t < ag.start or step == 0:
                ag.v = 0.0
                continue
            others = [o for o in agents if o is not ag]
            _perceive(ag, others, occluders, cfg, t, log)
            hazard_target = _hazard(ag, [o for o in others if o.id in ag.detected], cfg, brake, dt)
            wait = _intersection_wait(ag, [o for o in others if o.kind == "robot"], intersections, cfg, brake, reservations)

            if hazard_target is not None:
                ag.clear_since = None
                if not ag.protective:
                    ag.protective = True
                    log.add_event(t, "protective_stop", ag.id, hazard_target)
            elif ag.protective:
                ag.clear_since = t if ag.clear_since is None else ag.clear_since
                if t - ag.clear_since >= float(cfg["resume_after_s"]):
                    ag.protective = False
                    ag.clear_since = None
                    log.add_event(t, "resume", ag.id)

            target_v = 0.0 if (ag.protective or wait) else ag.speed
            # Arrive at the goal smoothly rather than stopping instantly: never be faster than
            # the speed from which we can still stop at the goal, counting this step's travel.
            remaining = ag.length - ag.s - ag.v * dt
            target_v = min(target_v, math.sqrt(2 * brake * max(0.0, remaining)))
            if ag.v > target_v:
                ag.v = max(target_v, ag.v - brake * dt)
            else:
                ag.v = min(target_v, ag.v + float(cfg["accel_mps2"]) * dt)
            if step > 0:
                ag.s += ag.v * dt
            ag.s = min(ag.s, ag.length)
            # Arrived once at the goal and fully stopped (speed is never removed instantly).
            if ag.length - ag.s <= 0.05 and ag.v <= 1e-9:
                ag.s, ag.v, ag.done = ag.length, 0.0, True
                log.add_event(t, "goal_reached", ag.id)
            ag.x, ag.y, ag.heading = point_along(ag.route, ag.s)
            for it in intersections:
                c = it["center"]
                if it["id"] not in ag.passed and _past(ag, c, float(it["radius_m"]) + ag.radius):
                    ag.passed.add(it["id"])
                    if reservations.get(it["id"]) == ag.id:
                        del reservations[it["id"]]

        # 3. Record everyone.
        for ag in agents:
            log.add_state(t, ag.id, ag.x, ag.y, ag.v)

        robots = [a for a in agents if a.kind == "robot"]
        walkers = [a for a in agents if a.kind == "pedestrian"]
        if all(r.done for r in robots) and all(w.done or t >= w.start + w.length / max(w.speed, 1e-6) + 1 for w in walkers):
            break
    return log


def _perceive(ag: _Agent, others: list[_Agent], occluders, cfg, t: float, log: Log) -> None:
    half_fov = math.radians(float(cfg["fov_deg"])) / 2
    for o in others:
        d = dist((ag.x, ag.y), (o.x, o.y))
        bearing = math.atan2(o.y - ag.y, o.x - ag.x)
        off = abs((bearing - ag.heading + math.pi) % (2 * math.pi) - math.pi)
        visible = d <= float(cfg["sensor_range_m"]) and off <= half_fov and line_of_sight((ag.x, ag.y), (o.x, o.y), occluders)
        if visible:
            since = ag.visible_since.setdefault(o.id, t)
            if o.id not in ag.detected and t - since >= float(cfg["latency_s"]) - 1e-9:
                ag.detected.add(o.id)
                log.add_event(t, "detection", ag.id, o.id)
        else:
            ag.visible_since.pop(o.id, None)


def _hazard(ag: _Agent, tracked: list[_Agent], cfg, brake: float, dt: float) -> str | None:
    """The id of a tracked actor predicted to enter this robot's protective corridor, if any."""
    base = ag.spec.get("base_radius_m")
    own = ag.radius if (cfg["corridor_includes_load"] or base is None) else float(base)
    half_width = own + float(cfg["safety_margin_m"])
    lookahead = ag.v * ag.v / (2 * brake) + own + float(cfg["safety_margin_m"]) + 1.0
    horizon = float(cfg["prediction_horizon_s"])
    for o in tracked:
        vx = vy = 0.0
        if o.prev is not None and dt > 0:
            vx, vy = (o.x - o.prev[0]) / dt, (o.y - o.prev[1]) / dt
        k = 0.0
        while k <= horizon + 1e-9:
            ahead, left = to_local((ag.x, ag.y), ag.heading, (o.x + vx * k, o.y + vy * k))
            if 0.0 < ahead <= lookahead and abs(left) <= half_width + o.radius:
                return o.id
            k += 0.1
    return None


def _past(ag: _Agent, center, margin: float) -> bool:
    ahead, _ = to_local((ag.x, ag.y), ag.heading, center)
    return ahead < -margin


def _intersection_wait(ag: _Agent, robots: list[_Agent], intersections, cfg, brake: float, reservations: dict[str, str]) -> bool:
    for it in intersections:
        if it["id"] in ag.passed:
            continue
        c, r = it["center"], float(it["radius_m"])
        ahead, left = to_local((ag.x, ag.y), ag.heading, c)
        if abs(left) > r or ahead <= 0:
            continue  # this route does not cross it, or we're already inside
        gate = r + ag.radius + ag.v * ag.v / (2 * brake) + 0.5
        if ahead > gate:
            continue
        if cfg["intersection_policy"] == "naive_yield":
            for o in robots:
                if it["id"] not in o.passed and dist((o.x, o.y), c) <= float(cfg["yield_radius_m"]):
                    return True
        else:
            owner = reservations.get(it["id"])
            if owner is None:
                reservations[it["id"]] = ag.id
            elif owner != ag.id:
                return True
    return False
