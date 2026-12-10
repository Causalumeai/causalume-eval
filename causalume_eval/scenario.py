"""Load, check and parameterise scenario files (JSON, or YAML when PyYAML is installed)."""
from __future__ import annotations

import itertools
import json
import random
from pathlib import Path
from typing import Any

from . import SCHEMA_VERSION
from .expr import ExprError, references, resolve

FAMILIES = {"human_robot_interaction", "load_environment", "fleet"}
ACTOR_KINDS = {"robot", "pedestrian", "static"}
LEVELS = ["L0", "L1", "L2", "L3", "L4", "L5"]
LEVEL_NAMES = {
    "L0": "Public incident evidence extracted",
    "L1": "Practitioner review",
    "L2": "Independent corroboration",
    "L3": "Robotics or safety engineering review",
    "L4": "Reproduced in simulation",
    "L5": "Real-robot evidence",
}
OPS = {">=", "<=", ">", "<", "==", "is_false", "is_true"}


class ScenarioError(ValueError):
    pass


def load(path: str | Path) -> dict[str, Any]:
    p = Path(path)
    text = p.read_text(encoding="utf-8")
    if p.suffix.lower() in {".yaml", ".yml"}:
        try:
            import yaml  # optional
        except ImportError as e:  # pragma: no cover
            raise ScenarioError("Install PyYAML to read YAML scenarios, or use JSON.") from e
        data = yaml.safe_load(text)
    else:
        data = json.loads(text)
    if not isinstance(data, dict):
        raise ScenarioError(f"{p.name}: a scenario must be an object")
    return data


def validate(sc: dict[str, Any]) -> list[str]:
    """Return a list of problems; an empty list means the scenario is usable."""
    from .metrics import METRICS  # local import avoids a cycle

    errs: list[str] = []

    def need(key: str, kind: type | tuple[type, ...]) -> Any:
        v = sc.get(key)
        if not isinstance(v, kind):
            errs.append(f"'{key}' is missing or has the wrong type")
            return None
        return v

    if sc.get("schema_version") != SCHEMA_VERSION:
        errs.append(f"schema_version must be '{SCHEMA_VERSION}'")
    for k in ("id", "version", "title", "summary"):
        need(k, str)
    if sc.get("family") not in FAMILIES:
        errs.append(f"family must be one of {sorted(FAMILIES)}")

    params = need("parameters", dict) or {}
    for name, spec in params.items():
        if not isinstance(spec, dict) or "default" not in spec:
            errs.append(f"parameter '{name}' needs a default")
            continue
        lo, hi, d = spec.get("min", spec["default"]), spec.get("max", spec["default"]), spec["default"]
        if not (isinstance(lo, (int, float)) and isinstance(hi, (int, float)) and isinstance(d, (int, float))):
            errs.append(f"parameter '{name}': default, min and max must be numbers")
        elif not lo <= d <= hi:
            errs.append(f"parameter '{name}': default must lie between min and max")
    defaults = {k: v["default"] for k, v in params.items() if isinstance(v, dict) and "default" in v}

    def check_refs(where: str, value: Any) -> None:
        missing = references(value) - set(defaults)
        if missing:
            errs.append(f"{where} refers to unknown parameter(s): {', '.join(sorted(missing))}")
            return
        try:
            resolve(value, defaults)
        except ExprError as e:
            errs.append(f"{where}: {e}")

    world = need("world", dict) or {}
    for i, occ in enumerate(world.get("occluders", [])):
        poly = occ.get("polygon") if isinstance(occ, dict) else None
        if not (isinstance(poly, list) and len(poly) >= 3 and all(isinstance(p, list) and len(p) == 2 for p in poly)):
            errs.append(f"occluder {i} needs a polygon of at least 3 [x, y] points")
    for i, it in enumerate(world.get("intersections", [])):
        if not (isinstance(it, dict) and isinstance(it.get("center"), list) and isinstance(it.get("radius_m"), (int, float))):
            errs.append(f"intersection {i} needs center and radius_m")

    actors = need("actors", list) or []
    ids = [a.get("id") for a in actors if isinstance(a, dict)]
    if len(ids) != len(set(ids)):
        errs.append("actor ids must be unique")
    for a in actors:
        if not isinstance(a, dict):
            errs.append("each actor must be an object")
            continue
        aid = a.get("id", "?")
        if a.get("kind") not in ACTOR_KINDS:
            errs.append(f"actor '{aid}': kind must be one of {sorted(ACTOR_KINDS)}")
        route = a.get("route")
        if not (isinstance(route, list) and route and all(isinstance(p, list) and len(p) == 2 for p in route)):
            errs.append(f"actor '{aid}': route must be a list of [x, y] points")
        for key in ("radius_m", "speed", "start_time_s"):
            if key in a:
                check_refs(f"actor '{aid}' {key}", a[key])
    if not any(isinstance(a, dict) and a.get("kind") == "robot" for a in actors):
        errs.append("at least one actor must be a robot")

    for i, asr in enumerate(need("assertions", list) or []):
        where = f"assertion '{asr.get('id', i)}'" if isinstance(asr, dict) else f"assertion {i}"
        if not isinstance(asr, dict):
            errs.append(f"{where} must be an object")
            continue
        if asr.get("metric") not in METRICS:
            errs.append(f"{where}: unknown metric '{asr.get('metric')}'")
        if asr.get("op") not in OPS:
            errs.append(f"{where}: op must be one of {sorted(OPS)}")
        for actor in asr.get("actors", []):
            if actor not in ids:
                errs.append(f"{where}: unknown actor '{actor}'")
        if asr.get("op") not in {"is_false", "is_true"}:
            if "threshold" not in asr:
                errs.append(f"{where}: needs a threshold")
            else:
                check_refs(f"{where} threshold", asr["threshold"])

    mech = need("mechanism", dict) or {}
    for k in ("triggering_conditions", "first_cue", "chain", "outcome"):
        if k not in mech:
            errs.append(f"mechanism.{k} is missing")
    val = need("validation", dict) or {}
    if val.get("level") not in LEVELS:
        errs.append(f"validation.level must be one of {LEVELS}")
    ev = need("evidence", dict) or {}
    if not ev.get("sources"):
        errs.append("evidence.sources must list at least one source")
    return errs


def require_valid(sc: dict[str, Any]) -> None:
    errs = validate(sc)
    if errs:
        raise ScenarioError(f"{sc.get('id', 'scenario')}: " + "; ".join(errs))


def defaults(sc: dict[str, Any]) -> dict[str, float]:
    return {k: float(v["default"]) for k, v in sc.get("parameters", {}).items()}


def sample_params(sc: dict[str, Any], samples: int | None = None, seed: int | None = None) -> list[dict[str, float]]:
    """Parameter sets to test. 'grid' crosses each swept parameter's levels; 'random' draws uniformly."""
    spec = sc.get("sampling", {})
    method = spec.get("method", "grid")
    seed = spec.get("seed", 0) if seed is None else seed
    base = defaults(sc)
    swept = {k: v for k, v in sc.get("parameters", {}).items() if v.get("sweep")}
    if not swept:
        return [base]
    if method == "random":
        n = samples or spec.get("samples", 20)
        rng = random.Random(seed)
        out = []
        for _ in range(n):
            p = dict(base)
            for k, v in swept.items():
                p[k] = round(rng.uniform(float(v["min"]), float(v["max"])), 4)
            out.append(p)
        return out
    levels = {}
    for k, v in swept.items():
        n = int(v.get("levels", 3))
        lo, hi = float(v["min"]), float(v["max"])
        levels[k] = [lo] if n <= 1 else [round(lo + i * (hi - lo) / (n - 1), 4) for i in range(n)]
    out = []
    for combo in itertools.product(*levels.values()):
        p = dict(base)
        p.update(dict(zip(levels.keys(), combo)))
        out.append(p)
    if samples:
        out = out[:samples]
    return out
