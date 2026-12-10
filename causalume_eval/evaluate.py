"""Score one trajectory log against a scenario's assertions."""
from __future__ import annotations

import math
from typing import Any

from .expr import resolve
from .logs import Log
from .metrics import METRICS, Context
from .scenario import defaults, require_valid

PASS, FAIL, NA, ERROR = "pass", "fail", "not_applicable", "error"


def _compare(value: Any, op: str, threshold: float | None) -> bool:
    if op == "is_false":
        return value is False
    if op == "is_true":
        return value is True
    # A tiny tolerance so values exactly at a limit are not failed by floating-point noise.
    eps = 1e-6 * max(1.0, abs(threshold or 0.0))
    if op == ">=":
        return value >= threshold - eps
    if op == "<=":
        return value <= threshold + eps
    if op == ">":
        return value > threshold
    if op == "<":
        return value < threshold
    return value == threshold


def evaluate(scenario: dict[str, Any], log: Log, params: dict[str, float] | None = None) -> dict[str, Any]:
    require_valid(scenario)
    p = {**defaults(scenario), **(params or {})}
    ctx = Context(scenario, log, p)
    results = []
    for asr in scenario["assertions"]:
        metric = METRICS[asr["metric"]]
        kwargs = {k: resolve(v, p) for k, v in asr.get("options", {}).items()}
        threshold = resolve(asr["threshold"], p) if "threshold" in asr else None
        row: dict[str, Any] = {
            "id": asr["id"],
            "description": asr.get("description", ""),
            "metric": asr["metric"],
            "actors": asr.get("actors", []),
            "op": asr["op"],
            "threshold": threshold,
        }
        try:
            value = metric(ctx, *asr.get("actors", []), **kwargs)
            row["value"] = None if value is None else (value if isinstance(value, bool) else (round(value, 4) if math.isfinite(value) else "infinite"))
            if value is None:
                row["status"] = NA
            else:
                row["status"] = PASS if _compare(value, asr["op"], threshold) else FAIL
        except Exception as e:  # a broken log should be reported, not crash a whole suite
            row["value"], row["status"], row["error"] = None, ERROR, str(e)
        results.append(row)
    statuses = [r["status"] for r in results]
    overall = ERROR if ERROR in statuses else (FAIL if FAIL in statuses else PASS)
    return {"scenario": scenario["id"], "scenario_version": scenario["version"], "params": p, "status": overall, "assertions": results}
