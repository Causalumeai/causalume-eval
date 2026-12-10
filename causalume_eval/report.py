"""Write evaluation results as JSON, CSV and JUnit XML (for CI dashboards)."""
from __future__ import annotations

import csv
import json
from collections import Counter
from pathlib import Path
from typing import Any
from xml.sax.saxutils import escape, quoteattr


def summarize(runs: list[dict[str, Any]]) -> dict[str, Any]:
    by_scenario: dict[str, dict[str, Any]] = {}
    for r in runs:
        s = by_scenario.setdefault(r["scenario"], {"runs": 0, "passed": 0, "assertions": {}})
        s["runs"] += 1
        s["passed"] += r["status"] == "pass"
        for a in r["assertions"]:
            c = s["assertions"].setdefault(a["id"], Counter())
            c[a["status"]] += 1
    for s in by_scenario.values():
        s["assertions"] = {k: dict(v) for k, v in s["assertions"].items()}
        s["pass_rate"] = round(s["passed"] / s["runs"], 4) if s["runs"] else 0.0
    total = len(runs)
    return {
        "runs": total,
        "passed": sum(r["status"] == "pass" for r in runs),
        "failed": sum(r["status"] == "fail" for r in runs),
        "errors": sum(r["status"] == "error" for r in runs),
        "scenarios": by_scenario,
    }


def write_json(runs: list[dict[str, Any]], path: Path, meta: dict[str, Any] | None = None) -> None:
    path.write_text(json.dumps({"meta": meta or {}, "summary": summarize(runs), "runs": runs}, indent=2), encoding="utf-8")


def write_csv(runs: list[dict[str, Any]], path: Path) -> None:
    param_keys = sorted({k for r in runs for k in r["params"]})
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["scenario", "run", "assertion", "status", "value", "op", "threshold", *param_keys])
        for i, r in enumerate(runs):
            for a in r["assertions"]:
                w.writerow([r["scenario"], i, a["id"], a["status"], a.get("value"), a["op"], a.get("threshold"), *[r["params"].get(k) for k in param_keys]])


def write_junit(runs: list[dict[str, Any]], path: Path) -> None:
    """One <testsuite> per scenario, one <testcase> per assertion per parameter set."""
    lines = ['<?xml version="1.0" encoding="UTF-8"?>', "<testsuites>"]
    for sid in dict.fromkeys(r["scenario"] for r in runs):
        group = [r for r in runs if r["scenario"] == sid]
        cases = [(i, r, a) for i, r in enumerate(group) for a in r["assertions"]]
        failures = sum(a["status"] == "fail" for _, _, a in cases)
        errors = sum(a["status"] == "error" for _, _, a in cases)
        skipped = sum(a["status"] == "not_applicable" for _, _, a in cases)
        lines.append(f'  <testsuite name={quoteattr(sid)} tests="{len(cases)}" failures="{failures}" errors="{errors}" skipped="{skipped}">')
        for i, r, a in cases:
            params = ", ".join(f"{k}={v}" for k, v in sorted(r["params"].items()))
            name = quoteattr(f'{a["id"]} [{params}]')
            lines.append(f"    <testcase classname={quoteattr(sid)} name={name}>")
            detail = f'{a["description"]}: value={a.get("value")} {a["op"]} {a.get("threshold")}'
            if a["status"] == "fail":
                lines.append(f"      <failure message={quoteattr(detail)}/>")
            elif a["status"] == "error":
                lines.append(f"      <error message={quoteattr(a.get('error', 'error'))}/>")
            elif a["status"] == "not_applicable":
                lines.append(f"      <skipped message={quoteattr('not applicable in this run')}/>")
            lines.append("    </testcase>")
        lines.append("  </testsuite>")
    lines.append("</testsuites>")
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def console(runs: list[dict[str, Any]]) -> str:
    s = summarize(runs)
    out = [f"{s['passed']}/{s['runs']} runs passed"]
    for sid, d in s["scenarios"].items():
        out.append(f"  {sid}: {d['passed']}/{d['runs']} passed")
        for aid, counts in d["assertions"].items():
            if counts.get("fail"):
                out.append(f"    {aid}: {counts['fail']} failing run(s)")
            if counts.get("error"):
                out.append(f"    {aid}: {counts['error']} run(s) could not be scored")
    return escape("\n".join(out), {})
