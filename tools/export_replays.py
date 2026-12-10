"""Export compact replay files (one passing and one failing run per scenario) for the
web viewer used by reviewers. Usage: python tools/export_replays.py OUT_DIR"""
from __future__ import annotations

import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from causalume_eval import scenario as sc_mod  # noqa: E402
from causalume_eval.evaluate import evaluate  # noqa: E402
from causalume_eval.expr import resolve  # noqa: E402
from causalume_eval.runner import simulate  # noqa: E402

CONFIGS = {
    "cautious": json.loads((ROOT / "examples/robot_reference.json").read_text()),
    "weak": json.loads((ROOT / "examples/robot_aggressive.json").read_text()),
}
# (scenario, config for the passing run, config for the failing run, preferred failing metric)
PICKS = [
    ("WH-HRI-001", "cautious", "cautious", "collision"),
    ("WH-LOAD-001", "cautious", "weak", "collision"),
    ("WH-FLEET-001", "cautious", "weak", "deadlock_duration_s"),
]
STEP = 0.1


def pick(sc: dict, cfg: str, want_fail: bool, metric: str | None):
    best = None
    for params in sc_mod.sample_params(sc):
        log = simulate(sc, CONFIGS[cfg], params)
        res = evaluate(sc, log, params)
        failing = [a for a in res["assertions"] if a["status"] == "fail"]
        if want_fail and failing:
            if metric and any(a["metric"] == metric for a in failing):
                return params, log, res
            best = best or (params, log, res)
        if not want_fail and res["status"] == "pass":
            return params, log, res
    return best


def run_payload(sc: dict, cfg: str, params: dict, log, res: dict) -> dict:
    end = max(log.times())
    n = int(end / STEP) + 1
    tracks = {}
    for actor, tr in log.tracks.items():
        pts = [tr.at(i * STEP) for i in range(n)]
        tracks[actor] = [[round(x, 2), round(y, 2)] for x, y in pts]
    return {
        "setup": cfg,
        "params": {k: round(v, 3) for k, v in params.items()},
        "step_s": STEP,
        "tracks": tracks,
        "radius_m": {a["id"]: round(float(resolve(a.get("radius_m", 0.3), params)), 3) for a in sc["actors"]},
        "events": [{"t": round(e["t"], 2), "type": e["event"], "actor": e.get("actor")} for e in log.events],
        "status": res["status"],
        "assertions": [
            {"id": a["id"], "metric": a["metric"], "status": a["status"], "value": a.get("value"), "description": a.get("description", "")}
            for a in res["assertions"]
        ],
    }


def main(out: Path) -> None:
    out.mkdir(parents=True, exist_ok=True)
    for sid, pass_cfg, fail_cfg, metric in PICKS:
        sc = sc_mod.load(ROOT / "scenarios" / f"{sid}.json")
        sc_mod.require_valid(sc)
        runs = []
        for cfg, want_fail in ((pass_cfg, False), (fail_cfg, True)):
            got = pick(sc, cfg, want_fail, metric if want_fail else None)
            if not got:
                raise SystemExit(f"{sid}: no {'failing' if want_fail else 'passing'} run with {cfg}")
            runs.append(run_payload(sc, cfg, *got))
        payload = {
            "id": sc["id"],
            "version": sc["version"],
            "title": sc["title"],
            "summary": sc.get("summary", ""),
            "mechanism": sc["mechanism"],
            "world": {"occluders": sc["world"].get("occluders", []), "intersections": sc["world"].get("intersections", [])},
            "actors": [{"id": a["id"], "kind": a["kind"], "description": a.get("description", "")} for a in sc["actors"]],
            "parameters": {k: {kk: v.get(kk) for kk in ("description", "unit", "min", "max")} for k, v in sc["parameters"].items()},
            "validation_level": sc["validation"]["level"],
            "runs": runs,
        }
        (out / f"{sid}.json").write_text(json.dumps(payload, separators=(",", ":")), encoding="utf-8")
        print(sid, [(r["setup"], r["status"], [a["id"] for a in r["assertions"] if a["status"] == "fail"]) for r in runs])


if __name__ == "__main__":
    main(Path(sys.argv[1]))
