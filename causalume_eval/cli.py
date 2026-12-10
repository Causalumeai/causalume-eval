"""Command line: causalume validate | run | evaluate."""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

from . import __version__, logs, report, runner, scenario
from .evaluate import evaluate


def _scenario_files(paths: list[str]) -> list[Path]:
    out: list[Path] = []
    for p in map(Path, paths):
        if p.is_dir():
            out.extend(sorted(q for q in p.iterdir() if q.suffix.lower() in {".json", ".yaml", ".yml"}))
        else:
            out.append(p)
    return out


def _load_json(path: str | None) -> dict:
    return json.loads(Path(path).read_text(encoding="utf-8")) if path else {}


def cmd_validate(a: argparse.Namespace) -> int:
    bad = 0
    for f in _scenario_files(a.scenarios):
        try:
            errs = scenario.validate(scenario.load(f))
        except Exception as e:  # unreadable file
            errs = [str(e)]
        if errs:
            bad += 1
            print(f"FAIL {f.name}")
            for e in errs:
                print(f"  - {e}")
        else:
            print(f"ok   {f.name}")
    return 1 if bad else 0


def _write_outputs(runs: list[dict], out: Path | None, meta: dict) -> None:
    if not out:
        return
    out.mkdir(parents=True, exist_ok=True)
    report.write_json(runs, out / "results.json", meta)
    report.write_csv(runs, out / "results.csv")
    report.write_junit(runs, out / "results.junit.xml")
    print(f"Wrote {out / 'results.json'}, results.csv and results.junit.xml")


def cmd_run(a: argparse.Namespace) -> int:
    robot = _load_json(a.robot_config)
    runs: list[dict] = []
    for f in _scenario_files(a.scenarios):
        sc = scenario.load(f)
        scenario.require_valid(sc)
        for i, params in enumerate(scenario.sample_params(sc, samples=a.samples, seed=a.seed)):
            log = runner.simulate(sc, robot, params, dt=a.dt)
            runs.append(evaluate(sc, log, params))
            if a.save_logs and a.out:
                d = Path(a.out) / "logs"
                d.mkdir(parents=True, exist_ok=True)
                logs.write_jsonl(log, d / f"{sc['id']}_{i:03d}.jsonl")
    print(report.console(runs))
    _write_outputs(runs, Path(a.out) if a.out else None, {"tool": f"causalume-eval {__version__}", "mode": "reference-simulator", "robot_config": robot.get("name", "reference")})
    return 0 if all(r["status"] == "pass" for r in runs) else 1


def cmd_evaluate(a: argparse.Namespace) -> int:
    sc = scenario.load(a.scenario)
    params = _load_json(a.params)
    log = logs.read(a.log)
    logged = log.meta.get("scenario")
    if logged and logged != sc["id"]:
        print(f"This log was recorded for scenario {logged}, not {sc['id']}. Score it against the matching scenario file.")
        return 2
    missing = [x["id"] for x in sc["actors"] if x["id"] not in log.tracks]
    if missing:
        print(f"The log has no positions for actor(s) {', '.join(missing)}. Actor ids in the log must match the scenario.")
        return 2
    if not params and log.meta.get("params"):
        params = log.meta["params"]
    result = evaluate(sc, log, params)
    print(report.console([result]))
    for row in result["assertions"]:
        print(f"  {row['id']} {row['status']:<15} value={row.get('value')} {row['op']} {row.get('threshold')}  {row['description']}")
    _write_outputs([result], Path(a.out) if a.out else None, {"tool": f"causalume-eval {__version__}", "mode": "customer-log", "log": str(a.log)})
    return 0 if result["status"] == "pass" else 1


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="causalume", description="Executable, expert-grounded failure scenarios for warehouse autonomy.")
    ap.add_argument("--version", action="version", version=f"causalume-eval {__version__}")
    sub = ap.add_subparsers(dest="command", required=True)

    v = sub.add_parser("validate", help="check scenario files")
    v.add_argument("scenarios", nargs="+", help="scenario files or folders")
    v.set_defaults(func=cmd_validate)

    r = sub.add_parser("run", help="run scenarios in the built-in reference simulator and score them")
    r.add_argument("scenarios", nargs="+")
    r.add_argument("--robot-config", help="JSON file with robot parameters (see examples/)")
    r.add_argument("--samples", type=int, help="limit the number of parameter sets per scenario")
    r.add_argument("--seed", type=int)
    r.add_argument("--dt", type=float, default=0.05, help="simulation step in seconds")
    r.add_argument("--out", help="folder for results.json, results.csv and results.junit.xml")
    r.add_argument("--save-logs", action="store_true", help="also save each run's trajectory log")
    r.set_defaults(func=cmd_run)

    e = sub.add_parser("evaluate", help="score a trajectory log from your own simulator")
    e.add_argument("scenario")
    e.add_argument("--log", required=True, help="JSON Lines or CSV trajectory log")
    e.add_argument("--params", help="JSON file with the parameter values used for this run")
    e.add_argument("--out")
    e.set_defaults(func=cmd_evaluate)

    a = ap.parse_args(argv)
    return a.func(a)


if __name__ == "__main__":
    sys.exit(main())
