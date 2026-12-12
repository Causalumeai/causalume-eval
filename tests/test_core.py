import json
import tempfile
import unittest
from pathlib import Path

from causalume_eval import cli, logs, runner, scenario
from causalume_eval.evaluate import evaluate
from causalume_eval.expr import ExprError, resolve
from causalume_eval.geometry import line_of_sight, point_along, segments_intersect

ROOT = Path(__file__).resolve().parents[1]
SCN = ROOT / "scenarios"
REFERENCE = json.loads((ROOT / "examples" / "robot_reference.json").read_text())
AGGRESSIVE = json.loads((ROOT / "examples" / "robot_aggressive.json").read_text())


def load(name):
    return scenario.load(SCN / f"{name}.json")


def status(result, aid):
    return next(a for a in result["assertions"] if a["id"] == aid)["status"]


class Geometry(unittest.TestCase):
    def test_segments(self):
        self.assertTrue(segments_intersect((0, 0), (2, 2), (0, 2), (2, 0)))
        self.assertFalse(segments_intersect((0, 0), (1, 0), (0, 1), (1, 1)))
        self.assertTrue(segments_intersect((0, 0), (2, 0), (1, 0), (3, 0)))  # collinear overlap

    def test_line_of_sight(self):
        wall = [[1, -1], [2, -1], [2, 1], [1, 1]]
        self.assertFalse(line_of_sight((0, 0), (3, 0), [wall]))
        self.assertTrue(line_of_sight((0, 2), (3, 2), [wall]))

    def test_point_along(self):
        x, y, _ = point_along([[0, 0], [10, 0], [10, 10]], 15)
        self.assertAlmostEqual(x, 10)
        self.assertAlmostEqual(y, 5)


class SafeExpressions(unittest.TestCase):
    def test_arithmetic(self):
        self.assertAlmostEqual(resolve("0.6 + ${a} * 2", {"a": 0.2}), 1.0)
        self.assertEqual(resolve(3, {}), 3.0)

    def test_no_code_execution(self):
        for bad in ["__import__('os').system('echo hi')", "${a}.__class__", "open('x')"]:
            with self.assertRaises((ExprError, SyntaxError)):
                resolve(bad if "$" in bad else bad + " + ${a}", {"a": 1})

    def test_unknown_parameter(self):
        with self.assertRaises(ExprError):
            resolve("${missing} + 1", {})


class Scenarios(unittest.TestCase):
    def test_all_valid(self):
        for f in SCN.glob("*.json"):
            self.assertEqual(scenario.validate(scenario.load(f)), [], f.name)

    def test_validation_catches_problems(self):
        sc = load("WH-HRI-001")
        sc["assertions"][0]["metric"] = "nonsense"
        sc["actors"][0]["speed"] = "${nope}"
        errs = scenario.validate(sc)
        self.assertTrue(any("unknown metric" in e for e in errs))
        self.assertTrue(any("unknown parameter" in e for e in errs))

    def test_sampling_sizes(self):
        self.assertEqual(len(scenario.sample_params(load("WH-HRI-001"))), 27)
        self.assertEqual(len(scenario.sample_params(load("WH-LOAD-001"))), 18)
        self.assertEqual(len(scenario.sample_params(load("WH-FLEET-001"))), 10)


class Findings(unittest.TestCase):
    """The failure mechanisms each scenario exists to expose."""

    def run_once(self, name, cfg, **overrides):
        sc = load(name)
        p = {**scenario.defaults(sc), **overrides}
        return evaluate(sc, runner.simulate(sc, cfg, p), p)

    def test_fleet_symmetric_yield_deadlocks(self):
        r = self.run_once("WH-FLEET-001", AGGRESSIVE, arrival_offset_s=0.0)
        self.assertEqual(status(r, "F3"), "fail")
        self.assertEqual(status(r, "F4"), "fail")
        self.assertEqual(self.run_once("WH-FLEET-001", REFERENCE, arrival_offset_s=0.0)["status"], "pass")

    def test_load_overhang_outside_corridor_strikes_worker(self):
        r = self.run_once("WH-LOAD-001", AGGRESSIVE, load_overhang_m=0.6)
        self.assertEqual(status(r, "L1"), "fail")
        self.assertEqual(self.run_once("WH-LOAD-001", REFERENCE, load_overhang_m=0.6)["status"], "pass")

    def test_load_braking_limit(self):
        r = self.run_once("WH-LOAD-001", {**REFERENCE, "respect_load_decel_limit": False}, load_safe_decel_mps2=0.8)
        self.assertEqual(status(r, "L3"), "fail")

    def test_cautious_robot_brakes_but_stops_too_close(self):
        """A cautious robot sees the pedestrian and brakes, but stops too close to their walking line."""
        r = self.run_once("WH-HRI-001", REFERENCE, vehicle_speed=2.0, pedestrian_speed=1.6, arrival_offset_s=1.5)
        self.assertEqual(status(r, "H2"), "fail")

    def test_safe_case_passes(self):
        r = self.run_once("WH-HRI-001", REFERENCE, vehicle_speed=1.2, pedestrian_speed=1.2, arrival_offset_s=0.0)
        self.assertEqual(r["status"], "pass")


class LogFormat(unittest.TestCase):
    def test_jsonl_round_trip_scores_identically(self):
        sc = load("WH-HRI-001")
        p = scenario.defaults(sc)
        log = runner.simulate(sc, REFERENCE, p)
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "run.jsonl"
            logs.write_jsonl(log, path)
            again = logs.read(path)
        a, b = evaluate(sc, log, p), evaluate(sc, again, p)
        self.assertEqual([x["status"] for x in a["assertions"]], [x["status"] for x in b["assertions"]])

    def test_csv_without_speed_column(self):
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "run.csv"
            path.write_text("t,actor,x,y\n0,forklift,0,0\n1,forklift,2,0\n2,forklift,4,0\n", encoding="utf-8")
            log = logs.read(path)
        self.assertAlmostEqual(log.tracks["forklift"].speed[1], 2.0)


class CommandLine(unittest.TestCase):
    def test_validate(self):
        self.assertEqual(cli.main(["validate", str(SCN)]), 0)

    def test_mismatched_log_is_refused(self):
        sc = load("WH-HRI-001")
        log = runner.simulate(sc, REFERENCE, scenario.defaults(sc))
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "run.jsonl"
            logs.write_jsonl(log, path)
            self.assertEqual(cli.main(["evaluate", str(SCN / "WH-FLEET-001.json"), "--log", str(path)]), 2)


if __name__ == "__main__":
    unittest.main()
