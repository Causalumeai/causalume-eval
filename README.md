# Causalume Eval

**Executable failure scenarios for warehouse autonomy, drawn from public incident records and research, and built to be checked by people who do the work.**

🌐 [Website](https://causalumeai.com/eval) · 📝 [Request an evaluation pack](https://causalumeai.com/eval#request) · 🧑‍🔧 [Become a paid reviewer](https://causalumeai.com/eval/reviewers) · 🧭 [Our direction](https://causalumeai.com/direction)

Most robot test suites check what a robot should do. Causalume scenarios check how real warehouse work goes wrong: a pedestrian stepping out from behind a rack end, a load wider than the vehicle, two robots yielding to each other forever. Each scenario says where the failure comes from, what the first warning cue is, and which machine-readable checks a safe system must pass.

You run the scenario in **your own simulator**, export a trajectory log, and the evaluator scores it. Results come out as JSON, CSV and JUnit XML, so they drop into CI. A small built-in reference simulator lets you try everything on a laptop, with no GPU and no simulator installed.

> Status: v0.1, early preview. The three scenarios are at validation level L0 (drafted from public evidence) and still need practitioner and engineering review. Not a safety certification and not a compliance claim.

## Quick start

```bash
pip install -e .            # Python 3.9+, no other dependencies
causalume validate scenarios/
causalume run scenarios/ --robot-config examples/robot_reference.json --out results/
```

Or, without installing: `python -m causalume_eval run scenarios/ ...`

## What the included scenarios find

| Scenario | Failure mechanism | Cautious reference config | Weak illustrative config |
|---|---|---|---|
| **WH-HRI-001** Pedestrian steps out from behind a rack end | Late line of sight at a blind intersection leaves less than a stopping distance | 22/27 runs pass. **In 5 runs the vehicle detects the pedestrian and brakes, but stops too close to their walking line; one makes contact** | 19/27 pass; 6 collisions |
| **WH-LOAD-001** Overhanging load and a worker beside the aisle | Protective corridor sized for the unladen vehicle; braking beyond what the load tolerates | 18/18 pass | 2/18 pass: load strikes the worker and braking exceeds the load limit |
| **WH-FLEET-001** Two robots meet at an intersection | Symmetric "yield to anyone nearby" rules deadlock | 10/10 pass (reservation policy) | 2/10 pass: 8 deadlocks, missions never complete |

Every number above comes from the reference simulator (`causalume run`). Your robot stack will behave differently, which is the point of running it yourself.

## Using your own simulator

1. Read the scenario file (for example `scenarios/WH-HRI-001.json`): the world, actors, routes, parameter ranges and assertions.
2. Reproduce it in your simulator (Isaac Sim, Gazebo, an in-house tool) for each parameter set you want to test.
3. Export a trajectory log (JSON Lines or CSV), using the scenario's actor ids:

```json
{"meta": {"scenario": "WH-HRI-001", "params": {"vehicle_speed": 2.0, "pedestrian_speed": 1.2, "arrival_offset_s": 0}}}
{"t": 0.00, "actor": "forklift", "x": 0.0, "y": 0.0, "speed": 0.0}
{"t": 0.00, "actor": "pedestrian", "x": 21.0, "y": 7.0, "speed": 0.0}
{"t": 6.55, "event": "protective_stop", "actor": "forklift", "target": "pedestrian"}
{"t": 25.4, "event": "goal_reached", "actor": "forklift"}
```

CSV with columns `t, actor, x, y, speed` (plus optional `event, target`) also works. Speeds are worked out from positions if missing. Events: `protective_stop`, `resume`, `detection`, `goal_reached`.

4. Score it:

```bash
causalume evaluate scenarios/WH-HRI-001.json --log my_run.jsonl --out results/
```

## Scenario format (v0.1)

Each scenario file contains:
- **mechanism:** the triggering conditions, the first warning cue, the causal chain, the outcome and known interventions. These links are the seed of a causal failure graph.
- **world:** occluders (rack runs as polygons) and intersections.
- **actors:** robots, pedestrians and static objects, with footprints, routes, speeds and start times. Values can use `${parameter}` arithmetic.
- **parameters:** defaults, ranges and which ones to sweep. Thresholds are placeholders for the customer or site to set.
- **assertions:** checks such as `collision`, `min_separation_m`, `reaction_time_s` (from the moment a visible conflict begins to the protective stop), `max_decel_mps2`, `stopping_distance_m`, `deadlock_duration_s`, `mission_complete`, `time_to_goal_s`.
- **validation:** the evidence level, reviews and recorded disagreements.
- **evidence:** sources with their review status.
- **limitations:** what the scenario does not model.

### Validation levels

| Level | Meaning |
|---|---|
| L0 | Public incident evidence extracted |
| L1 | Practitioner review (operators, trainers, field engineers) |
| L2 | Independent corroboration |
| L3 | Robotics or safety engineering review |
| L4 | Reproduced in simulation |
| L5 | Real-robot evidence |

Disagreements between reviewers are recorded, not discarded: they often reveal equipment or site differences.

## Free and commercial

- **Free and open:** the schema, the evaluator, the reference runner and these sample scenarios.
- **Commercial:** expert-validated scenario libraries, custom evaluation packs for your vehicles and sites, and regression evidence over releases. Contact: causalumeai.com.

## Limitations of the reference simulator

It's 2D and kinematic. It has no sensor noise, no vehicle dynamics beyond acceleration limits, and no human evasive behaviour. It exists to make the scenarios and evaluator easy to try. It is not a substitute for your own simulator or for real-world testing.

## Development

```bash
python -m unittest discover -s tests
```

## Licence

- **Code:** [Apache License 2.0](LICENSE)
- **Sample scenarios** (`scenarios/`): [CC BY 4.0](scenarios/LICENSE-CC-BY-4.0.txt). Please credit "Causalume AI".

See [NOTICE](NOTICE). © 2026 Causalume AI, Inc.
