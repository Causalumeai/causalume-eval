"""The trajectory log format any simulator can export, plus reading and writing it.

JSON Lines (one object per line), two kinds of record:

  {"t": 1.25, "actor": "robot", "x": 3.1, "y": 0.0, "speed": 1.8, "heading_deg": 0}
  {"t": 1.30, "event": "protective_stop", "actor": "robot", "target": "ped"}

CSV works too, with columns t, actor, x, y, speed, heading_deg and optional event, target.
Known events: detection, protective_stop, resume, goal_reached. Unknown events are kept.
"""
from __future__ import annotations

import bisect
import csv
import json
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Iterable


@dataclass
class Track:
    t: list[float] = field(default_factory=list)
    x: list[float] = field(default_factory=list)
    y: list[float] = field(default_factory=list)
    speed: list[float] = field(default_factory=list)

    def at(self, t: float) -> tuple[float, float]:
        """Position at time t, linearly interpolated and clamped to the ends of the track."""
        if not self.t:
            raise ValueError("empty track")
        if t <= self.t[0]:
            return self.x[0], self.y[0]
        if t >= self.t[-1]:
            return self.x[-1], self.y[-1]
        i = bisect.bisect_right(self.t, t)
        t0, t1 = self.t[i - 1], self.t[i]
        f = 0.0 if t1 == t0 else (t - t0) / (t1 - t0)
        return self.x[i - 1] + f * (self.x[i] - self.x[i - 1]), self.y[i - 1] + f * (self.y[i] - self.y[i - 1])


@dataclass
class Log:
    tracks: dict[str, Track] = field(default_factory=dict)
    events: list[dict[str, Any]] = field(default_factory=list)
    meta: dict[str, Any] = field(default_factory=dict)

    def add_state(self, t: float, actor: str, x: float, y: float, speed: float) -> None:
        tr = self.tracks.setdefault(actor, Track())
        tr.t.append(t)
        tr.x.append(x)
        tr.y.append(y)
        tr.speed.append(speed)

    def add_event(self, t: float, event: str, actor: str, target: str | None = None) -> None:
        e: dict[str, Any] = {"t": t, "event": event, "actor": actor}
        if target:
            e["target"] = target
        self.events.append(e)

    def first_event(self, event: str, actor: str, target: str | None = None, after: float = float("-inf")) -> float | None:
        for e in sorted(self.events, key=lambda e: e["t"]):
            if e["event"] == event and e["actor"] == actor and e["t"] >= after and (target is None or e.get("target") in (None, target)):
                return float(e["t"])
        return None

    def times(self) -> list[float]:
        return sorted({t for tr in self.tracks.values() for t in tr.t})

    def records(self) -> Iterable[dict[str, Any]]:
        rows: list[dict[str, Any]] = []
        for actor, tr in self.tracks.items():
            for i in range(len(tr.t)):
                rows.append({"t": round(tr.t[i], 4), "actor": actor, "x": round(tr.x[i], 4), "y": round(tr.y[i], 4), "speed": round(tr.speed[i], 4)})
        rows.extend({**e, "t": round(e["t"], 4)} for e in self.events)
        return sorted(rows, key=lambda r: (r["t"], "event" in r, r["actor"]))


def write_jsonl(log: Log, path: str | Path) -> None:
    with open(path, "w", encoding="utf-8") as f:
        if log.meta:
            f.write(json.dumps({"meta": log.meta}) + "\n")
        for r in log.records():
            f.write(json.dumps(r) + "\n")


def _ingest(log: Log, r: dict[str, Any]) -> None:
    if "meta" in r and len(r) == 1:
        log.meta.update(r["meta"])
        return
    t = float(r["t"])
    if r.get("event"):
        log.add_event(t, str(r["event"]), str(r["actor"]), str(r["target"]) if r.get("target") else None)
    else:
        speed = r.get("speed")
        log.add_state(t, str(r["actor"]), float(r["x"]), float(r["y"]), float(speed) if speed not in (None, "") else float("nan"))


def read(path: str | Path) -> Log:
    p = Path(path)
    log = Log()
    if p.suffix.lower() == ".csv":
        with open(p, newline="", encoding="utf-8") as f:
            for r in csv.DictReader(f):
                _ingest(log, {k: v for k, v in r.items() if v not in (None, "")})
    else:
        for n, line in enumerate(p.read_text(encoding="utf-8").splitlines(), 1):
            if line.strip():
                try:
                    _ingest(log, json.loads(line))
                except (KeyError, ValueError) as e:
                    raise ValueError(f"{p.name} line {n}: {e}") from e
    for tr in log.tracks.values():
        order = sorted(range(len(tr.t)), key=tr.t.__getitem__)
        tr.t, tr.x, tr.y, tr.speed = ([seq[i] for i in order] for seq in (tr.t, tr.x, tr.y, tr.speed))
        # Fill missing speeds from positions, so logs without a speed column still work.
        for i in range(len(tr.t)):
            if tr.speed[i] != tr.speed[i]:  # NaN
                j = i - 1 if i > 0 else i + 1
                if 0 <= j < len(tr.t) and tr.t[j] != tr.t[i]:
                    dx, dy = tr.x[i] - tr.x[j], tr.y[i] - tr.y[j]
                    tr.speed[i] = (dx * dx + dy * dy) ** 0.5 / abs(tr.t[i] - tr.t[j])
                else:
                    tr.speed[i] = 0.0
    return log
