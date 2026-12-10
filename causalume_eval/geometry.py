"""2D geometry helpers: distances, segment intersection and line of sight past occluders."""
from __future__ import annotations

import math
from typing import Iterable, Sequence

Point = Sequence[float]
Polygon = Sequence[Point]


def dist(a: Point, b: Point) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])


def _orient(p: Point, q: Point, r: Point) -> float:
    return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])


def _on_segment(p: Point, q: Point, r: Point) -> bool:
    """r lies on segment pq, given the three points are collinear."""
    return min(p[0], q[0]) - 1e-12 <= r[0] <= max(p[0], q[0]) + 1e-12 and min(p[1], q[1]) - 1e-12 <= r[1] <= max(p[1], q[1]) + 1e-12


def segments_intersect(p1: Point, p2: Point, q1: Point, q2: Point) -> bool:
    """True if segment p1p2 touches or crosses segment q1q2."""
    d1, d2 = _orient(q1, q2, p1), _orient(q1, q2, p2)
    d3, d4 = _orient(p1, p2, q1), _orient(p1, p2, q2)
    if ((d1 > 0) != (d2 > 0)) and ((d3 > 0) != (d4 > 0)) and d1 != 0 and d2 != 0 and d3 != 0 and d4 != 0:
        return True
    eps = 1e-12
    if abs(d1) < eps and _on_segment(q1, q2, p1):
        return True
    if abs(d2) < eps and _on_segment(q1, q2, p2):
        return True
    if abs(d3) < eps and _on_segment(p1, p2, q1):
        return True
    if abs(d4) < eps and _on_segment(p1, p2, q2):
        return True
    return False


def point_in_polygon(pt: Point, poly: Polygon) -> bool:
    inside = False
    n = len(poly)
    for i in range(n):
        a, b = poly[i], poly[(i + 1) % n]
        if (a[1] > pt[1]) != (b[1] > pt[1]):
            x = a[0] + (pt[1] - a[1]) * (b[0] - a[0]) / (b[1] - a[1])
            if pt[0] < x:
                inside = not inside
    return inside


def line_of_sight(a: Point, b: Point, occluders: Iterable[Polygon]) -> bool:
    """True if nothing in `occluders` blocks the straight line from a to b."""
    for poly in occluders:
        n = len(poly)
        for i in range(n):
            if segments_intersect(a, b, poly[i], poly[(i + 1) % n]):
                return False
        if point_in_polygon(a, poly) or point_in_polygon(b, poly):
            return False
    return True


def polyline_length(points: Sequence[Point]) -> float:
    return sum(dist(points[i], points[i + 1]) for i in range(len(points) - 1))


def point_along(points: Sequence[Point], s: float) -> tuple[float, float, float]:
    """Position and heading (radians) at arc length s along a polyline (clamped to its ends)."""
    if len(points) == 1:
        return points[0][0], points[0][1], 0.0
    s = max(0.0, s)
    for i in range(len(points) - 1):
        a, b = points[i], points[i + 1]
        seg = dist(a, b)
        if s <= seg or i == len(points) - 2:
            f = 1.0 if seg == 0 else min(1.0, s / seg)
            heading = math.atan2(b[1] - a[1], b[0] - a[0])
            return a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]), heading
        s -= seg
    last, prev = points[-1], points[-2]
    return last[0], last[1], math.atan2(last[1] - prev[1], last[0] - prev[0])


def to_local(origin: Point, heading: float, pt: Point) -> tuple[float, float]:
    """Express pt in a frame at origin facing `heading`: (ahead, left)."""
    dx, dy = pt[0] - origin[0], pt[1] - origin[1]
    c, s = math.cos(heading), math.sin(heading)
    return dx * c + dy * s, -dx * s + dy * c
