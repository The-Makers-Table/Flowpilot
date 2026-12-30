"""
world.py — 2D indoor floor plans and a simulated RPLidar A1.

Coordinates are metres in the flight controller's frame: x = north, y = east,
yaw = clockwise from north.  Walls are vertical, so a floor plan is a list of
line segments.  Furniture is taller than the flight height: a 2D LiDAR flying at
1 m looks straight over a normal table.
"""

import math
from dataclasses import dataclass, field

import numpy as np

LIDAR_RANGE_M = (0.15, 8.0)     # usable RPLidar A1 range indoors
LIDAR_NOISE = 0.01              # 1 % of distance (1 sigma)
LIDAR_BEAMS = 360


def _box(x1, y1, x2, y2):
    return [(x1, y1, x2, y1), (x2, y1, x2, y2), (x2, y2, x1, y2), (x1, y2, x1, y1)]


@dataclass
class World:
    name: str
    about: str
    segments: list
    start: tuple                 # x, y, yaw_deg
    furniture: tuple = ()        # solid boxes: (x1, y1, x2, y2, height, kind)
    goal: tuple = None           # far area to reach: (x1, y1, x2, y2)
    _w: np.ndarray = field(init=False, repr=False)

    def __post_init__(self):
        self._w = np.array(
            self.segments + [s for f in self.furniture for s in _box(*f[:4])], dtype=float)

    def raycast(self, x, y, bearings_rad):
        """Distance to the nearest wall along each bearing (inf if none)."""
        dx, dy = np.cos(bearings_rad)[:, None], np.sin(bearings_rad)[:, None]
        x1, y1, x2, y2 = self._w.T
        ex, ey = x2 - x1, y2 - y1
        denom = dx * ey - dy * ex
        with np.errstate(divide="ignore", invalid="ignore"):
            t = ((x1 - x) * ey - (y1 - y) * ex) / denom
            u = ((x1 - x) * dy - (y1 - y) * dx) / denom
        t[~((t > 0) & (u >= 0) & (u <= 1))] = np.inf
        return t.min(axis=1)

    def clearance(self, x, y):
        """Distance from a point to the nearest wall."""
        x1, y1, x2, y2 = self._w.T
        ex, ey = x2 - x1, y2 - y1
        t = np.clip(((x - x1) * ex + (y - y1) * ey) / (ex**2 + ey**2), 0, 1)
        return float(np.hypot(x1 + t * ex - x, y1 + t * ey - y).min())

    def crosses_wall(self, a, b):
        """True if the straight move from a to b passes through a wall."""
        d = math.dist(a, b)
        if d < 1e-6:
            return False
        bearing = np.array([math.atan2(b[1] - a[1], b[0] - a[0])])
        return bool(self.raycast(a[0], a[1], bearing)[0] <= d)

    def scan(self, x, y, yaw_rad, rng):
        """One LiDAR revolution as (quality, angle_deg, distance_mm) rows."""
        angles = np.arange(LIDAR_BEAMS) * (360.0 / LIDAR_BEAMS)
        dist = self.raycast(x, y, yaw_rad + np.radians(angles))
        dist = dist * (1 + rng.normal(0, LIDAR_NOISE, LIDAR_BEAMS))
        ok = (dist >= LIDAR_RANGE_M[0]) & (dist <= LIDAR_RANGE_M[1])
        return np.column_stack([np.where(ok, 47, 0), angles,
                                np.where(ok, dist * 1000, 0)]).astype("<f4")


WORLDS = {w.name: w for w in [
    World("room", "Empty 6 x 5 m room", _box(0, 0, 6, 5), (1.0, 4.4, 0)),
    World("furnished", "6 x 5 m room with a cupboard against the wall and a free-standing shelf",
          _box(0, 0, 6, 5), (1.0, 4.4, 0),
          ((2.8, 4.2, 3.8, 5, 1.9, "cupboard"), (2.6, 2.0, 3.6, 2.8, 1.6, "shelf"))),
    World("corridor", "L-shaped corridor, 2 m wide",
          [(0, 0, 8, 0), (8, 0, 8, 7), (8, 7, 6, 7), (6, 7, 6, 2), (6, 2, 0, 2), (0, 2, 0, 0)],
          (1.0, 1.4, 0), goal=(6, 5, 8, 7)),
    World("two_rooms", "Two rooms joined by a 1.4 m doorway",
          _box(0, 0, 9, 5) + [(4.5, 0, 4.5, 1.8), (4.5, 3.2, 4.5, 5)],
          (1.0, 4.4, 0), goal=(7, 0, 9, 5)),
    World("narrow_door", "Two rooms joined by a normal 0.9 m door (too narrow: passes it by)",
          _box(0, 0, 9, 5) + [(4.5, 0, 4.5, 2.05), (4.5, 2.95, 4.5, 5)],
          (1.0, 4.4, 0)),
    World("dead_end", "0.9 m wide dead end (known limitation: stops, cannot turn back)",
          [(0, 0, 5, 0), (5, 0, 5, 0.9), (5, 0.9, 0, 0.9), (0, 0.9, 0, 0)],
          (1.0, 0.45, 0)),
]}
