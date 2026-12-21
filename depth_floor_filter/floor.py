"""Find the floor in a depth picture and pick out what stands above it.

Plain numpy, no ROS. Points are an (rows, cols, 3) array in metres in the
robot's frame: x forward, y left, z up. Missing readings are NaN.
"""
from dataclasses import dataclass
from typing import Optional

import numpy as np


@dataclass
class Settings:
    floor_z: float = 0.0           # normal height of the floor in the robot's frame
    obstacle_height: float = 0.03  # anything further than this above the floor is an obstacle
    max_height: float = 0.5        # ignore things the robot fits under
    max_range: float = 1.5         # ignore anything further away than this
    max_tilt_deg: float = 6.0      # most the robot leans, plus any error in the mounting angle
    max_offset: float = 0.02       # most the floor height can be out, below the robot's origin
    fit_range: float = 1.0         # look for the floor within this distance
    fit_tolerance: float = 0.012   # how closely points must follow the floor surface
    min_points: int = 60           # floor points needed to trust the fit
    min_length: float = 0.15       # ... and how far they must stretch, forwards
    min_width: float = 0.10        # ... and sideways
    unseen_tilt_deg: float = 1.0   # extra allowance per metre beyond the floor that was seen
    fallback_tilt_deg: float = 3.0  # allowance per metre when no floor was found
    min_neighbours: int = 2        # an obstacle point needs this many beside it


@dataclass
class Floor:
    """The surface z = a*x + b*y + c, seen out to the distance reach."""

    a: float
    b: float
    c: float
    reach: float

    def height(self, p):
        return p[..., 2] - (self.a * p[..., 0] + self.b * p[..., 1] + self.c)


@dataclass
class Result:
    floor: Optional[Floor]   # None if no floor could be trusted
    height: np.ndarray       # height of each point above the floor
    obstacle: np.ndarray     # which points are obstacles
    usable: np.ndarray       # which points had a reading in range


def find_floor(points, s, rng):
    """Fit the floor to an (n, 3) list of points, or return None."""
    r = np.hypot(points[:, 0], points[:, 1])
    slope = np.tan(np.radians(s.max_tilt_deg))
    z = points[:, 2] - s.floor_z
    near = (r < s.fit_range) & (np.abs(z) < s.max_offset + s.fit_tolerance + slope * r)
    p, r = points[near], r[near]
    if len(p) < s.min_points:
        return None

    # Try surfaces through random sets of three points
    tri = p[rng.integers(0, len(p), (150, 3))]
    m = np.concatenate([tri[..., :2], np.ones((len(tri), 3, 1))], axis=2)
    ok = np.abs(np.linalg.det(m)) > 1e-3   # not all in a line
    if not ok.any():
        return None
    planes = np.linalg.solve(m[ok], tri[ok][..., 2:3])[..., 0]
    planes = planes[_plausible(planes, s, slope)]
    if not len(planes):
        return None
    h = p[:, 2] - (planes[:, :2] @ p[:, :2].T + planes[:, 2:3])
    best = planes[np.argmax((np.abs(h) < s.fit_tolerance).sum(1))]

    # Tidy up using every point that agrees
    a = np.c_[p[:, :2], np.ones(len(p))]
    for _ in range(3):
        on = np.abs(p[:, 2] - a @ best) < s.fit_tolerance
        if on.sum() < s.min_points:
            return None
        best = np.linalg.lstsq(a[on], p[on, 2], rcond=None)[0]
    h = p[:, 2] - a @ best
    on = np.abs(h) < s.fit_tolerance
    if on.sum() < s.min_points or not _plausible(best[None], s, slope)[0]:
        return None
    x = np.percentile(p[on, 0], [5, 95])
    y = np.percentile(p[on, 1], [5, 95])
    if x[1] - x[0] < s.min_length or y[1] - y[0] < s.min_width:
        return None
    # Nothing should be under the floor. If a lot is, this is the top of something.
    if (h < -2 * s.fit_tolerance).sum() > 0.1 * on.sum():
        return None
    return Floor(*map(float, best), reach=float(np.percentile(r[on], 95)))


def _plausible(planes, s, slope):
    return ((np.hypot(planes[:, 0], planes[:, 1]) < slope)
            & (np.abs(planes[:, 2] - s.floor_z) < s.max_offset))


def _drop_specks(obstacle, dist, needed):
    """Remove obstacle points without enough neighbours at a similar distance."""
    rows, cols = obstacle.shape
    ob = np.pad(obstacle, 1)
    d = np.pad(np.where(obstacle, dist, np.inf), 1, constant_values=np.inf)
    count = np.zeros((rows, cols), int)
    allowed = 0.04 + 0.05 * np.where(obstacle, dist, 0)
    here = np.where(obstacle, dist, 0)
    for dy in (-1, 0, 1):
        for dx in (-1, 0, 1):
            if dx or dy:
                w = (slice(1 + dy, 1 + dy + rows), slice(1 + dx, 1 + dx + cols))
                count += ob[w] & (np.abs(d[w] - here) < allowed)
    return obstacle & (count >= needed)


def analyse(points, s, rng):
    """Split a picture into floor and obstacles."""
    dist = np.hypot(points[..., 0], points[..., 1])
    usable = np.isfinite(points).all(-1) & (np.nan_to_num(dist, nan=np.inf) < s.max_range)
    floor = find_floor(points[usable], s, rng)
    if floor:
        beyond = np.maximum(dist - floor.reach, 0)
        limit = s.obstacle_height + np.tan(np.radians(s.unseen_tilt_deg)) * beyond
        height = floor.height(points)
    else:
        limit = s.obstacle_height + np.tan(np.radians(s.fallback_tilt_deg)) * dist
        height = points[..., 2] - s.floor_z
    with np.errstate(invalid='ignore'):
        obstacle = usable & (height > limit) & (height < s.max_height)
    return Result(floor, height, _drop_specks(obstacle, dist, s.min_neighbours), usable)
