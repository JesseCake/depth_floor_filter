"""A pretend MaixSense A010 on a wobbling robot, looking at a floor and boxes."""
import numpy as np

N = 50
F = 37.5
LENS = np.array([0.20, 0.0, 0.05])


def rotation(pitch, roll):
    """Robot attitude. Positive pitch is nose down."""
    cp, sp, cr, sr = np.cos(pitch), np.sin(pitch), np.cos(roll), np.sin(roll)
    return (np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
            @ np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]]))


def picture(rng, pitch=0.0, roll=0.0, boxes=(), noise=0.015, floor=True, stray=0.01, lens=LENS):
    """Return points in the robot's frame, which leans with the robot.

    Boxes are (x0, x1, y0, y1, height) on the floor, measured from the wheels.
    """
    v, u = np.mgrid[0:N, 0:N]
    c = (N - 1) / 2
    ray = np.stack([np.ones((N, N)), -(u - c) / F, -(v - c) / F], -1)  # depth 1 along x
    rot = rotation(np.radians(pitch), np.radians(roll))
    o, d = rot @ lens, ray @ rot.T
    t = np.full((N, N), np.inf)
    if floor:
        with np.errstate(divide='ignore'):
            t = np.where(d[..., 2] < 0, -o[2] / d[..., 2], np.inf)
        # A floor seen at a very shallow angle sends nothing back
        t[np.abs(d[..., 2]) / np.linalg.norm(d, axis=-1) < np.sin(np.radians(3))] = np.inf
    for x0, x1, y0, y1, h in boxes:
        lo, hi = np.array([x0, y0, 0.0]), np.array([x1, y1, h])
        with np.errstate(divide='ignore', invalid='ignore'):
            t1, t2 = (lo - o) / d, (hi - o) / d
        a, b = np.minimum(t1, t2).max(-1), np.maximum(t1, t2).min(-1)
        t = np.where((a < b) & (a > 0) & (a < t), a, t)
    edge = np.zeros((N, N), bool)
    edge[:, 1:] = np.abs(np.diff(np.where(np.isfinite(t), t, 9), axis=1)) > 0.1
    t = t + rng.normal(0, noise, t.shape)
    mix = edge & (rng.random(t.shape) < 0.5)      # edges give readings in mid-air
    t = np.where(mix, t * rng.uniform(0.7, 1.0, t.shape), t)
    t = np.where(rng.random(t.shape) < stray, rng.uniform(0.1, 2.0, t.shape), t)
    p = np.round(5.1 * np.sqrt(np.clip(t, 0, 9) * 1000))      # 8 bits, like the sensor
    t = np.where((p < 1) | (p >= 254), np.nan, (p / 5.1) ** 2 / 1000)
    return lens + ray * t[..., None]
