import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(__file__))
from depth_floor_filter.floor import analyse, Settings  # noqa: E402
from simulator import picture  # noqa: E402

RUNS = 60


def run(boxes=(), tilt=3.0, **kw):
    rng = np.random.default_rng(7)
    out = []
    for _ in range(RUNS):
        pitch, roll = rng.uniform(-tilt, tilt, 2)
        out.append((pitch, roll, analyse(picture(rng, pitch, roll, boxes, **kw), Settings(), rng)))
    return out


def seen(results):
    return np.mean([r.obstacle.any() for _, _, r in results])


@pytest.mark.parametrize('tilt', [0.0, 3.0, 5.0])
def test_empty_floor(tilt):
    results = run(tilt=tilt)
    assert seen(results) <= 0.02
    assert np.mean([r.floor is not None for *_, r in results]) > 0.95
    for pitch, roll, r in results:
        if r.floor:
            assert abs(np.degrees(np.arctan(r.floor.a)) - pitch) < 1.0
            assert abs(np.degrees(np.arctan(r.floor.b)) + roll) < 1.0


@pytest.mark.parametrize('ahead,height', [(0.1, 0.10), (0.3, 0.04), (0.3, 0.05), (0.6, 0.05),
                                          (1.0, 0.10)])
def test_sees_boxes(ahead, height):
    x = 0.2 + ahead
    assert seen(run([(x, x + 0.2, -0.1, 0.1, height)])) > 0.95


def test_sees_chair_leg():
    assert seen(run([(0.7, 0.73, -0.015, 0.015, 0.4)])) == 1


@pytest.mark.parametrize('ahead', [0.15, 0.4, 0.8])
def test_wall_is_not_floor(ahead):
    for *_, r in run([(0.2 + ahead, 3, -2, 2, 1)]):
        assert r.obstacle.sum() > 200


def test_ignores_thin_mat():
    assert seen(run([(0.5, 2, -2, 2, 0.01)])) <= 0.02


def test_nothing_visible():
    r = analyse(np.full((50, 50, 3), np.nan), Settings(), np.random.default_rng(0))
    assert r.floor is None and not r.obstacle.any() and not r.usable.any()
