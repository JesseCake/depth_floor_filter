import numpy as np

from depth_floor_filter.votes import VoteGrid


def floor_points(rng, n=3000):
    return np.c_[rng.uniform(0.2, 1.5, n), rng.uniform(-0.6, 0.6, n)]


def test_still_object_kept_and_noise_dropped():
    rng = np.random.default_rng(1)
    grid = VoteGrid()
    for i in range(30):
        # the robot drives forwards 1 cm per picture, so the room shifts in its view
        room = floor_points(rng) + [0.01 * i, 0]
        obj = np.c_[rng.uniform(0.80, 0.84, 200), rng.uniform(-0.1, 0.1, 200)]  # hides the floor behind
        xy = np.r_[room, obj]
        cand = np.r_[rng.random(len(room)) < 0.03, np.ones(len(obj), bool)]  # 3% noise
        out = grid.update(xy, cand)
        if i >= 4:
            assert out[len(room):].mean() > 0.9, i
            assert out[:len(room)].sum() <= 3, (i, out[:len(room)].sum())


def test_error_fixed_to_the_sensor_is_dropped_when_moving():
    rng = np.random.default_rng(2)
    grid = VoteGrid()
    fixed = np.c_[np.linspace(0.4, 1.2, 30), np.linspace(-0.3, 0.3, 30)]  # same pixels each time
    for i in range(20):
        xy = np.r_[floor_points(rng), fixed] + [0.03 * i, 0]  # 3 cm per picture
        cand = np.r_[np.zeros(3000, bool), np.ones(30, bool)]
        out = grid.update(xy, cand)
    assert out.sum() == 0


def test_needs_enough_pictures_first():
    grid = VoteGrid(window=5, needed=4)
    xy = np.array([[1.0, 0.0]])
    got = [bool(grid.update(xy, np.array([True]))[0]) for _ in range(5)]
    assert got == [False, False, False, True, True]


def test_pictures_that_miss_the_cell_dont_count_against_it():
    grid = VoteGrid(window=5, needed=4)
    obj, other = np.array([[1.0, 0.0]]), np.array([[0.5, 0.5]])
    for i in range(10):
        if i % 2:  # the object is out of view every other picture
            grid.update(other, np.array([False]))
        else:
            out = grid.update(obj, np.array([True]))
    assert out[0]


def test_seeing_the_cell_free_takes_votes_away():
    grid = VoteGrid(window=5, needed=4)
    xy = np.array([[1.0, 0.0]])
    for _ in range(5):
        grid.update(xy, np.array([True]))
    for _ in range(2):
        grid.update(xy, np.array([False]))
    assert not grid.update(xy, np.array([True]))[0]  # only 3 of the last 5


def test_forgets_cells_long_out_of_view():
    grid = VoteGrid(forget=10)
    grid.update(np.array([[1.0, 0.0]]), np.array([True]))
    for _ in range(12):
        grid.update(np.array([[5.0, 5.0]]), np.array([False]))
    assert len(grid.keys) == 1
