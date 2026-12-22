"""Keep only obstacles that stay put in the room from picture to picture.

Each picture votes into a grid fixed to the room (the odometry frame), so a
real object lands in the same cell even while the robot moves. Noise lands
somewhere new each time, and so does any error that is tied to the sensor's
pixels rather than to the floor.
"""
import numpy as np

_BITS = np.array([bin(i).count('1') for i in range(1 << 16)], np.uint8)


class VoteGrid:
    def __init__(self, cell=0.02, window=5, needed=4, share=0.5, forget=45):
        if not 1 <= needed <= window <= 16:
            raise ValueError('need 1 <= vote_needed <= vote_window <= 16')
        self.cell, self.needed, self.share, self.forget = cell, needed, share, forget
        self.mask = (1 << window) - 1
        self.picture = 0
        self.keys = np.zeros(0, np.int64)    # sorted cell ids
        self.bits = np.zeros(0, np.uint16)   # a bit per picture that saw the cell, newest lowest
        self.last = np.zeros(0, np.int64)    # last picture that saw the cell

    def _key(self, xy):
        i = np.floor(xy / self.cell).astype(np.int64) + (1 << 30)
        return (i[:, 0] << 31) | i[:, 1]

    def update(self, xy, candidate):
        """Vote with one picture.

        xy: (n, 2) positions in the room of every point the picture saw.
        candidate: which of them look like obstacles in this picture alone.
        A cell counts as an obstacle in a picture when at least `share` of
        that picture's points in it are candidates, which averages out noise
        within the cell. Returns which points are candidates in cells that
        were obstacles in at least `needed` of the last pictures that saw them.
        """
        self.picture += 1
        key = self._key(xy)
        seen, inverse, count = np.unique(key, return_inverse=True, return_counts=True)
        hit = np.bincount(inverse, weights=candidate, minlength=len(seen)) >= self.share * count

        keys = np.union1d(self.keys, seen)
        bits = np.zeros(len(keys), np.uint16)
        last = np.zeros(len(keys), np.int64)
        old = np.searchsorted(keys, self.keys)
        bits[old], last[old] = self.bits, self.last
        now = np.searchsorted(keys, seen)
        bits[now] = ((bits[now].astype(np.uint32) << 1 | hit) & self.mask).astype(np.uint16)
        last[now] = self.picture

        keep = self.picture - last <= self.forget   # forget cells long out of view
        self.keys, self.bits, self.last = keys[keep], bits[keep], last[keep]

        out = np.zeros(len(key), bool)
        where = np.searchsorted(self.keys, key[candidate])
        out[candidate] = _BITS[self.bits[where]] >= self.needed
        return out
