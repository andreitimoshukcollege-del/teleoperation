"""A made-up simulation: where it would say a thing went, right, roughly or wrongly. For tests and trials of the live scan only."""
import numpy as np

KINDS = ("right", "poor", "end", "neighbour", "old")
RIGHT_M, RIGHT_DEG, POOR_M = 0.007, 5.0, 0.116      # pushed on the table; knocked off a stack: measured with the arm in the simulator


def about(R, c, to):
    """Turned by R about the point c, which ends up at ``to``."""
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, to - R @ c
    return T


def yaw(deg):
    a = np.radians(deg)
    return np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1.0]])


def guess(kind, rng, T_true, V, others):
    """A 4x4 as in ``Part.T``. T_true: how the thing really moved; V: its corners in the scan; others: (n, 3) the other things' middles now."""
    from teleop_recon.live.place import _down, _rests
    if kind == "old":
        return np.eye(4)
    c = (V.min(0) + V.max(0)) / 2
    R, mid = T_true[:3, :3], T_true[:3, :3] @ c + T_true[:3, 3]
    a = rng.uniform(0, 2 * np.pi)
    way = np.array([np.cos(a), np.sin(a), 0])
    if kind == "right":
        return about(yaw(rng.uniform(-RIGHT_DEG, RIGHT_DEG)) @ R, c, mid + rng.uniform(0, RIGHT_M) * way)
    if kind == "end":
        return about(yaw(180) @ R, c, mid)
    if kind == "neighbour":
        near = np.asarray(others)[np.linalg.norm(np.asarray(others) - mid, axis=1).argmin()]
        return about(R, c, np.r_[near[:2], mid[2]])
    assert kind == "poor", kind
    sides = np.concatenate([np.eye(3)[None], _down(_rests(V - c), np.array([0, 0, 1.0]))])
    T = about(yaw(rng.uniform(0, 360)) @ sides[rng.integers(len(sides))], c, mid + rng.uniform(0, POOR_M) * way)
    low = lambda M: (V @ M[2, :3]).min() + M[2, 3]
    T[2, 3] += low(T_true) - low(T)                                 # on what it really lies on
    return T
