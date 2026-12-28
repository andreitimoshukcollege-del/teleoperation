"""How far two fixed cameras' COLOUR poses are apart, measured from the still scene both see: all six numbers.

The calibration fits each fixed camera to the arm on its own, so nothing ties the two together (2026-12-20: 4.1-4.5
degrees and 27-33 mm apart by three ChArUco boards, mostly tilt). Here the pictures do it. The cameras look at the scene
from up to 90 degrees apart, too far for features on the raw pictures, but each has depth:

1. warp: each camera's picture is drawn into the other's view through that view's depth. What is left between the
   drawn and the real picture is a small shift, on any surface, level or not.
2. match: patches around the drawn picture's corners are looked up in the real one (normalised correlation; one clear
   peak that falls off in every direction). Both ways, as each picture has its own corners.
3. solve: the relative pose at which the matched points' rays meet (robust least squares on the miss in pixels). A
   crowd of matches in one place counts as a few (CELL_M), or the one printed cover would outvote the rest. The
   depth gives the baseline's length, which rays alone cannot, and counts as DEPTH_READINGS readings in all: its error
   is one tilt and one offset per camera, not noise that many points average away.
4. again from 1 with the better pose, the first time over a wide search with a RANSAC, then over a narrow one.

Where that finds too few matches, or leaves them too close together, at one height (only flat things on the table), the
pose loose or one part of the scene to decide it, more ways are tried. First the same matches with each camera's own depth
of the table (level.py), which then holds tilt and height (TABLE_DEG, TABLE_M), so that they only have to give the turn and
the shift. Not used where the pictures do it alone: a camera's depth leans against its own pictures (2026-12-20: 1.2 degrees
between the two tables at the pose the boards give), so it would make a good answer worse. Then the same again from the pose
that lays the two tables on each other, if that is another start: with the tables 3 degrees apart the pictures drawn through
the depth lie outside the search. Then the level tops both cameras see (level.py, for a glossy cover, whose depth the light
spoils: 2026-12-15), last, as one printed cover is all they need, and can fit a wrong place. All pass the same checks but the
matches' height, and less spread is enough. A refusal of an answer (the clouds contradict it, too far) stands: another way to
the same pictures would only hide it.

With tilt and height held by the tables, half of the pose's six numbers are left to the matches, so half as many of them
in half as many places (FEW_MATCHES, FEW_CELLS) may do; but then the answer must be more than twice what leaving a part of
them out changes, in turn and in shift, or it is no answer.

measure() returns the correction with its evidence and says whether to use it. It refuses when the matches are too few,
too close together, too level, do not meet, leave the pose too loose, change it when a part of the scene is left out, or
ask for more than MAX_ROT_DEG / MAX_SHIFT_M: a pair that far off needs a new calibration. It also refuses when the two
depth clouds lie further apart after the correction than before (depth_gap): the pictures only speak for the places with
matches, the clouds for all the rest. That stops a turn that lifts one cloud off the other (an object moved between the
two pictures can cause it); a slide along the table hardly changes it, so it says little about those. The clouds have no
say where every fifth of the scene could be a measurement of its own and all say the same (LEAVE_PARTS x MIN_MATCHES in
LEAVE_PARTS x MIN_CELLS places, a part left out changes less than KEEP_DEG and KEEP_M) and the two depths lie apart at the
matches too, by half of what the clouds do or more: a depth camera that leans against its own pictures does that, and
register.py turns it back afterwards. At a large thing that moved the depths meet, as they moved with it, and only the
rest parts.

Under KEEP_DEG and KEEP_M the two "agree". Over them but still "uncertain", so not corrected either:
- under twice what leaving a part of the scene out changes: it may as well be this measurement's own error;
- only a shift along the line between the cameras: the pictures don't change with it, so the depth alone asks for it, and
  a depth 2 % off in one camera asks for 10 mm just the same.

What it is good for: about 1 degree. On 2026-12-20 it took 4.1-4.5 degrees to 0.4-1.7, by the boards, over seeds, starts
and random parts of the matches; the lens models are good to about 0.4 px, and the matches fill only 0.3 x 0.2 x 0.2 m.

The pictures and the depth must show the same still scene, the robot too if it is in them: medians over one recording
in which the arm does not move (not masked: the robot's own flat parts are good evidence), or `valid` / zero depth where
it does. numpy, OpenCV and SciPy, on the CPU, about 2 s a recording, 2 more with level.py.
"""
import numpy as np

from . import level
from .geom import inv
from .register import _rot_between, residual

VERSION = 4                                # of the method: a result kept by another version is measured again

MAX_ROT_DEG, MAX_SHIFT_M = 6.0, 0.05       # the largest correction believed; the shift at the scene's middle
KEEP_DEG, KEEP_M = 1.0, 0.010              # femto-board-check's own limits: within these the pair agrees

RANGE_M = (0.2, 1.6)                       # depth used
EDGE_M = 0.02                              # a jump of the depth within a pixel: an edge, not used
SEARCH_PX = (64, 24, 10, 10, 10)           # each round's search half-width; the first ones cover MAX_ROT_DEG
HIDDEN_M = (0.08, 0.05, 0.03, 0.03, 0.03)  # each round's: the other camera's depth this far off the point = hidden there
HALF_PX = (14, 12, 10, 10, 10)             # each round's patch half-width
CHECK_ROUNDS = (0, 2)                      # enough to see whether a camera moved since: the wide search and a narrow one
MAX_CORNERS = 3000
MIN_NCC, MIN_LEAD = 0.7, 0.05              # the peak's correlation, and its lead over any other in the window
MIN_CURVE = 0.01                           # the peak's fall per px^2 in its flattest direction (else it slides on an edge)
MIN_CONTRAST = 3.0                         # grey levels

SIGMA_PX = 0.5                             # one match with the lens' own error, which many matches do not average away
SIGMA_DEPTH_M = 0.006
DEPTH_READINGS = 3.0
CELL_M, CELL_MATCHES = 0.04, 2.0
PRIOR_DEG, PRIOR_MM = 6.0, 60.0            # weak: only keeps an undetermined direction from running away
INLIER_PX, INLIER_DEPTH_M = 1.5, 0.025

MIN_MATCHES, MIN_CELLS = 20, 8
MIN_SPREAD_M, MIN_HEIGHT_M = 0.15, 0.05    # 5th to 95th percentile over the cells: along both level directions, and up
MIN_TOP_CELLS, MIN_TOP_SPREAD_M = 3, 0.03   # level.py's own; the spread also where the tables hold tilt and height
FEW_MATCHES, FEW_CELLS = 10, 4             # there three of the six numbers are left to the matches: half of both
MIN_INLIER_SHARE = 0.6                     # of the last round's matches: a wrong pose makes them random
MAX_SD_DEG, MAX_SD_M = 1.0, 0.006
MAX_LEAVE_DEG, MAX_LEAVE_M = 2.0, 0.015    # the change when one of LEAVE_PARTS parts of the scene is left out
LEAVE_PARTS = 5
TABLE_DEG, TABLE_M = 1.0, 0.004            # 1 sigma of one table against the other, by the depth (12-20: 1.2 deg, 3 mm)
GAP_M, GAP_STEP, GAP_WORSE_M = 0.05, 3, 0.0005   # depth_gap: points this near count, every 3rd pixel; the most it may grow


def longest_still(t, q, tol):
    """(first, last) of times t (N,) between which no column of q (N, joints) spans more than tol, as long as can be."""
    o = np.argsort(t, kind="stable")
    t, q = np.asarray(t, float)[o], np.asarray(q, float)[o]
    best, i = (t[0], t[0]), 0
    for j in range(len(t)):
        while np.ptp(q[i:j + 1], 0).max() > tol:
            i += 1
        if t[j] - t[i] > best[1] - best[0]:
            best = t[i], t[j]
    return float(best[0]), float(best[1])


# ------------------------------------------------------------------------------------------------------------ depth
def colour_depth(cam):
    """The camera's depth on its colour pixels (h, w), 0 where there is none or at an edge."""
    import cv2
    K, Kd, T = np.asarray(cam["K"], float), np.asarray(cam["K_depth"], float), inv(np.asarray(cam["T_color_depth"], float))
    h, w = cam["img"].shape[:2]
    d = np.nan_to_num(np.asarray(cam["depth"], np.float32))
    d = cv2.medianBlur(np.where((d > RANGE_M[0]) & (d < RANGE_M[1]), d, 0).astype(np.float32), 5)
    k = np.ones((3, 3), np.uint8)
    edge = (cv2.dilate(d, k) - cv2.erode(np.where(d > 0, d, 9).astype(np.float32), k)) > EDGE_M
    edge |= cv2.erode((d > 0).astype(np.uint8), k) == 0
    ds = cv2.bilateralFilter(d, 7, 0.01, 2.5)
    v, u = np.mgrid[0:h, 0:w].astype(np.float32)
    r = (np.stack([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones_like(u)], -1) @ T[:3, :3].T).astype(np.float32)
    t = T[:3, 3]
    z = np.full((h, w), 0.7, np.float32)
    for _ in range(6):                     # the point on the colour ray whose depth the depth camera confirms
        X = r * z[..., None] + t
        a = (Kd[0, 0] * X[..., 0] / X[..., 2] + Kd[0, 2]).astype(np.float32)
        b = (Kd[1, 1] * X[..., 1] / X[..., 2] + Kd[1, 2]).astype(np.float32)
        q = cv2.remap(ds, a, b, cv2.INTER_LINEAR)
        z = ((np.where(q > RANGE_M[0] * 0.75, q, 0.7) - t[2]) / r[..., 2]).astype(np.float32)
    got = cv2.remap(ds, a, b, cv2.INTER_NEAREST)
    bad = cv2.remap(edge.astype(np.uint8), a, b, cv2.INTER_NEAREST, borderValue=1) > 0
    bad |= (got <= 0) | (np.abs(got - X[..., 2]) > EDGE_M)
    if cam.get("valid") is not None:
        bad |= ~np.asarray(cam["valid"], bool)
    z[bad] = 0
    return z


# ---------------------------------------------------------------------------------------------------------- matches
def _match(src, dst, T_src_dst, search, hidden, half):
    """(points in src, points in dst): src's picture drawn into dst through dst's depth, its corners found in dst's
    picture. src, dst: dict(g grey, z depth, K)."""
    import cv2
    K, Ks, z = dst["K"], src["K"], dst["z"]
    h, w = z.shape
    v, u = np.mgrid[0:h, 0:w].astype(np.float32)
    X = np.stack([(u - K[0, 2]) / K[0, 0] * z, (v - K[1, 2]) / K[1, 1] * z, z], -1) @ T_src_dst[:3, :3].T + T_src_dst[:3, 3]
    zs = np.maximum(X[..., 2], 1e-3)
    a = (Ks[0, 0] * X[..., 0] / zs + Ks[0, 2]).astype(np.float32)
    b = (Ks[1, 1] * X[..., 1] / zs + Ks[1, 2]).astype(np.float32)
    ok = (z > 0) & (X[..., 2] > 0.1)
    ok &= np.abs(cv2.remap(src["z"], a, b, cv2.INTER_NEAREST) - X[..., 2]) < hidden
    W = cv2.remap(src["g"], a, b, cv2.INTER_CUBIC)
    W[~ok] = 0
    whole = cv2.boxFilter(ok.astype(np.float32), -1, (2 * half + 1,) * 2) > 0.97
    pts = cv2.goodFeaturesToTrack(W, MAX_CORNERS, 0.0005, 4, mask=whole.astype(np.uint8), blockSize=5)
    A, B, m = [], [], half + search
    for x, y in (pts[:, 0].astype(int) if pts is not None else ()):
        if not (m <= x < w - m and m <= y < h - m):
            continue
        t = W[y - half:y + half + 1, x - half:x + half + 1]
        if t.std() < MIN_CONTRAST:
            continue
        R = cv2.matchTemplate(dst["g"][y - m:y + m + 1, x - m:x + m + 1], t, cv2.TM_CCOEFF_NORMED)
        p = level.peak(R, MIN_NCC, MIN_LEAD, MIN_CURVE)
        if p is not None:
            A.append((a[y, x], b[y, x]))
            B.append((x + p[0] - search, y + p[1] - search))
    return np.array(A, float).reshape(-1, 2), np.array(B, float).reshape(-1, 2)


def _at(z, p):
    h, w = z.shape
    return z[np.clip(np.round(p[:, 1]).astype(int), 0, h - 1), np.clip(np.round(p[:, 0]).astype(int), 0, w - 1)].astype(float)


def matches(A, B, T_ab, search, hidden, half):
    """(uv in a, uv in b, depth in a, depth in b) of the points both cameras see, with depth in both."""
    b1, a1 = _match(B, A, inv(T_ab), search, hidden, half)
    a2, b2 = _match(A, B, T_ab, search, hidden, half)
    a, b = np.r_[a1, a2], np.r_[b1, b2]
    za, zb = _at(A["z"], a), _at(B["z"], b)
    ok = (za > 0) & (zb > 0)
    return a[ok], b[ok], za[ok], zb[ok]


# ------------------------------------------------------------------------------------------------------------ solve
def _move(x, piv):
    """4x4 of x = (rotation vector, degrees; shift, mm) about piv."""
    import cv2
    T = np.eye(4)
    T[:3, :3] = cv2.Rodrigues(np.radians(np.asarray(x[:3], float)))[0]
    T[:3, 3] = piv - T[:3, :3] @ piv + np.asarray(x[3:], float) * 1e-3
    return T


class _Rays:
    """The matches' rays in the base frame, camera b's to be moved."""

    def __init__(self, m, Ka, Kb, Ta, Tb, piv, tables=None):
        ray = lambda K, u: np.c_[(u[:, 0] - K[0, 2]) / K[0, 0], (u[:, 1] - K[1, 2]) / K[1, 1], np.ones(len(u))]
        self.a, self.b, self.za, self.zb = ray(Ka, m[0]) @ Ta[:3, :3].T, ray(Kb, m[1]), m[2], m[3]
        self.fa, self.fb, self.ta, self.Tb, self.piv, self.tables = Ka[0, 0], Kb[0, 0], Ta[:3, 3], Tb, piv, tables

    def __call__(self, x):
        """(miss in px, depth of the meeting point minus camera a's (m), minus b's, meeting points)."""
        T = _move(x, self.piv) @ self.Tb
        a, b, t = self.a, self.b @ T[:3, :3].T, T[:3, 3] - self.ta
        n = np.cross(a, b)
        aa, bb, ab, at, bt = (a * a).sum(1), (b * b).sum(1), (a * b).sum(1), a @ t, b @ t
        D = aa * bb - ab ** 2
        s, r = (at * bb - bt * ab) / D, (at * ab - bt * aa) / D
        px = np.sqrt((s / self.fa) ** 2 + (r / self.fb) ** 2)
        X = (self.ta + a * s[:, None] + T[:3, 3] + b * r[:, None]) / 2
        return (n @ t) / np.linalg.norm(n, axis=1) / px, s - self.za, r - self.zb, X

    def jacobian(self, x, step=0.01):
        r = np.stack(self(x)[:3])
        return r, np.stack([(np.stack(self(x + np.eye(6)[k] * step)[:3]) - r) / step for k in range(6)], -1)

    def table(self, x, step=0.01):
        """(r (3,), J (3, 6)), in sigmas: by how much b's table (n, d: n x = d), moved, is tilted against a's (both ways)
        and lies over it at piv. Zeros where the tables have no say."""
        if self.tables is None:
            return np.zeros(3), np.zeros((3, 6))
        (na, da), (nb, db) = self.tables

        def off(x):
            T = _move(x, self.piv)
            n = T[:3, :3] @ nb
            return np.r_[np.degrees(n - na)[:2] / TABLE_DEG, (n @ (self.piv - T[:3, 3]) - db - na @ self.piv + da) / TABLE_M]
        return off(x), np.stack([(off(x + np.eye(6)[k] * step) - off(x)) / step for k in range(6)], -1)


PRIOR = np.r_[np.full(3, 1 / PRIOR_DEG), np.full(3, 1 / PRIOR_MM)]


def _ransac(rays, n, seed, trials=3000, size=5, px=4.0, depth=0.05):
    """A start for the solve among wrong matches: the pose linear in x, five matches at a time."""
    r, J = rays.jacobian(np.zeros(6))
    s = np.array([1.0, SIGMA_DEPTH_M * 2, SIGMA_DEPTH_M * 2])[:, None]
    r, J = r / s, J / s[..., None]
    rng = np.random.default_rng(seed)
    pick = np.argsort(rng.random((trials, n)), 1)[:, :size]
    Jp = J[:, pick].transpose(1, 0, 2, 3).reshape(trials, -1, 6)
    rp = r[:, pick].transpose(1, 0, 2).reshape(trials, -1)
    rt, Jt = rays.table(np.zeros(6))
    N = Jp.transpose(0, 2, 1) @ Jp + np.diag(PRIOR ** 2) + Jt.T @ Jt
    x = -np.linalg.solve(N, Jp.transpose(0, 2, 1) @ rp[..., None] + (Jt.T @ rt)[:, None])[..., 0]
    e = r[None] + np.einsum("cnk,tk->tcn", J, x)
    good = (np.abs(e[:, 1:]) * s[1] < depth).all(1)
    score = (np.maximum(0, 1 - (e[:, 0] / px) ** 2) * good).sum(1)
    return x[int(np.argmax(score))]


def _solve(rays, x, keep=None, rounds=12):
    """(x, covariance, weights) of the robust balanced fit from x; keep: the matches that may count."""
    for i in range(rounds):
        (e, da, db), J = rays.jacobian(x)
        X = rays(x)[3]
        g = (np.abs(e) < (4 * INLIER_PX if i < 3 else INLIER_PX)) & (np.abs(da) < INLIER_DEPTH_M * (2 if i < 3 else 1)) \
            & (np.abs(db) < INLIER_DEPTH_M * (2 if i < 3 else 1))
        if keep is not None:
            g &= keep
        w = np.zeros(len(e))
        if g.sum() < 6:
            return x, None, w
        _, c, cnt = np.unique(np.floor(X[g] / CELL_M).astype(int), axis=0, return_inverse=True, return_counts=True)
        w[g] = np.minimum(1.0, CELL_MATCHES / cnt[c.ravel()])
        wz = w / w.sum() * DEPTH_READINGS
        W = np.r_[w / (1 + e ** 2) / SIGMA_PX ** 2, wz / SIGMA_DEPTH_M ** 2, wz / SIGMA_DEPTH_M ** 2]
        Jf = J.reshape(-1, 6)
        rt, Jt = rays.table(x)
        N = Jf.T @ (W[:, None] * Jf) + np.diag(PRIOR ** 2) + Jt.T @ Jt
        dx = np.linalg.solve(N, -(Jf.T @ (W * np.r_[e, da, db]) + PRIOR ** 2 * x + Jt.T @ rt))
        x = x + dx
        if i >= 4 and np.abs(dx).max() < 1e-3:
            break
    return x, np.linalg.inv(N), w


def _spread(X, w, up):
    """5th to 95th percentile (m) along the wider and the narrower level direction, and up, each 4 cm cell once."""
    X = X[w > 0]
    _, i = np.unique(np.floor(X / CELL_M).astype(int), axis=0, return_index=True)
    X = X[i]
    u = np.linalg.svd(np.eye(3) - np.outer(up, up))[0][:, :2]
    L = (X - X.mean(0)) @ u
    L = L @ np.linalg.svd(L, full_matrices=False)[2].T if len(L) > 1 else L
    r = lambda q: float(np.ptp(np.percentile(q, [5, 95])))
    return [r(L[:, 0]), r(L[:, 1]), r(X @ up)], len(i)


def depth_gap(a, b, C):
    """The median distance (m) between the two cameras' depth clouds, b's moved by C: each point to the other cloud's
    nearest within GAP_M, both ways, the mean of the two and over the recordings; None without such points. No
    picture is in it."""
    def cloud(c, M):
        d, K = np.nan_to_num(np.asarray(c["depth"], float))[::GAP_STEP, ::GAP_STEP], np.asarray(c["K_depth"], float)
        v, u = np.nonzero((d > RANGE_M[0]) & (d < RANGE_M[1]))
        z = d[v, u]
        X = np.stack([(u * GAP_STEP - K[0, 2]) / K[0, 0] * z, (v * GAP_STEP - K[1, 2]) / K[1, 1] * z, z], 1)
        T = M @ np.asarray(c["T_base_color"], float) @ np.asarray(c["T_color_depth"], float)
        return X @ T[:3, :3].T + T[:3, 3]
    out = []
    for p, q in zip(a, b):
        P, Q = cloud(p, np.eye(4)), cloud(q, C)
        if len(P) and len(Q):
            out += [residual(P, Q, GAP_M)[0], residual(Q, P, GAP_M)[0]]
    return float(np.mean(out)) if out and None not in out else None


# ---------------------------------------------------------------------------------------------------------- measure
NO_WAY = 4                                 # measure's "way" without an answer


def measure(a, b, seed=0, up=(0.0, 0.0, 1.0), rounds=range(len(SEARCH_PX)), better=NO_WAY):
    """How camera b must move for its picture to agree with a's. a, b: dict(img (h, w, 3) RGB or (h, w) grey without
    distortion, K, depth (h', w') metres along the axis, 0 = none, K_depth, T_base_color, T_color_depth, valid=None
    (h, w) bool); or as many of them as there are recordings, a[i] and b[i] of the same one: other light, other noise,
    and an arm that hid something may have moved.

    rounds: which of the rounds to do (CHECK_ROUNDS: a quick look, for a pair thought right). better: only ways more
    direct than this one are tried.

    dict(accept, status "corrected" / "agree" / "uncertain" / "refused", why, T_correction (4x4 base -> base, moves b's pose:
    T_correction @ T_base_color; None without a solution), rotation_deg, shift_mm (at the scene's middle), and the
    evidence, way: how directly it was found, 0 best). split() shares the correction between the two cameras."""
    import cv2
    grey = lambda i: i if i.ndim == 2 else cv2.cvtColor(i, cv2.COLOR_RGB2GRAY)
    a, b = ([c] if isinstance(c, dict) else list(c) for c in (a, b))
    As, Bs = ([dict(g=grey(np.asarray(c["img"])), z=colour_depth(c), K=np.asarray(c["K"], float)) for c in q] for q in (a, b))
    up = np.asarray(up, float) / np.linalg.norm(up)
    out = _judge(_by_depth(As, Bs, a[0], b[0], seed, rounds), a, b, up)
    out["way"] = 0 if out["status"] != "refused" else NO_WAY     # which of the ways below answered, the best first
    tables = [level.tops(c[0], q[0]["z"]) for c, q in ((a, As), (b, Bs))] if out.pop("lack", False) and better > 1 else [None]
    if None in tables:                     # or a refusal of an answer: it stands
        return out
    held = [t[:2] for t in tables]
    onto = _onto(*held, np.asarray(a[0]["T_base_color"], float))
    ways = (("with the tables' tilt and height", "tilt and height held to both tables' depth",
             lambda: _by_depth(As, Bs, a[0], b[0], seed, rounds, held)),
            ("the same from where the tables lie on each other", "tilt and height held to both tables' depth, from where "
             "the two lie on each other", None if onto is None else
             lambda: _by_depth(As, Bs, a[0], b[0], seed, rounds, held, onto)),
            ("by a level top", "all on level tops, tilt and height by the depth",
             lambda: _by_level(As[0], Bs[0], a[0], b[0], *tables)))
    for way, (name, how, solve) in enumerate(ways, 1):
        if way >= better:
            break
        if solve is None:
            continue
        r = _judge(solve(), a, b, up)
        r.pop("lack", None)
        if r["status"] != "refused":
            return {**r, "way": way, "why": f"{r['why']}, {how}; elsewhere {out['why']}"}
        out["why"] += f"; {name}: {r['why']}"
    return out


def _onto(fa, fb, T):
    """The move (base -> base) that lays b's table fb = (n, d), n x = d, on a's, about the place of it that camera a, at T,
    looks at; None where they lie so close already that the search from the calibration's pose sees all this one would."""
    import cv2
    (na, da), (nb, db), c, r = fa, fb, T[:3, 3], T[:3, 2]
    piv = c + r * (da - na @ c) / (na @ r)
    turn, lift = np.degrees(cv2.Rodrigues(_rot_between(nb, na))[0].ravel()), nb @ piv - db
    return _move(np.r_[turn, 1e3 * lift * na], piv) if np.linalg.norm(turn) > KEEP_DEG or abs(lift) > KEEP_M else None


def _by_depth(As, Bs, a, b, seed, rounds, tables=None, start=None):
    """The module's own way, 1 to 4: what _judge needs of it, or dict(why, matches) without a solution. tables: both
    cameras' own (n, d), which then hold tilt and height, so matches at one height will do, and fewer. start: the move of
    b the first pictures are drawn with."""
    Ka, Kb = As[0]["K"], Bs[0]["K"]
    Ta, Tb0 = np.asarray(a["T_base_color"], float), np.asarray(b["T_base_color"], float)
    C = np.eye(4) if start is None else start
    at = lambda C: None if tables is None else (tables[0], (C[:3, :3] @ tables[1][0], tables[1][1] + C[:3, 3] @ C[:3, :3] @ tables[1][0]))
    for k in rounds:
        search, hidden, half = SEARCH_PX[k], HIDDEN_M[k], HALF_PX[k]
        m = [np.concatenate(q) for q in zip(*(matches(A, B, inv(Ta) @ C @ Tb0, search, hidden, half)
                                              for A, B in zip(As, Bs)))]
        n = len(m[0])
        if n < MIN_MATCHES // 2:
            return dict(why=f"{n} matches in round {k + 1}", matches=n)
        piv = Ta[:3, 3] + np.median((m[2][:, None] * _Rays(m, Ka, Kb, Ta, C @ Tb0, 0).a), 0)
        rays = _Rays(m, Ka, Kb, Ta, C @ Tb0, piv, at(C))
        x = _ransac(rays, n, seed) if k < 2 else np.zeros(6)
        rays = _Rays(m, Ka, Kb, Ta, Tb0, piv, tables)       # from the calibration's pose, so the prior is about it
        x, cov, w = _solve(rays, _params(_move(x, piv) @ C, piv))
        if cov is None:
            return dict(why=f"the matches do not meet ({n} in round {k + 1})", matches=n)
        C = _move(x, piv)
        if np.linalg.norm(x[:3]) > 2 * MAX_ROT_DEG or np.linalg.norm(x[3:]) > 2e3 * MAX_SHIFT_M:
            break
    used = w > 0

    def leave(keep):
        k = np.ones(n, bool)
        k[used] = keep
        y, c, _ = _solve(rays, x, k)
        return None if c is None else y
    T = C @ Tb0
    apart = np.linalg.norm(Ta[:3, 3] + rays.a * m[2][:, None] - T[:3, 3] - rays.b @ T[:3, :3].T * m[3][:, None], axis=1)
    return dict(x=x, cov=cov, piv=piv, X=rays(x)[3][used], e0=rays(np.zeros(6))[0][used], e1=rays(x)[0][used],
                apart=float(np.median(apart[used])),
                share=float(used.mean()), matches=n, leave=leave,
                least=(MIN_MATCHES, MIN_CELLS, MIN_SPREAD_M, MIN_HEIGHT_M) if tables is None else
                (FEW_MATCHES, FEW_CELLS, MIN_TOP_SPREAD_M, 0.0))


def _by_level(A, B, a, b, fa, fb):
    """The same from the level tops both see (level.py), fa and fb."""
    C, piv, votes, rival = level.start(a, b, fa, fb, A["g"], B["g"])
    if C is None:
        return dict(why=f"no clear start ({votes:.1f} votes, another {rival:.1f})", matches=0)
    r = level.fit(a, b, fa, fb, A["g"], B["g"], C, piv, _move, _params)
    if "x" not in r:
        return dict(why=f"{r['n']} matches", matches=r["n"])
    return dict(r, piv=piv, least=(MIN_MATCHES, MIN_TOP_CELLS, MIN_TOP_SPREAD_M, 0.0))


def _judge(s, a, b, up):
    """measure()'s result of a solution s = dict(x, cov, piv, X the matched points used, e0 and e1 their miss before and
    after, share of the matches they are, matches, leave(keep) -> x or None, least (matches, places, spread, height),
    apart: how far the two depths lie from each other at the matches (m); not from level.py).
    lack: refused for too little evidence, not for what it says."""
    out = dict(accept=False, status="refused", T_correction=None, rotation_deg=None, shift_mm=None, matches=s["matches"])

    def no(why, **kw):
        out.update(why=why, **kw)
        return out

    if "x" not in s:
        return no(s["why"], lack=True)
    x, cov, piv, X, n = s["x"], s["cov"], s["piv"], s["X"], len(s["X"])
    C = _move(x, piv)
    spread, cells = _spread(X, np.ones(n), up)
    sd = np.sqrt(np.linalg.eigvalsh(cov[:3, :3])[-1]), np.sqrt(np.linalg.eigvalsh(cov[3:, 3:])[-1])
    # leave one part of the scene out: the parts are cut along the widest direction of the matches
    leave = []
    c = X - X.mean(0)
    for part in np.array_split(np.argsort(c @ np.linalg.svd(c, full_matrices=False)[2][0]), LEAVE_PARTS):
        y = s["leave"](~np.isin(np.arange(n), part))
        D = None if y is None else _move(y, piv) @ inv(C)
        leave.append((np.inf, np.inf) if y is None else
                     (_angle(D), float(np.linalg.norm(D[:3, :3] @ piv + D[:3, 3] - piv))))
    rot, shift = float(np.linalg.norm(x[:3])), float(np.linalg.norm(x[3:]) * 1e-3)
    rms = lambda e: float(np.sqrt(np.mean(e ** 2)))
    lv = np.max(np.array(leave), 0)
    out.update(T_correction=C, rotation_deg=round(rot, 3), shift_mm=round(shift * 1e3, 2), pivot=piv.round(4).tolist(),
               inliers=n, inlier_share=round(s["share"], 3), cells=cells,
               spread_mm=[round(1e3 * v) for v in spread], miss_px=[round(rms(s["e0"]), 2), round(rms(s["e1"]), 2)],
               sd_deg=round(float(sd[0]), 2), sd_mm=round(float(sd[1]), 1),
               leave_out_deg=round(float(lv[0]), 2), leave_out_mm=round(float(lv[1] * 1e3), 1), points=X.round(4))
    if rot > MAX_ROT_DEG or shift > MAX_SHIFT_M:
        return no(f"too far apart to correct ({rot:.1f} deg, {shift * 1e3:.0f} mm; limits {MAX_ROT_DEG:g} deg, "
                  f"{MAX_SHIFT_M * 1e3:.0f} mm)")
    many, places, wide, high = s["least"]
    if n < many or cells < places:
        return no(f"too few matches ({n} in {cells} places; needs {many} in {places})", lack=True)
    if s["share"] < MIN_INLIER_SHARE:
        return no(f"only {s['share']:.0%} of the matches agree")
    if min(spread[:2]) < wide or spread[2] < high:
        return no(f"the matches are too close together ({spread[0] * 1e3:.0f} x {spread[1] * 1e3:.0f} mm, "
                  f"{spread[2] * 1e3:.0f} mm high)", lack=True)
    if sd[0] > MAX_SD_DEG or sd[1] > MAX_SD_M * 1e3:
        return no(f"the matches leave the pose loose (+-{sd[0]:.2f} deg, {sd[1]:.1f} mm)", lack=True)
    if lv[0] > MAX_LEAVE_DEG or lv[1] > MAX_LEAVE_M:
        return no(f"a part of the scene decides alone (without it {lv[0]:.2f} deg, {lv[1] * 1e3:.1f} mm other)", lack=True)
    if many < MIN_MATCHES and (n < MIN_MATCHES or cells < MIN_CELLS) and (rot <= 2 * lv[0] or shift <= 2 * lv[1]):
        return no(f"too few matches ({n} in {cells} places) for {rot:.2f} deg, {shift * 1e3:.1f} mm that a part of them "
                  f"changes by {lv[0]:.2f} deg, {lv[1] * 1e3:.1f} mm", lack=True)
    how = f"{n} matches in {cells} places, miss {rms(s['e0']):.1f} -> {rms(s['e1']):.1f} px"
    size = f"{rot:.2f} deg, {shift * 1e3:.1f} mm"
    if rot <= KEEP_DEG and shift <= KEEP_M:
        out.update(status="agree", why=f"no error that this can tell: {size} ({how})")
        return out
    line = (C @ np.asarray(b[0]["T_base_color"], float))[:3, 3] - np.asarray(a[0]["T_base_color"], float)[:3, 3]
    along = float(x[3:] @ line / np.linalg.norm(line)) * 1e-3
    across = float(np.sqrt(max(0.0, shift ** 2 - along ** 2)))
    out.update(along_mm=round(along * 1e3, 1), across_mm=round(across * 1e3, 1))
    if rot <= KEEP_DEG and across <= KEEP_M:
        out.update(status="uncertain", why=f"{size}, but {abs(along) * 1e3:.1f} mm of it along the line between the "
                   f"cameras, which only the depth asks for: a depth error looks the same ({how})")
        return out
    if rot <= max(KEEP_DEG, 2 * lv[0]) and shift <= max(KEEP_M, 2 * lv[1]):
        out.update(status="uncertain", why=f"{size}, but without a part of the scene {lv[0]:.2f} deg, {lv[1] * 1e3:.1f} mm "
                   f"other: it may be the measurement's own error ({how})")
        return out
    gap = [depth_gap(a, b, M) for M in (np.eye(4), C)]
    out.update(depth_gap_mm=[None if g is None else round(g * 1e3, 2) for g in gap])
    # by the pictures alone, any fifth of them would say it, and the depth lies off at the matches as it does elsewhere (it
    # leans; at a thing that moved it would fit)
    firm = (many, places) == (MIN_MATCHES, MIN_CELLS) and n >= LEAVE_PARTS * many and cells >= LEAVE_PARTS * places \
        and lv[0] <= KEEP_DEG and lv[1] <= KEEP_M and None not in gap and s["apart"] > gap[1] / 2
    if not firm and (None in gap or gap[1] > gap[0] + GAP_WORSE_M):
        return no(f"{size} by the pictures, but the depth contradicts it: the two clouds are "
                  f"{' -> '.join('?' if g is None else f'{g * 1e3:.1f}' for g in gap)} mm apart ({how})")
    out.update(accept=True, status="corrected", why=f"{size} apart ({how})")
    return out


def _angle(T):
    return float(np.degrees(np.arccos(np.clip((np.trace(T[:3, :3]) - 1) / 2, -1, 1))))


def _params(T, piv):
    """_move's x of a 4x4."""
    import cv2
    return np.r_[np.degrees(cv2.Rodrigues(T[:3, :3])[0].ravel()), 1e3 * (T[:3, :3] @ piv + T[:3, 3] - piv)]


def split(T_correction, share_b, pivot):
    """(Ma, Mb), the moves (base -> base) of a and b whose sum is the correction: b takes share_b of it, a the rest the
    other way, both about the scene's middle, so the scene turns as little as it can."""
    piv = np.asarray(pivot, float)
    x = _params(np.asarray(T_correction, float), piv)
    Mb = _move(x * share_b, piv)
    return Mb @ inv(np.asarray(T_correction, float)), Mb
