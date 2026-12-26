"""Two fixed cameras' relative pose from one printed level top both see: pair.py's way out where its own matches are too few.

pair.py draws each picture into the other view through the measured depth. On a glossy cover (2026-12-15) that depth is
spoiled where the light mirrors, so the drawn print is torn and hardly a patch matches. But a level top needs only its
height, one number that thousands of depth pixels agree on:

1. tops: each camera's own depth gives the table's plane and the level tops above it, each with its height.
2. start: b's table is laid on a's (tilt and height); left are a turn and a slide on the table. Both pictures are laid
   flat at a top's height, and small patches of a's vote for the slide they fit at, turn by turn. The print's fine detail
   only (HIGH_PX), so a soft shine does not count, and a hard one costs the few patches it covers. One clear winner, or
   no start.
3. fit: the same patches, looked up near the start to a part of a pixel, and the pose at which every match is one point
   of one level plane. The pictures say the turn and the slide well; the tilt and the height hardly, from one spot at one
   height. These are held to both cameras' depth of the table (TILT_DEG, HEIGHT_M), whose own error is what is left.

So an answer from here is as level as the depth is, whatever the pictures say: it can be wrong by a slide or a turn only
if many patches of a print agree on a wrong place.
"""
import numpy as np

from .geom import inv
from .register import _rot_between, support_plane

TOP_M, SAME_M = (0.02, 0.3), 0.01          # tops this high over the table; the same top in both cameras within SAME_M
FLAT_M, OFF_M = 0.006, 0.012               # a top's height changes less over a patch; what is further off stands on it
MIN_TOP_M2 = 0.004
PX_M, HALF, HIGH_PX = 0.001, 10, 5         # the flat pictures' pixel, a patch's half-width, the detail kept (sigma)
STD, SHINE = 4.0, 240                      # a patch's least contrast (grey levels); brighter is a mirror's light
TURNS = np.arange(-9, 9.1, 1.5)            # deg; pair.MAX_ROT_DEG and the planes' part of it
SLIDE_PX, PATCHES = 50, 200                # of the start's search; about the most patches that vote
VOTE_NCC, MIN_VOTE, RIVAL_PX = 0.7, 1.5, 12     # votes above this correlation; the winner needs MIN_VOTE and twice any
                                           # other slide's further than RIVAL_PX
NEAR_PX, NCC, LEAD, CURVE = (6, 4, 4), 0.75, 0.05, 0.005    # of the fit's search in each round, and of a match
SIGMA_PX, TILT_DEG, HEIGHT_M, TOP_SIGMA_M = 0.5, 0.6, 0.003, 0.0015     # 1 sigma: a match, the depth's planes, a top's
CELL_M, CELL_MATCHES = 0.04, 2.0           # as pair.py's
KEEP_PX = (5.0, 1.5)                       # matches further off the fit are dropped, each round twice


def tops(cam, z):
    """(n, d, [(height, mask (h, w))]): the table's plane n x = d and the level tops over it, in camera cam's own depth z
    (h, w) on its colour pixels. None without a table."""
    import cv2
    K, T, s = np.asarray(cam["K"], float), np.asarray(cam["T_base_color"], float), 2
    v, u = np.mgrid[0:z.shape[0]:s, 0:z.shape[1]:s]
    r = np.stack([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones(u.shape)], -1) @ T[:3, :3].T
    zs = z[::s, ::s]
    on = zs > 0
    if on.sum() < 5000:
        return None
    X = r * zs[..., None] + T[:3, 3]
    n, d, _ = support_plane(X[on][::5])
    H = np.where(on, X @ n + d, -9.0).astype(np.float32)
    k = np.ones((5, 5), np.uint8)
    m = cv2.blur(np.where(on, H, 0), (3, 3))
    flat = on & (cv2.dilate(m, k) - cv2.erode(m, k) < FLAT_M) & (H > TOP_M[0]) & (H < TOP_M[1])
    count = np.convolve(np.histogram(H[flat], np.arange(TOP_M[0], TOP_M[1] + 0.002, 0.002))[0], np.ones(3), "same")
    area = (zs / K[0, 0] * s) * (zs / K[1, 1] * s) / np.maximum(np.abs(r @ n), 0.05)     # m2 of a level face a pixel
    out = []
    for _ in range(6):
        i = int(np.argmax(count))
        near = flat & (np.abs(H - (TOP_M[0] + 0.002 * i + 0.001)) < 0.006)
        count[max(0, i - 5):i + 6] = 0
        if near.sum() < 100:
            break
        h = float(np.median(H[near]))
        _, lab, st, _ = cv2.connectedComponentsWithStats(cv2.morphologyEx((flat & (np.abs(H - h) < 0.006)).astype(np.uint8),
                                                                          cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8)))
        top = np.zeros(H.shape, np.uint8)
        for j in range(1, len(st)):
            if area[(lab == j) & on].sum() > MIN_TOP_M2:
                hull = cv2.convexHull(np.argwhere(lab == j)[:, ::-1].astype(np.int32))
                cv2.fillConvexPoly(top, hull, 1)       # the shine's holes too, but nothing that stands on it
        top = cv2.dilate(top, k)                       # flat lost the rim
        top[(np.abs(H - h) > OFF_M) & on] = 0
        if top.any():
            out.append((h, cv2.resize(top, z.shape[::-1], interpolation=cv2.INTER_NEAREST) > 0))
    return n, -d, out


def peak(R, ncc, lead, curve):
    """(x, y) of correlation map R's one clear peak, to a part of a pixel; None without: too low, at the rim, another as
    high to within lead, or falling off less than curve per px^2 in some direction (it slides along an edge)."""
    import cv2
    _, top, _, (px, py) = cv2.minMaxLoc(R)
    if top < ncc or not (0 < px < R.shape[1] - 1 and 0 < py < R.shape[0] - 1):
        return None
    f = R[py - 1:py + 2, px - 1:px + 2].astype(float)
    R[max(0, py - 3):py + 4, max(0, px - 3):px + 4] = -1
    if R.max() > top - lead:
        return None
    dxy = (f[2, 2] - f[2, 0] - f[0, 2] + f[0, 0]) / 4
    H = np.array([[f[1, 2] + f[1, 0] - 2 * f[1, 1], dxy], [dxy, f[2, 1] + f[0, 1] - 2 * f[1, 1]]])
    if np.linalg.eigvalsh(H)[1] > -curve:
        return None
    o = -np.linalg.solve(H, [(f[1, 2] - f[1, 0]) / 2, (f[2, 1] - f[0, 1]) / 2])
    return (px + o[0], py + o[1]) if np.abs(o).max() <= 1 else None


def _uv(cam, T, P):
    q = (P - T[:3, 3]) @ T[:3, :3] @ np.asarray(cam["K"], float).T
    return (q[..., :2] / np.maximum(q[..., 2:], 0.05)).astype(np.float32)


class _Top:
    """One top both cameras see: a's picture laid flat, and its patches (x, y)."""

    def __init__(self, a, fa, h, mask, grey, hb, step):
        import cv2
        n, d = fa[:2]
        K, T = np.asarray(a["K"], float), np.asarray(a["T_base_color"], float)
        self.h, self.a, self.n, self.d = (h + hb) / 2, a, n, h + d
        v, u = np.nonzero(mask)
        r = np.stack([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones(len(u))], -1) @ T[:3, :3].T
        P = (T[:3, 3] + r * ((self.d - n @ T[:3, 3]) / (r @ n))[:, None])[:, :2]
        self.lo, self.size = P.min(0), np.ceil(np.ptp(P, axis=0) / PX_M).astype(int) + 1
        self.uv = _uv(a, T, self.points(0))
        self.g = _detail(grey, self.uv)
        ok = cv2.remap((mask & (grey < SHINE)).astype(np.float32), self.uv[..., 0], self.uv[..., 1], cv2.INTER_LINEAR)
        ok = cv2.boxFilter(ok, -1, (2 * HALF + 1,) * 2, borderType=cv2.BORDER_CONSTANT) > 0.85
        at = [(x, y) for y in range(HALF, self.size[1] - HALF, step) for x in range(HALF, self.size[0] - HALF, step) if ok[y, x]]
        self.at = [q for q in at if self.patch(*q).std() > STD]

    def points(self, m):
        """The flat picture's pixels, m more on every side, as base points."""
        x, y = np.meshgrid(*(self.lo[i] + PX_M * np.arange(-m, self.size[i] + m) for i in (0, 1)))
        return np.stack([x, y, (self.d - self.n[0] * x - self.n[1] * y) / self.n[2]], -1)

    def patch(self, x, y):
        return self.g[y - HALF:y + HALF + 1, x - HALF:x + HALF + 1]


def _detail(grey, uv):
    import cv2
    g = cv2.remap(cv2.GaussianBlur(grey.astype(np.float32), (0, 0), 0.7), uv[..., 0], uv[..., 1], cv2.INTER_LINEAR)
    return g - cv2.GaussianBlur(g, (0, 0), HIGH_PX)


def _tops(a, fa, ga, fb, step):
    out = [_Top(a, fa, h, m, ga, min((q[0] for q in fb[2]), key=lambda q: abs(q - h)), step) for h, m in fa[2]
           if any(abs(h - q[0]) < SAME_M for q in fb[2])]
    return [t for t in out if t.at]


def start(a, b, fa, fb, ga, gb):
    """(C (4x4 base -> base, moves b), the table's point under the tops, votes, the best rival's) of the turn and slide most
    patches agree on; C None without a clear one."""
    import cv2
    ts = _tops(a, fa, ga, fb, 8)
    if not ts:
        return None, None, 0.0, 0.0
    at = [(*q, k) for k, t in enumerate(ts) for q in t.at]
    at = at[::len(at) // PATCHES + 1]
    piv = np.mean([t.points(0).reshape(-1, 3).mean(0) for t in ts], 0)
    piv = piv - fa[0] * (fa[0] @ piv - fa[1])
    lay = np.eye(4)                        # b's table on a's
    lay[:3, :3] = _rot_between(fb[0], fa[0])
    lay[:3, 3] = piv - lay[:3, :3] @ (piv - fb[0] * (fb[0] @ piv - fb[1]))
    S, V, Cs = SLIDE_PX, [], []
    for deg in TURNS:
        C = np.eye(4)
        C[:3, :3] = cv2.Rodrigues(np.radians(deg) * fa[0])[0]
        C[:3, 3] = piv - C[:3, :3] @ piv
        C = C @ lay
        gs = [_detail(gb, _uv(b, C @ b["T_base_color"], t.points(S))) for t in ts]
        V.append(sum(cv2.dilate(np.maximum(cv2.matchTemplate(gs[k][y - HALF:y + HALF + 2 * S + 1, x - HALF:x + HALF + 2 * S + 1],
                                                             ts[k].patch(x, y), cv2.TM_CCOEFF_NORMED) - VOTE_NCC, 0),
                                np.ones((3, 3), np.uint8)) for x, y, k in at))
        Cs.append(C)
    V = np.stack(V)
    i, y, x = np.unravel_index(int(V.argmax()), V.shape)
    top = float(V[i, y, x])
    V[:, max(0, y - RIVAL_PX):y + RIVAL_PX + 1, max(0, x - RIVAL_PX):x + RIVAL_PX + 1] = 0
    rival = float(V.max())
    if top < MIN_VOTE or top < 2 * rival:
        return None, piv, top, rival
    s = np.array([S - x, S - y, 0.0]) * PX_M
    s[2] = -(fa[0][:2] @ s[:2]) / fa[0][2]
    C = Cs[i].copy()
    C[:3, 3] += s
    return C, piv, top, rival


def _matches(b, gb, C, ts, planes, r):
    """(uv in a, uv in b, which top) of the patches found within r of where C puts them; planes: each top's (n, d) as fitted
    so far, on which a's pixels lie."""
    import cv2
    A, B, k = [], [], []
    for j, t in enumerate(ts):
        o, (n, d) = t.a["T_base_color"][:3, 3], planes[j]
        P = t.points(r) - o
        uv = _uv(b, C @ b["T_base_color"], o + P * ((d - n @ o) / (P @ n))[..., None])
        g = _detail(gb, uv)
        for x, y in t.at:
            p = peak(cv2.matchTemplate(g[y - HALF:y + HALF + 2 * r + 1, x - HALF:x + HALF + 2 * r + 1], t.patch(x, y),
                                       cv2.TM_CCOEFF_NORMED), NCC, LEAD, CURVE)
            if p is not None:
                A.append(t.uv[y, x])
                B.append(cv2.remap(uv, np.float32([[x + p[0]]]), np.float32([[y + p[1]]]), cv2.INTER_LINEAR)[0, 0])
                k.append(j)
    return np.array(A, float).reshape(-1, 2), np.array(B, float).reshape(-1, 2), np.array(k, int)


def fit(a, b, fa, fb, ga, gb, C, piv, move, params):
    """dict(x: move's six numbers of b about piv, cov (of the pictures' part: the common plane held), X the n matched points, e0
    and e1 their miss (px) before and after, share of the last
    round's matches they are, leave(keep): x from some of them only) from the start C; dict(n) with too few."""
    from scipy.optimize import least_squares
    ts = _tops(a, fa, ga, fb, 5)
    Ka, Kb, Ta, Tb = (np.asarray(c[k], float) for k in ("K", "T_base_color") for c in (a, b))
    hs = np.array([t.h for t in ts])
    ray = lambda K, u: np.c_[(u - K[:2, 2]) / [K[0, 0], K[1, 1]], np.ones(len(u))]

    def plane(x):                          # the common table: tilt x[6:8] deg, height x[8] mm; the tops over it: x[9:] mm
        n = fa[0] + np.r_[np.radians(x[6:8]), 0]
        n /= np.linalg.norm(n)
        return n, (n - fa[0]) @ piv + fa[1] + x[8] * 1e-3 + hs + x[9:] * 1e-3

    def meet(x, m):                        # b's rays on it
        n, h = plane(x)
        T, h = move(x[:6], piv) @ Tb, h[m[2]]
        r = ray(Kb, m[1]) @ T[:3, :3].T
        X = T[:3, 3] + r * ((h - n @ T[:3, 3]) / (r @ n))[:, None]
        q = (X - Ta[:3, 3]) @ Ta[:3, :3] @ Ka.T
        return q[:, :2] / q[:, 2:] - m[0], X, n, T @ inv(Tb)

    def solve(m, x0):
        _, c, cnt = np.unique(np.floor(meet(x0, m)[1] / CELL_M).astype(int), axis=0, return_inverse=True, return_counts=True)
        w = np.sqrt(np.minimum(1, CELL_MATCHES / cnt[c.ravel()]))[:, None] / SIGMA_PX

        def res(x):
            e, _, n, M = meet(x, m)
            nb = M[:3, :3] @ fb[0]         # b's own table, moved
            gap = (nb @ (piv - M[:3, 3]) - fb[1]) - (fa[0] @ piv - fa[1] - x[8] * 1e-3)
            return np.r_[(e * w).ravel(), x[6:8] / TILT_DEG, np.degrees(nb - n)[:2] / TILT_DEG, x[8] / HEIGHT_M / 1e3,
                         gap / HEIGHT_M, x[9:] / TOP_SIGMA_M / 1e3]
        r = least_squares(res, x0, loss="soft_l1", x_scale="jac", max_nfev=30)
        return r.x, np.linalg.inv((r.jac.T @ r.jac)[:6, :6])

    x = np.r_[params(C, piv), np.zeros(3 + len(ts))]
    for r in NEAR_PX:
        n, h = plane(x)
        m = _matches(b, gb, move(x[:6], piv), ts, [(n, d) for d in h], r)
        used = np.ones(len(m[0]), bool)
        for far in KEEP_PX:
            if used.sum() < 10:
                return dict(n=int(used.sum()))
            x, cov = solve([q[used] for q in m], x)
            used = np.linalg.norm(meet(x, m)[0], axis=1) < far
    good = [q[used] for q in m]
    off = lambda x: np.linalg.norm(meet(x, good)[0], axis=1)
    return dict(x=x[:6], cov=cov, X=meet(x, good)[1], e0=off(0 * x), e1=off(x), share=float(used.mean()),
                n=int(used.sum()), matches=len(used), leave=lambda keep: solve([q[keep] for q in good], x)[0][:6])
