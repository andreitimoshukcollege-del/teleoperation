"""Dishes: a plate, a bowl, a roll of tape. One lathed body whose inside lies as low as the cameras' depth saw it.

A plate's inside lies only some mm over its underside, so a solid disc passes every test on the depth that allows for a
camera's error, and a solid is what the fit and turned.py make of it. A roll's hole shows in its outlines, so no solid
passes there and its hull stays, which is too large. Here

- outside() takes the width from the outlines: what is seen of a dish from above is the circle of its rim, and the depth has
  no usable pixel along it. They have the height too, between where the depth puts the rim and what it may miss of it;
- profile() reads each camera's own depth of the inside as heights over the distance to that circle's middle;
- fit() believes in a dish where the outlines are round, that profile rises to the rim in most directions and two cameras
  agree where the inside lies. A glossy top that reads too far does so up to its edge: it does not rise.
"""
import numpy as np
from scipy.optimize import least_squares

from . import turned
from .prim import LINE_M, NARROW_FX

SIDES = 64
BIN_M = 0.004                  # one step of the profile: a depth pixel
MOST_ARM = 8                   # outlines of the arm camera that are looked at, those with the longest borders
ROUND_PX = 1.5                 # a border pixel on the circles is this near them
ROUND_SHARE, LEAST_SHARE = 0.65, 0.5      # ... all cameras' border pixels together, and of one that counts: one fixed one at least
AGREE_M = 0.004                # two cameras see the same inside, as armdepth.AGREE
EDGE_PX = 4                    # the depth has no pixel to trust this near a rim
WAYS_SHARE = 0.65              # ... it rises in this share of the directions that are seen
LIKE_SHARE = 0.15              # two cameras' profiles differ by this share of their rise
ALIKE_M = 0.004                # ... and is the same all round: half its points are this near its profile
MIN_PX = 40
ROUND_M, OFF_M = 0.03, 0.015   # the table is looked at so far around a thing; a camera's depth is off by up to this
SHIFT_PX = (0.7, 1.0)          # how far a fixed camera's, an arm picture's place is off
LOW_M, RIM_M = (0.0015, 0.005), (0.012, 0.004)     # the depth has a rim this much too low, and at most (hollow.LOW_M); it is looked for this far in and out
ALONE_M, ALONE_WAYS, ALONE_ALIKE_M = 0.015, 0.8, 0.002     # an inside that one camera alone shows: deeper than any top reads too far (13 mm)
WALL_M, FOOT_M = (0.002, 0.012), 0.003    # a wall's thickness; a hole's bottom is the table, this near it as the depth has it
THICK_M, TOP_SHARE = 0.010, 0.6     # what is this wide at its top, seen at this share of the height, and falls to the table is a ring
_a = np.arange(SIDES) * 2 * np.pi / SIDES
RING = np.stack([np.cos(_a), np.sin(_a)], 1)


def circles(x):
    """(3, SIDES, 3): the circles at the plane, at half the height and at the rim. x: middle, radius and height of the
    rim, and the shares of its radius that the other two have."""
    r = x[2] * np.array([x[5], x[4], 1.0])
    P = np.concatenate([x[:2] + r[:, None, None] * RING, np.zeros((3, SIDES, 1))], 2)
    P[..., 2] = x[3] * np.array([0.0, 0.5, 1.0])[:, None]
    return P


def start(P):
    """What outside() begins with, from the points P alone."""
    lo, hi, tip = np.percentile(P, [2, 98, 99.5], axis=0)
    return np.r_[(lo[:2] + hi[:2]) / 2, max(np.mean(hi[:2] - lo[:2]) / 2, 0.01), max(tip[2] + LOW_M[0], 0.006), 0.9, 0.8]


def outside(P, sil, Tbp):
    """(x as circles() takes it, the share of each fixed outline's border on it, of the arm's outlines') by the outlines, or
    None. P: the thing's points in its plane's frame: the rim is not lower than they are, nor much higher. Two fixed outlines
    have width and height; the arm's, whose places are known less well, are only held against that, and help where one is left."""
    pics = []
    for v, m, ign in sil:
        y, x = np.flatnonzero(m.any(1)), np.flatnonzero(m.any(0))
        a, b = (max(i[0] - 9, 0) if len(i) else 0 for i in (y, x))       # only what is near the mask: it is ten times as fast
        o = turned.outline(*(i[a:y[-1] + 10, b:x[-1] + 10] for i in (m, ign)), 60) if len(y) else None
        if o is not None:
            px, M = o[0][o[1] == 0].numpy() + [b, a], v.T @ Tbp
            wrist = v.group == "wrist"
            pics.append((wrist, -len(px), len(pics), px @ RING.T + np.abs(RING).sum(1) / 2, v.K[:2] @ M[:3], M[2],
                         max(getattr(v, "off_px", 0.0), SHIFT_PX[wrist])))
    pics = [p for p in pics if not p[0]] + sorted(p for p in pics if p[0])[:MOST_ARM]
    x0 = start(P)

    def each(x):
        """How many pixels every border pixel lies outside the outline of x. No camera's place is known as well as a thing's
        size: each picture has its shift."""
        q = np.c_[circles(x).reshape(-1, 3), np.ones(3 * SIDES)]
        return [(d + x[6 + 2 * k:8 + 2 * k] @ RING.T - ((q @ A.T) / (q @ z)[:, None] @ RING.T).max(0)).max(1)
                for k, (_, _, _, d, A, z, _) in enumerate(pics)]

    def small(x):
        r = [np.sign(e) * np.sqrt(np.log1p((e / turned.SIL_PX / 2) ** 2)) * 2 * (60 / len(e)) ** 0.5 for e in each(x)]
        shift = x[6:].reshape(-1, 2) / np.array([[p[6]] for p in pics])
        return np.concatenate(r + [shift.ravel(), (x[4:6] - x0[4:6]) / 0.5])

    def slopes(x):
        """small()'s derivative: a picture's shift moves its own rows only, so all shifts are tried at once."""
        f, k = small(x), np.arange(len(pics))
        J, own = np.zeros((len(f), len(x))), np.r_[np.repeat(k, [len(p[3]) for p in pics]), np.repeat(k, 2), -1, -1]
        for i in range(6):
            J[:, i] = (small(x + 1e-6 * (np.arange(len(x)) == i)) - f) / 1e-6
        for i in (0, 1):
            d = (small(x + 1e-4 * ((np.arange(len(x)) >= 6) & (np.arange(len(x)) % 2 == i))) - f) / 1e-4
            for k in range(len(pics)):
                J[own == k, 6 + 2 * k + i] = d[own == k]
        return J

    def solved(x, tip, top, k=0):
        """x with every picture's shift, its rim between tip and top; k = 6: the shifts alone."""
        n = np.full(2 * len(pics), 15.0)
        lo, hi = np.r_[x0[:2] - 0.05, 0.005, tip, 0.2, 0.1, -n], np.r_[x0[:2] + 0.05, 0.25, top + 3e-6, 1, 1, n]
        y = np.clip(np.r_[x[:6], 0 * n], lo + 1e-6, hi - 1e-6)
        x = np.r_[y[:k], least_squares(lambda z: small(np.r_[y[:k], z]), y[k:], lambda z: slopes(np.r_[y[:k], z])[:, k:],
                                       bounds=(lo[k:], hi[k:]), x_scale=np.r_[[0.01] * 4, 0.3, 0.3, n / 15][k:], max_nfev=20).x]
        share.update({p[2]: float((np.abs(e) < ROUND_PX).mean()) for e, p in zip(each(x), pics)})
        return x

    if not pics or pics[0][0]:
        return None
    x, every, share, arms = x0, pics, {}, [p for p in pics if p[0]]
    pics = pics[:-len(arms)] if arms and len(pics) - len(arms) > 1 else pics
    for _ in range(4):              # then without the pictures (the arm's first) whose outlines are none of a round thing's: half of
        r = np.hypot(*(P[:, :2] - x[:2]).T) - x[2]           # the thing hidden, or something else in the mask
        rim = P[(r > -RIM_M[0]) & (r < RIM_M[1]), 2]              # what lies on it or stands beside it is no rim
        tip = np.percentile(rim, 99) if len(rim) >= MIN_PX else x0[3] - LOW_M[0]
        two = not pics[-1][0] and len(pics) > 1                   # one alone can't tell a wide thing from a high one
        x = solved(x, *np.maximum(tip + np.array([0, LOW_M[1]] if two else [LOW_M[0]] * 2), 0.006))
        bad = [p for p in pics if share[p[2]] < LEAST_SHARE]
        good = [p for p in pics if p not in ([q for q in bad if q[0]] or bad)]
        good = good if good and not good[0][0] else pics
        good = good + arms if two and len(good) == 1 else good
        if _ and len(good) == len(pics):
            break
        pics, x = good, x[:6]
    if two:
        pics = arms
        if arms:
            solved(x, x[3], x[3], 6)
        x[3] += turned.behind_edge([*x[:2], x[3]], sil, Tbp)
    return x[:6], [share[p[2]] for p in every if not p[0]], [share[p[2]] for p in pics if p[0]]


def profile(X, C, x, fx):
    """One camera's view of the inside: dict(h: median height over each step of the distance to the middle, nan unseen; rise:
    from the inside to the highest step; least: what it could be off by; ways, alike: see fit), None where it sees too little. X (n, 3), C
    in the plane's frame; fx its focal length (0: the arm's)."""
    far = np.linalg.norm(C - x[:3] * [1, 1, 0])
    edge = EDGE_PX * far / fx if fx else BIN_M
    d = X[:, :2] - x[:2]
    r = np.hypot(*d.T)
    z = X[(r > x[2] + edge) & (r < x[2] + edge + ROUND_M) & (np.abs(X[:, 2]) < OFF_M), 2]
    X = X - [0, 0, np.median(z) if len(z) >= MIN_PX else 0]     # a camera is off by as much on the table beside it
    k = (r < x[2] - edge) & (X[:, 2] < x[3] + 0.01) & (X[:, 2] > -0.012)
    r, h, way = r[k], X[k, 2], ((np.arctan2(d[k, 1], d[k, 0]) / np.pi + 1) * 6).astype(int) % 12
    n = int(x[2] / BIN_M) + 1
    b = (r / BIN_M).astype(int)
    p = np.array([np.median(h[b == i]) if (b == i).sum() >= 4 else np.nan for i in range(n)])
    seen = np.flatnonzero(~np.isnan(p))
    top = seen[np.argmax(p[seen])] if len(seen) >= 3 else 0
    inner = r < 0.5 * top * BIN_M
    least = AGREE_M + LINE_M * (far * NARROW_FX / fx if fx else 1.0)
    if len(r) >= MIN_PX and len(seen) >= 3 and top < n / 2:
        return dict(rise=0.0, least=least, ways=0.0, alike=0.0)         # highest near its middle: it has no inside
    if len(r) < MIN_PX or inner.sum() < 8:
        return None
    floor = np.median(h[inner])
    up = [np.median(h[w]) - floor for i in range(12) if (w := (way == i) & (b >= top - 1)).sum() >= 3]
    return dict(h=p, rise=float(p[top] - floor), least=least, floor=float(floor), top=float(p[top]),
                ways=float(np.mean(np.array(up) > least)) if len(up) >= 5 else 0.0, alike=float(np.nanmedian(np.abs(h - p[b]))))


def agree(a, b):
    """Whether two cameras see one inside: the same profile but for an offset and a scale. Some materials read up to 13 mm too
    far from the side, the top of a black roll or a white plate as a whole, so heights are not held against each other; and a
    camera's place is off by up to a step."""
    p, q = ((c["h"] - c["floor"]) / c["rise"] for c in (a, b))
    d = [np.abs(p[1:-1] - q[1 + i:len(q) - 1 + i]) for i in (-1, 0, 1)]
    return any((~np.isnan(e)).sum() >= 3 and np.nanmean(e) < LIKE_SHARE for e in d)


def arm(kept, P):
    """The arm camera's look at the thing of the points P (base) as fit() takes the looks, from armdepth.keep's frames: []
    where it saw nothing of it."""
    K, frames = kept or (None, [])
    c, out = (P.min(0) + P.max(0)) / 2, []
    far = np.linalg.norm(P - c, axis=1).max() + 0.03
    for T, d in sorted(frames, key=lambda f: np.linalg.norm(f[0][:3, :3] @ c + f[0][:3, 3])):
        q = T[:3, :3] @ c + T[:3, 3]
        if len(out) < MOST_ARM and q[2] > 0.1:
            u, v, w = *(K @ q / q[2])[:2], K[0, 0] * far / q[2]
            (a, b), (e, f) = np.maximum([u - w, v - w], 0).astype(int), np.maximum([u + w, v + w], 0).astype(int)
            y, x = np.nonzero(d[b:f:2, a:e:2])
            z = d[b:f:2, a:e:2][y, x].astype(float)
            X = np.stack([(a + 2 * x - K[0, 2]) / K[0, 0] * z, (b + 2 * y - K[1, 2]) / K[1, 1] * z, z], 1)
            if len(X) >= 4 * MIN_PX:
                out.append(((X - T[:3, 3]) @ T[:3, :3], -T[:3, :3].T @ T[:3, 3]))
    return [("arm", np.mean([C for _, C in out], 0), np.concatenate([X for X, _ in out]), 0)] if out else []


def lathe(under, over):
    """(V, F) of the closed body between two rows of (radius, height), both from the middle out."""
    p = np.concatenate([under, over[::-1]])
    V = np.concatenate([p[:, None, :1] * RING, np.repeat(p[:, None, 1:], SIDES, 1)], 2).reshape(-1, 3)
    i, j = np.arange(len(p))[:, None] * SIDES, np.roll(np.arange(len(p)), -1)[:, None] * SIDES
    a, b = np.arange(SIDES), (np.arange(SIDES) + 1) % SIDES
    F = np.concatenate([np.stack([i + a, i + b, j + b], 2).reshape(-1, 3), np.stack([i + a, j + b, j + a], 2).reshape(-1, 3)])
    return V, F


def body(x, a):
    """((V, F) in the plane's frame, text) of the dish: the outside x, the inside as the camera with the profile a has it."""
    ok = ~np.isnan(a["h"])
    r, p, R, H = ((np.arange(len(ok)) + 0.5) * BIN_M)[ok], a["h"][ok], x[2], x[3]
    i = int(np.argmax(p > (a["floor"] + a["top"]) / 2))
    if i and a["floor"] < FOOT_M and a["top"] > TOP_SHARE * H and R - r[i] > THICK_M and \
            p[min(i + 1, len(p) - 1)] - a["floor"] > 0.75 * a["rise"]:
        hole = np.interp((a["floor"] + a["top"]) / 2, p[i - 1:i + 1], r[i - 1:i + 1])
        return lathe(np.array([[hole, 0], [R, 0], [R, H]]), np.array([[hole, H], [R - 1e-4, H]])), \
            f"a ring, its hole {hole * 2000:.1f} mm wide"
    p = np.maximum.accumulate(np.clip(p + max(WALL_M[0] - a["floor"], 0), WALL_M[0], H))      # no inside lies under the table
    over = np.concatenate([[[1e-4, p[0]]], np.stack([r, p], 1), [[R - WALL_M[0], H], [R, H]]])
    out = np.interp(over[:, 0], np.maximum.accumulate([R * x[5], R * x[4] + 1e-6, R + 2e-6]), [0, H / 2, H])
    under = np.stack([over[:, 0], np.clip(out, np.maximum(over[:, 1] - WALL_M[1], 0), over[:, 1] - WALL_M[0])], 1)
    return lathe(under, over), f"a dish, its floor {p[0] * 1000:.1f} mm high"


def fit(P, sil, Tbp, looks):
    """((V base, F) or None, text): the dish that a thing is, or why it is none. P: its points (base); sil, Tbp:
    Build.fit_inputs; looks: [(the camera's name, its centre, its depth points (base), its focal length)]."""
    Tpb = np.linalg.inv(Tbp)
    to = lambda X: X @ Tpb[:3, :3].T + Tpb[:3, 3]
    P = to(P)
    x, far = start(P), np.ptp(P, axis=0).max() + ROUND_M
    looks = [(n, to(C[None])[0], X[np.abs(X - P.mean(0)).max(1) < far], fx) for n, C, X, fx in ((n, C, to(X), fx) for n, C, X, fx in looks)]
    if not any((a := profile(X, C, x, fx)) and a["rise"] > a["least"] / 2 for n, C, X, fx in looks):
        return None, "no dip"                                # most things: none of the outlines has to be looked at
    got = outside(P, sil, Tbp)
    if got is None:
        return None, "no fixed outline"
    x, near, arms = got
    said = f"{x[2] * 2000:.1f} mm wide, {x[3] * 1000:.1f} mm high, on its outlines {np.round(near, 2)}, the arm's {np.round(arms, 2)}"
    seen = {n: a for n, C, X, fx in looks if (a := profile(X, C, x, fx)) is not None}
    dips = {n: a for n, a in seen.items() if a["rise"] > a["least"]}
    clear = {n: a for n, a in dips.items() if a["ways"] >= WAYS_SHARE and a["alike"] < ALIKE_M}
    borne = {n for n, a in clear.items() if any(agree(a, b) for m, b in dips.items() if m != n)}
    if len(borne) < 3 and (max(near) < LEAST_SHARE or np.mean(near + arms) < ROUND_SHARE):       # three cameras saw it round
        return None, f"not round: {said}"
    said += "; " + ", ".join(f"{n} rises {a['rise'] * 1000:.1f} mm ({a['least'] * 1000:.0f}) in {a['ways']:.2f}, alike to "
                             f"{a['alike'] * 1000:.1f}" for n, a in seen.items())
    borne |= {n for n, a in clear.items() if a["rise"] > ALONE_M and a["ways"] >= ALONE_WAYS and a["alike"] < ALONE_ALIKE_M
              and all(b["rise"] > b["least"] / 2 for b in seen.values())}           # and no other camera sees it level
    for n in sorted(borne, key=lambda n: (n != "arm", dips[n]["floor"])):         # the arm is nearest and looks in from above
        (V, F), text = body(x, dips[n])
        return ((V + [x[0], x[1], 0]) @ Tbp[:3, :3].T + Tbp[:3, 3], F), f"{text}, by {n}; {said}"
    return None, f"no inside that two cameras see, or one clearly: {said}"
