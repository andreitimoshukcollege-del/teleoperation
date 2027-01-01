"""How well does a scene explain what the cameras saw? One score for whole scenes, from all pictures at once.

A scene is a list of bodies in front of a plane. It is laid over every picture that sees a region and four kinds of
evidence are taken over the same pixels for every scene, each kept apart:

- outline: how far the visible silhouette's edge lies from the edge of the thing's mask, both ways, after one slide of the
  picture, at a cost (the cameras' places are off by some mm);
- depth: measured against rendered depth, cut off at CUT_M, after one shift of the thing's depth in that picture, at a cost:
  depth cameras see a dark or shiny thing some mm too near or too far as a whole;
- through: the scene stands in front of what the camera measured: the camera looks through it;
- unexplained: something measured stands in front of everything in the scene.

Every deviation d counts min((d / sigma)^2, MOST): one bad pixel cannot decide. The fixed depth cameras' sigma comes from the
recording itself (scatter). Nothing here knows what is true.
"""
from dataclasses import dataclass, replace

import cv2
import numpy as np

CUT_M = 0.015            # a larger error in depth is no error of measurement: something else is there
MOST = 9.0               # three sigma: worse than that is just wrong
SIDE = 112               # px: the longer side of a crop; larger ones are taken coarser
NEAR_BODY = 0.3          # a body belongs to the masks when this share of what is seen of it lies in them
MIN_PX = 30              # fewer pixels of the region than this: the picture says nothing
BESIDE_M = 0.02          # this near to a thing the table's own depth is asked how good the picture is
STEP_M = 0.02            # a step in the measured depth: its neighbours are mixtures of both sides


@dataclass(frozen=True)
class Camera:
    """One kind of camera: errors of one sigma (m), how far it may slide (m)."""
    edge: float
    depth: float
    beyond: float        # a deviation in depth over this is not the camera's
    slide: float
    shift: float         # what a surface's colour and gloss shift the depth of a whole thing by (m, one sigma)


FIXED = Camera(edge=0.0020, depth=0.0030, beyond=0.008, slide=0.0080, shift=0.006)
ARM = Camera(edge=0.0025, depth=0.0045, beyond=0.010, slide=0.0080, shift=0.003)


def caster(bodies):
    """A scene for casting rays: body k is geometry k."""
    import open3d as o3d
    s = o3d.t.geometry.RaycastingScene(nthreads=4)
    for V, F in bodies:
        s.add_triangles(np.ascontiguousarray(V, np.float32), np.ascontiguousarray(F, np.uint32))
    return s


def cast(scene, rays, n):
    """(depth along each ray, inf where nothing; which body, -1)."""
    if not n or not len(rays):
        return np.full(len(rays), np.inf, np.float32), np.full(len(rays), -1)
    import open3d as o3d
    r = scene.cast_rays(o3d.core.Tensor(rays), nthreads=4)
    t, g = r["t_hit"].numpy(), r["geometry_ids"].numpy().astype(np.int64)
    return t, np.where(np.isfinite(t), g, -1)


def signed(m):
    """Distance (px) of every pixel to the edge of m, inside positive."""
    far = lambda a: cv2.distanceTransform(a.astype(np.uint8), cv2.DIST_L2, 5) - 0.5
    return np.where(m, far(m), -far(~m))


def rim(m):
    """The pixels of m at its edge."""
    return m & (cv2.erode(m.astype(np.uint8), np.ones((3, 3), np.uint8), borderType=cv2.BORDER_CONSTANT, borderValue=1) == 0)


def grown(m, px=1):
    return cv2.dilate(m.astype(np.uint8), np.ones((2 * px + 1,) * 2, np.uint8)) > 0


class Look:
    """One picture's crop over the region: its rays, and what it measured there."""

    def __init__(self, view, corners, camera, depth=None, mask=None, ignore=None, side=SIDE):
        self.name, self.cam, self.ok, self.depth, self.mask = view.name, camera, False, None, None
        uv, z = view.project(corners)
        if (z < 0.08).any():
            return
        lo = np.maximum(np.floor(uv.min(0)).astype(int) - 3, 0)
        hi = np.minimum(np.ceil(uv.max(0)).astype(int) + 4, [view.w, view.h])
        if mask is not None:                            # a mask larger than the region is seen whole, up to the same again
            x, y = np.flatnonzero(mask.any(0)), np.flatnonzero(mask.any(1))
            if len(x):
                more = (hi - lo) // 2
                lo, hi = np.maximum(np.minimum(lo, [x[0] - 3, y[0] - 3]), np.maximum(lo - more, 0)), np.minimum(
                    np.maximum(hi, [x[-1] + 4, y[-1] + 4]), np.minimum(hi + more, [view.w, view.h]))
        if (hi - lo < 6).any():
            return
        s = max(1, int(np.ceil((hi - lo).max() / side)))
        w, h = (hi - lo) // s
        u, v = np.meshgrid(lo[0] + (np.arange(w) + .5) * s - .5, lo[1] + (np.arange(h) + .5) * s - .5)
        self.shape, self.mm = (h, w), float(np.median(z)) * s / float(view.K[0, 0])     # m a pixel, at the region
        R = view.T[:3, :3]
        d = np.stack([(u - view.K[0, 2]) / view.K[0, 0], (v - view.K[1, 2]) / view.K[1, 1], np.ones(u.shape)], -1) @ R
        self.rays = np.concatenate([np.broadcast_to(view.C, d.shape), d], -1).reshape(-1, 6).astype(np.float32)
        cut = lambda a: np.asarray(a)[lo[1]:lo[1] + h * s, lo[0]:lo[0] + w * s]
        share = lambda a: cut(a).astype(np.float32).reshape(h, s, w, s).mean((1, 3))
        if mask is not None:
            self.mask, self.ignore = share(mask) > .5, share(ignore) > .3
            # where the picture ends is no edge of the thing
            self.ignore[:, [x for x, end in ((0, lo[0] == 0), (-1, hi[0] >= view.w - s)) if end]] = True
            self.ignore[[y for y, end in ((0, lo[1] == 0), (-1, hi[1] >= view.h - s)) if end]] = True
            self.to_mask, self.edge = signed(self.mask), rim(self.mask)
        if depth is not None:
            full = np.nan_to_num(cut(depth)).astype(np.float32)
            k = np.ones((3, 3), np.uint8)
            step = cv2.dilate(full, k) - cv2.erode(np.where(full > 0, full, 99).astype(np.float32), k) > STEP_M
            self.depth = np.where(step, 0, full)[s // 2::s, s // 2::s][:h, :w]
        self.ok = mask is None or bool(self.mask.any())

    def hide(self, lo, hi):
        """What was measured in front of the whole box (the robot's arm, mostly) only hides what is in it."""
        if self.depth is not None:
            C, d = self.rays[:, :3], self.rays[:, 3:]
            with np.errstate(all="ignore"):
                a, b = (lo - C) / d, (hi - C) / d
                enter = np.nanmax(np.minimum(a, b), 1).reshape(self.shape)
            self.depth = np.where(self.depth < enter, 0, self.depth)


class Region:
    """The pictures of one place on the table, and all that stands there but is not in question (others)."""

    def __init__(self, box, plane, others, fixed_depth=(), arm_depth=(), masks=(), most_arm=24):
        """box: (lo, hi) m; plane (n, d); others [(V, F)]; *_depth [(view, m)], the fixed ones
        with their Camera from scatter() behind; masks [(view, mask, ignore, fixed?)]."""
        c = np.array([[box[i >> k & 1][k] for k in range(3)] for i in range(8)], float)
        arm = [Look(v, c, ARM, depth=d) for v, d in arm_depth]
        fix = [Look(v, c, *(cam or [FIXED]), depth=d) for v, d, *cam in fixed_depth]
        for k in fix + arm:
            if k.ok:
                k.hide(*np.asarray(box))
        arm = [k for k in arm if k.ok and (k.depth > 0).sum() > 4 * MIN_PX]
        worth = [(k.depth > 0).sum() * k.mm ** 2 for k in arm]
        keep = sorted(np.argsort(worth)[::-1][:2 * most_arm:2 if len(arm) > 2 * most_arm else 1][:most_arm])
        self.looks = [k for k in fix + [arm[i] for i in keep]
                      + [Look(v, c, FIXED if fx else ARM, mask=m, ignore=g) for v, m, g, fx in masks] if k.ok]
        self.rays = np.concatenate([k.rays for k in self.looks]) if self.looks else np.zeros((0, 6), np.float32)
        self.cuts = np.cumsum([0] + [len(k.rays) for k in self.looks])
        n, d = np.asarray(plane[0], float), float(plane[1])
        with np.errstate(all="ignore"):
            g = -(self.rays[:, :3] @ n + d) / (self.rays[:, 3:] @ n)
        self.ground = np.where(g > 0.05, g, np.inf).astype(np.float32)
        self.others = cast(caster(others), self.rays, len(others))[0]

    def frame(self, scenes, pad=0.0):
        """Fix the pixels over which depth is compared: what any of these scenes covers, and pad (m) round it."""
        hits = [cast(caster(b), self.rays, len(b))[0] for b in scenes]
        for k, a, b in zip(self.looks, self.cuts, self.cuts[1:]):
            if k.depth is not None:
                front = np.minimum(self.others[a:b], self.ground[a:b] + .003)
                reg = np.any([t[a:b] < front for t in hits] or [np.zeros(b - a, bool)], 0).reshape(k.shape)
                k.region = (grown(reg, max(1, round(pad / k.mm))) if pad else reg) & (k.depth > 0)
        return self

    def scores(self, scenes):
        """After frame(), for scenes [[(V, F), ...], ...]: [{(kind, "fixed" or "arm"): [(picture, sum over it, its pixels or
        edge points, the region's pixels, m a pixel)]}]."""
        hits = [cast(caster(b), self.rays, len(b)) for b in scenes]
        out = [{} for _ in scenes]
        for k, a, b in zip(self.looks, self.cuts, self.cuts[1:]):
            oth, gr = self.others[a:b].reshape(k.shape), self.ground[a:b].reshape(k.shape)
            own = [(t[a:b].reshape(k.shape), g[a:b].reshape(k.shape)) for t, g in hits]
            who = "arm" if k.cam is ARM else "fixed"
            if k.mask is not None:
                for o, (t, g) in zip(out, own):
                    r = self._outline(k, t, g, oth)
                    if r:
                        o.setdefault(("outline", who), []).append((k.name, *r, int(k.mask.sum()), k.mm))
                continue
            reg, c, n = k.region, k.cam, int(k.region.sum())
            if n < MIN_PX:
                continue
            for o, (t, _) in zip(out, own):
                z = np.minimum(np.minimum(t, oth), gr)[reg]
                e = k.depth[reg] - np.where(np.isfinite(z), z, 9)
                mine, off = (t < np.minimum(oth, gr))[reg], 0.0
                near = mine & (np.abs(e) < 4 * c.shift)
                if near.sum() >= MIN_PX / 2:
                    off = float(np.median(e[near])) / (1 + (c.depth / c.shift) ** 2)
                    e[mine] -= off
                e[(e > 0) & ~np.isfinite(np.minimum(t, oth)[reg])] = 0          # nothing is claimed there
                rho = np.minimum((np.clip(e, -CUT_M, CUT_M) / c.depth) ** 2, MOST)
                for kind, x in (("depth", rho), ("through", (e > c.beyond) * MOST), ("unexplained", (e < -c.beyond) * MOST)):
                    cost = min((off / c.shift) ** 2, MOST) / 3 * mine.sum() if kind == "depth" else 0.0
                    o.setdefault((kind, who), []).append((k.name, float(x.sum() + cost), n, n, k.mm))
        return out

    @staticmethod
    def _outline(k, t, g, oth):
        """(sum of rho over the edge points, their number) of one picture, None when it cannot say."""
        c, seen, S = k.cam, (g >= 0) & (t < oth), np.zeros(k.shape, bool)
        for i in np.unique(g[seen]):                                # a body without a mask here is not held against the scene
            m = seen & (g == i)
            if (m & (k.mask | k.ignore)).sum() >= NEAR_BODY * m.sum() and (m & k.mask).any():
                S |= m
        bad = grown(k.ignore | ((g >= 0) & (t >= oth)))
        q = k.edge & ~bad
        if q.sum() < 8:
            return None
        if not S.any():
            return MOST * float(q.sum()), int(q.sum())
        to = signed(S)
        p = rim(S) & ~bad
        gy, gx = np.gradient(k.to_mask)
        hy, hx = np.gradient(to)
        r = np.r_[k.to_mask[p] - .5, .5 - to[q]] * k.mm           # + : the mask reaches further than the body
        n = -np.r_[np.c_[gx[p], gy[p]], np.c_[hx[q], hy[q]]]                    # outwards
        w = np.r_[np.full(p.sum(), .5 / max(p.sum(), 1)), np.full(q.sum(), .5 / q.sum())]
        slide = np.zeros(2)
        for _ in range(3):                              # the slide, by the points it can explain
            u = n * (w * (np.abs(r - n @ slide) < 4 * c.edge))[:, None] / c.edge ** 2
            slide = np.linalg.solve(u.T @ n + np.eye(2) / c.slide ** 2, u.T @ r)
        rho = np.minimum(((r - n @ slide) / c.edge) ** 2, MOST)
        return float((w * rho).sum() + min((slide @ slide) / c.slide ** 2, MOST) / 3) * int(q.sum()), int(q.sum())


def scatter(depths, plane, bodies, masks):
    """[Camera] for each of the fixed depth pictures [(view, m)]: how far its depth can be trusted in THIS recording. Close to
    where things stand, light from their sides spoils the depth of the table: on some days by 3 mm, on others by 20. There the
    truth is known, it is the table wherever no picture's mask has a thing. bodies [(V, F)]; masks [(view, mask)]."""
    out = [FIXED] * len(depths)
    if not bodies:
        return out
    n, d0, sc = np.asarray(plane[0], float), float(plane[1]), caster(bodies)
    P = np.concatenate([np.asarray(V) for V, _ in bodies])
    lo, hi = P.min(0) - BESIDE_M, P.max(0) + BESIDE_M
    corners = np.array([[(lo, hi)[i >> k & 1][k] for k in range(3)] for i in range(8)])
    for i, (v, d) in enumerate(depths):
        k = Look(v, corners, FIXED, depth=d, side=2 * SIDE)
        if not k.ok:
            continue
        t = cast(sc, k.rays, len(bodies))[0]
        with np.errstate(all="ignore"):
            g = -(k.rays[:, :3] @ n + d0) / (k.rays[:, 3:] @ n)
        z, thing = k.depth.reshape(-1), (t < g + .003).reshape(k.shape)
        near = grown(thing, max(1, round(BESIDE_M / k.mm))) & ~grown(thing)
        near = np.flatnonzero(near.reshape(-1) & (z > 0) & (np.abs(z - g) < 2 * CUT_M))
        at, free = k.rays[near, :3] + k.rays[near, 3:] * z[near, None], np.ones(len(near), bool)
        for w, m in masks:
            uv, zc = w.project(at)
            x, y = np.round(uv).astype(int).T
            here = (zc > 0) & (x >= 0) & (y >= 0) & (x < w.w) & (y < w.h)
            free[here] &= ~np.asarray(m)[y[here], x[here]]
        if free.sum() >= MIN_PX:
            q = float(np.quantile(np.abs(z - g)[near[free]], .68))
            out[i] = replace(FIXED, depth=max(FIXED.depth, q), beyond=max(FIXED.beyond, FIXED.beyond / FIXED.depth * q))
    return out


# what each kind of evidence weighs, chosen on made-up tables with a known truth: the arm's pictures are nearer
WEIGHTS = {("outline", "fixed"): 0.5, ("outline", "arm"): 1.0, ("depth", "fixed"): 0.5, ("depth", "arm"): 1.0,
           ("through", "fixed"): 0.5, ("through", "arm"): 1.0, ("unexplained", "fixed"): 1.0, ("unexplained", "arm"): 1.0}


DOUBTFUL = 0.685          # total() of a part as it stands: 9 of 10 right ones of simulated tables lie below


def total(evidence):
    """The one score of a scene, smaller is better: the mean over the kinds of evidence had, each weighed."""
    w = {k: x for k, x in WEIGHTS.items() if evidence.get(k)}
    return sum(x * float(np.mean([e[1] / e[2] for e in evidence[k]])) for k, x in w.items()) / max(len(w), 1)


def gain(old, new):
    """By how much new explains the pictures better than old (both from one scores()): only over pictures that judge both."""
    both = {k: {e[0] for e in old[k]} & {e[0] for e in new[k]} for k in old if k in new}
    a, b = ({k: [e for e in x[k] if e[0] in n] for k, n in both.items()} for x in (old, new))
    return total(a) - total(b)


# ----------------------------------------------------------------------------------------------- of a finished scan (case.py)
def bodies_of(case):
    """{seed id: (V, F)} of the scan's parts as they stand."""
    return {i: case.parts[n] for i, n in case.name.items()}


def trusted(case, bodies, inputs):
    """[(view, m, Camera)] of the fixed cameras beside these bodies; inputs: the masks, as case.inputs."""
    masks = [(v, m) for s in case.seeds for v, m, _ in inputs[s.id] if case.views[v.name]["plate"]]
    return [(v, d, c) for (v, d), c in zip(case.fixed, scatter(case.fixed, case.plane, list(bodies.values()), masks))]


def around(case, seeds, bodies, inputs, trust, also=()):
    """The Region of some seeds that may be one thing. It carries scene: the bodies they have now; all other bodies stand in the
    way as they are. trust: trusted(case, bodies, inputs); also: points of bodies that will be tried there, so that the
    pictures are cut wide enough for them."""
    ids = {s.id for s in seeds}
    scene = [b for i, b in bodies.items() if i in ids]
    P = np.concatenate([V for V, _ in scene] + list(also) + [s.P for s in seeds])
    masks = {}
    for s in seeds:
        for v, m, g in inputs[s.id]:
            g = getattr(v, "unseen", g) & ~m
            if v.name in masks:                     # one outline of all of them
                _, m0, g0 = masks[v.name]
                m, g = m0 | m, g0 & g & ~(m0 | m)
            masks[v.name] = v, m, g
    beside = [b for i, b in bodies.items() if i not in ids] + [case.parts[n] for n in case.lost]
    R = Region((P.min(0) - 0.015, P.max(0) + 0.015), case.plane, beside, trust, case.armd,
               [(v, m, g, case.views[v.name]["plate"]) for v, m, g in masks.values()])
    R.scene = scene
    return R


def scores(case):
    """{seed id: total() of the part made of it as it stands, None where no picture says anything}."""
    bodies, out = bodies_of(case), {}
    trust = trusted(case, bodies, case.inputs)
    for s in case.seeds:
        if s.id in bodies:
            R = around(case, [s], bodies, case.inputs, trust)
            e = R.frame([R.scene], 0.01).scores([R.scene])[0]
            out[s.id] = total(e) if e else None
    return out
