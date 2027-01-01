"""What became of every known thing: there, moved, gone, hidden, or it can't be told (``report``'s words), from pairs of ``View``s.

Each camera is compared with its own earlier depth, pixel by pixel: the same, looked through (deeper than what stood there) or in
front (nearer). A thing has left its place when that place is MEASURED empty, twice running; a missing reading says nothing, and what
is in front only hides. A thing that left is "unsure" as long as something says it may only stand elsewhere, and "gone" once the search
has looked at that, still, and not found it (``States._held``). Where a thing is too flat for a pixel to tell, all its pixels together
do, or its colours. Rather "unsure" than a move nobody made. The depth's noise alone can make the search find another place, or none: a new
place is told once a second look, at later pictures, finds it too.
"""
from __future__ import annotations

from dataclasses import dataclass, field, replace
from typing import Optional

import cv2
import numpy as np

from ..watch_detect import WatchConfig, dissimilarity
from .report import GONE, HIDDEN, MOVED, THERE, UNSURE, Thing
from .view import COLUMN_M, Scene, View, table_top

SAME, THROUGH, FRONT = 1, 2, 3
FITS_M = 0.025              # the old depth this near the drawn thing is of the thing
FLOOR_M, PER_M, SIGMAS = 0.003, 0.003, 3        # a pixel differs beyond this, this times its depth, and three times its spread (measured:
                                                # one in a thousand beyond 5 mm at 0.7 m, both on the simulated tables and in the lab)
PAIR_S = 0.5                # a camera's last picture stands for it so long
FRESH_S = 1.0               # two readings further apart don't confirm each other
OLDEST_S = 4.0              # ... unless no picture of that camera lies between them: then up to this. Pictures 3 s apart, each up to a third late; in
                            # the slowest recorded runs 7 of 1340 gaps were longer. After a longer one a picture stands alone: "unsure", never "gone"
AREA_M2 = 4e-4              # less than this of a thing that tells isn't judged
JUDGED = 0.30               # ... nor when less than this share of it is measured now
EMPTIED = 0.70              # looked through over this share of what is measured: not there any more
PATCH_M2 = 3e-4             # this much of it looked through: something about it changed
CRUMB_M2 = 1e-4             # ... in pieces no smaller than this
COVERED = 0.50              # this much of it behind something else, or behind the robot: hidden
FLAT_M = 0.004              # a thing standing out this much is told from its background by all its pixels together
FLAT_PX = 60
COLOUR_PX = 80
COLOUR_SAME, COLOUR_OTHER = 0.25, 0.60          # share of a thing's colour pixels that differ
SHIFT_M, SHIFT_SIGMAS = 0.006, 3                # a place nearer than this to the old one isn't another place
AGAIN_S = (1, 2, 4, 8)      # a search that found nothing is made again after so long
NEW_M2 = 3e-4               # ... for a thing that is gone: when at least this much new surface is seen
TILE = 16                   # px; the table is compared tile by tile
TILE_M, BUMPED = 0.004, 0.30                    # so many of its tiles this far off: the camera isn't where it was
CONFIRM_S = 0.35, 2.0       # a step of a thing whose old place isn't seen empty counts when it is found again, this much later
LOOKS = 3                   # with slow pictures so many looks in vain are forgiven where all that is measured fits the thing: "two places fit alike"
OTHER_END = 25              # deg: ends of a thing further apart than this are two
INSIDE = 0.2                # a place this much inside another thing is that thing's
ADDED_IN = 0.35             # ... and with this share of an added thing in it, the place is the added thing's
STEP = 0.1                  # a thing whose old place isn't seen empty can only have made a step: it stands this much where it stood
BESIDE_PX = 3               # this near the robot's pixels what stands in front may be the robot
SOON_S = 0.4                # a surface that fewer than two searches have looked at since it stands still is searched again so soon after the
                            # pictures of the last one. Two in vain are an answer: the depth's noise alone can make one miss
LATER_S = 1.8               # any new surface, searched or not, holds "gone" back so long: with the next report no more than 2 s
END_S = 8.0                 # ... and what may well be the thing itself so long: the slowest find took 5.4 s
LIKE = 0.25                 # new surface of so many of the thing's own pixels may be the thing: a hand or the gripper covers some of it
BEFORE_S = 1.0              # what stood there so long before the thing was last seen in its place isn't the thing
CARRIED_M, CARRIED_S = 0.01, 1.5                # the simulation carries a thing that went so far within so long: it writes a line a second
STANDS = 0.30               # this much of a thing's place in the simulation has something new in it: it may be the thing
CHANGING = 0.10             # share of a thing's pixels that say something else than in the last picture


def finder():
    """The function that finds a thing's new place (``live.place``)."""
    try:
        from .place import place
    except ImportError:
        return None
    return place


def _least(d):
    """The nearest reading in a 3 x 3 window; inf where there is none."""
    return cv2.erode(np.where(d > 0, d, np.inf).astype(np.float32), np.ones((3, 3), np.uint8), borderValue=np.inf)


def _most(d):
    return cv2.dilate(np.where(np.isfinite(d), d, 0).astype(np.float32), np.ones((3, 3), np.uint8), borderValue=0)
SLOW = 2.5                  # with pictures more than FRESH_S apart what waits for a next one waits so many times as long as they are apart: one without
                            # a reading also keeps the one after it from being confirmed


def pause(cams, t):
    """How long to wait for a next picture at least, by the longest that one of these cameras now takes from picture to picture; 0: the usual
    times will do."""
    return SLOW * max((s for c in cams for s in (c.gap, t - c.t) if FRESH_S < s <= OLDEST_S), default=0.0)


class _Cam:
    """One camera: what it saw when the scan was made, kept in step with what has moved since, and which pixels are whose."""

    def __init__(self, v: View, scene: Scene):
        self.scene, (self.h, self.w), self.K, self.T = scene, v.ref.shape, v.K, v.T
        self.ref, self.spread = v.ref, v.spread
        self.base = v.ref.copy()                                # its earlier depth, brought up to date where a thing left or came
        self.stale = np.zeros_like(v.robot)                     # base is still of a thing that left
        self.want = np.zeros_like(v.robot)                      # base is still of what a thing that came now covers
        x, y = (np.arange(self.w) - v.K[0, 2]) / v.K[0, 0], (np.arange(self.h) - v.K[1, 2]) / v.K[1, 1]
        self.ray = np.stack(np.broadcast_arrays(x[None], y[:, None], np.float64(1)), -1) @ v.T[:3, :3]     # base_link, z = 1
        self.things, self.mount = scene.objects, scene.mount(v.cam)
        self.layers = np.full((len(self.things) + 1, self.h, self.w), np.inf, np.float32)
        self.slant = np.zeros_like(self.layers)                 # a pixel's area over its depth squared
        self.layers[-1], self.slant[-1] = self._draw(without=self.things + self.mount)
        self.label = np.zeros((self.h, self.w), np.uint8)       # of the last picture
        self.last_label, self.last_t = self.label.copy(), np.full((self.h, self.w), -np.inf)
        self.depth, self.t, self.gap = None, -np.inf, np.inf    # gap: from the picture before to the last one
        self.since = np.full((self.h, self.w), np.inf)          # when what nothing explains came to stand there, and how far it is; inf: nothing does
        self.how_far = np.zeros((self.h, self.w), np.float32)
        self.draw(self.things)
        self.own0, self.tells0 = self.own & (self.who >= 0), self.tells
        self.who0, self.area0 = self.who, self.area

    def _draw(self, **which):
        d, _, n = self.scene.render(self.T, self.K, self.w, self.h, **which)
        cos = np.abs((n * self.ray).sum(-1)) / np.linalg.norm(self.ray, axis=-1)
        return np.where(d > 0, d, np.inf), 1 / (self.K[0, 0] * self.K[1, 1] * np.maximum(cos, 0.17))

    def draw(self, parts):
        """These things stand elsewhere, or not at all."""
        for i in parts:
            k = self.things.index(i)
            gone = self.scene.parts[i].name in self.scene.away
            self.layers[k], self.slant[k] = (np.inf, 0) if gone else self._draw(only=(i,))
        o = np.argpartition(self.layers, 1, axis=0)[:2] if len(self.layers) > 1 else np.zeros((2, self.h, self.w), int)
        d = np.take_along_axis(self.layers, o, 0)
        a = d[0] <= d[1]
        k, self.front, behind = np.where(a, o[0], o[1]), np.where(a, d[0], d[1]), np.where(a, d[1], d[0])
        seen = np.isfinite(self.front)
        self.who = np.where(seen & (k < len(self.things)), k, -1)                               # index in things
        self.table = seen & (k == len(self.things))
        with np.errstate(invalid="ignore"):
            self.E = np.where(seen, behind - self.front, 0)                                     # how much deeper once it is gone
            self.area = np.where(seen, np.take_along_axis(self.slant, k[None], 0)[0] * np.where(seen, self.front, 0) ** 2, 0)
        self.pixels = np.flatnonzero(self.who >= 0)
        self.whose, self.areas = self.who.reshape(-1)[self.pixels], self.area.reshape(-1)[self.pixels]
        self.colour = None                                                                      # whose the colour picture's pixels are
        self.rebase()

    def rebase(self):
        self.thr = FLOOR_M + PER_M * self.base + SIGMAS * np.maximum(self.spread, 0.0005)
        self.own = (self.base > 0) & np.isfinite(self.front) & (np.abs(self.base - np.where(np.isfinite(self.front), self.front, 0)) < FITS_M)
        self.deep = self.front + self.E - self.base                                              # from its earlier depth to what lies behind; inf: nothing
        self.tells = self.own & (self.who >= 0) & (np.minimum(self.E, self.deep) > 1.3 * self.thr)
        self.far, self.near = _most(self.base), _least(self.base)
        self.base_area = self._sum(self.base > 0)

    def look(self, v: View):
        """Labels for this picture. steady: the reading is the last picture's too; twice: so is what it says."""
        self.v, d, known = v, v.depth, (v.depth > 0) & (self.base > 0) & ~v.robot
        L = np.where(known & (np.abs(d - self.base) <= self.thr), SAME, 0).astype(np.uint8)       # an edge that jitters says nothing
        L[known & (d - self.base > self.thr) & (_least(d) > self.far + self.thr)] = THROUGH
        L[known & (self.base - d > self.thr) & (_most(d) < self.near - self.thr)] = FRONT
        self.gap = v.t - self.t
        self.fresh = self.gap <= OLDEST_S                       # the picture before can confirm this one, however slowly they come
        was = v.t - self.last_t < (max(FRESH_S, self.gap + 1e-3) if self.fresh else FRESH_S)
        self.twice = (L == self.last_label) & was & (L > 0)
        self.changed = was & (L > 0) & (L != self.last_label) & (L != FRONT) & (self.last_label != FRONT)
        self.steady = np.zeros_like(known) if self.depth is None or not self.fresh else \
            (d > 0) & (self.depth > 0) & (np.abs(d - self.depth) < np.maximum(self.thr, 0.006))
        self.label, self.depth, self.t = L, d, v.t
        self.last_label = np.where(L > 0, L, self.last_label)
        self.last_t[L > 0] = v.t
        now = self.stale & (L == THROUGH) & self.twice          # what a thing that left had covered
        if self.want.any():
            now |= self.want & self.steady & ~v.robot & (np.abs(d - self.front) < FITS_M / 2)
        if now.any():
            self.base[now], self.stale[now], self.want[now] = d[now], False, False
            self.rebase()
            self.label[now] = SAME
        self.robot = v.robot
        self.sums = {k: self._sum(m) for k, m in dict(
            same=self.tells & (L == SAME), through=self.tells & (L == THROUGH) & self.twice, maybe=self.tells & (L == THROUGH), tells=self.tells,
            front=(L == FRONT) & (self.base > 0), robot=v.robot & (self.base > 0), seen=(L == SAME) | (L == THROUGH), all_same=L == SAME,
            changed=self.changed, drawn=np.ones_like(known)).items()}

    def _sum(self, m):
        return np.bincount(self.whose, self.areas * m.reshape(-1)[self.pixels], len(self.things))

    def bumped(self):
        """Much of what can't move is a little nearer or further than it was."""
        m = self.table & self.own & (self.label > 0) & ~self.stale & (np.abs(self.depth - self.base) < 0.03)
        size = (self.w // TILE, self.h // TILE)
        n = cv2.resize(m.astype(np.float32), size, interpolation=cv2.INTER_AREA)
        e = cv2.resize(np.where(m, self.depth - self.base, 0).astype(np.float32), size, interpolation=cv2.INTER_AREA)
        ok = n > 0.5
        return ok.sum() >= 12 and (np.abs(e[ok] / n[ok]) > TILE_M).mean() > BUMPED

    def flat(self, k):
        """How far the readings of a thing went from where it was (0) to what lies behind it (1), all pixels together; None: not told."""
        m = (self.who == k) & self.own
        now = m & (self.depth > 0) & ~self.robot & (self.depth - self.base > -self.thr)
        if now.sum() < max(FLAT_PX, 0.5 * m.sum()):
            return None
        deep = np.median(np.minimum(self.deep[now], 1))
        return float(np.median((self.depth - self.base)[now]) / deep) if deep > FLAT_M else None

    def _pieces(self, m, near=None):
        """The area of m without its crumbs, m2; near: only of the pieces that reach into it."""
        n, lab = cv2.connectedComponents(m.astype(np.uint8), connectivity=8)
        a = np.bincount(lab[m], self.area[m], n)
        a[a < CRUMB_M2] = 0
        if near is not None:
            a[~np.isin(np.arange(n), lab[near & m])] = 0
        return float(a.sum())

    def patch(self, k):
        """How much of a thing is looked through."""
        return self._pieces(self.tells & (self.who == k) & (self.label == THROUGH) & self.twice)

    def touched(self, k):
        """How much stands still in front of a thing's place or right beside it: it may be the thing itself, a little further."""
        own = (self.who == k).astype(np.uint8)
        x, y, w, h = cv2.boundingRect(own)
        if not w:
            return 0.0
        m = (self.label == FRONT) & self.twice & self.steady
        if not m[max(y - 2, 0):y + h + 2, max(x - 2, 0):x + w + 2].any():
            return 0.0
        n, lab = cv2.connectedComponents(m.astype(np.uint8), connectivity=8)
        arm = cv2.dilate(self.robot.astype(np.uint8), np.ones((2 * BESIDE_PX + 1,) * 2, np.uint8)) > 0
        return self._pieces(m & ~np.isin(lab, np.unique(lab[arm & m])), cv2.dilate(own, np.ones((5, 5), np.uint8)) > 0)

    def stands(self, front):
        """front: the pixels nothing explains. One that is nearer or further than when it came is another; one behind the robot stays."""
        front = front & self.steady & ~(self.stale & (self.label == SAME))                  # steady: the search gets no other
        other = np.abs(self.depth - self.how_far) > np.maximum(self.thr, 0.006)
        came = front & (np.isinf(self.since) | other)
        self.since[came], self.how_far[came] = self.t, self.depth[came]
        self.since[~front & ~self.robot & (self.depth > 0) & (self.label != FRONT) & (other | (self.label > 0))] = np.inf

    def came_since(self, first):
        """What nothing explains and came to stand there after first, without the robot's edge and crumbs: (m2, pixels)."""
        m = (self.since > first) & np.isfinite(self.since)
        if not m.any():
            return 0.0, 0
        m &= cv2.dilate(self.robot.astype(np.uint8), np.ones((2 * BESIDE_PX + 1,) * 2, np.uint8)) == 0
        n, lab = cv2.connectedComponents(m.astype(np.uint8), connectivity=8)
        a = np.bincount(lab[m], self.area0[m], n)
        big = a >= CRUMB_M2
        return float(a[big].sum()), int(np.bincount(lab[m], minlength=n)[big].sum())

    def fits(self, k, strange=False):
        """Of thing k as drawn now, where nothing is in front of it and what lies behind is clearly deeper: what is measured on it, what is
        measured behind it, and all of it, m2. strange: only the pixels without an earlier depth of it."""
        p = self.pixels[self.whose == k]
        d, front, steady, robot, E, own, a = (x.reshape(-1)[p] for x in (self.depth, self.front, self.steady, self.robot, self.E, self.own, self.area))
        seen = (E > FITS_M) & ~robot & ~((d > 0) & (d < front - FITS_M)) & ~(strange & own)
        here = seen & steady & (d > 0)
        on = here & (d <= front + FITS_M)
        return np.array([a[on].sum(), a[here & ~on].sum(), a[seen].sum()])

    def measured(self, k):
        """Of thing k as drawn now, however flat: what of it has a reading that stays, its own or one behind it, all of it that neither the
        robot nor anything nearer hides, and all of it, m2."""
        p = self.pixels[self.whose == k]
        d, front, steady, robot, a = (x.reshape(-1)[p] for x in (self.depth, self.front, self.steady, self.robot, self.area))
        seen = ~robot & ~((d > 0) & (d < front - FITS_M))
        return np.array([a[seen & steady].sum(), a[seen].sum(), a.sum()])

    def rest(self, k):
        """What is still measured where a thing was that left, m2."""
        return self._pieces(self.stale & self.tells0 & (self.who0 == k) & (self.label == SAME) & self.steady)

    def other_colour(self, k):
        """The share of a thing's pixels whose colours differ from before; None: no colours, or too few pixels."""
        v = self.v
        if v.rgb is None or v.rgb_ref is None:
            return None
        if self.colour is None:
            H, W = v.rgb_ref.shape[:2]
            self.colour = self.scene.render(v.T_rgb, v.K_rgb, W, H, without=self.mount)[1]
        m = cv2.erode((self.colour == self.things[k]).astype(np.uint8), np.ones((3, 3), np.uint8), borderValue=0)
        if m.sum() < COLOUR_PX:
            return None
        x, y, w, h = cv2.boundingRect(m)
        c = np.s_[max(y - 40, 0):y + h + 40, max(x - 40, 0):x + w + 40]             # its surroundings: for the white balance
        d = dissimilarity(v.rgb[c], v.rgb_ref[c], np.ones(m[c].shape, bool), WatchConfig())
        return float((d[m[c] > 0] > WatchConfig.d_thr).mean())

    def back(self, k):
        """The thing's first place looks as it did when the scan was made: (measured as then, measured at all, all that tells), m2."""
        m = self.own0 & self.tells0 & (self.who0 == k)
        ok = m & (self.depth > 0) & ~self.robot
        return np.array([self.area0[ok & (np.abs(self.depth - self.ref) < self.thr)].sum(), self.area0[ok].sum(), self.area0[m].sum()])

    def came(self, i, first=False):
        """Thing i stands where the scene now says: what is measured there is of it."""
        m = self.who == self.things.index(i)
        if first:
            m &= self.own0 & (self.who0 == self.things.index(i))
            self.base[m] = self.ref[m]
        else:
            ok = m & (self.depth > 0) & ~self.robot & (np.abs(self.depth - np.where(m, self.front, 0)) < FITS_M)
            self.want |= m & ~ok
            m = ok
            self.base[m] = self.depth[m]
        self.stale[m] = False

    def add(self, i):
        """Part i is a thing the scan didn't have, the last of the scene's: it stands there since before now."""
        k, self.things = len(self.things), self.scene.objects
        self.layers, self.slant = (np.insert(x, k, v, axis=0) for x, v in ((self.layers, np.inf), (self.slant, 0)))
        self.sums = {n: np.append(x, 0.0) for n, x in self.sums.items()}
        self.draw([i])
        self.came(i)
        self.rebase()
        m = self.own & (self.who == k)
        self.ref, self.own0, self.tells0 = np.where(m, self.base, self.ref), self.own0 | m, np.where(m, self.tells, self.tells0)
        self.who0, self.area0 = np.where(m, k, self.who0), np.where(m, self.area, self.area0)

    def keep(self):
        """What to go back to when the thing placed next turns out not to stand there."""
        return self.base.copy(), self.stale.copy(), self.want.copy()

    def undo(self, k, was):
        """Thing k (as last drawn) never stood there: what is measured there is of something not known yet."""
        m = self.who == k
        self.base[m], self.stale[m], self.want[m] = (x[m] for x in was)

    def left(self, k):
        """Thing k (as last drawn) isn't there any more."""
        m = (self.who == k) & self.own
        now, behind = m & (self.label == THROUGH), self.front + self.E
        with np.errstate(invalid="ignore"):
            it = now & np.isfinite(behind) & (behind - self.depth > FITS_M)     # deeper than it was, yet in front of what lies behind
        self.base[now] = np.where(it, behind, self.depth)[now]
        self.stale |= m & ~now
        self.want = self.want & (self.who != k) | it
        return it


@dataclass
class _Lost:
    """What is known of a thing that left its place, besides that."""
    stood: float = -np.inf                      # when it was last seen in its place
    begun: float = -np.inf                      # since when it is missing, or since the simulation last carried it
    missed: tuple = (-np.inf, -np.inf)          # of when the pictures were that the last two searches in vain had
    told: float = np.inf                        # since when "gone" is said
    pixels: dict = field(default_factory=dict)  # {camera: how many it had in its place}
    sim: Optional[np.ndarray] = None            # where the simulation had it when it last went CARRIED_M
    went: float = -np.inf                       # ... and when that was
    astray: bool = False                        # the simulation has had it elsewhere than where it left
    carried: float = -np.inf                    # when the search last found it in the air


class States:
    """step() with every pair of views; ``scene`` is kept as the things stand. unexplained: {camera: the pixels in front of all that is
    known, not the robot's nor a thing's found again}: what the search for new things starts from.
    place: the search for a thing's new place, done at once; or beside: a ``beside.Beside``, whose answers come with a later step."""

    def __init__(self, scene: Scene, place=None, beside=None):
        self.scene, self.place, self.beside, self.cams, self.unexplained = scene, place, beside, {}, {}
        n, self.top = len(scene.objects), table_top(scene)
        self.at = [THERE] * n                                   # what its place is: THERE, MOVED or GONE
        self.found = [None] * n
        self.said = [UNSURE] * n
        self.tries = [(0, -np.inf)] * n                         # searches in vain, and when the last was
        self.hint = [(-np.inf, -np.inf, None)] * n              # when a step of it was found once: in pictures of when, known when, and where to
        self.doubt = [None] * n                                 # when it was looked for, if that look alone says where it is, or that it is nowhere
        self.before = [None] * n                                # what the cameras compared with before that look placed it
        self.changes = [0] * n                                  # how often its place became another
        self.lost = [_Lost() for _ in range(n)]
        self.held = set()                                       # those said "unsure" that are gone but for what may be them elsewhere
        self.open = set()                                       # ... and those with something new where the simulation has them: nobody looks for them
        self.seen_standing = frozenset()                        # those said "unsure" that the cameras see in their place
        self.new = 0.0                                          # m2 that nothing explains, in the last pictures
        self.stepped = set()                                    # those that don't stand quite where they stood, in the last pictures
        self.odd = [0] * n                                      # pictures running in which a flat thing, or its colours, were not as before

    def add(self, part):
        """A new thing's finished part: from now on a thing like the others, the last of them."""
        self.scene.parts.append(part)
        self.scene.__dict__.pop("_finder", None)                # place's: made for the parts there were
        for of, x in ((self.at, THERE), (self.found, None), (self.said, THERE), (self.tries, (0, -np.inf)), (self.hint, (-np.inf, -np.inf, None)),
                      (self.doubt, None), (self.before, None), (self.changes, 0), (self.odd, 0), (self.lost, _Lost())):
            of.append(x)
        for c in self.cams.values():
            c.add(len(self.scene.parts) - 1)

    def step(self, views, starts=None, added=()):
        """The things as the report has them. starts: {part name: 4x4 as in ``Part.T``}, where the simulation has them: a first guess for those
        that left their place, never a reason to look. added: (points, the height it stands on, since when) of each thing put there later."""
        self.starts, self.added = starts or {}, added
        for v in views:
            if v.cam not in self.cams:
                self.cams[v.cam] = _Cam(v, self.scene)
            self.cams[v.cam].look(v)
        self.t = max(v.t for v in views)
        cams = [c for c in self.cams.values() if self.t - c.t < PAIR_S]         # one that has no picture now is asked for its last
        fresh = [c for c in cams if c.fresh]
        self.slow = pause(self.cams.values(), self.t)
        self.end = max(END_S, 2 * self.slow)                    # a search takes a picture, and two things may each need two
        cams = fresh or cams                                    # a picture that nothing confirms waits while another camera can answer
        self.unexplained = {c.v.cam: (c.label == FRONT) & c.twice for c in cams}
        n = len(self.at)
        self.seen_standing = frozenset()
        if any([c.bumped() for c in cams]):
            self.said = [UNSURE] * n
            parts = [self.scene.parts[i] for i in self.scene.objects]
            return [Thing(p.name, UNSURE, self._seen(cams, k), new_id=p.new_id, built=p.built) for k, p in enumerate(parts)]
        verdict = [self._look(cams, k) for k in range(n)]
        self.stepped = {k for k, s in enumerate(verdict) if s == "changed"}
        placed = self._move(cams, verdict)
        self.stepped -= placed
        out, self.held, self.open = [], set(), set()
        for k, s in enumerate(verdict):
            self._carried(k)
            if s == "hold":                                     # one picture alone says otherwise
                s = UNSURE if not fresh else THERE if self.said[k] in (THERE, MOVED) else self.said[k]
            if self.at[k] == GONE:                              # ... unless a piece of it is still there
                doubt = self.doubt[k] is not None and self.new >= NEW_M2 and self.t - self.lost[k].begun < self.end    # else no look comes to end it
                s = UNSURE if doubt or sum(c.rest(k) for c in cams) > PATCH_M2 else GONE
                if self._held(cams, k) and s == GONE:
                    s = UNSURE
                    self.held.add(k)
                elif s == GONE and self._new_where(cams, k):
                    s = UNSURE
                    self.open.add(k)
                if not fresh and self.said[k] != GONE:          # no one is told so by pictures that nothing confirms
                    s = UNSURE
            elif s not in (HIDDEN, UNSURE):
                s = self.at[k] if s == THERE and self.doubt[k] is None else UNSURE
            self.said[k], x = s, self.lost[k]
            x.told = min(x.told, self.t) if s == GONE or k in self.open else np.inf
            if s in (THERE, MOVED) or x.stood == -np.inf:
                x.stood = self.t
            drawn = sum(c.sums["drawn"][k] for c in cams)
            moving = k in placed or s in (THERE, MOVED, UNSURE) and sum(c.sums["changed"][k] for c in cams) > CHANGING * max(drawn, 1e-9)
            p = self.scene.parts[self.scene.objects[k]]
            out.append(Thing(p.name, s, self._seen(cams, k), self.found[k] if s == MOVED else None, 1e3 * SHIFT_M / 2, 1.0, moving, p.new_id, p.built))
        self.seen_standing = frozenset(self.scene.objects[k] for k in range(n) if self._in_place(cams, k))
        return out

    def _in_place(self, cams, k):
        """Thing k is unsure, and yet measured where it is. Not one that a single look placed: something else may stand there."""
        if self.said[k] != UNSURE or self.at[k] == GONE or self._once(k):
            return False
        return self._fits(cams, k)

    @staticmethod
    def _fits(cams, k):
        """What is measured where thing k is drawn is where it would be."""
        on, past, seen = sum(c.fits(k) for c in cams)
        return on + past >= max(AREA_M2, JUDGED * seen) and on >= EMPTIED * (on + past)

    def sought(self):
        """The things that left their place, or stepped from it, and whose first answer, or the second look at it, is still to come from the
        search beside the reports: it takes one thing at a time, so a thing may wait for the others. And those held back from being gone."""
        held = {self.scene.objects[k] for k in self.held}
        if self.beside is None or self.beside.dead:
            return held
        return held | {self.scene.objects[k] for k, at in enumerate(self.at)
                if (at == GONE or k in self.stepped) and not self.tries[k][0] and self.lost[k].carried == -np.inf or self.hint[k][2] is not None or self._once(k)}

    def known(self, things):
        """step's things for the search for new ones: what is held back from being gone is gone."""
        return [replace(x, state=GONE) if k in self.held | self.open else x for k, x in enumerate(things)]

    def placed_once(self):
        """The things, by their place among the scene's, that stand where one look alone found them."""
        return [k for k in range(len(self.at)) if self._once(k)]

    def _like(self, cams, k, first):
        """New surface that may be thing k came to stand there after first, and after the thing was last in its place."""
        x = self.lost[k]
        first, most = max(first, x.stood - BEFORE_S), max(x.pixels.values(), default=0)
        for c in cams:
            area, n = c.came_since(first)
            if area >= NEW_M2 and n >= LIKE * (x.pixels.get(c.v.cam) or most):
                return True
        return False

    @staticmethod
    def _apart(p, A, B):
        """The simulation has a part CARRIED_M from there."""
        return np.linalg.norm(p.V @ (A - B)[:3, :3].T + (A - B)[:3, 3], axis=1).max() > CARRIED_M

    def _carried(self, k):
        """Keeps when the simulation last carried thing k; also before its place is seen empty: the arm hides that at first."""
        x, p = self.lost[k], self.scene.parts[self.scene.objects[k]]
        S = self.starts.get(p.name)
        if S is not None and x.sim is None:
            x.sim = S
        elif S is not None and S is not x.sim and self._apart(p, S, x.sim):
            x.sim, x.went, x.begun = S, self.t, self.t

    def _held(self, cams, k):
        """Thing k left its place, and something says that it may stand elsewhere: new surface that two searches haven't looked at since it
        stands still, or for a moment any, or the simulation, which carries it, or has it where nobody can see now, or where something new
        stands. All of it has an end."""
        x, p = self.lost[k], self.scene.parts[self.scene.objects[k]]
        S = self.starts.get(p.name)
        if S is not None:
            x.astray = x.astray or self._apart(p, S, p.T)
            if self.t - x.went < CARRIED_S:
                return True
        if self.t - x.told >= FRESH_S or self.t - x.begun >= self.end:             # it was said long enough to be believed
            return False
        if self.place is not None or self.beside is not None and not self.beside.dead:
            if self._like(cams, k, x.missed[0]):
                return True
            if self.t - x.begun < LATER_S and any(c.came_since(x.stood - BEFORE_S)[0] >= NEW_M2 for c in cams):
                return True
        return S is not None and x.astray and not self._empty_at(cams, k, S)

    def _new_where(self, cams, k):
        """Something that nothing explains stands where the simulation has thing k, and not where it left. It may be the thing, however long the
        search takes to say so: no time ends this, only what is measured there."""
        S, i = self.starts.get(self._name(k)), self.scene.objects[k]
        if S is None or not self.lost[k].astray:
            return False
        at = [(c, c.scene.render(c.T, c.K, c.w, c.h, only=(i,), poses={i: S})[0] > 0) for c in cams]
        return any((m & ~c.robot & self.unexplained[c.v.cam]).sum() > STANDS * m.sum() for c, m in at)

    def _empty_at(self, cams, k, T):
        """A camera sees that thing k isn't at T, and none sees something new there."""
        i, empty = self.scene.objects[k], False
        for c in cams:
            m = c.scene.render(c.T, c.K, c.w, c.h, only=(i,), poses={i: T})[0] > 0
            old = c.stale & (c.label == SAME)                   # what was seen of the thing itself, where it has come back to
            if (m & ~c.robot & ((c.label == FRONT) | old)).sum() > STANDS * m.sum():
                return False
            empty |= m.any() and (m & ~c.robot & ~old & ((c.label == SAME) | (c.label == THROUGH))).sum() > EMPTIED * m.sum()
        return empty

    def _name(self, k):
        return self.scene.parts[self.scene.objects[k]].name

    @staticmethod
    def _seen(cams, k):
        return float(np.clip(sum(c.sums["seen"][k] for c in cams) / max(sum(c.sums["drawn"][k] for c in cams), 1e-9), 0, 1))

    def _look(self, cams, k):
        """THERE (where it was last), "empty", "changed", HIDDEN, UNSURE, or "hold"."""
        if self.at[k] == GONE:
            return "back" if self._is_back(cams, k) else GONE
        s = {n: sum(c.sums[n][k] for c in cams) for n in cams[0].sums}
        base = sum(c.base_area[k] for c in cams)
        judged = s["same"] + s["through"]
        enough = judged >= max(AREA_M2, JUDGED * s["tells"])
        # where a thing was placed, also the pixels that never had a depth of it: a wrong place has hardly any others. Not where the scan has
        # it: there they are what the cameras never could see
        on, past, seen = sum(c.fits(k, strange=True) for c in cams) if self.at[k] == MOVED else (0.0, 0.0, 0.0)
        measured = judged + on + past
        if (enough or measured >= max(AREA_M2, JUDGED * (s["tells"] + seen))) and s["through"] + past >= EMPTIED * measured:
            return "empty"
        if s["through"] >= PATCH_M2 and max(c.patch(k) for c in cams) >= PATCH_M2:
            return "changed"
        if base > 0 and s["front"] + s["robot"] > COVERED * base:
            return HIDDEN
        if s["maybe"] > max(PATCH_M2, 0.3 * (s["maybe"] + s["same"])):
            return "hold"
        if enough and s["tells"] > 0.3 * base:
            return THERE
        # too flat, or its earlier depth isn't of it: all pixels together, else the colours
        r = [x for x in (c.flat(k) for c in cams) if x is not None]
        if r:
            self.odd[k] = self.odd[k] + 1 if min(r) > 0.6 and max(r) < 1.6 else 0
            if self.odd[k] >= 3:
                return "empty"
            if max(np.abs(r)) < 0.4:
                return THERE
            return "hold" if self.odd[k] else UNSURE
        if s["front"] + s["robot"] > 0.1 * max(base, 1e-9) or not base:
            return UNSURE
        r = [x for x in (c.other_colour(k) for c in cams) if x is not None]
        self.odd[k] = self.odd[k] + 1 if r and min(r) > COLOUR_OTHER else 0
        if self.odd[k] >= 3:
            return "changed"
        return THERE if r and max(r) < COLOUR_SAME and s["all_same"] > 0.5 * base else UNSURE

    def _move(self, cams, verdict):
        """What the things that left, came back or changed have become; which of them were placed."""
        scene, objects = self.scene, self.scene.objects
        size = lambda k: -np.ptp(scene.parts[objects[k]].V, axis=0).prod()
        for c in cams:                                          # what is still there of a thing that left is somebody's
            self.unexplained[c.v.cam] |= c.stale & (c.label == SAME) & c.steady & c.tells0
        redraw, placed = [], set()
        for k, s in enumerate(verdict):
            if s in ("back", "empty"):
                if s == "empty":
                    x = self.lost[k]
                    if not self._once(k):                       # else it stood there by one look only: it is missing since before that
                        self.lost[k] = _Lost(x.stood, self.t, pixels={c.v.cam: int((c.who == k).sum()) for c in cams}, sim=x.sim, went=x.went)
                    for c in cams:
                        self.unexplained[c.v.cam] |= c.left(k)
                    scene.away.add(self._name(k))
                    self.at[k], self.found[k], self.tries[k], self.odd[k], self.doubt[k] = GONE, None, (0, -np.inf), 0, None
                    self.changes[k] += 1
                redraw.append(k)
        new = sum(float((c.area0 * (self.unexplained[c.v.cam] & c.steady)).sum()) for c in cams)
        self.new = new
        for c in cams:
            c.stands(self.unexplained[c.v.cam])
        still = [replace(c.v, depth=np.where(c.steady, c.depth, 0).astype(np.float32)) for c in cams]
        search = self.place is not None or self.beside is not None
        answer = self.beside.answer() if self.beside is not None else None
        # with slow pictures, and so few searches, one that is missing and has until self.end goes before one that made a step
        late = lambda k: self.slow > 0 and not self._once(k) and not (self.at[k] == GONE and self.t - self.lost[k].begun < self.end)
        turn = lambda k: (late(k), self.hint[k][2] is None and not self._once(k), max(self.tries[k][1], self.lost[k].carried), size(k)) if self.beside is not None else size(k)
        for k in sorted(range(len(verdict)), key=turn):
            i, p = objects[k], scene.parts[objects[k]]
            gone, once = self.at[k] == GONE, self._once(k)
            look = verdict[k] == "changed" or once
            if not once and verdict[k] in (THERE, HIDDEN, UNSURE) and search:        # a small step may only show beside it
                look = sum(c.touched(k) for c in cams) > PATCH_M2
                if not look:
                    self.tries[k] = (0, -np.inf)
            if verdict[k] == "back" or gone and verdict[k] == "empty" and self._is_back(cams, k):
                self._stand(cams, k, None)
                placed.add(k)
                verdict[k] = THERE
                continue
            q, asked = None, self.t
            if answer is not None and answer[0][:2] == (k, self.changes[k]):            # it counts if the thing's place is still what it was
                (_, _, asked, looked), q = answer
                if q is not None and not self._stands(cams, i, q.T):                    # ... and nobody took it from there since
                    continue
            else:
                wait = AGAIN_S[min(max(self.tries[k][0] - 1, 0), len(AGAIN_S) - 1)]
                x = self.lost[k].missed
                if gone and self.t - self.tries[k][1] < wait and self.t - x[1] >= SOON_S and self._like(cams, k, x[0]):
                    wait = 0                                    # what fewer than two searches have seen
                if not search or not (gone or look) or gone and new < NEW_M2 or self.t - self.tries[k][1] < wait \
                        or not gone and self.t - (self.doubt[k] if once else self.hint[k][0]) < CONFIRM_S[0]:
                    continue
                start = self.starts.get(self._name(k)) if gone or once else p.T
                looked = not once or self._looked(cams, k) and (LOOKS if self.slow and self._fits(cams, k) else 1)       # so many looks in vain are forgiven
                if self.beside is not None:
                    if self.beside.free():
                        self.beside.ask((k, self.changes[k], self.t, looked), i, still, scene, start)
                    continue
                q = self.place(i, still, scene, start=start)
            if once and q is not None and (not self._free(i, q, True) or self._on_added(k, q.T)):
                q = None
            if q is None and not looked:                        # nothing was measured where it stands: no look, neither for nor against
                self.tries[k], self.doubt[k] = (self.tries[k][0], self.t), asked
                continue
            if q is not None and self._in_the_air(cams, i, q.T):
                if not once:                                    # somebody carries it: no place, and no search in vain
                    self.lost[k].carried = self.t
                    continue
                q = None
            if once:                                            # the second look at a place that one look found
                if self._again(cams, k, q, asked, looked):
                    placed.add(k)
                    verdict[k] = THERE
                else:
                    redraw.append(k)
                continue
            near = lambda T, sigmas=SHIFT_SIGMAS: 1e3 * np.linalg.norm(p.V @ (q.T - T)[:3, :3].T + (q.T - T)[:3, 3], axis=1).max() \
                < max(1e3 * SHIFT_M, sigmas * q.error_mm)
            corrects = self.at[k] == MOVED                      # it was placed, and not quite right: something is measured beside it
            slid = verdict[k] == "changed" and max(c.patch(k) for c in cams) >= PATCH_M2       # it doesn't stand where it stood: a small step
            if q is not None and not gone and not corrects and (near(p.T) or self._turned(i, q)) \
                    and (near(p.T, 1) or not slid or self._missing(cams, i, q) >= PATCH_M2):    # ... says why, if all of it is measured there
                q = None
            if q is None or not self._free(i, q, gone) or gone and self._on_added(k, q.T):
                self.tries[k], self.hint[k] = (self.tries[k][0] + 1, self.t), (-np.inf, -np.inf, None)
                self.lost[k].missed = self.lost[k].missed[1], asked
                self.doubt[k] = None                            # gone: this look found it nowhere, like the one before
                continue
            if not gone:
                (_, t, last), self.hint[k] = self.hint[k], (asked, self.t, q)
                if asked - t > max(CONFIRM_S[1], self.slow):
                    continue
                if not near(last.T):
                    self.tries[k] = self.tries[k][0] + 1, self.t
                    continue
                q = self._both(last, q)
            if not gone:
                for c in cams:
                    c.left(k)
            tries, was = (self.tries[k][0] + 1, self.t), {n: c.keep() for n, c in self.cams.items()}
            self._stand(cams, k, None if near(np.eye(4), 1 if slid else SHIFT_SIGMAS) and self._is_back(cams, k) else q)
            if gone and self.at[k] == MOVED:
                self.doubt[k], self.before[k] = asked, was
            if corrects:                                        # no better than before: asked again less and less often
                self.tries[k] = tries
            placed.add(k)
            verdict[k] = THERE
        if set(redraw) - placed:
            for c in self.cams.values():
                c.draw([objects[k] for k in redraw if k not in placed])
        return placed

    def _turned(self, i, q):
        """All that q says of thing i is a turn, and one within what q itself says it may be turned wrong."""
        p = self.scene.parts[i]
        D, m = q.T - p.T, (p.V.min(0) + p.V.max(0)) / 2
        turn = np.degrees(np.arccos(np.clip((np.trace(q.T[:3, :3] @ p.T[:3, :3].T) - 1) / 2, -1, 1)))
        return 1e3 * np.linalg.norm(D[:3, :3] @ m + D[:3, 3]) < max(1e3 * SHIFT_M, SHIFT_SIGMAS * q.error_mm) and turn < SHIFT_SIGMAS * q.error_deg

    def _once(self, k):
        """It stands where one look found it."""
        return self.at[k] == MOVED and self.doubt[k] is not None

    def _looked(self, cams, k):
        """Enough is measured where thing k is drawn for a search that doesn't find it there to say something."""
        a, seen, drawn = sum(c.measured(k) for c in cams)
        return a >= max(min(AREA_M2, JUDGED * drawn), JUDGED * seen) > 0

    def _again(self, cams, k, q, asked, more=1):
        """What a second look says of a place that one look found: the same (told from now on), another (that one is looked at again), or
        nothing: it is asked once more (more: so often), and then looked for as before. False: it stands nowhere now."""
        i, was = self.scene.objects[k], self.found[k]
        if q is None and self.tries[k][0] < more:               # two of three looks decide
            self.tries[k], self.doubt[k] = (self.tries[k][0] + 1, -np.inf), asked
            return True
        for c, x in self.before[k].items():
            self.cams[c].undo(k, x)
        if q is not None:
            V = self.scene.parts[i].V
            off = min(1e3 * np.linalg.norm(V @ (q.T - T)[:3, :3].T + (q.T - T)[:3, 3], axis=1).max() for T in (was.T, *was.others))
            # what was lower or higher at the first look was in a hand then, and may be still, however unsure its turn
            held = abs(self._low(i, q.T) - self._low(i, was.T)) >= 2 * SHIFT_M
            same = not held and off < max(1e3 * SHIFT_M, SHIFT_SIGMAS * max(q.error_mm, was.error_mm))
            wrong = not same and not held                       # one that was held was no search in vain
            tries = self.tries[k][0] + wrong, self.t if wrong else -np.inf
            self._stand(cams, k, self._both(was, q) if same else q)
            self.tries[k], self.doubt[k] = tries, None if same else asked
            return True
        self.scene.away.add(self._name(k))
        self.at[k], self.found[k], self.tries[k], self.doubt[k] = GONE, None, (self.tries[k][0] + 1, self.t), asked
        self.changes[k] += 1
        self.lost[k].missed = self.lost[k].missed[1], asked
        return False

    def _low(self, i, T):
        """The height of thing i's lowest point at T."""
        return float((self.scene.parts[i].V @ T[2, :3]).min() + T[2, 3])

    @staticmethod
    def _both(a, b):
        """One place from two looks that agree: the later one's (b: more of the thing has been measured twice by then), with every end
        that either of them leaves open."""
        a, b = b, a
        ends, apart = [a.T, *a.others], max(OTHER_END, SHIFT_SIGMAS * max(a.error_deg, b.error_deg))
        axis = None if a.free_axis is None else a.T[:3, :3].T @ a.free_axis[1]          # a turn round it isn't seen
        cos = lambda D: (np.trace(D) - 1) / 2 if axis is None else D @ axis @ axis
        for T in (b.T, *b.others):
            if all(np.degrees(np.arccos(np.clip(cos(E[:3, :3].T @ T[:3, :3]), -1, 1))) > apart for E in ends):
                ends.append(T)
        return replace(a, others=tuple(ends[1:]))

    @staticmethod
    def _through(cams, i, T):
        """Where thing i would stand at T: how many pixels are measured there or behind it, and how many behind it."""
        n = through = 0
        for c in cams:
            d = c.scene.render(c.T, c.K, c.w, c.h, only=(i,), poses={i: T})[0]
            m = (d > 0) & (c.depth > d - FITS_M) & ~c.robot
            n, through = n + m.sum(), through + (m & (c.depth > d + FITS_M)).sum()
        return n, through

    def _stands(self, cams, i, T):
        """Not looked through where thing i would stand."""
        n, through = self._through(cams, i, T)
        return through <= 0.5 * n

    def _in_the_air(self, cams, i, T):
        """At T thing i hangs over the table: lowered onto it, it would be looked through. One that stands on something, known or not, would
        be hidden in that."""
        up = self._low(i, T) - self.top if self.top is not None else 0
        if up <= FITS_M:
            return False
        down = T.copy()
        down[2, 3] -= up
        n, through = self._through(cams, i, down)
        return n >= FLAT_PX and through > 0.5 * n

    def _free(self, i, q, gone):
        """One place for a thing and one thing in a place: q isn't inside another thing, and near the thing's old place unless that is empty."""
        scene, ends = self.scene, (q.T, *q.others)
        if not gone and max(scene.shared(i, T, i, scene.parts[i].T) for T in ends) < STEP:
            return False
        others = [j for j in scene.objects if j != i and scene.parts[j].name not in scene.away]
        return any(all(scene.shared(i, T, j, scene.parts[j].T) < INSIDE for j in others) for T in ends)

    def _on_added(self, k, T):
        """At T thing k would be in an added thing that stood there well before k was last seen in its place. One that came later may be k itself.
        Only for a k that left: beside one that made a step, a strip of k itself may have been added, and the right place would be in that."""
        return any(since < self.lost[k].stood - BEFORE_S and self._inside(self.scene.objects[k], T, P, rest) > ADDED_IN for P, rest, since in self.added)

    def _inside(self, i, T, P, rest):
        """The share of an added thing that is inside thing i at T. Of the added one only points P are seen, most of them on its top: what is
        between them and rest, where it stands, is its too. So what stands on it or touches it, a few mm wrong, shares next to nothing with it."""
        V = self.scene.parts[i].V @ T[:3, :3].T + T[:3, 3]
        c, n = (V.min(0) + V.max(0)) / 2, int(np.linalg.norm(np.ptp(V, axis=0)) / COLUMN_M) + 4
        low, high = self.scene.columns(i, T, c, n)
        at, k = np.unique(np.floor(n / 2 + (P[:, 1::-1] - c[1::-1]) / COLUMN_M * (-1, 1)).astype(int), axis=0, return_inverse=True)
        top = np.full(len(at), rest)
        np.maximum.at(top, k.ravel(), P[:, 2])                  # of each column
        m = ((at >= 0) & (at < n)).all(1)
        r, q = at[m].T
        return float(np.nansum(np.clip(np.minimum(high[r, q], top[m]) - np.maximum(low[r, q], rest), 0, None)) / max((top - rest).sum(), 1e-9))

    @staticmethod
    def _missing(cams, i, q):
        """How much of thing i should be seen at place q and isn't measured there, m2."""
        return (1 - q.explained) * max(float(c.area[c.scene.render(c.T, c.K, c.w, c.h, only=(i,), poses={i: q.T})[0] > 0].sum()) for c in cams)

    def _is_back(self, cams, k):
        same, seen, all_ = sum(c.back(k) for c in cams)
        return seen > max(AREA_M2, 2 * JUDGED * all_) and same > 0.9 * seen

    def _stand(self, cams, k, place):
        """Thing k stands at place, or (None) where the scan has it."""
        i = self.scene.objects[k]
        self.scene.parts[i].T = np.eye(4) if place is None else place.T
        self.scene.away.discard(self._name(k))
        self.at[k], self.found[k], self.tries[k], self.odd[k] = THERE if place is None else MOVED, place, (0, -np.inf), 0
        self.hint[k], self.doubt[k] = (-np.inf, -np.inf, None), None
        self.changes[k] += 1
        for c in self.cams.values():
            c.draw([i])
            if c in cams:
                c.came(i, first=place is None)
                c.rebase()
