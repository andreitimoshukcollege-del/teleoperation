"""Do the two fixed cameras' outlines of one small object fit each other? If not, the wrong one is asked for again.

What one camera sees of an object lies between the plane it stands on and its top, so the ray of each pixel of one outline
must meet the other camera's outline somewhere in that slab. Most outlines that are wrong break this. (12-15: the seed of
the ball with four pegs was too low, so SAM's box in the right plate cut off the upper pegs and took in the ball's
reflection on the shiny cover below it. SAM gave ball and reflection as one thing without those pegs, and the sharp outline
is asked for from the same box. The ball came out 48-57 mm wide instead of 37.)

SAM's own estimate cannot show that alone: one face of the thing or the reflection by itself scores 0.95 too. The other
camera's outline sorts those out, and among what is left SAM's estimate is right: 0.95-0.98 for the ball, 0.6-0.8 with its
reflection. So the box's four sides are moved, SAM answers for each box, and the surest answer that fits the other camera's
outline (both ways) is taken. Without one everything stays as it was.
"""
import itertools

import cv2
import numpy as np

from . import sharp
from .prim import PinView

ODD = 0.02         # outlines that contradict each other: a share of one's pixels that the other cannot explain. Of the 8 small
FITS = 0.01        # objects of three days 7 have at most 0.005 at this margin, the 12-15 ball 0.06-0.08
MARGIN_M = 0.003   # the other outline is widened by this: the cameras' poses are some millimetres apart
STEP_M = 0.0015    # along a ray, half the margin
TOP = 2.0          # the slab's height in the seed's: a seed can be too low (that ball: 45 mm of 60)
MIN_TOP_M = 0.03
MAX_RAYS = 3000
MOVES = (0.15, 0.25)   # the box's sides go in or out by these shares of its own size


def unexplained(m, v, other, w, unknown, plane, top):
    """The share of mask m's pixels (view v) whose ray meets mask other (view w) at no height from the plane (n, d) up to
    top. Pixels of w that are unknown, or outside its picture, explain every ray."""
    a, b = (PinView(x["name"], x["group"], x["K"], x["T"], x["w"], x["h"]) for x in (v, w))
    y, x = np.nonzero(m)
    if not len(x):
        return 1.0
    k = len(x) // MAX_RAYS + 1
    D = a.backproject(x[::k] + 0.0, y[::k] + 0.0, np.ones(len(x[::k]))) - a.C
    hs = np.arange(0, top + STEP_M, STEP_M)
    P = a.C + ((hs - (a.C @ plane[0] + plane[1])) / (D @ plane[0])[:, None])[..., None] * D[:, None]
    uv, z = b.project(P.reshape(-1, 3))
    r = int(np.ceil(MARGIN_M * w["K"][0, 0] / np.median(z)))
    good = cv2.dilate(other.astype(np.uint8), np.ones((2 * r + 1,) * 2, np.uint8)) > 0
    good |= unknown
    u = np.rint(uv).astype(int)
    hit = ((u < 0) | (u >= [w["w"], w["h"]])).any(1)
    hit[~hit] = good[u[~hit, 1], u[~hit, 0]]
    return 1 - hit.reshape(len(D), -1).any(1).mean()


def boxes(box):
    """The box with its sides moved in or out, each by the same share: 16 boxes for each of MOVES."""
    b = np.asarray(box, float)
    size = np.tile(b[2:] - b[:2], 2)
    return [(b + f * np.array(k) * size).tolist() for f in MOVES for k in itertools.product((-1, 1), repeat=4)]


def settle(sam, es, unknown, plane, height, log=None, name="obj"):
    """es: the two plates' entries (view, box, mask, sharp) of one object, both with a mask; unknown: view -> (h, w) bool,
    pixels that say nothing about it. Where they contradict each other, the entry whose new outline fits gets it as
    its "sharp"; True then. SAM is asked in the view's "near" picture, if it has one: the narrow margin round the robot.
    What lies in the wide one is black in the other picture, so of a thing that reaches into it a part was missing.
    The entry's margin is the narrow one from then on (its "near")."""
    if max((np.asarray(e["box"], float)[2:] - np.asarray(e["box"], float)[:2]).max() for e in es) > sharp.MAX_BOX_PX:
        return False
    top = max(TOP * height, MIN_TOP_M)
    ms = [e["sharp"] if e.get("sharp") is not None else e["mask"] for e in es]
    un = [unknown(e["view"]) for e in es]

    def odd(i, m, u=None):
        """Both ways, with m in place of outline i: (what of the other one m does not explain, what of m it does not).
        u: what is unknown to m, if not what is to outline i."""
        v, w, u = es[i]["view"], es[1 - i]["view"], un[i] if u is None else u
        return (unexplained(ms[1 - i], w, m, v, u, plane, top), unexplained(m, v, ms[1 - i], w, un[1 - i], plane, top))
    now = odd(0, ms[0])
    if max(now) < ODD:
        return False
    # an outline that leaves the other's pixels unexplained lacks something: that one first
    for i in (0, 1) if now[0] >= now[1] else (1, 0):
        v = es[i]["view"]
        first = [(np.asarray(es[i]["box"], float).tolist(), [], [])]        # the crop is around this one
        near = dict(v, **v["near"]) if "near" in v else v
        u = unknown(near)
        got, q = sharp.segment(sam, near["img"], first + [(b, [], []) for b in boxes(es[i]["box"])], whole=True)
        for k in np.argsort(-q, kind="stable"):
            m = got[k] & np.asarray(near["valid"], bool)
            if q[k] < sharp.MIN_SAM_IOU:
                break
            if m.sum() >= sharp.MIN_POINTS and max(odd(i, m, u)) <= FITS:
                if log:
                    log(f"[{name}] the two cameras' outlines contradict each other ({max(now):.1%}): in {v['name']} "
                        f"{int(ms[i].sum())} px -> {int(m.sum())} px, SAM {q[k]:.2f}")
                es[i].update(sharp=m, near=near is not v)
                return True
    if log:
        log(f"[{name}] the two cameras' outlines contradict each other ({max(now):.1%}), and no other outline fits: kept")
    return False
