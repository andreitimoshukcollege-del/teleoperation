"""Sharp outlines of small objects in the fixed cameras' pictures, for the fit and the hull.

SAM answers on a 256 x 256 grid over the whole picture: 5 px a cell in a 1280 px plate. On an object 50 px wide its
outline is 1-2 px out all round, a sixth of the object's area (the 12-20 ball: 0.83 and 0.88 against its outline drawn by
hand, 0.96 and 0.97 here). So each small object is segmented again in a crop around its box, enlarged to SAM's own size.

A mask the first pass refused gets a second chance. Its click came from the fused surface, which smears a thin object
towards where no camera looks (the 12-20 T: the click fell on the book beside it), so here several clicks are tried, on
the raw depth's points and on the hull of the other views, and the mask that agrees best with that hull is kept. The hull needs no
mask of this view: a mask is never checked against itself.
"""
import cv2
import numpy as np

from . import heldout
from .prim import PinView

CROP = 2.0            # the crop's side, in the prompt box's longer side
CROP_MIN_PX = 64
MAX_BOX_PX = 320      # a box longer than this gains little from a crop: left as it is
SAM_PX = 1024
AGREE = 0.6           # a sharp mask that overlaps the accepted one less than this found something else
AGREE_HULL = 0.5      # the same for a refused mask, against the other views' hull ...
HULL_SHIFT_M = 0.01   # ... moved by at most this: the views' poses are some millimetres apart
CLICKS = 6            # clicks tried on the raw depth's points of an object whose mask was refused
MIN_SAM_IOU = 0.6
PAD_PX = 4


def crop_box(box, w, h):
    """(x0, y0, x1, y1) int: the crop around a prompt box."""
    b = np.asarray(box, float)
    c, r = (b[:2] + b[2:]) / 2, max((b[2:] - b[:2]).max() * CROP, CROP_MIN_PX) / 2
    x0, y0 = np.maximum(0, np.floor(c - r)).astype(int)
    x1, y1 = np.minimum([w, h], np.ceil(c + r)).astype(int)
    return int(x0), int(y0), int(x1), int(y1)


def segment(sam, img, prompts):
    """(masks (n, h, w) bool, SAM's IoU estimates) of prompts [(box, points, labels)] in one enlarged crop around the
    first one's box. The masks are area-averaged back to the picture's pixels."""
    h, w = img.shape[:2]
    x0, y0, x1, y1 = crop_box(prompts[0][0], w, h)
    z = SAM_PX / max(x1 - x0, y1 - y0)
    im = cv2.resize(img[y0:y1, x0:x1], None, fx=z, fy=z, interpolation=cv2.INTER_CUBIC)
    S, o = np.array([im.shape[1] / (x1 - x0), im.shape[0] / (y1 - y0)]), np.array([x0, y0])

    def to(p):
        return ((np.asarray(p, float) - o + 0.5) * S - 0.5).tolist()
    m, q = sam.segment(im, [to(b[:2]) + to(b[2:]) for b, _, _ in prompts], [[to(p) for p in ps] for _, ps, _ in prompts],
                       [list(lb) for _, _, lb in prompts])
    out = np.zeros((len(prompts), h, w), bool)
    for k in range(len(prompts)):
        out[k, y0:y1, x0:x1] = cv2.resize(m[k].astype(np.float32), (x1 - x0, y1 - y0), interpolation=cv2.INTER_AREA) > 0.5
    return out, q


def _box(px, w, h):
    lo, hi = np.percentile(px, 2, 0) - PAD_PX, np.percentile(px, 98, 0) + PAD_PX
    return [max(0.0, lo[0]), max(0.0, lo[1]), min(w - 1.0, hi[0]), min(h - 1.0, hi[1])]


def _spread(px, n):
    """Up to n of the pixels px (m, 2), far from each other: the one nearest their median, then the farthest each time."""
    out = [px[np.argmin(np.linalg.norm(px - np.median(px, 0), axis=1))]]
    d = np.linalg.norm(px - out[0], axis=1)
    while len(out) < n and d.max() > 3:
        out.append(px[d.argmax()])
        d = np.minimum(d, np.linalg.norm(px - out[-1], axis=1))
    return [p.tolist() for p in out]


def refine(sam, v, e, Q=None, others=None, log=None, name="obj"):
    """The sharp mask of one object in one fixed camera's plate v, or None (then the first pass's stays, if accepted).
    e: its first-pass entry (mask, ok, box); Q (n, 3): its raw depth points; others: () -> hull (V, F) of the other
    views or None, asked for only when the first pass's mask was refused."""
    box = np.asarray(e["box"], float)
    if (box[2:] - box[:2]).max() > MAX_BOX_PX:
        return None
    w, h, K, T = v["w"], v["h"], v["K"], v["T"]
    valid = np.asarray(v["valid"], bool)
    if e["ok"]:
        ref, least, r = e["mask"], AGREE, 0
        px = np.argwhere(ref)[:, ::-1].astype(float)
        ps = [(box.tolist(), [], []), (_box(px, w, h), _spread(px, 1), [1])]
    else:
        mesh = others() if others else None
        if mesh is None:
            return None
        view = PinView(v["name"], v["group"], K, T, w, h)
        ref, least = heldout.silhouette(*mesh, view), AGREE_HULL
        r = int(np.ceil(K[0, 0] * HULL_SHIFT_M / np.linalg.norm(view.C - mesh[0].mean(0))))
        px = np.argwhere(ref)[:, ::-1].astype(float)
        if len(px) < 20:
            return None
        box = _box(px, w, h)
        clicks = _spread(px, 3)
        if Q is not None and len(Q) >= 10:
            uv, z = view.project(Q)
            uv = uv[(z > 0.05) & (uv > np.array(box[:2]) - r).all(1) & (uv < np.array(box[2:]) + r).all(1)]
            if len(uv):
                clicks += _spread(uv, CLICKS)
        ps = [(box, [c], [1]) for c in clicks]
    m, q = segment(sam, v["img"], ps)
    a = [_agree(k, ref, valid, r) if s >= MIN_SAM_IOU else 0.0 for k, s in zip(m, q)]
    i = int(np.argmax(a))
    if log:
        log(f"[{name}] {v['name']}: outline from an enlarged crop {int(m[i].sum())} px (first {int(e['mask'].sum())}"
            f"{'' if e['ok'] else ', refused'}), SAM {q[i]:.2f}, agrees {a[i]:.2f}{'' if a[i] >= least else ': not used'}")
    return m[i] & valid if a[i] >= least else None


def _agree(m, ref, valid, r):
    """IoU of a mask with ref over the valid pixels, the best within a shift of r px."""
    ys, xs = np.nonzero(m | ref)
    c = np.s_[max(0, ys.min() - r):ys.max() + r + 1, max(0, xs.min() - r):xs.max() + r + 1]
    return heldout.iou_shift(ref[c], m[c], ~valid[c], r)[1]
