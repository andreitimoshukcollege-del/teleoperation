"""What the mask network (SAM 2.1, teleop_recon/sam.py) is asked about a finished scan's cut-outs, and how it answers.

A question is about one cut-out in one picture:

    (id, kind, points)                      points [[x, y], ...] px, all on the thing
    (id, kind, points, labels[, box])       labels 1 on the thing, 0 beside it; box [x0, y0, x1, y1] px

Questions go out as {picture's name: (the picture as jpg bytes, [question, ...])}, and segment(questions, full) gives for every
picture one answer to each question, in the same order:

    (id, kind, (3, h, w), bits, scores)             full False: three masks over the whole picture, on the network's 256 x 256 grid
    (id, kind, (3, h, w), bits, scores, (y, x))     full True: in the picture's own pixels, cut to what they cover; its corner

bits: the masks through np.packbits. scores: how sure the network is of each. Whoever calls the pass gives segment:
segment_with_sam(Sam()), or answers from elsewhere in a test."""
import cv2
import numpy as np
from scipy import ndimage
from scipy.spatial import cKDTree

from .whole import N

BATCH = 32              # questions the network answers at once
POINTS, BESIDE = 7, 6   # so many points on the thing at most, and beside it
APART_PX2 = 64          # points nearer to each other than 8 px ask the same
BESIDE_M = 0.06, 0.008  # beside a body: no further from it than the first, no nearer than the second


def far(uv, k):
    """Up to k of the points uv (n, 2), spread out: the one in the middle first, then always the one farthest from all before."""
    p = [int(np.argmin(((uv - np.median(uv, 0)) ** 2).sum(1)))]
    d = ((uv - uv[p[0]]) ** 2).sum(1)
    for _ in range(k - 1):
        j = int(np.argmax(d))
        if d[j] < APART_PX2:
            break
        p.append(j)
        d = np.minimum(d, ((uv - uv[j]) ** 2).sum(1))
    return p


def _pixels(m, view):
    """The picture's pixels (x, y) in the middle of the grid cells m."""
    return (np.argwhere(m)[:, ::-1] + .5) * np.array([view["w"] / N, view["h"] / N])


def _inner(m, by):
    e = ndimage.binary_erosion(m, iterations=by)
    return e if e.sum() >= 6 else m


def first(w):
    """The first questions about every cut-out, and every thing that is none, in each picture that shows its points (w: whole.Whole):
    single points, and all of them together."""
    out = {}
    for n, v in w.views.items():
        asks = []
        for i, own in w.own.items():
            r = w.on(n, w.marked(own))
            if len(own) < 5 or r.sum() < 8:
                continue
            u = _pixels(_inner(r, 1), v)
            p = u[far(u, POINTS)].tolist()
            asks += [(i, "one", [q]) for q in p]
            if len(p) > 1:
                asks.append((i, "all", p))
        if asks:
            out[n] = v["jpg"], asks
    return out


def second(w):
    """The second questions, about every cut-out's whole body: points on it and beside it, with its box and without."""
    out = {}
    for i in w.ids:
        f = w.bodies[i]
        d, _ = cKDTree(w.xyz[f]).query(w.xyz, distance_upper_bound=BESIDE_M[0])
        near = np.isfinite(d) & (d > BESIDE_M[1]) & ~f
        for n, v in w.views.items():
            r = ndimage.binary_opening(w.on(n, f), np.ones((2, 2)))
            if r.sum() < 25:
                continue
            q, g = _pixels(_inner(r, 2), v), _pixels(ndimage.binary_erosion(w.on(n, near), iterations=2), v)
            on, off = q[far(q, POINTS)].tolist(), g[far(g, BESIDE)].tolist() if len(g) > 5 else []
            points, labels = on + off, [1] * len(on) + [0] * len(off)
            a, cell = _pixels(r, v), np.array([v["w"] / N, v["h"] / N])
            lo, hi = np.percentile(a, .5, axis=0) - 2 * cell, np.percentile(a, 99.5, axis=0) + 2 * cell
            box = [*np.maximum(lo, 0).tolist(), *np.minimum(hi, [v["w"], v["h"]]).tolist()]
            out.setdefault(n, (v["jpg"], []))[1].extend([(i, "box", points, labels, box), (i, "points", points, labels)])
    return out


def segment_with_sam(sam):
    """segment() by SAM 2.1 (a teleop_recon.sam.Sam)."""
    import torch

    def some(img, asks, keep, full):
        """The answers to questions that all have a box, or all have none."""
        most = max(len(a[2]) for a in asks)
        points = [a[2] + [[0., 0.]] * (most - len(a[2])) for a in asks]
        labels = [(list(a[3]) if len(a) > 3 else [1] * len(a[2])) + [-10] * (most - len(a[2])) for a in asks]      # -10: no point
        boxes = dict(input_boxes=[[a[4] for a in asks]]) if len(asks[0]) > 4 else {}
        with torch.inference_mode():
            x, inp = sam._answer(img, keep, True, input_points=[points], input_labels=[labels], **boxes)
            sure = x.iou_scores[0].float().cpu().numpy()
            if full:
                M = sam.proc.post_process_masks(x.pred_masks.cpu(), inp["original_sizes"])[0].numpy().astype(bool)
            else:
                M = (x.pred_masks[0] > 0).cpu().numpy()
        out = []
        for a, m, q in zip(asks, M, sure):
            if full:
                ys, xs = np.nonzero(m.any(0))
                y0, y1, x0, x1 = (ys.min(), ys.max() + 1, xs.min(), xs.max() + 1) if len(ys) else (0, 1, 0, 1)
                m = m[:, y0:y1, x0:x1]
                out.append((*a[:2], m.shape, np.packbits(m), q, (y0, x0)))
            else:
                out.append((*a[:2], m.shape, np.packbits(m), q))
        return out

    def segment(questions, full):
        answers = {}
        for n, (jpg, asks) in questions.items():
            img, keep = cv2.imdecode(np.frombuffer(jpg, np.uint8), 1)[..., ::-1].copy(), {}      # keep: the picture is encoded once
            out = [None] * len(asks)
            for boxed in (False, True):
                ks = [k for k, a in enumerate(asks) if (len(a) > 4) == boxed]
                for j in range(0, len(ks), BATCH):
                    some_ks = ks[j:j + BATCH]
                    for k, a in zip(some_ks, some(img, [asks[k] for k in some_ks], keep, full)):
                        out[k] = a
            answers[n] = out
        return answers
    return segment
