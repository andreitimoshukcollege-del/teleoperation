"""SAM 2.1 (pretrained, Hugging Face transformers) prompted with boxes and points. Never trained or fine-tuned here.

The weights come from the Hugging Face cache (HF_HOME / HF_HUB_CACHE; offline once downloaded). TELEOP_RECON_SAM
names another checkpoint (a hub id or a local folder).
"""
import os
from concurrent.futures import ThreadPoolExecutor

import cv2
import numpy as np
import torch

from .device import DEV
from .wires import stretches

DEFAULT = "facebook/sam2.1-hiera-large"
TILE = 640      # px of a picture that are asked about at once for its lines


_LOADED = {}   # checkpoint -> (processor, model): loaded once per process (a build asks twice, a warm server every build)


class Sam:
    def __init__(self, name=None):
        name = name or os.environ.get("TELEOP_RECON_SAM", DEFAULT)
        self.name = name
        if name not in _LOADED:
            from transformers import Sam2Model, Sam2Processor
            _LOADED[name] = (Sam2Processor.from_pretrained(name),
                             Sam2Model.from_pretrained(name, torch_dtype=torch.float32).to(DEV).eval())
        self.proc, self.model = _LOADED[name]

    @torch.inference_mode()
    def segment(self, img, boxes, points, labels, keep=None, whole=False):
        """img uint8 RGB (h, w, 3); per object a box [x0, y0, x1, y1], points [[x, y], ...] and labels [1/0, ...].
        Returns (n_obj, h, w) bool and the predicted IoU per object. keep: this picture's dict; it gets the picture's
        encoding (most of a call's time), and the next call with it needs no other. whole: SAM gives three masks per
        object (part, larger part, whole) and the one it is surest of counts, not its single answer, which on a few
        prompts can be one face of a thing. boxes None: points alone."""
        if not (points if boxes is None else boxes):
            return np.zeros((0,) + img.shape[:2], bool), np.zeros(0)
        npts = max(1, max(len(p) for p in points))
        pts = [list(p) + [[0.0, 0.0]] * (npts - len(p)) for p in points]
        lbs = [list(l) + [-10] * (npts - len(l)) for l in labels]   # -10 = padding
        out, inp = self._answer(img, keep, whole, input_boxes=boxes and [boxes], input_points=[pts], input_labels=[lbs])
        masks, q = out.pred_masks, out.iou_scores
        if whole:
            i = q[0].argmax(1)[None, :, None]
            masks, q = masks.take_along_dim(i[..., None, None], 2), q.take_along_dim(i, 2)
        m = self.proc.post_process_masks(masks.cpu(), inp["original_sizes"])[0]
        return m[:, 0].numpy().astype(bool), q[0, :, 0].float().cpu().numpy()

    def _answer(self, img, keep, whole, **prompts):
        known = keep.get("sam_encoding") if keep else None
        pic = dict(images=img) if known is None else dict(original_sizes=[list(img.shape[:2])])
        inp = self.proc(**pic, **prompts, return_tensors="pt").to(DEV)
        if known is not None:
            inp["image_embeddings"] = known
        out = self.model(**inp, multimask_output=whole)
        if keep is not None:
            keep["sam_encoding"] = out.image_embeddings
        return out, inp

    @torch.inference_mode()
    def ask(self, img, pts, keep, batch=32):
        """All three masks (part, larger part, whole) for each single point of pts (n, 2): ((3 n, 256, 256) float on the
        device, over the whole picture, inside above 0; SAM's own scores (3 n,)). keep: see segment."""
        out = [self._answer(img, keep, True, input_points=[[[p] for p in np.asarray(pts[i:i + batch], float).tolist()]],
                            input_labels=[[[1]] * len(pts[i:i + batch])])[0] for i in range(0, len(pts), batch)]
        return (torch.cat([o.pred_masks[0].flatten(0, 1) for o in out]).float(),
                torch.cat([o.iou_scores[0].flatten() for o in out]).float().cpu().numpy())

    @torch.inference_mode()
    def lines(self, img, lines):
        """What lies under every stretch (wires.stretches) of the lines of a picture: one dict each. f: how large the thing
        under one point is, how much wider than the line the things under three and under one are, how much of the last is the
        line, how large the one under four; mask: that one (256 x 256 bits), None where it is wider; tile, scale: where it lies.
        The model sees squares of TILE px, enlarged: a wire of 5 px is nothing to it in a whole picture."""
        S, (h, w), s, tiles, out = stretches(lines), img.shape[:2], 256 / TILE, {}, {}
        if min(h, w) < TILE:
            raise ValueError("a picture too small to ask about")
        for k, (i, a, b) in enumerate(S):
            c = np.round((lines[i]["xy"][a:b].mean(0) - TILE / 2) / (TILE // 2)) * (TILE // 2)
            tiles.setdefault(tuple(int(v) for v in np.clip(c, 0, (w - TILE, h - TILE))), []).append(k)
        for (x, y), ks in tiles.items():
            encoding = self.encode(cv2.resize(img[y:y + TILE, x:x + TILE], (1024, 1024), interpolation=cv2.INTER_CUBIC))
            Q = [lines[S[k][0]]["xy"][S[k][1]:S[k][2]] for k in ks]
            W = [lines[S[k][0]]["w"][S[k][1]:S[k][2]] for k in ks]
            t = [np.gradient(cv2.GaussianBlur(q, (1, 9), 0), axis=0) for q in Q]
            t = np.concatenate([v / np.maximum(np.linalg.norm(v, axis=1, keepdims=True), 1e-9) for v in t])
            strip = np.zeros((len(ks), 256, 256), np.uint8)
            for m, k, q in zip(strip, ks, W):
                line = np.round((lines[S[k][0]]["xy"] - (x, y)) * s * 8).astype(np.int32)
                cv2.polylines(m, [line], False, 1, max(1, int(round((1.6 * np.median(q) + 2) * s))), 8, 3)
            got = []
            for at in ((0.08, 0.36, 0.64, 0.92), (0.22, 0.5, 0.78), (0.5,)):
                p = [[((q[min(int(f * len(q)), len(q) - 1)] - (x, y) + 0.5) * 1024 / TILE - 0.5).clip(0, 1023).tolist() for f in at]
                     for q in Q]
                o = self.model(**self.proc(original_sizes=[[1024, 1024]], input_points=[p], input_labels=[[[1] * len(at)] * len(p)],
                                           return_tensors="pt").to(DEV), image_embeddings=encoding, multimask_output=True)
                m, of = (o.pred_masks[0] > 0).cpu().numpy(), np.repeat(np.arange(len(ks)), [len(q) for q in Q])
                on, wide = _across(m, of, np.concatenate(Q) - (x, y), np.stack([-t[:, 1], t[:, 0]], 1), np.concatenate(W), s)
                area = np.maximum(m.sum((2, 3)), 1)
                got.append((m, on, wide, (m & (strip[:, None] > 0)).sum((2, 3)) / area, area / s ** 2,
                            o.iou_scores[0].float().cpu().numpy()))
            (m, on, wide, line, area, sure), three, one = got
            for j, k in enumerate(ks):
                g = int(np.argmax(on[j] * np.minimum(line[j] * 2, 1) * sure[j]))
                out[k] = dict(f=[np.log(one[4][j, 1] + 30) / 2, -abs(np.log(max(three[2][j, 1], 0.1))),
                                 -abs(np.log(max(one[2][j, 1], 0.1))), one[3][j, 1], np.log(area[j, g] + 30) / 2],
                              mask=None if wide[j, g] > 2.5 else np.packbits(m[j, g]), tile=(x, y), scale=s)
        return [out[k] for k in range(len(S))]

    def encode(self, img):
        """The encoding segment() would keep of this picture. (By way of a prompt, so that it is the same one.)"""
        keep = {}
        self.segment(img, [[0.0, 0.0, 1.0, 1.0]], [[]], [[]], keep=keep)
        return keep["sam_encoding"]


def _across(M, of, q, n, w, s):
    """Of the masks M (stretches, 3, 256, 256) at the points q (px, n across the line, w its width) of the stretches `of`: how
    many of a stretch's points lie on each mask, and the median of how much wider than the line it is there (9: on none)."""
    o = np.arange(-24, 24.5, 0.5)
    i, mid, at = np.clip(((q[:, None] + n[:, None] * o[:, None]) * s).astype(int), 0, 255), len(o) // 2, np.arange(len(o))
    v = np.moveaxis(M[of[:, None], :, i[..., 1], i[..., 0]], 2, 1)                      # (points, 3, places across)
    cost = np.where(v & (np.abs(at - mid) <= np.maximum(1, (w / 2).astype(int))[:, None, None]), 2 * np.abs(at - mid) + (at > mid), 999)
    j = cost.argmin(2)[..., None]                                                       # the mask nearest to the line's middle
    lo = np.take_along_axis(np.maximum.accumulate(np.where(v, -1, at), 2), j, 2)
    hi = np.take_along_axis(np.minimum.accumulate(np.where(v, len(o), at)[..., ::-1], 2)[..., ::-1], j, 2)
    wide, on = (hi - lo - 1)[..., 0] * 0.5 / np.maximum(w, 2)[:, None], v[..., mid - 1:mid + 2].any(2)
    k = [np.flatnonzero(of == a) for a in range(len(M))]
    return (np.array([on[a].mean(0) for a in k]),
            np.array([[np.median(wide[a, g][on[a, g]]) if on[a, g].any() else 9 for g in range(3)] for a in k]))


class Ahead:
    """SAM on a thread of its own, ahead of the objects: the model loads while the depth is fused, and the pictures are
    encoded (most of a segmentation, and the same whichever thread asks) while the CPU has the build."""

    def __init__(self):
        self.pool = ThreadPoolExecutor(1, thread_name_prefix="recon-sam")
        self.sam = self.pool.submit(Sam)
        self.pics = []

    def encode(self, imgs):
        self.pics = [(im, self.beside(lambda sam, im=im: sam.encode(im))) for im in imgs]

    def beside(self, ask):
        """The future of ask(the model), on its thread."""
        return self.pool.submit(lambda: ask(self.sam.result()))

    def give(self, views):
        """Hand each view the encoding of its picture (segment's keep), and end. Waits for them; raises what they raised."""
        self.pool.shutdown(wait=True)
        done = {id(im): f for im, f in self.pics}
        for v in views:
            if id(v["img"]) in done:
                v["sam_encoding"] = done[id(v["img"])].result()
        self.pics = []
