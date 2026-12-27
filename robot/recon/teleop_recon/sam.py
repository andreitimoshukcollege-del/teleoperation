"""SAM 2.1 (pretrained, Hugging Face transformers) prompted with boxes and points. Never trained or fine-tuned here.

The weights come from the Hugging Face cache (HF_HOME / HF_HUB_CACHE; offline once downloaded). TELEOP_RECON_SAM
names another checkpoint (a hub id or a local folder).
"""
import os
from concurrent.futures import ThreadPoolExecutor

import numpy as np
import torch

from .device import DEV

DEFAULT = "facebook/sam2.1-hiera-large"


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

    def encode(self, img):
        """The encoding segment() would keep of this picture. (By way of a prompt, so that it is the same one.)"""
        keep = {}
        self.segment(img, [[0.0, 0.0, 1.0, 1.0]], [[]], [[]], keep=keep)
        return keep["sam_encoding"]


class Ahead:
    """SAM on a thread of its own, ahead of the objects: the model loads while the depth is fused, and the pictures are
    encoded (most of a segmentation, and the same whichever thread asks) while the CPU has the build."""

    def __init__(self):
        self.pool = ThreadPoolExecutor(1, thread_name_prefix="recon-sam")
        self.sam = self.pool.submit(Sam)
        self.pics = []

    def encode(self, imgs):
        self.pics = [(im, self.pool.submit(lambda im=im: self.sam.result().encode(im))) for im in imgs]

    def give(self, views):
        """Hand each view the encoding of its picture (segment's keep), and end. Waits for them; raises what they raised."""
        self.pool.shutdown(wait=True)
        done = {id(im): f for im, f in self.pics}
        for v in views:
            if id(v["img"]) in done:
                v["sam_encoding"] = done[id(v["img"])].result()
        self.pics = []
