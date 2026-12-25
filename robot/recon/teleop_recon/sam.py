"""SAM 2.1 (pretrained, Hugging Face transformers) prompted with boxes and points. Never trained or fine-tuned here.

The weights come from the Hugging Face cache (HF_HOME / HF_HUB_CACHE; offline once downloaded). TELEOP_RECON_SAM
names another checkpoint (a hub id or a local folder).
"""
import os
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
    def segment(self, img, boxes, points, labels, keep=None):
        """img uint8 RGB (h, w, 3); per object a box [x0, y0, x1, y1], points [[x, y], ...] and labels [1/0, ...].
        Returns (n_obj, h, w) bool and the predicted IoU per object. keep: this picture's dict; it gets the picture's
        encoding (most of a call's time), and the next call with it needs no other."""
        if not boxes:
            return np.zeros((0,) + img.shape[:2], bool), np.zeros(0)
        npts = max(1, max(len(p) for p in points))
        pts = [list(p) + [[0.0, 0.0]] * (npts - len(p)) for p in points]
        lbs = [list(l) + [-10] * (npts - len(l)) for l in labels]   # -10 = padding
        inp = self.proc(images=img, input_boxes=[boxes], input_points=[pts], input_labels=[lbs],
                        return_tensors="pt").to(DEV)
        if keep and "sam_encoding" in keep:
            del inp["pixel_values"]
            inp["image_embeddings"] = keep["sam_encoding"]
        out = self.model(**inp, multimask_output=False)
        if keep is not None:
            keep["sam_encoding"] = out.image_embeddings
        m = self.proc.post_process_masks(out.pred_masks.cpu(), inp["original_sizes"])[0]
        return m[:, 0].numpy().astype(bool), out.iou_scores[0, :, 0].float().cpu().numpy()
