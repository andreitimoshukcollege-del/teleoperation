"""The fixed cameras' depth split (build.depth_split, ADR 0040 amendment 5 item 4): a short still gives its even frames to
the median and its odd ones to the held-out depth, so the part choice (depthcheck) still has depth the fit never saw.
Runs Build.fuse on a synthetic still of 30 and of 100 frames (CPU, no TSDF: fuse's integration is stubbed)."""
from types import SimpleNamespace

import numpy as np
import torch

from synth import Scene, box, K, W, H, TABLE_Z
from teleop_recon import build as bd
from teleop_recon import depthcheck as dc
from test_depthcheck import _surface, PLANE


def _old_split(n):
    """The split before the rule (and still above MEDIAN_FRAMES + 1 frames)."""
    sub = np.unique(np.linspace(0, n - 1, min(n, bd.MEDIAN_FRAMES)).round().astype(int))
    hsub = np.setdiff1d(np.unique(np.clip(np.round(np.linspace(0, n - 1, min(n, bd.HELD_DEPTH_FRAMES)) +
                                                    (n - 1) / (2 * max(len(sub), 1))), 0, n - 1).astype(int)), sub)
    return sub, hsub


def test_short_fixed_stills_split_even_and_odd_and_long_ones_keep_the_spread():
    sub, hsub = bd.depth_split(30, True)
    assert sub.tolist() == list(range(0, 30, 2)) and hsub.tolist() == list(range(1, 30, 2))
    for n in range(bd.SPLIT_MIN_FRAMES, bd.MEDIAN_FRAMES + 2):
        sub, hsub = bd.depth_split(n, True)
        assert sub.tolist() == list(range(0, n, 2)), n
        assert len(hsub) > 0 and np.all(hsub % 2 == 1) and len(np.intersect1d(sub, hsub)) == 0, n
        assert len(_old_split(n)[1]) == 0, n          # what the rule is for: no held-out depth before it
    for n in (bd.MEDIAN_FRAMES + 2, 70, 100, 400):
        sub, hsub = bd.depth_split(n, True)
        osub, ohsub = _old_split(n)
        assert sub.tolist() == osub.tolist() and hsub.tolist() == ohsub.tolist(), n
    for n in range(1, bd.SPLIT_MIN_FRAMES):            # too few to split: all to the median, none held out
        sub, hsub = bd.depth_split(n, True)
        assert sub.tolist() == list(range(n)) and len(hsub) == 0, n
    for n in (3, 30, 100):                             # wrist cameras hold nothing out
        sub, hsub = bd.depth_split(n, False)
        assert sub.tolist() == _old_split(n)[0].tolist() and len(hsub) == 0, n


class _NoTSDF:
    def __init__(self, *a, **k):
        self.n = 0

    def integrate(self, *a, **k):
        self.n += 1

    integrate_still = integrate

    def forget_view(self):
        pass


def _fused(scene, n, monkeypatch):
    """Build.fuse over two fixed cameras recording a still of n depth frames (seeded 2 mm noise, 2 % dropouts)."""
    monkeypatch.setattr(bd, "TSDF", _NoTSDF)
    rect = SimpleNamespace(K=K, w=W, h=H)
    frames, clean = [], {}
    for k, T in enumerate(scene.cameras()[:2]):
        cam = SimpleNamespace(id=f"cam{k}", T_depth_base=lambda T=T: T)
        frames.append(SimpleNamespace(cam=cam, name=f"rec/cam{k}", rec="rec", fixed=True, interferes=False, rect=rect,
                                      depth_t=np.arange(n) * 0.2, raw_depth=lambda idx: idx))
        clean[f"cam{k}"] = scene.render(T)[0]

    def process(cf, idx, selfmask=None, raw=None):
        ds = []
        for i in idx:
            rng = np.random.default_rng(1000 * int(cf.cam.id[-1]) + int(i))
            d = clean[cf.cam.id] + rng.normal(0, 0.002, (H, W))
            d[(clean[cf.cam.id] <= 0) | (rng.random((H, W)) < 0.02)] = 0
            ds.append(d)
        d = torch.tensor(np.stack(ds), dtype=torch.float32)
        return d, (d > 0).float(), torch.eye(4).repeat(len(idx), 1, 1), torch.zeros_like(d, dtype=torch.bool)

    b = bd.Build.__new__(bd.Build)
    b.frames, b.log, b._process = frames, (lambda *a: None), process
    b.fuse()
    return b


def _choice(b):
    c, size = (0.42, 0.10, TABLE_Z), (0.12, 0.08, 0.05)
    cands = {"shape": box(c, size, yaw=0.4, r=0.01),
             "hull": box(c, (0.07, 0.05, 0.03), yaw=0.4, r=0.01),       # the masks' miss
             "measured": box(c, (0.17, 0.12, 0.07), yaw=0.4, r=0.01)}   # surface that is not there
    sc = dc.scores(cands, _surface(*cands["shape"]), [_surface(*Scene().objects["jar"])], PLANE,
                   list(b.held_depth.values()))
    return dc.choose(True, sc)


def test_a_30_frame_still_has_held_out_depth_and_chooses_as_a_100_frame_one(monkeypatch):
    s = Scene()
    short, full = _fused(s, 30, monkeypatch), _fused(s, 100, monkeypatch)
    for b, n in ((short, 30), (full, 100)):
        for k in range(2):
            st = b.fuse_stats[f"rec/cam{k}"]
            assert st["frames"] == n and st["fused"] == n
            assert st.get("held_out_depth_frames", 0) > 0, (n, st)
        assert set(b.held_depth) == {"cam0", "cam1"} and set(b.median_depth) == {"cam0", "cam1"}
    assert short.fuse_stats["rec/cam0"]["held_out_depth_frames"] == 15
    a, z = _choice(short), _choice(full)
    assert a is not None and z is not None
    assert a[0] == z[0] == "shape"
