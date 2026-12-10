"""depth_compare.py on synthetic recordings of a still plane: holes, noise and bias are measured on the reference's pixels."""
import csv
import json
import os

import numpy as np
import pytest

import depth_compare as dc

cv2 = pytest.importorskip("cv2")


def recording(root, name, sigma, dropout=0.0, bias=0.0, camera="left", n=40, seed=0, scale=None):
    rng = np.random.default_rng(seed)
    d = os.path.join(root, name)
    os.makedirs(os.path.join(d, camera, "depth"))
    rows = []
    for k in range(n):
        img = 1000.0 + bias + rng.normal(0, sigma, (48, 64))
        img[:, :8] = 0  # a strip the camera never sees
        img[rng.random((48, 64)) < dropout] = 0
        raw = np.round(img / (scale or 1.0)).clip(0, 65535).astype(np.uint16)
        f = f"depth/{k:06d}.png"
        cv2.imwrite(os.path.join(d, camera, f), raw)
        rows.append({"seq": k, "host_mono_ns": int(1e9 + k * 0.2e9), "file": f})
    with open(os.path.join(d, camera, "index_depth.csv"), "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=["seq", "host_mono_ns", "file"])
        w.writeheader()
        w.writerows(rows)
    if scale:
        json.dump({"cameras": {camera: {"depth_value_scale_mm": scale}}}, open(os.path.join(d, "summary.json"), "w"))
    return d


def test_more_holes_more_noise_and_a_shift_are_each_measured(tmp_path):
    ref = recording(tmp_path, "alone", sigma=2.0)
    noisy = recording(tmp_path, "together", sigma=6.0, dropout=0.10, seed=1)
    shifted = recording(tmp_path, "shifted", sigma=2.0, bias=5.0, seed=2, scale=0.5)  # values in half-millimetres
    other = recording(tmp_path, "dabai-only", sigma=2.0, camera="front")
    res = dc.compare([ref, noisy, shifted, other], frames=40, skip_s=0.0)
    rows = {r["recording"]: r for r in res["left"]}
    assert rows["alone"]["pixels_compared"] == 48 * 56
    assert rows["alone"]["invalid_pct"] == 0 and abs(rows["together"]["invalid_pct"] - 10) < 1.5
    assert abs(rows["alone"]["noise_mm"] - 2.0) < 0.3 and abs(rows["together"]["noise_mm"] - 6.0) < 0.8
    assert rows["alone"]["bias_mm"] == 0 and abs(rows["shifted"]["bias_mm"] - 5.0) < 0.5
    assert "not in this recording" in rows["dabai-only"]["note"]
    assert dc.main([ref, noisy, "--frames", "20", "--json", str(tmp_path / "out.json")]) == 0
    assert "left" in json.load(open(tmp_path / "out.json"))
