"""depth_quality.py on synthetic recordings of a still scene (a plane 1 m away and a box 10 cm in front of it), in two
resolutions and two fields of view: holes, noise, mixed pixels, islands, coverage and the bias between modes."""
import csv
import json
import os

import numpy as np
import pytest

import depth_quality as dq

cv2 = pytest.importorskip("cv2")


def scene(w, h, fx, offset=0.0):
    """Per-pixel depth (mm) of the scene seen by a centred pinhole of focal fx: a plane at 1005 mm and a 20 x 16 cm box
    whose face is at 905 mm."""
    ys, xs = np.mgrid[0:h, 0:w]
    x, y = (xs - (w - 1) / 2) / fx, (ys - (h - 1) / 2) / fx
    z = np.full((h, w), 1005.0)
    box = (np.abs(x * 905) < 100) & (np.abs(y * 905) < 80)
    z[box] = 905.0
    return z + offset, box


def recording(root, name, w=200, h=160, fx=250.0, sigma=1.0, dropout=0.0, mixed=False, islands=0, offset=0.0, n=20, seed=0,
              mode="nfov_unbinned", cpu=None, summary=None, camera="left"):
    rng = np.random.default_rng(seed)
    d = os.path.join(root, name)
    os.makedirs(os.path.join(d, camera, "depth"))
    z0, box = scene(w, h, fx, offset)
    edge = box & ~cv2.erode(box.astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool)
    spots = [(int(rng.integers(5, h // 6)), int(rng.integers(5, w - 8))) for _ in range(islands)]
    rows = []
    for k in range(n):
        img = z0 + rng.normal(0, sigma, (h, w))
        if mixed:
            img[edge] = 955.0 + rng.normal(0, sigma, int(edge.sum()))  # half foreground, half background: a flying pixel
        for (yy, xx) in spots:
            img[yy:yy + 3, xx:xx + 3] = 1205.0  # a 3x3 island 20 cm behind the plane, cut off from its neighbours
        img[rng.random((h, w)) < dropout] = 0
        f = f"depth/{k:06d}.png"
        cv2.imwrite(os.path.join(d, camera, f), np.round(img).clip(0, 65535).astype(np.uint16))
        rows.append({"seq": k, "host_mono_ns": int(1e9 + k * 0.2e9), "file": f})
    with open(os.path.join(d, camera, "index_depth.csv"), "w", newline="") as fh:
        wr = csv.DictWriter(fh, fieldnames=["seq", "host_mono_ns", "file"])
        wr.writeheader()
        wr.writerows(rows)
    cal = {"depth_mode": {"name": mode},
           "streams": {"depth": {"intrinsic": {"fx": fx, "fy": fx, "cx": (w - 1) / 2, "cy": (h - 1) / 2, "width": w, "height": h},
                                 "distortion": {"k1": 0, "k2": 0, "k3": 0, "k4": 0, "k5": 0, "k6": 0, "p1": 0, "p2": 0}}}}
    json.dump(cal, open(os.path.join(d, camera, "calibration.json"), "w"))
    if summary is not None:
        json.dump(summary, open(os.path.join(d, "summary.json"), "w"))
    if cpu is not None:
        with open(os.path.join(d, "cpu.log"), "w") as fh:
            fh.write("t_s,cpu_busy_pct,recorder_cpu_pct_one_core,disk_write_mb_s,free_gb,load1\n")
            for t, (c, r, dw) in enumerate(cpu):
                fh.write(f"{5 * (t + 1)},{c},{r},{dw},5.0,1.0\n")
    return d


def rows_by_name(res, camera="left"):
    return {r["recording"]: r for r in res[camera]}


def test_holes_noise_mixed_pixels_and_islands_are_each_measured(tmp_path):
    clean = recording(tmp_path, "clean", sigma=1.0)
    dirty = recording(tmp_path, "dirty", sigma=2.5, dropout=0.05, mixed=True, islands=6, seed=1)
    rows = rows_by_name(dq.compare([clean, dirty], frames=20, skip_s=0.0))
    c, d = rows["clean"], rows["dirty"]
    assert c["lit_pct"] == 100 and c["invalid_lit_pct"] == 0 and c["invalid_near_pct"] == 0
    assert abs(d["invalid_lit_pct"] - 5) < 1 and abs(d["invalid_near_pct"] - 5) < 1
    assert abs(c["noise_mm"]["0.8-1.2m"] - 1.0) < 0.2 and abs(d["noise_mm"]["0.8-1.2m"] - 2.5) < 0.4
    assert c["noise_mm"]["2.0-3.5m"] is None  # nothing there
    assert c["flying_permille"] == 0 and d["flying_permille"] > 5  # the box's rim at half depth
    assert c["islands_permille"] == 0 and d["islands_permille"] > 0.5
    assert abs(d["bias_mm"]) < 0.5  # same scene, same mode


def test_a_binned_mode_is_compared_with_the_reference_by_coverage_and_bias(tmp_path):
    unbinned = recording(tmp_path, "nfov", w=200, h=160, fx=250.0)
    binned = recording(tmp_path, "binned", w=100, h=80, fx=125.0, offset=3.0, mode="nfov_binned", seed=2)
    rows = rows_by_name(dq.compare([unbinned, binned], frames=20, skip_s=0.0))
    u, b = rows["nfov"], rows["binned"]
    assert u["resolution"] == "200x160" and b["resolution"] == "100x80" and b["mode"] == "nfov_binned"
    # The same surface: 0.8 x 0.64 m less nothing, about 51 dm2 either way (cells, not pixels).
    assert 40 < u["coverage_dm2"] < 62 and abs(b["coverage_dm2"] - u["coverage_dm2"]) / u["coverage_dm2"] < 0.15
    assert abs(b["bias_mm"] - 3.0) < 0.6 and b["p90_mm"] < 6


def test_a_wider_field_of_view_covers_more(tmp_path):
    narrow = recording(tmp_path, "narrow", w=200, h=160, fx=250.0)
    wide = recording(tmp_path, "wide", w=320, h=256, fx=250.0, mode="wfov_unbinned", seed=3)
    rows = rows_by_name(dq.compare([narrow, wide], frames=20, skip_s=0.0))
    assert rows["wide"]["coverage_dm2"] > 2 * rows["narrow"]["coverage_dm2"]
    assert abs(rows["wide"]["bias_mm"]) < 0.5


def test_settings_and_the_jetson_s_load_come_from_summary_and_cpu_log(tmp_path):
    summ = {"fps": 5, "depth_mode": "nfov_unbinned", "warmup_s": 600, "soft_filter": "off", "post_filters": "",
            "cameras": {"left": {"sync_role": "primary", "temperature_first": {"laser": 31.5}, "temperature_last": {"laser": 38.0},
                                 "settings_restored": "restored", "warmup_framesets": 3000,
                                 "streams": {"depth": {"delivered": 20, "queue_drops": 0, "missed_frames": 0}}}}}
    rec = recording(tmp_path, "warm", summary=summ, cpu=[(40, 80, 3.0), (50, 90, 4.0)])
    other = recording(tmp_path, "other", seed=4)
    res = dq.compare([rec, other], frames=20, skip_s=0.0)
    r = rows_by_name(res)["warm"]
    assert r["warmup_s"] == 600 and r["soft_filter"] == "off" and r["sync_role"] == "primary"
    assert r["temperature_last"]["laser"] == 38.0 and r["delivered"] == 20 and r["queue_drops"] == 0
    assert r["jetson"] == {"samples": 2, "cpu_busy_pct": 45.0, "recorder_cpu_pct_one_core": 85.0, "disk_write_mb_s": 3.5}
    assert rows_by_name(res)["other"]["jetson"] is None


def test_main_prints_a_table_and_writes_json(tmp_path, capsys):
    a = recording(tmp_path, "a")
    b = recording(tmp_path, "b", seed=5)
    other = recording(tmp_path, "dabai-only", camera="front")
    out = tmp_path / "q.json"
    assert dq.main([a, b, other, "--frames", "10", "--skip-s", "0", "--json", str(out)]) == 0
    text = capsys.readouterr().out
    assert "== left" in text and "camera not in this recording" in text
    assert set(json.load(open(out))["left"][1]) >= {"invalid_lit_pct", "coverage_dm2", "bias_mm"}


def test_a_calibration_that_does_not_match_the_frames_is_refused(tmp_path):
    rec = recording(tmp_path, "bad")
    cal = json.load(open(os.path.join(rec, "left", "calibration.json")))
    cal["streams"]["depth"]["intrinsic"]["width"] = 640
    json.dump(cal, open(os.path.join(rec, "left", "calibration.json"), "w"))
    with pytest.raises(ValueError, match="calibration says"):
        dq.compare([rec], frames=5, skip_s=0.0)


def test_rays_invert_project_through_a_real_distortion():
    """A recording's calibration carries the Femto Bolt's rational distortion, so rays() goes through OpenCV, which the
    distortion-free synthetic recordings above never reach (on 2026-12-02 that call had the wrong binding and failed on
    the first real recording)."""
    K = np.array([[500.0, 0, 320], [0, 500.0, 240], [0, 0, 1]])
    dist = np.array([0.3, -0.1, 0.001, -0.002, 0.02, 0.6, -0.05, 0.04])
    r = dq.rays(K, dist, (64, 48))
    uv = dq.project(np.concatenate([r.reshape(-1, 2), np.ones((64 * 48, 1))], 1), K, dist)
    ys, xs = np.mgrid[0:48, 0:64]
    assert np.hypot(uv[:, 0] - xs.ravel(), uv[:, 1] - ys.ravel()).max() < 1e-3
