"""The still-length study's tools (docs/adr/0040 amendment 5 item 2): still_variants (frame selection), still_grid
(matching and gating a build against the reference), depth_noise (autocorrelation, variance ratio, median errors) and
motion_study (labels, classes, threshold choice). numpy only: no recon library, no recordings."""
import numpy as np
import pytest

import depth_noise as dn
import motion_study as ms
import still_grid as sg
import still_variants as sv


# ---------------------------------------------------------------------------------------------- still_variants
def test_variant_specs():
    assert sv.parse_spec("n30") == (30, 1, 0, False)
    assert sv.parse_spec("n20s5") == (20, 5, 0, False)
    assert sv.parse_spec("n30s3o4") == (30, 3, 4, False)
    assert sv.parse_spec("n30@end") == (30, 1, 0, True)
    for bad in ("30", "n0", "n30s0", "n30o2@end", "n30x"):
        with pytest.raises(ValueError):
            sv.parse_spec(bad)


def test_select_rows():
    assert sv.select_rows(100, 5, 3) == [0, 3, 6, 9, 12]
    assert sv.select_rows(100, 5, 3, first=10) == [10, 13, 16, 19, 22]
    assert sv.select_rows(100, 3, 2, at_end=True) == [95, 97, 99]
    with pytest.raises(ValueError):
        sv.select_rows(98, 50, 2)                      # needs 99 rows
    assert sv.select_rows(98, 50, 2, clip=True) == list(range(0, 98, 2))   # 49 frames: as many as fit
    assert sv.select_rows(98, 100, 1, clip=True) == list(range(98))


def test_colour_policies():
    ct = [0.0, 0.1, 0.2, 0.3, 0.4, 0.5]
    assert sv.colour_rows([0.12, 0.31], ct, "nearest") == [1, 3]
    assert sv.colour_rows([0.12, 0.13], ct, "nearest") == [1]       # each colour frame once
    assert sv.colour_rows([0.1, 0.3], ct, "span") == [1, 2, 3]
    assert sv.colour_rows([0.1], ct, "tail:2") == [4, 5]
    assert sv.colour_rows([0.1], ct, "all") == list(range(6))
    assert sv.colour_rows([0.1], [], "nearest") == []
    with pytest.raises(ValueError):
        sv.colour_rows([0.1], ct, "bogus")


# -------------------------------------------------------------------------------------------------- still_grid
def _obj(name, keep, kind, fp, h, iou):
    return dict(name=name, keep=keep, kind=kind, fp=fp, h=h, iou=iou)


REF = dict(objects=[_obj("books", "measured", None, 340.0, 8.6, 0.78), _obj("teal", "shape", "lay", 41.0, 7.7, 0.77),
                    _obj("flat", "measured", None, 52.0, 2.4, 0.08)])


def test_match_by_footprint_and_height_ignores_names():
    res = [_obj("teal_box", "shape", "lay", 38.0, 7.7, 0.77), _obj("red_box", "measured", None, 333.0, 8.6, 0.75)]
    assert sg.match(REF["objects"], res) == {0: 1, 1: 0}
    far = [_obj("x", "shape", "lay", 41.0 * 2.5, 7.7, 0.7)]           # footprint 2.5x off: no match
    assert sg.match(REF["objects"], far) == {}


def test_judge_gates():
    same = dict(objects=[dict(o) for o in REF["objects"]])
    assert sg.judge(REF, same)["ok"]
    worse = dict(objects=[dict(o) for o in REF["objects"]])
    worse["objects"][0]["iou"] = 0.78 - 0.013
    j = sg.judge(REF, worse)
    assert not j["ok"] and any("below the reference" in f for f in j["fails"])
    worse["objects"][0]["iou"] = 0.78 - 0.011                          # inside the tolerance
    assert sg.judge(REF, worse)["ok"]
    part = dict(objects=[dict(o) for o in REF["objects"]])
    part["objects"][1]["keep"] = "hull"
    assert any("hull/lay not shape/lay" in f for f in sg.judge(REF, part)["fails"])
    missing = dict(objects=[dict(o) for o in REF["objects"][:2]] + [_obj("blue", "hull", None, 23.0, 3.5, 0.3)])
    j = sg.judge(REF, missing)
    assert "flat missing" in j["fails"] and j["spurious"] == ["blue"]


# ------------------------------------------------------------------------------------------------- depth_noise
def _ar1(rho, T=4000, P=200, seed=0):
    rng = np.random.default_rng(seed)
    e = rng.standard_normal((T, P))
    x = np.zeros((T, P))
    for t in range(T):
        x[t] = (rho * x[t - 1] if t else 0) + e[t]
    return x - x.mean(0, keepdims=True)


def test_autocorr_and_variance_ratio():
    white = _ar1(0.0)
    ac = dn.autocorr(white, (1, 2))
    assert abs(ac[1]) < 0.01 and abs(ac[2]) < 0.01
    vr = dn.var_ratio(white, (2, 10))
    assert vr[2] == pytest.approx(1.0, abs=0.03) and vr[10] == pytest.approx(1.0, abs=0.05)
    red = _ar1(0.5)
    ac = dn.autocorr(red, (1, 2))
    assert ac[1] == pytest.approx(0.5, abs=0.02) and ac[2] == pytest.approx(0.25, abs=0.02)
    # AR(1): var(mean of n) * n / var -> (1 + rho) / (1 - rho) = 3 for large n
    assert dn.var_ratio(red, (2,))[2] == pytest.approx(1.5, abs=0.05)
    assert dn.var_ratio(red, (50,))[50] > 2.5


def test_grid_errors_stride_helps_correlated_noise_only():
    rng = np.random.default_rng(1)
    T, P = 120, 400
    white = 1000 + rng.standard_normal((T, P))
    red = 1000 + _ar1(0.8, T=T, P=P, seed=2)
    mask = np.ones(P, bool)
    gw = dn.grid_errors(white, mask, ["n20", "n20s4"])
    gr = dn.grid_errors(red, mask, ["n20", "n20s4", "n20s4h"])
    assert gw["n20s4"]["mae_mm"] == pytest.approx(gw["n20"]["mae_mm"], rel=0.1)
    assert gr["n20s4"]["mae_mm"] < 0.8 * gr["n20"]["mae_mm"]
    assert gr["n20s4h"]["median_of"] == 10
    assert "error" in dn.grid_errors(white, mask, ["n60s2"])["n60s2"]   # 119 frames: none left for the reference
    assert dn.parse_spec("n30s3h") == (30, 3, True)


def test_static_mask_drops_pixels_that_move():
    st = np.full((10, 4), 1000.0)
    st[5, 1] = 1100.0                                   # moved by 100 mm once
    st[3, 2] = np.nan                                   # invalid once
    ok, med = dn.static_mask(st)
    assert ok.tolist() == [True, False, False, True]


# ------------------------------------------------------------------------------------------------ motion_study
def test_far_changed():
    a = np.array([[1000, 2000, 2000, 500, 0]])
    b = np.array([[1030, 2030, 2010, 2000, 900]])
    # valid in both: 4; changed > 20: 0, 1, 3; beyond 1100 in both: 1 only (3 has the arm at 500 in front)
    assert ms.far_changed(a, b) == pytest.approx(1 / 4)
    assert ms.far_changed(np.zeros((2, 2)), np.zeros((2, 2))) is None


def _row(cam, t, mean, frac, tip=0.0, vis=0.0, far=0.0):
    return dict(recording="r", camera=cam, i=0, j=0, t_s=t, dt_s=0.4, mean_mm=mean, changed_frac=frac, n=100,
                tip_mm=tip, joint_deg=0.0, vis_frac=vis, robot_frac=0.05, tip_speed_mps=0.0, far_frac=far)


def test_classify():
    rows = [_row("l", 0, 2, 0.001), _row("l", 0, 2, 0.001, tip=10, vis=0.004), _row("l", 0, 2, 0.001, tip=10),
            _row("l", 0, 9, 0.04, far=0.02)]
    assert ms.classify(rows) == ["still", "moving", "hidden", "background"]


def test_report_recommends_thresholds_above_the_still_scene_with_margin():
    still = [_row(c, 0.2 * k, 2.0 + 0.01 * (k % 5), 0.002 + 0.0002 * (k % 6)) for c in ("l", "r") for k in range(50)]
    moving = []
    for k in range(40):
        tip = 3 + k                                     # 3..42 mm
        moving.append(_row("l", 0.2 * k, 2.0 + 0.1 * tip, 0.002 + 0.0006 * tip, tip=tip, vis=0.0003 * tip))
        moving.append(_row("r", 0.2 * k, 1.6, 0.001, tip=tip, vis=0.0001))    # the right camera barely sees it
    rep = ms.report({"still": (still, "still"), "sweep": (moving, "labelled")})
    best = rep["recommend"]
    assert best["mean_mm"] >= 1.25 * rep["scene_max"]["mean_mm"]
    assert best["changed_frac"] >= 1.25 * rep["scene_max"]["changed_frac"]
    assert best["scene_false_move"] == 0.0
    anyc = rep["any_camera"]["3/0.005"]
    assert anyc["scene_false_move"] == 0.0
    assert anyc["caught_by_tip_mm"]["20-50"][0] == 1.0
    assert ms.run_reject(0.01, 30) == pytest.approx(1 - 0.99 ** 30)


# ---------------------------------------------------------------------------------------------------- png_cost
def test_png_bytes_round_trip_and_levels(tmp_path):
    import png_cost as pc
    rng = np.random.default_rng(3)
    a = (800 + rng.integers(0, 40, (64, 48))).astype(np.uint16)
    a[10:20, 5:9] = 0
    sizes = {}
    for lv in (0, 1, 6):
        png, _, _ = pc.png_bytes(a, lv)
        p = tmp_path / f"l{lv}.png"
        p.write_bytes(png)
        assert np.array_equal(pc.read_png16(str(p)), a), lv     # lossless at every level
        sizes[lv] = len(png)
    assert sizes[0] > sizes[1] >= sizes[6]
    cams = {"left": {"levels": {"1": {"bytes": 100_000}}, "colour": {"bytes": 50_000}}}
    t = pc.copy_table(cams, ns=(10,), levels=(1,), links=(100,))
    assert t["n10/level1"]["MB"] == 1.5 and t["n10/level1"]["copy_s"]["100 Mbit/s"] == 0.12
