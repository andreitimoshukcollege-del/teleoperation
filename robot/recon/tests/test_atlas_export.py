"""Atlas unwrapping, baking from views, and writing the scan (version 0 folder, and version 1 when S2's writer is
present)."""
import json
import os

import numpy as np
import pytest

from synth import Scene, K
from teleop_recon import texture, export


def _parts_and_views():
    s = Scene()
    parts = [dict(name="table", V=s.table[0], F=s.table[1], texel=0.01,
                  basis=(np.array([1.0, 0, 0]), np.array([0, 1.0, 0])))]
    for k, (V, F) in s.objects.items():
        parts.append(dict(name=k, V=V, F=F, texel=0.004))
    views = []
    for i, T in enumerate(s.cameras()):
        d, col, pid, names = s.render(T)
        views.append(texture.View(f"cam{i}", col, np.ones(d.shape, bool), K, T, plate=True))
    return s, parts, views


def test_atlas_blocks_and_crop():
    _, parts, _ = _parts_and_views()
    at = texture.Atlas(parts, max_side=1024)
    assert at.W <= 1024 and at.H <= 1024
    for pi, o in enumerate(at.out):
        assert (o["UV"] >= 0).all() and (o["UV"] <= 1).all()
        x0, y0, w, h = o["block"]
        px = np.stack([o["UV"][:, 0] * at.W, (1 - o["UV"][:, 1]) * at.H], 1)
        assert (px[:, 1] >= y0 - 1e-6).all() and (px[:, 1] <= y0 + h + 1e-6).all()
        img, uv = at.crop(pi, np.zeros((at.H, at.W, 3), np.uint8))
        assert img.shape[:2] == (h, w) and (uv >= 0).all() and (uv <= 1).all()
        # positions survive the seam split
        assert np.allclose(o["V"], parts[pi]["V"][o["src_vert"]])


def test_bake_colours_each_part_from_the_views():
    s, parts, views = _parts_and_views()
    at = texture.Atlas(parts, max_side=1024)
    rgb, cls, info = texture.bake(at, views, [(p["V"], p["F"]) for p in parts], border_px=2, log=lambda *a: None)
    assert info["seen_share"] > 0.5
    for pi, p in enumerate(parts):
        img, uv = at.crop(pi, rgb)
        c, _ = at.crop(pi, cls)
        seen = c == 0
        assert seen.mean() > 0.3, p["name"]
        _, _, bw, bh = at.out[pi]["block"]
        # covered texels of the block (approx: seen ones) carry the part's colour
        med = np.median(img[seen].reshape(-1, 3), 0)
        assert np.abs(med - np.array(s.colors[p["name"]])).max() < 25, (p["name"], med)


def _export_parts():
    s, parts, views = _parts_and_views()
    at = texture.Atlas(parts, max_side=1024)
    rgb, cls, _ = texture.bake(at, views, [(p["V"], p["F"]) for p in parts], border_px=2, log=lambda *a: None)
    out = []
    for pi, p in enumerate(parts):
        o = at.out[pi]
        tex, uv = at.crop(pi, rgb)
        ctex, _ = at.crop(pi, cls)
        fn = texture.face_normals(o["V"], o["F"])
        vn = np.zeros_like(o["V"])
        np.add.at(vn, o["F"].ravel(), np.repeat(fn, 3, 0))
        vn /= np.linalg.norm(vn, axis=1, keepdims=True)
        out.append(dict(name=p["name"], label=p["name"], V=o["V"], N=vn, UV=uv, F=o["F"],
                        cls=texture.vertex_class(uv, ctex), tex=tex, cls_tex=ctex,
                        texel_completed_share=float((ctex > 127).mean()), meta=dict(kind="test")))
    return out


JOINTS = [dict(motor_id=2, role="Proximal", offset_deg=1.5, profile_zero_deg=-36.95)]


def test_tags():
    assert export.tag_of(np.zeros(5), 0.0) == "measured"
    assert export.tag_of(np.ones(5), 1.0) == "completed"
    assert export.tag_of(np.zeros(5), 0.2) == "mixed"
    assert export.tag_of(np.array([0, 1]), 0.0) == "mixed"


def test_write_v0_roundtrip(tmp_path):
    parts = _export_parts()
    fmt, n = export.write(str(tmp_path / "scan"), parts, JOINTS, dict(scan_id_note="t"), "test-scan", 0, "synthetic",
                          fmt="v0", log=lambda *a: None)
    assert fmt == "v0" and n < 3e6
    man = json.load(open(tmp_path / "scan" / "manifest.json"))
    assert os.path.exists(tmp_path / "scan" / "READY")
    assert [p["name"] for p in man["parts"]] == ["table", "box", "jar"]
    for mp, p in zip(man["parts"], parts):
        V, N, UV, cls, F = export.read_v0_part(str(tmp_path / "scan"), mp)
        assert np.allclose(V, p["V"], atol=1e-6) and (F == p["F"]).all()
        assert mp["tag"] in export.TAGS
    # outward winding agrees with the normals
    assert all(p["winding_agree"] > 0.95 for p in parts)


@pytest.mark.skipif(export.scan_file is None, reason="S2's scan_file writer is not on this branch")
def test_write_v1_roundtrip(tmp_path):
    parts = _export_parts()
    out = str(tmp_path / "scan.tscan")
    fmt, n = export.write(out, parts, JOINTS, dict(note="t"), "test-scan", 1765000000000, "synthetic",
                          log=lambda *a: None, captured_utc_ms=1764990000000)
    assert fmt == "v1"
    sc = export.scan_file.load(out)
    assert sc.captured_utc_ms == 1764990000000 and sc.built_utc_ms == 1765000000000
    # no frame with a wall clock: the build time stands in for the capture, and the manifest says so
    out2 = str(tmp_path / "scan2.tscan")
    export.write(out2, _export_parts(), JOINTS, {}, "test-scan", 1765000000000, "synthetic", log=lambda *a: None)
    sc2 = export.scan_file.load(out2)
    assert sc2.captured_utc_ms == 1765000000000 and "built_utc_ms" in sc2.manifest["captured_utc_source"]
    assert [p.name for p in sc.parts] == ["table", "box", "jar"]
    assert sc.manifest["part_meta"]["box"]["kind"] == "test"


def test_bake_with_masks_keeps_table_colour_off_an_oversized_object():
    """The box part 10 % too wide (as a fit can be): without masks its rim takes the table's colour; with each view's
    object mask (View.lab) it does not, and the table takes no box colour either."""
    s = Scene()
    parts = [dict(name="table", V=s.table[0], F=s.table[1], texel=0.01,
                  basis=(np.array([1.0, 0, 0]), np.array([0, 1.0, 0])))]
    V, F = s.objects["box"]
    c = V.mean(0)
    Vb = V.copy()
    Vb[:, :2] = c[:2] + 1.10 * (V[:, :2] - c[:2])
    parts.append(dict(name="box", V=Vb, F=F, texel=0.004))

    def bad_share(use_lab):
        views = []
        for i, T in enumerate(s.cameras()):
            d, col, pid, names = s.render(T)
            lab = None
            if use_lab:
                lab = np.full(d.shape, -1, np.int16)
                lab[pid == names.index("box")] = 1
                lab[(pid >= 0) & (pid != names.index("box")) & (pid != names.index("table"))] = -2
            views.append(texture.View(f"cam{i}", col, np.ones(d.shape, bool), K, T, plate=True, lab=lab))
        at = texture.Atlas(parts, max_side=1024)
        rgb, cls, _ = texture.bake(at, views, [(p["V"], p["F"]) for p in parts], border_px=2, object_parts=[1],
                                   log=lambda *a: None)
        img, _ = at.crop(1, rgb)
        cc, _ = at.crop(1, cls)
        seen = img[cc == 0].reshape(-1, 3).astype(float)
        return float((np.abs(seen - np.array(s.colors["table"])).max(1) < 30).mean())

    assert bad_share(False) > 0.03
    assert bad_share(True) < 0.005


def test_object_fill_continues_the_sides_round_the_object():
    # a box whose sides carry 1 cm stripes of height and whose top is green; one side and half the top unseen. The
    # fill (strip rows interpolated round the object; the top by push-pull) continues the stripes onto the unseen side;
    # the atlas push-pull the bake leaves there mixes the charts packed beside it
    import torch
    from synth import box, TABLE_Z
    V, F = box((0.4, 0.0, TABLE_Z), (0.10, 0.06, 0.05))
    at = texture.Atlas([dict(name="box", V=V, F=F, texel=0.002)], max_side=1024)
    P, N, part, _, cov = (x.cpu().numpy() for x in at.texels())
    mine = cov & (part == 0)
    h = P[..., 2] - TABLE_Z
    side = mine & (np.abs(N[..., 2]) < 0.5)
    top = mine & (N[..., 2] > 0.5)
    stripe = np.floor(h / 0.01).astype(int) % 2 == 0
    truth = np.zeros(P.shape, np.uint8)
    truth[side & stripe] = (220, 40, 40)
    truth[side & ~stripe] = (40, 40, 220)
    truth[top] = (40, 200, 40)
    hidden = mine & ((side & (N[..., 0] < -0.9)) | (top & (P[..., 0] > 0.4)))
    known = mine & ~hidden & (side | top)
    rgb = np.where(known[..., None], truth, 0).astype(np.uint8)
    out, k = texture.object_fill(rgb, known, P, N, mine, (np.array([0.0, 0, 1]), -TABLE_Z), 0.002 * at.scale)
    under = mine & (N[..., 2] < -0.5)
    assert int((hidden & (side | top)).sum()) < k <= int((hidden & (side | top)).sum() + under.sum())
    assert (out[known] == truth[known]).all()
    # away from the stripes' edges the unseen side has the right stripe
    q = hidden & side & (np.abs(h / 0.01 - np.round(h / 0.01)) > 0.25)
    err = np.abs(out[q].astype(int) - truth[q].astype(int)).max(1)
    assert q.sum() > 100 and (err < 30).mean() > 0.95
    assert np.abs(out[hidden & top].astype(int) - (40, 200, 40)).max() < 12
    # the underside near the outline takes the bottom stripe (a hull's rounded foot shows it)
    rim = under & ((np.abs(P[..., 0] - 0.4) > 0.04) | (np.abs(P[..., 1]) > 0.02))
    assert rim.sum() > 50 and (np.abs(out[rim].astype(int) - (220, 40, 40)).max(1) < 40).mean() > 0.9
    pp = texture.push_pull(torch.as_tensor(rgb / 255.0, dtype=torch.float32), torch.as_tensor(known)).numpy() * 255
    assert (np.abs(pp[q] - truth[q]).max(1) < 30).mean() < 0.5


def test_object_fill_keeps_a_small_mark_at_the_seen_border_from_running_round():
    # two of a box's sides are seen, with a yellow label on 15 of its 50 mm of height that ends where the seen part does;
    # the unseen sides are the box's own colour, up to the label's fade
    from synth import box, TABLE_Z
    V, F = box((0.4, 0.0, TABLE_Z), (0.10, 0.06, 0.05))
    at = texture.Atlas([dict(name="box", V=V, F=F, texel=0.002)], max_side=1024)
    P, N, part, _, cov = (x.cpu().numpy() for x in at.texels())
    mine = cov & (part == 0)
    side = mine & (np.abs(N[..., 2]) < 0.5)
    known = side & ((N[..., 0] > 0.9) | (N[..., 1] > 0.9))
    h = P[..., 2] - TABLE_Z
    label = known & (N[..., 1] > 0.9) & (P[..., 0] < 0.38) & (h > 0.02) & (h < 0.035)
    rgb = np.zeros(P.shape, np.uint8)
    rgb[known] = (40, 140, 140)
    rgb[label] = (230, 210, 60)
    out, k = texture.object_fill(rgb, known, P, N, mine, (np.array([0.0, 0, 1]), -TABLE_Z), 0.002 * at.scale)
    far = side & ~known & ((N[..., 1] < -0.9) | (P[..., 1] < 0.03 - texture.ROW_FADE_M - 0.004))
    assert k and label.sum() > 100 and far.sum() > 1000
    assert np.abs(out[far].astype(int) - (40, 140, 140)).max() < 3


def test_object_fill_ends_a_mostly_seen_side_in_its_own_colour():
    # a book: a dark spine whose last 3 of 10 cm no camera saw, light pages on the two seen sides next to it. The spine's
    # end is spine, though the rows show more page than spine; the unseen fourth side is page
    from synth import box, TABLE_Z
    V, F = box((0.4, 0.0, TABLE_Z), (0.10, 0.12, 0.05))
    at = texture.Atlas([dict(name="box", V=V, F=F, texel=0.002)], max_side=1024)
    P, N, part, _, cov = (x.cpu().numpy() for x in at.texels())
    mine = cov & (part == 0)
    side = mine & (np.abs(N[..., 2]) < 0.5)
    spine, x = N[..., 1] > 0.9, P[..., 0]
    known = side & ((np.abs(N[..., 0]) > 0.9) | (spine & (x < 0.42)))
    rgb = np.zeros(P.shape, np.uint8)
    rgb[known] = (220, 215, 200)
    rgb[known & spine] = (30, 25, 25)
    out, _ = texture.object_fill(rgb, known, P, N, mine, (np.array([0.0, 0, 1]), -TABLE_Z), 0.002 * at.scale)
    end, back = side & spine & (x > 0.424) & (x < 0.438), side & (N[..., 1] < -0.9) & (np.abs(x - 0.4) < 0.045)
    assert end.sum() > 100 and np.abs(out[end].astype(int) - (30, 25, 25)).max() < 12
    assert back.sum() > 100 and np.abs(out[back].astype(int) - (220, 215, 200)).max() < 3
