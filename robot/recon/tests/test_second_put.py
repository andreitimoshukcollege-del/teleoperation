"""The second pass's last step (teleop_recon.second.put) on a made-up table: a red box and a blue one with a green one on it, seen by two
fixed cameras and the arm's. No recording, no network, no graphics card."""
import copy
import types

import cv2
import numpy as np
import pytest

from teleop_recon import scan_file
from teleop_recon.prim import PinView
from teleop_recon.second import case as cases, fit, put, state

K, W, H = np.array([[320.0, 0, 160], [0, 320.0, 120], [0, 0, 1]]), 320, 240
PLANE = np.array([0, 0, 1.0]), 0.0


def box(at, size, low=0.0, n=8):
    """(V, F) of a box standing at (x, y) from the height low, each side cut into n x n x 2 triangles."""
    V, F, g = [], [], np.linspace(-.5, .5, n + 1)
    a, b = [q.ravel() for q in np.meshgrid(g, g)]
    i = np.arange((n + 1) ** 2).reshape(n + 1, n + 1)
    p, q, r, s = i[:-1, :-1].ravel(), i[:-1, 1:].ravel(), i[1:, :-1].ravel(), i[1:, 1:].ravel()
    for k in range(3):
        for side in (-.5, .5):
            P = np.zeros((len(a), 3))
            P[:, k], P[:, (k + 1) % 3], P[:, (k + 2) % 3] = side, a, b
            f = np.concatenate([np.c_[p, q, r], np.c_[q, s, r]])
            F.append((f if side > 0 else f[:, ::-1]) + sum(map(len, V)))
            V.append(P)
    return (np.concatenate(V) + [0, 0, .5]) * size + [*at, low], np.concatenate(F)


def camera(name, group, eye, to=(0.3, 0.08, 0.03)):
    z = np.subtract(to, eye) / np.linalg.norm(np.subtract(to, eye))
    x = np.cross(z, [0, 0, 1.0])
    x /= np.linalg.norm(x)
    T = np.eye(4)
    T[:3, :3] = [x, np.cross(z, x), z]
    T[:3, 3] = -T[:3, :3] @ eye
    return PinView(name, group, K, T, W, H)


GROUND = np.array([[0, -.4, 0], [.7, -.4, 0], [.7, .5, 0], [0, .5, 0.0]]), np.array([[0, 1, 2], [0, 2, 3]])
TRUE = {0: box((0.30, 0.0), (.09, .06, .07)), 1: box((0.30, 0.18), (.06, .06, .05)), 2: box((0.30, 0.18), (.04, .04, .04), .05)}
COLOUR = np.array([[128, 128, 128], [200, 30, 30], [30, 30, 200], [30, 180, 30]], np.uint8)     # the table's, then TRUE's
SCAN = [("support", None, GROUND), ("red_box", 0, box((0.295, 0.0), (.06, .06, .05))), ("blue_box", 1, TRUE[1]), ("green_box", 2, TRUE[2])]


def png(rgb):
    return cv2.imencode(".png", np.full((8, 8, 3), rgb[::-1], np.uint8))[1].tobytes()


@pytest.fixture(scope="module")
def table(tmp_path_factory):
    """(the scan's file, its Case)."""
    folder = tmp_path_factory.mktemp("table")
    fixed = [camera("left plate", "left", (0.0, 0.6, 0.45)), camera("right plate", "right", (0.0, -0.5, 0.45))]
    wrist = [camera(f"wrist k{i}", "wrist", (0.3 + .3 * np.cos(a), .08 + .3 * np.sin(a), .3)) for i, a in enumerate(np.arange(6) * np.pi / 3)]

    def seen(v):
        d = np.stack([cases.seen_from(v.K, v.T, W, H, m) for m in (GROUND, *TRUE.values())])
        d = np.where(d > 0, d, np.inf)
        return np.where(np.isfinite(d.min(0)), d.min(0), 0).astype(np.float32), d.argmin(0)
    seeds = [types.SimpleNamespace(id=i, P=V[V[:, 2] > .001], centre=V.mean(0), low=V[:, 2].min(), top_m=V[:, 2].max(), platform=None, on=None)
             for i, (V, _) in TRUE.items()]
    seeds[2].on = seeds[1]
    look = {v.name: (v, *seen(v)) for v in fixed + wrist}
    masks = {i: [(v, which == i + 1, (which > 0) & (which != i + 1)) for v, _, which in look.values()] for i in TRUE}
    views = [dict(name=v.name, group=v.group, K=v.K, T=v.T, w=W, h=H, plate=v.group != "wrist", valid=np.ones((H, W), bool), img=COLOUR[look[v.name][2]])
             for v in fixed + wrist]
    build = types.SimpleNamespace(
        seeds=seeds, plane=PLANE, median_depth={v.group: (v, look[v.name][1]) for v in fixed}, held_depth={}, view_list=views, results={}, stacks=[],
        arm_kept=(K, [(v.T, look[v.name][1]) for v in wrist]), V=GROUND[0], F=GROUND[1], fit_inputs=lambda s: (masks[s.id], [], np.eye(4)))
    state.save(folder / "a.state", build)
    parts, meta, objects = [], {}, []
    for name, i, (V, F) in SCAN:
        colour = COLOUR[0 if i is None else i + 1]
        parts.append(scan_file.Part(name, f"{name.replace('_', ' ')} (visual hull)", "measured", V.astype("<f4"), np.tile([0, 0, 1], (len(V), 1)).astype("<f4"),
                                    np.full((len(V), 2), .5, "<f4"), F.astype("<u4").ravel(), png(colour), None, np.zeros(len(V), np.uint8)))
        meta[name] = {"kind": "support"} if i is None else dict(id=f"object_{i}", kind="object", shape="visual hull", stands_on="blue_box" if i == 2 else "support")
        if i is not None:
            objects.append(dict(meta[name], name=name))
    now = 1_790_000_000_000
    man = dict(part_meta=meta, scores=dict(support=dict(normal=[0, 0, 1.0], d=0.0), objects=objects))
    scan_file.save(str(folder / "a.tscan"), scan_file.Scan("made-up", now, now, [], parts, "test", manifest=man))
    return str(folder / "a.tscan"), cases.Case(folder / "a.tscan", state.State(folder / "a.state"))


def choice(i, gone=()):
    V, F = TRUE[i]
    return fit.Choice(V=V, F=F[:, ::-1], gain=2.0, before=2.5, after=.5, body="3", gone=list(gone))     # inside out, as a network's may be


def written(scan, folder):
    scan_file.save(str(folder / "b.tscan"), scan)
    return scan_file.load(str(folder / "b.tscan"))


def bytes_of(p):
    return [x if isinstance(x, (bytes, str, int, float, type(None))) else np.asarray(x).tobytes()
            for x in (p.name, p.label, p.tag, p.optional, p.unlit, p.max_mip_levels, p.positions, p.normals, p.uvs, p.classes, p.indices, p.texture_png, p.class_texture_png)]


@pytest.fixture(scope="module")
def red(table, tmp_path_factory):
    path, case = table
    return scan_file.load(path), written(put.put(path, case, {"red_box": choice(0)}, lambda _: None, network="made up"), tmp_path_factory.mktemp("red"))


def colours(p):
    """(the texture's colour at each vertex, its normals)."""
    tex, uv = cv2.imdecode(np.frombuffer(p.texture_png, np.uint8), 1)[..., ::-1], np.asarray(p.uvs).reshape(-1, 2)
    h, w = tex.shape[:2]
    return tex[np.clip(((1 - uv[:, 1]) * h).astype(int), 0, h - 1), np.clip((uv[:, 0] * w).astype(int), 0, w - 1)].astype(int), np.asarray(p.normals).reshape(-1, 3)


def test_nothing_chosen_is_the_same_file(table, tmp_path):
    path, case = table
    written(put.put(path, case, {}, network="made up"), tmp_path)
    assert (tmp_path / "b.tscan").read_bytes() == open(path, "rb").read()


def test_the_others_stay_and_the_thing_keeps_its_place(red):
    a, b = red
    assert [p.name for p in b.parts] == [p.name for p in a.parts]
    assert all(bytes_of(p) == bytes_of(q) for p, q in zip(a.parts, b.parts) if p.name != "red_box")
    ma, mb = a.manifest["part_meta"], b.manifest["part_meta"]
    assert all({k: v for k, v in mb[n].items() if k != "physics"} == ma[n] for n in ma if n != "red_box")
    assert (mb["red_box"]["id"], mb["red_box"]["kind"], mb["red_box"]["stands_on"]) == ("object_0", "object", "support")
    assert mb["red_box"][put.FIELD] == dict(network="made up", body="3", score_before=2.5, score_after=.5, was="red box (visual hull)")
    assert put.FIELD not in ma["red_box"] and "shape" not in mb["red_box"] and b.manifest["scores"]["objects"][0][put.FIELD]["body"] == "3"


def test_the_shape_is_the_body_and_faces_outward(red):
    p = red[1].part("red_box") if hasattr(red[1], "part") else next(q for q in red[1].parts if q.name == "red_box")
    V = np.asarray(p.positions).reshape(-1, 3)
    assert np.allclose([V.min(0), V.max(0)], [TRUE[0][0].min(0), TRUE[0][0].max(0)], atol=1e-6) and p.label == "red box (second pass)"
    N = np.asarray(p.normals).reshape(-1, 3)
    assert ((V - V.mean(0)) * N).sum(1).min() > 0


def test_the_paint_is_the_pictures(red):
    C, N = colours(next(p for p in red[1].parts if p.name == "red_box"))
    top, below = N[:, 2] > .9, N[:, 2] < -.9
    assert top.any() and np.abs(C[top] - COLOUR[1]).max() < 25
    assert np.abs(np.median(C[~below], 0) - COLOUR[1]).max() < 25                   # the sides
    assert np.abs(np.median(C[below], 0) - COLOUR[1]).max() < 60                    # never seen: filled, not black and not the table's grey


def test_the_simulation_gets_new_solids(red):
    b = red[1].manifest["part_meta"]["red_box"]["physics"]
    assert b["movable"] and b["stands_on"] in ("table", "support") and b["mass_kg"] == pytest.approx(.09 * .06 * .07 * 300, rel=.1)
    assert red[1].manifest["part_meta"]["green_box"]["physics"]["stands_on"] == "blue_box"


def test_a_body_for_two_parts_takes_the_other_out(table, tmp_path):
    path, case = table
    V, F = box((0.30, 0.18), (.06, .06, .09))
    c = fit.Choice(V=V, F=F, gain=1.0, before=1.4, after=.4, body="1", gone=["blue_box"])
    before = copy.deepcopy(case.name)
    b = written(put.put(path, case, {"green_box": c}, lambda _: None, network="made up"), tmp_path)
    meta = b.manifest["part_meta"]
    assert [p.name for p in b.parts] == ["support", "red_box", "green_box"] and "blue_box" not in meta and case.name == before
    assert meta["green_box"]["stands_on"] == "support" and meta["green_box"][put.FIELD]["stands_for"] == ["blue_box"]
    assert [o["name"] for o in b.manifest["scores"]["objects"]] == ["red_box", "green_box"]
    C, N = colours(b.parts[2])
    z = np.asarray(b.parts[2].positions).reshape(-1, 3)[:, 2]
    side = np.abs(N[:, 2]) < .3                                                     # the lower part shows the blue thing, the upper the green
    assert np.median(C[side & (z < .035)], 0).argmax() == 2 and np.median(C[side & (z > .065)], 0).argmax() == 1


def test_an_unknown_part_is_an_error(table):
    with pytest.raises(ValueError, match="yellow_box"):
        put.put(*table, {"yellow_box": choice(0)}, network="made up")
