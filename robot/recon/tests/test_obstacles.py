"""In-reach obstacles: a column beside the bench becomes one upright box; a far wall and a low lump do not."""
import numpy as np

from teleop_recon import obstacles as obst, raster
from teleop_recon.prim import PinView


def _quad(p0, e1, e2, step=0.01):
    """A flat rectangle p0 + s e1 + t e2 (s, t in [0, 1]) as a triangle grid of about step metres."""
    p0, e1, e2 = (np.asarray(x, float) for x in (p0, e1, e2))
    n1 = max(1, int(np.ceil(np.linalg.norm(e1) / step)))
    n2 = max(1, int(np.ceil(np.linalg.norm(e2) / step)))
    s, t = np.meshgrid(np.linspace(0, 1, n1 + 1), np.linspace(0, 1, n2 + 1), indexing="ij")
    V = (p0 + s[..., None] * e1 + t[..., None] * e2).reshape(-1, 3)
    idx = np.arange(len(V)).reshape(n1 + 1, n2 + 1)
    a, b, c, d = idx[:-1, :-1].ravel(), idx[1:, :-1].ravel(), idx[1:, 1:].ravel(), idx[:-1, 1:].ravel()
    return V, np.concatenate([np.stack([a, b, c], 1), np.stack([a, c, d], 1)])


def _merge(meshes):
    Vs, Fs, off = [], [], 0
    for V, F in meshes:
        Vs.append(V)
        Fs.append(F + off)
        off += len(V)
    return np.vstack(Vs), np.vstack(Fs)


def test_box_grid_is_closed_and_outward():
    V, F = obst.box_grid(np.zeros(3), np.array([1.0, 0, 0]), np.array([0, 1.0, 0]), np.array([0, 0, 1.0]),
                         np.array([0.3, -0.2]), np.array([0.1, 0.04]), 0.3, 0.5)
    cen = np.array([0.3, -0.2, 0.25])
    fn = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]])
    assert (np.einsum("ij,ij->i", fn, V[F].mean(1) - cen) > 0).all()
    area = 0.5 * np.linalg.norm(fn, axis=1).sum()
    assert abs(area - (2 * (0.2 + 0.08) * 0.5 + 2 * 0.2 * 0.08)) < 1e-6
    assert abs(V[:, 2].min()) < 1e-9 and abs(V[:, 2].max() - 0.5) < 1e-9


def test_column_beside_the_bench_is_one_box_and_far_or_low_things_are_not():
    n, d, axis = np.array([0, 0, 1.0]), 0.0, np.zeros(3)
    meshes = [
        _quad([-0.10, -0.35, 0.0], [0.30, 0, 0], [0, 0, 0.5]),     # the column's face toward the arm
        _quad([0.23, -0.35, 0.0], [0, -0.15, 0], [0, 0, 0.5]),     # its side face, 3 cm apart in the mesh
        _quad([-0.40, -0.95, 0.0], [0.80, 0, 0], [0, 0, 0.5]),     # a wall out of reach
        _quad([0.30, 0.20, 0.04], [0.05, 0, 0], [0, 0, 0.06]),     # a low lump in reach
    ]
    V, F = _merge(meshes)
    taken = np.zeros(len(F), bool)
    found = obst.find(V, F, taken, n, d, axis, log=lambda *_: None)
    assert len(found) == 1
    m = found[0]["meta"]
    assert m["kind"] == "obstacle"
    assert abs(m["nearest_to_arm_axis_m"] - 0.35) < 0.02
    assert abs(m["height_m"] - 0.5) < 0.02
    assert max(m["footprint_m"]) > 0.3                              # both faces in one box
    # the unseen back is grown away from the arm, never toward it
    assert found[0]["V"][:, 1].max() < -0.34
    assert 0.0 < m["measured_share"] < 1.0
    assert set(np.unique(found[0]["cls"])) == {0, 1}
    # the faces it took are the column's, not the wall's or the lump's
    nf = [len(f) for _, f in meshes]
    col = np.zeros(len(F), bool)
    col[:nf[0] + nf[1]] = True
    above = V[F].mean(1)[:, 2] > obst.OBST_BASE_M                   # below that is the support's or an object's
    assert (found[0]["faces"] == (col & above)).all()


def test_robot_and_taken_surface_are_not_obstacles():
    n, d, axis = np.array([0, 0, 1.0]), 0.0, np.zeros(3)
    V, F = _quad([-0.10, -0.35, 0.0], [0.30, 0, 0], [0, 0, 0.5])
    assert obst.find(V, F, np.ones(len(F), bool), n, d, axis, log=lambda *_: None) == []
    robot = lambda P: np.ones(len(P), bool)
    assert obst.find(V, F, np.zeros(len(F), bool), n, d, axis, robot_excl=robot, log=lambda *_: None) == []


N, AXIS = np.array([0, 0, 1.0]), np.zeros(3)
TABLE = _quad([-0.8, -1.0, 0.0], [1.6, 0, 0], [0, 1.6, 0], 0.05)
WALL = _quad([-1.5, -1.0, -0.5], [3.0, 0, 0], [0, 0, 2.0], 0.05)


def _eyes(meshes, eyes=((-0.35, 0.3, 0.3), (0.45, 0.3, 0.3)), at=(0.05, -0.36, 0.25)):
    """{camera: (view, depth)} of still cameras at eyes that look at `at` and see the meshes, the table and a wall."""
    V, F = _merge([*meshes, TABLE, WALL])
    K, out = np.array([[300.0, 0, 200], [0, 300, 200], [0, 0, 1]]), {}
    for i, e in enumerate(np.asarray(eyes, float)):
        z = np.asarray(at) - e
        z /= np.linalg.norm(z)
        x = np.cross(z, N)
        x /= np.linalg.norm(x)
        T = np.eye(4)
        T[:3, :3] = np.stack([x, np.cross(z, x), z])
        T[:3, 3] = -T[:3, :3] @ e
        v = PinView(f"c{i}", f"c{i}", K, T, 400, 400)
        out[f"c{i}"] = (v, raster.depth(V, F, T, K, 400, 400)[0].cpu().numpy())
    return out


def _solid(x, y, z, ang=0.0):
    """The closed upright box over x, y, z (from, to), turned by ang about its corner (x[0], y[1])."""
    c, s = np.cos(ang), np.sin(ang)
    m = np.array([np.mean(x) - x[0], np.mean(y) - y[1]]) @ np.array([[c, s], [-s, c]]) + [x[0], y[1]]
    return obst.box_grid(np.zeros(3), *np.eye(3), m, np.array([np.ptp(x), np.ptp(y)]) / 2, ang, z[1], low=z[0])


def _find(measured, real):
    """Obstacles in the measured faces of the real (solid) things, which are what the cameras see."""
    V, F = _merge(measured)
    return obst.find(V, F, np.zeros(len(F), bool), N, 0.0, AXIS, depth=_eyes(real), log=lambda *_: None)


def _span(o, k):
    return o["V"][:, k].min(), o["V"][:, k].max()


def test_a_panel_hanging_beside_a_column_is_a_part_of_its_own():
    column = _quad([-0.10, -0.33, 0.0], [0.10, 0, 0], [0, 0, 0.5])
    panel = _quad([0.01, -0.36, 0.46], [0.18, 0, 0], [0, 0, 0.05])     # 1 cm beside it, 3 cm behind, 46 cm up
    found = _find([column, panel], [_solid((-0.10, 0.0), (-0.40, -0.33), (0, 0.5)),
                                    _solid((0.01, 0.19), (-0.42, -0.36), (0.46, 0.8))])
    assert len(found) == 2
    col, pan = found
    assert np.allclose(_span(col, 0), (-0.10, 0.0), atol=0.005) and np.allclose(_span(col, 2), (0, 0.49), atol=0.012)
    assert "bottom_m" not in col["meta"]
    assert np.allclose(_span(pan, 0), (0.01, 0.19), atol=0.011)       # its strip beside the column is unsure
    assert abs(_span(pan, 2)[0] - 0.46) < 0.01 and abs(pan["meta"]["bottom_m"] - 0.46) < 0.01
    assert abs(_span(col, 1)[1] + 0.33) < 0.003 and abs(_span(pan, 1)[1] + 0.36) < 0.003


def test_two_legs_with_free_space_between_get_no_box_round_both():
    legs = [_quad([x, -0.36, 0.0], [0.05, 0, 0], [0, 0, 0.4]) for x in (-0.05, 0.06)]
    real = [_solid((x, x + 0.05), (-0.41, -0.36), (0, 0.4)) for x in (-0.05, 0.06)]
    bar = _quad([-0.05, -0.36, 0.05], [0.16, 0, 0], [0, 0, 0.03])
    for more, solid in ([], []), ([bar], [_solid((-0.05, 0.11), (-0.41, -0.36), (0.05, 0.08))]):
        found = _find([*legs, *more], [*real, *solid])
        assert len(found) == 2 and all(np.ptp(_span(o, 0)) < 0.06 for o in found)


def test_a_surface_the_cameras_see_past_gets_no_box():
    assert _find([_quad([-0.10, -0.36, 0.0], [0.16, 0, 0], [0, 0, 0.5])], []) == []


def test_a_thing_that_fills_little_of_its_side_gets_no_box():
    lean = _quad([-0.10, -0.36, 0.0], [0.02, 0, 0], [0.20, 0, 0.4])
    V, F = lean
    assert obst.find(V, F, np.zeros(len(F), bool), N, 0.0, AXIS, log=lambda *_: None) == []     # no camera saw past it


def test_two_faces_of_one_column_stay_one_box_the_cameras_do_not_see_past():
    found = _find([_quad([-0.10, -0.33, 0.0], [0.16, 0, 0], [0, 0, 0.5]),
                   _quad([0.06, -0.37, 0.0], [0, -0.06, 0], [0, 0, 0.5])],          # 4 cm of its edge not measured
                  [_solid((-0.10, 0.06), (-0.43, -0.33), (0, 0.5))])
    assert len(found) == 1
    assert np.allclose(_span(found[0], 0), (-0.10, 0.06), atol=0.005)
    assert np.allclose(_span(found[0], 1), (-0.43, -0.33), atol=0.006)


def test_a_box_seen_past_is_made_smaller_not_dropped():
    low, column = _solid((-0.10, 0.06), (-0.49, -0.33), (0, 0.15)), _solid((-0.10, 0.06), (-0.36, -0.33), (0, 0.5))
    found = _find([_quad([-0.10, -0.33, 0.0], [0.16, 0, 0], [0, 0, 0.5]),           # the end is 16 cm deep, but only low
                   _quad([0.06, -0.33, 0.0], [0, -0.16, 0], [0, 0, 0.15])], [low, column])
    assert len(found) == 1
    assert -0.46 < _span(found[0], 1)[0] < -0.40 and abs(_span(found[0], 1)[1] + 0.33) < 0.003


def test_the_box_follows_the_face_not_the_strays():
    a = np.deg2rad(12)
    e = np.array([np.cos(a), np.sin(a), 0])
    face = _quad([-0.10, -0.36, 0.0], 0.16 * e, [0, 0, 0.5])
    strays = _quad([0.055, -0.345, 0.2], [0.0, -0.03, 0], [0, 0, 0.06])
    found = _find([face, strays], [_solid((-0.10, 0.06), (-0.42, -0.36), (0, 0.5), a)])
    assert len(found) == 1
    q = found[0]["V"][:, :2]
    side = (q - [-0.10, -0.36]) @ [-e[1], e[0]]
    assert abs(side.max()) < 0.003 and (np.abs(side - side.max()) < 1e-6).sum() > 50     # one side lies on the face
