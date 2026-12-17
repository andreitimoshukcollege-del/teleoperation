"""In-reach obstacles: a column beside the bench becomes one upright box; a far wall and a low lump do not."""
import numpy as np

from teleop_recon import obstacles as obst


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
