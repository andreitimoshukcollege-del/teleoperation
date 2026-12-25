"""The calibration on a synthetic session (teleop_recon.calib.synth): a Femto's pose recovered from a cold start and
passing the outline check; the wrist depth check passing at the true mount and failing at a wrong mount or a wrong
joint offset. CPU only; needs OpenCV and SciPy."""
import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")
pytest.importorskip("scipy")

from teleop_recon.calib import femto, recording, schema, synth, urdf, wrist  # noqa: E402
from teleop_recon.calib.geom import pose_diff  # noqa: E402


@pytest.fixture(scope="module")
def session(tmp_path_factory):
    root = tmp_path_factory.mktemp("synth")
    s = synth.make_session(str(root))
    s["doc"] = schema.read(s["robot"])
    s["rec"] = recording.Recording(s["rec"], s["take"])
    s["holds"] = s["rec"].holds()
    s["offsets"] = schema.offsets_rad_by_slot(s["doc"])
    s["rb"] = urdf.Robot(X_depth=s["X"]).decimate(0.002)
    return s


def test_holds_found(session):
    assert len(session["holds"]) == len(synth.HOLD_Q)


@pytest.fixture(scope="module")
def femto_fit(session):
    data = femto.FemtoData(session["rec"], "left", session["doc"]["cameras"]["left"], session["holds"], session["rb"],
                           session["offsets"])
    model = femto.ArmModel(session["rb"], session["offsets"])
    A, folds, info = femto.fit_camera(data, model)
    return data, model, A, folds


def test_femto_cold_start_recovers_pose(session, femto_fit):
    data, model, A, folds = femto_fit
    dt, dr = pose_diff(A, session["A_left"])
    assert dt < 0.010 and dr < 1.0, (dt, dr)


def test_femto_outline_check(session, femto_fit):
    data, model, A, folds = femto_fit
    ch = femto.check_camera(data, model, A, folds)
    assert ch["arm_outline_px"]["pass"], ch["arm_outline_px"]
    off = synth.perturbed(session["A_left"], (0.03, 0.0, 0.0), (0.0, 2.0, 0.0))
    bad = femto.check_camera(data, model, off)
    assert not bad["arm_outline_px"]["pass"], bad["arm_outline_px"]


def test_the_outline_of_a_dark_arm_is_the_arms(session):
    # 2026-12-20: the right Femto saw the arm dark (HSV value about 57, much of it under 50). The mask kept only the
    # brighter patches, and their edges inside the arm were fitted and scored as if they were its outline.
    rb = session["rb"]
    A, K = session["A_left"], synth.FEMTO_COLOR
    T_color_base = synth.T_COLOR_DEPTH @ np.linalg.inv(A)
    q = np.asarray(synth.HOLD_Q[0], float)
    _, rgb = synth._Renderer(rb).render(q[None], T_color_base, K["K"], K["w"], K["h"])
    arm = (rgb == synth.GREEN).all(-1)
    assert arm.sum() > 1000
    v = 30 + 45 * (np.arange(K["w"]) // 12 % 2)               # stripes of value 30 and 75
    rgb[arm] = (np.array(synth.GREEN) / max(synth.GREEN) * np.broadcast_to(v[None, :, None], rgb.shape)[arm]).astype(np.uint8)
    G = femto.green_mask(rgb)
    assert G[arm].mean() > 0.95, G[arm].mean()
    D = femto.edge_dt(rgb)
    edge = arm & ~cv2.erode(arm.astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool)
    inside = cv2.distanceTransform(arm.astype(np.uint8), cv2.DIST_L2, 3) > 4
    assert np.median(D[edge]) <= 1.0
    assert (D[inside] < 1).mean() < 0.02, "edges inside the arm"


def test_a_last_pose_too_far_off_falls_back_to_a_cold_start(session):
    # 2026-12-20: the right Femto had been moved; from the last session's pose ICP found no arm and raised, and the
    # calibration stopped instead of starting cold.
    from teleop_recon.calib import cli
    far = synth.perturbed(session["A_left"], (0.4, 0.3, 0.0), (0.0, 0.0, 70.0))
    lines = []
    A, ch, fit, data = cli.calibrate_femto(session["rec"], "left", session["doc"]["cameras"]["left"], session["holds"],
                                           session["rb"], session["offsets"], far, lines.append)
    assert any("starting cold" in line for line in lines), lines
    assert fit["method"] == "refit-cold", fit
    dt, dr = pose_diff(A, session["A_left"])
    assert dt < 0.010 and dr < 1.0, (dt, dr)


@pytest.fixture(scope="module")
def wrist_setup(session, femto_fit):
    data, model, A, folds = femto_fit
    return data, A


def _wrist(session, X=None, offsets=None):
    cam = {k: v for k, v in session["doc"]["cameras"]["wrist"].items()}
    if X is not None:
        st = {n: dict(s) for n, s in cam["streams"].items()}
        st["depth"] = dict(st["depth"], pose=schema.pose_link("wrist_link", X))
        cam["streams"] = st
    off = session["offsets"] if offsets is None else offsets
    return wrist.WristData(session["rec"], cam, session["holds"], session["rb"], off)


def test_wrist_passes_at_true_mount(session, wrist_setup):
    data, A = wrist_setup
    ch = wrist.check_wrist(_wrist(session), [data], {"left": A})
    assert all(c["pass"] for c in ch.values()), ch     # the scene's walls and boxes make the mount observable


@pytest.mark.parametrize("shift,rot", [((0.0, 0.0, 0.02), (0.0, 0.0, 0.0)), ((0.0, 0.0, 0.0), (3.0, 0.0, 0.0)),
                                       ((0.0, 0.0, 0.0), (0.0, 3.0, 0.0))])
def test_wrist_fails_at_wrong_mount(session, wrist_setup, shift, rot):
    data, A = wrist_setup
    ch = wrist.check_wrist(_wrist(session, X=synth.perturbed(session["X"], shift, rot)), [data], {"left": A})
    assert not all(c["pass"] for c in ch.values()), ch
    assert not ch["wrist_mount_shift_mm"]["detail"]["inconclusive"], ch    # a real failure (exit 3), not "can't see"


def test_wrist_fails_at_wrong_joint_offset(session, wrist_setup):
    data, A = wrist_setup
    off = np.array(session["offsets"], float).copy()
    off[1] += np.radians(3.0)
    ch = wrist.check_wrist(_wrist(session, offsets=off), [data], {"left": A})
    assert not all(c["pass"] for c in ch.values()), ch


def test_wrist_flat_scene_is_blind(session, wrist_setup):
    """The floor alone cannot show an in-plane mount error: the self-test must say so (and the full scene must not)."""
    from scipy.spatial import cKDTree
    data, A = wrist_setup
    wd = _wrist(session)
    full = wrist.Scene([data], {"left": A})
    D, _ = wrist.fit_mount(wd, full, wd.X)
    assert all(f is not None and f >= 0.5 for f in wrist.recovery(wd, full, wd.X, D).values())
    flat = wrist.Scene([data], {"left": A})           # replaced by the floor plane alone
    g = np.arange(-0.4, 1.0, 0.004)
    gx, gy = np.meshgrid(g, g)
    flat.P = np.stack([gx.ravel(), gy.ravel(), np.full(gx.size, session["rb"].support_z())], 1)
    flat.N = np.tile([0.0, 0.0, 1.0], (len(flat.P), 1))
    flat.tree = cKDTree(flat.P)
    D, _ = wrist.fit_mount(wd, flat, wd.X)
    rec = wrist.recovery(wd, flat, wd.X, D)
    assert any(f is None or f < 0.5 for f in rec.values()), rec
