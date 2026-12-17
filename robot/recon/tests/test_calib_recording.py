"""Reading a session: joints and holds from robothost.jlog, the CameraHost wrist frames (camera.jlog + TFRM)."""
import struct

import numpy as np
import pytest

from teleop_recon.calib import recording


def _jlog(path, t, q):
    with open(path, "w") as f:
        f.write("JSES|1|robothost|1000000000|CLOCK_MONOTONIC|test\n")
        for k, (tt, qq) in enumerate(zip(t, q)):
            ns = int(round(tt * 1e9))
            items = ";".join(f"{m}:1:{qq[j]:.7f}" for m, j in ((1, 0), (2, 1), (3, 2), (4, 3), (5, 4), (10, 5)))
            f.write(f"FR|{ns}|{k}|{ns}|{ns}|0|0|{items}\n")


def test_joints_and_holds(tmp_path):
    t = np.arange(0, 6, 0.025) + 100.0
    q = np.zeros((len(t), 6))
    q[:, 1] = np.where(t <= 102, 1.0, np.where(t >= 103, 1.4, 1.0 + 0.4 * (t - 102)))
    _jlog(tmp_path / "robothost.jlog", t, q)
    J = recording.Joints.from_take(str(tmp_path))
    assert np.allclose(J.t, t) and np.allclose(J.q[:, 1], q[:, 1], atol=1e-6)
    H = recording.find_holds(J.t, J.q)
    assert len(H) == 2
    assert H[0][0] == pytest.approx(100.0) and H[0][1] <= 102.05  # within the hold tolerance (3 counts) of the start
    assert H[1][0] >= 102.95 and H[1][2][1] == pytest.approx(1.4)


def test_unsensed_values_carry_forward(tmp_path):
    p = tmp_path / "robothost.jlog"
    with open(p, "w") as f:
        f.write("JSES|1|robothost|1000000000|CLOCK_MONOTONIC|test\n")
        f.write("FR|1|0|1|1000000000|0|0|1:1:0.1;2:1:0.2;3:1:0.3;4:1:0.4\n")
        f.write("FR|2|1|2|1100000000|0|0|1:0:9.9;2:1:0.25;3:1:0.3;4:1:0.4\n")
    J = recording.Joints.from_take(str(tmp_path))
    assert J.q[1, 0] == pytest.approx(0.1) and J.q[1, 1] == pytest.approx(0.25)


def test_camerahost_frames(tmp_path):
    cv2 = pytest.importorskip("cv2")
    (tmp_path / "camera").mkdir()
    blobs, lines, off = [], ["CM|front|64|36|mjpeg"], 8
    for i in range(3):
        im = np.full((36, 64, 3), 40 * i + 20, np.uint8)
        ok, buf = cv2.imencode(".jpg", im)
        b = buf.tobytes()
        sensed = 5_000_000_000 + i * 33_000_000
        lines.append(f"VF|{sensed + 32_000_000}|{i}|{sensed}|0|front.rgb:{off}:{len(b)}")
        blobs.append(b)
        off += len(b)
    with open(tmp_path / "camera" / "front.rgb.frames", "wb") as f:
        f.write(b"TFRM" + struct.pack("<HH", 1, 0))
        for b in blobs:
            f.write(b)
    (tmp_path / "camera.jlog").write_text("\n".join(lines) + "\n")
    fr = recording.CameraHostFrames(str(tmp_path))
    assert len(fr) == 3 and (fr.width, fr.height) == (64, 36)
    assert np.allclose(fr.t, [5.0, 5.033, 5.066])
    assert np.allclose(fr.queued - fr.t, 0.032)
    assert abs(int(fr.read(2)[..., 0].mean()) - 100) <= 3
