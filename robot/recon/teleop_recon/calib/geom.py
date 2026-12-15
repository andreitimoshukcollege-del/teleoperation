"""Rigid transforms and small solvers (numpy). T_a_b maps b coordinates to a coordinates; 4x4 homogeneous."""
import numpy as np


def inv(T):
    T = np.asarray(T, float)
    out = np.eye(4)
    out[:3, :3] = T[:3, :3].T
    out[:3, 3] = -T[:3, :3].T @ T[:3, 3]
    return out


def rodrigues(w):
    """Rotation vector (3,) -> 3x3."""
    w = np.asarray(w, float)
    th = np.linalg.norm(w)
    if th < 1e-12:
        K = skew(w)
        return np.eye(3) + K
    k = w / th
    K = skew(k)
    return np.eye(3) + np.sin(th) * K + (1 - np.cos(th)) * (K @ K)


def rotvec(R):
    """3x3 -> rotation vector (3,)."""
    R = np.asarray(R, float)
    c = np.clip((np.trace(R) - 1) / 2, -1.0, 1.0)
    th = np.arccos(c)
    if th < 1e-9:
        return np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]) / 2
    if np.pi - th < 1e-6:
        # near 180 degrees: axis from the symmetric part
        A = (R + np.eye(3)) / 2
        k = np.sqrt(np.clip(np.diag(A), 0, None))
        i = int(np.argmax(k))
        k = A[i] / k[i]
        return k / np.linalg.norm(k) * th
    return th / (2 * np.sin(th)) * np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])


def skew(v):
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]], float)


def se3(xi):
    """xi = (rx, ry, rz, tx, ty, tz) -> 4x4 (rotation by Rodrigues, translation as given)."""
    T = np.eye(4)
    T[:3, :3] = rodrigues(xi[:3])
    T[:3, 3] = xi[3:6]
    return T


def rot_axis(axis, angle):
    axis = np.asarray(axis, float)
    return rodrigues(axis / np.linalg.norm(axis) * float(angle))


def apply(T, P):
    """T (4, 4) applied to points P (..., 3)."""
    T = np.asarray(T, float)
    return P @ T[:3, :3].T + T[:3, 3]


def pose_diff(Ta, Tb):
    """(translation difference in m, rotation difference in degrees) between two poses T_base_cam."""
    D = inv(Ta) @ Tb
    return float(np.linalg.norm(Ta[:3, 3] - Tb[:3, 3])), float(np.degrees(np.linalg.norm(rotvec(D[:3, :3]))))


def kabsch(A, B, w=None):
    """T minimizing sum w |T A - B|^2 (A, B (n, 3)). Returns 4x4."""
    A, B = np.asarray(A, float), np.asarray(B, float)
    w = np.ones(len(A)) if w is None else np.asarray(w, float)
    w = w / w.sum()
    ca, cb = w @ A, w @ B
    H = ((A - ca) * w[:, None]).T @ (B - cb)
    U, _, Vt = np.linalg.svd(H)
    d = np.sign(np.linalg.det(Vt.T @ U.T))
    D = np.diag([1, 1, d])
    R = Vt.T @ D @ U.T
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = cb - R @ ca
    return T


def look_at(eye, target, up=(0, 0, 1.0)):
    """T_cam_base of an OpenCV camera at eye looking at target."""
    eye, target, up = (np.asarray(v, float) for v in (eye, target, up))
    z = target - eye
    z /= np.linalg.norm(z)
    x = np.cross(z, up)
    if np.linalg.norm(x) < 1e-9:
        x = np.cross(z, [1.0, 0, 0])
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    T = np.eye(4)
    T[:3, :3] = np.stack([x, y, z])
    T[:3, 3] = -T[:3, :3] @ eye
    return T


def K3(K4):
    fx, fy, cx, cy = K4
    return np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1.0]])


def project(K4, Pc):
    """Pinhole projection of camera-frame points (n, 3) -> (u, v), z."""
    fx, fy, cx, cy = K4
    z = Pc[:, 2]
    zs = np.where(np.abs(z) < 1e-9, 1e-9, z)
    return np.stack([fx * Pc[:, 0] / zs + cx, fy * Pc[:, 1] / zs + cy], 1), z
