"""Writing the scan: the headset scan file version 1 (S2's teleop_recon.scan_file, docs/recon-scan-format.md) when the
writer is present, else the version 0 folder (~/work/recon-scan-export/FORMAT.md on the PC: manifest.json, per part
<part>.bin, <part>.png and <part>_class.png, then READY with every file's sha256).

Both carry the same geometry block: positions, normals, uv (v = 0 is the PNG's bottom row), per-vertex class (0
measured, 1 completed, 2 assumed) and uint32 indices, counter-clockwise in ROS seen from the side the normals point to.
"""
import os
import json
import hashlib
import numpy as np
import cv2

try:
    from . import scan_file
except ImportError:  # S2's writer not on this branch yet
    scan_file = None
from . import physics

TAGS = ("measured", "completed", "mixed")


def png_rgb(img):
    ok, buf = cv2.imencode(".png", cv2.cvtColor(np.ascontiguousarray(img), cv2.COLOR_RGB2BGR),
                           [cv2.IMWRITE_PNG_COMPRESSION, 9])
    assert ok
    return buf.tobytes()


def png_gray(img):
    ok, buf = cv2.imencode(".png", np.ascontiguousarray(img), [cv2.IMWRITE_PNG_COMPRESSION, 9])
    assert ok
    return buf.tobytes()


def tag_of(vertex_class, texel_completed_share):
    """A part's tag covers its geometry and its colour: measured only if every vertex is measured and no texel was
    completed, completed if no vertex and no texel was measured, mixed otherwise."""
    c = np.asarray(vertex_class)
    if (c == 0).all() and texel_completed_share <= 0.0:
        return "measured"
    if (c != 0).all() and texel_completed_share >= 1.0:
        return "completed"
    return "mixed"


def geometry_bytes(V, N, UV, cls, F):
    V, N, UV = (np.ascontiguousarray(x, "<f4") for x in (V, N, UV))
    out = V.tobytes() + N.tobytes() + UV.tobytes()
    if cls is not None:
        out += np.ascontiguousarray(cls, np.uint8).tobytes()
    return out + np.ascontiguousarray(np.asarray(F).ravel(), "<u4").tobytes()


def check_part(p):
    V, N, UV, F = p["V"], p["N"], p["UV"], np.asarray(p["F"])
    assert len(V) >= 3 and len(F) >= 1, p["name"]
    assert np.isfinite(V).all() and np.isfinite(N).all() and np.isfinite(UV).all(), p["name"]
    assert np.allclose(np.linalg.norm(N, axis=1), 1, atol=1e-4), p["name"]
    assert F.max() < len(V) and F.min() >= 0, p["name"]
    assert (UV >= 0).all() and (UV <= 1).all(), p["name"]
    a, b, c = V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]
    fn = np.cross(b - a, c - a)
    nn = N[F].sum(1)
    agree = float(((fn * nn).sum(1) > 0).mean())
    return agree


def write(out, parts, joints, manifest, scan_id, built_utc_ms, environment, fmt=None, log=print, captured_utc_ms=None):
    """parts: [dict(name, label, V, N, UV, F (T,3), cls (N,) u8, tex (h,w,3) u8, cls_tex (h,w) u8, optional, unlit,
    texel_completed_share, extra manifest keys under 'meta')]. joints: [dict(motor_id, role, offset_deg,
    profile_zero_deg)]. fmt: 'v1' | 'v0' | None (v1 when the writer is present). Returns (format written, bytes)."""
    fmt = fmt or ("v1" if scan_file is not None else "v0")
    for p in parts:
        p["tag"] = p.get("tag") or tag_of(p["cls"], p["texel_completed_share"])   # a part may fix its own (room)
        p["winding_agree"] = check_part(p)
    if fmt == "v1":
        if scan_file is None:
            raise RuntimeError("teleop_recon.scan_file (S2's writer) is not installed: use --format v0")
        sp = [scan_file.Part(name=p["name"], label=p.get("label", ""), tag=p["tag"], positions=np.asarray(p["V"], "<f4"),
                             normals=np.asarray(p["N"], "<f4"), uvs=np.asarray(p["UV"], "<f4"),
                             indices=np.asarray(p["F"], "<u4").ravel(), classes=np.asarray(p["cls"], np.uint8),
                             texture_png=p["png"][0] if "png" in p else png_rgb(p["tex"]),       # a kept part's pictures as they were
                             class_texture_png=p["png"][1] if "png" in p else png_gray(p["cls_tex"]),
                             optional=bool(p.get("optional", False)), unlit=bool(p.get("unlit", True)),
                             max_mip_levels=4, texel_completed_share=float(p["texel_completed_share"]))
              for p in parts]
        man = dict(manifest)
        man["part_meta"] = {p["name"]: p.get("meta", {}) for p in parts}
        if captured_utc_ms is None:      # no stream had a wall-clock anchor: the build time stands in, and says so
            captured_utc_ms, man["captured_utc_source"] = int(built_utc_ms), "built_utc_ms (no frame had a wall clock)"
        else:
            man["captured_utc_source"] = "newest frame used (host_realtime_ns / take startedUtc)"
        man["captured_utc_ms"] = int(captured_utc_ms)
        scan = scan_file.Scan(scan_id=scan_id, built_utc_ms=int(built_utc_ms), captured_utc_ms=int(captured_utc_ms),
                              environment=environment or "", joints=[scan_file.Joint(**j) for j in joints], parts=sp,
                              manifest=man)
        physics.add_or_say_why(scan, log)
        os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
        scan_file.save(out, scan)
        n = os.path.getsize(out)
        log(f"  wrote {out} (scan file v1, {n / 1e6:.2f} MB, {len(parts)} parts)")
        return "v1", n
    # ---- version 0 folder
    os.makedirs(out, exist_ok=True)
    files, total = {}, 0
    mparts = []
    for p in parts:
        cls = np.asarray(p["cls"], np.uint8)
        g = geometry_bytes(p["V"], p["N"], p["UV"], cls, p["F"])
        for fn, data in ((f"{p['name']}.bin", g), (f"{p['name']}.png", png_rgb(p["tex"])),
                         (f"{p['name']}_class.png", png_gray(p["cls_tex"]))):
            with open(os.path.join(out, fn), "wb") as f:
                f.write(data)
            files[fn] = hashlib.sha256(data).hexdigest()
            total += len(data)
        mparts.append(dict(name=p["name"], file=f"{p['name']}.bin", texture=f"{p['name']}.png",
                           class_texture=f"{p['name']}_class.png", tag=p["tag"], optional=bool(p.get("optional", False)),
                           vertex_count=len(p["V"]), index_count=int(np.asarray(p["F"]).size), has_class=True,
                           bbox_min=np.min(p["V"], 0).tolist(), bbox_max=np.max(p["V"], 0).tolist(),
                           label=p.get("label", ""), shading="unlit" if p.get("unlit", True) else "lit",
                           texture_size=[int(p["tex"].shape[1]), int(p["tex"].shape[0])],
                           texel_completed_share=float(p["texel_completed_share"]), **p.get("meta", {})))
    man = dict(format="teleop-recon-scan", version=0, scan_id=scan_id, frame="base_link", units="m",
               axes="ROS: x forward, y left, z up, right-handed", environment=environment or "",
               joint_offsets_deg={j["role"]: j["offset_deg"] for j in joints},
               joint_motor_ids={j["role"]: j["motor_id"] for j in joints},
               joint_profile_zero_deg={j["role"]: j["profile_zero_deg"] for j in joints}, parts=mparts, **manifest)
    data = json.dumps(man, indent=1).encode()
    with open(os.path.join(out, "manifest.json"), "wb") as f:
        f.write(data)
    files["manifest.json"] = hashlib.sha256(data).hexdigest()
    total += len(data)
    with open(os.path.join(out, "READY"), "w") as f:
        f.write("".join(f"{h}  {n}\n" for n, h in sorted(files.items())))
    log(f"  wrote {out}/ (scan folder v0, {total / 1e6:.2f} MB, {len(parts)} parts)")
    return "v0", total


def read_v0_part(folder, part):
    """(V, N, UV, cls, F) of one v0 part, for checks."""
    n, m = part["vertex_count"], part["index_count"]
    b = open(os.path.join(folder, part["file"]), "rb").read()
    assert len(b) == 32 * n + n + 4 * m
    V = np.frombuffer(b, "<f4", 3 * n, 0).reshape(n, 3)
    N = np.frombuffer(b, "<f4", 3 * n, 12 * n).reshape(n, 3)
    UV = np.frombuffer(b, "<f4", 2 * n, 24 * n).reshape(n, 2)
    cls = np.frombuffer(b, np.uint8, n, 32 * n)
    F = np.frombuffer(b, "<u4", m, 33 * n).reshape(-1, 3)
    return V, N, UV, cls, F
