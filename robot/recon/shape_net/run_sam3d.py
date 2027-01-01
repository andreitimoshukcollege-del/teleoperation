#!/usr/bin/env python3
"""The bodies SAM 3D Objects makes of things: a folder of inputs goes in, meshes in the robot's frame come out.

    run_sam3d.py <in folder> <out folder> [--seeds 42,7] [--home DIR]

In, <name>.npz: image (H, W, 3 uint8), mask (H, W bool), pointmap (H, W, 3 float32: x left, y up, z forward, metres, NaN where
unknown), T_base_cam (4x4). Out: <name>.ply for seed 42, <name>_s<seed>.ply for any other, and beside each a .json with the time,
the memory, the pose and the network's name. The .json is written last: what has one is done, and a run that was stopped goes on after it.

It runs in the network's own environment (install.sh, README.md) and imports nothing of teleop_recon, so another network can take
its place. It never goes to the internet. Exit 0: every body is there; 1: some input failed, the others are done; 75: no room on
the card, try again later."""
import argparse
import json
import os
import sys
import time
import traceback
from pathlib import Path

import numpy as np

NETWORK = "SAM 3D Objects (facebookresearch/sam-3d-objects f91db41)"    # goes into every body's .json; the scan names it from there
ROOM_GB = 22                # the network's peak is 21 GB
NO_ROOM = 75
FIRST_SEED = 42             # its bodies carry the input's own name
FLIP = np.diag([-1.0, -1.0, 1.0])                               # x left, y up -> x right, y down
MESH_AXES = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0.0]])      # the network hands its mesh over y up; its pose is for z up


def read(path):
    """image with the mask as its fourth channel, pointmap, T_base_cam. A point at depth 0 is a hole too."""
    with np.load(path) as z:
        rgba = np.dstack([z["image"][..., :3], z["mask"].astype(np.uint8) * 255])
        points, T = z["pointmap"].astype(np.float32), z["T_base_cam"].astype(float)
    points[~np.isfinite(points).all(-1) | (np.abs(points[..., 2]) < 1e-6)] = np.nan
    return rgba, points, T


def place(V, scale, rotation, translation, T_base_cam):
    """The network's mesh points V (n, 3) in the robot's frame. rotation: quaternion, w first, for points written as rows."""
    w, *v = np.asarray(rotation, float) / np.linalg.norm(rotation)
    v = np.array(v)
    R = (w * w - v @ v) * np.eye(3) + 2 * np.outer(v, v) + 2 * w * np.cross(np.eye(3), v)
    cam = (V @ MESH_AXES.T * scale) @ R + translation
    return cam @ FLIP @ T_base_cam[:3, :3].T + T_base_cam[:3, 3]


def free_gb():
    import torch
    try:
        return torch.cuda.mem_get_info()[0] / 1e9
    except RuntimeError as e:       # a full card cannot even be asked
        if no_room(e):
            return 0.0
        raise


def no_room(error):
    """Whether an error means that the card is full. Where the driver's library cannot be asked, PyTorch says "nvmlInit" instead."""
    return "out of memory" in str(error) or "nvmlInit" in str(error)


def load(home):
    """The network, without its depth model: a given pointmap takes that one's place before the seed is set."""
    os.environ.update(LIDRA_SKIP_INIT="1", HF_HUB_OFFLINE="1", TRANSFORMERS_OFFLINE="1", TORCH_HOME=str(home / "torch"),
                      WARP_CACHE_PATH=str(home / "warp"))
    sys.path.insert(0, str(home / "sam-3d-objects"))
    import torch
    from hydra.utils import instantiate
    from loguru import logger
    from omegaconf import OmegaConf
    logger.remove()
    logger.add(sys.stderr, level="WARNING")
    hub_load = torch.hub.load       # it asks GitHub for news even when the code is here

    def from_disk(repo_or_dir, model, source="github", **more):
        return hub_load(os.path.join(torch.hub.get_dir(), repo_or_dir.replace("/", "_") + "_main"), model, source="local", **more)

    torch.hub.load = from_disk
    config = OmegaConf.load(home / "weights/checkpoints/pipeline.yaml")
    config.update(rendering_engine="pytorch3d", compile_model=False, workspace_dir=str(home / "weights/checkpoints"), depth_model=None)
    return instantiate(config)


def body(net, rgba, points, T, seed):
    """The mesh of one thing in the robot's frame, and what is worth knowing about it."""
    import torch
    torch.cuda.reset_peak_memory_stats()
    start = time.time()
    out = net.run(rgba, None, seed, with_mesh_postprocess=False, with_texture_baking=False, with_layout_postprocess=False,
                  use_vertex_color=True, pointmap=torch.from_numpy(points))
    mesh, pose = out["glb"], {k: out[k].detach().cpu().numpy().reshape(-1) for k in ("scale", "rotation", "translation")}
    if not len(mesh.faces):
        raise ValueError("the network made an empty mesh")
    mesh.vertices = place(np.asarray(mesh.vertices), T_base_cam=T, **pose)
    return mesh, {"seed": seed, "runtime_s": time.time() - start, "peak_gpu_gb": torch.cuda.max_memory_allocated() / 1e9,
                  "gpu": torch.cuda.get_device_name(0), "faces": len(mesh.faces), **{k: v.tolist() for k, v in pose.items()}}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("inp", type=Path, metavar="in")
    ap.add_argument("out", type=Path)
    ap.add_argument("--seeds", default=str(FIRST_SEED), help="numbers with commas between them")
    ap.add_argument("--home", type=Path, default=os.environ.get("SHAPE_NET_HOME") or Path(sys.prefix).parent,
                    help="holds sam-3d-objects/, weights/ and torch/ (default: $SHAPE_NET_HOME, else the folder the environment is in)")
    a = ap.parse_args(argv)
    files = sorted(a.inp.glob("*.npz"))
    if not files:
        ap.error(f"no .npz in {a.inp}")
    a.out.mkdir(parents=True, exist_ok=True)
    todo = [(f, s, f.stem + ("" if s == FIRST_SEED else f"_s{s}")) for f in files for s in map(int, a.seeds.split(","))]
    there, todo = len(todo), [t for t in todo if not (a.out / f"{t[2]}.json").exists()]
    print(f"{len(todo)} bodies to make, {there - len(todo)} are there", flush=True)
    if not todo:
        return 0
    if (free := free_gb()) < ROOM_GB:
        print(f"no room on the card: {free:.1f} GB free, the network needs {ROOM_GB}", flush=True)
        return NO_ROOM
    start = time.time()
    try:
        net = load(a.home.resolve())
    except RuntimeError as e:
        if not no_room(e):
            raise
        print("no room on the card: it filled up while the network was loaded", flush=True)
        return NO_ROOM
    print(f"network loaded in {time.time() - start:.0f} s", flush=True)
    failed = full = 0
    for f, seed, name in todo:
        try:
            mesh, facts = body(net, *read(f), seed)
            (a.out / f"{name}.ply").write_bytes(mesh.export(file_type="ply"))
            (a.out / f"{name}.json").write_text(json.dumps({"name": name, "network": NETWORK, **facts}, indent=1))
            print(f"{name}: {facts['runtime_s']:.1f} s, {facts['peak_gpu_gb']:.1f} GB", flush=True)
        except Exception as e:      # one bad input must not cost the others
            failed, full = failed + 1, full + no_room(e)
            print(f"FAILED {name}: {'no room on the card' if no_room(e) else repr(e)[:300]}", flush=True)
            traceback.print_exc()
            import torch
            torch.cuda.empty_cache()
    print(f"{len(todo) - failed} made, {failed} failed", flush=True)
    return NO_ROOM if full else int(failed > 0)


if __name__ == "__main__":
    sys.exit(main())
