"""Fit the depth model's edge parameters (docs/adr/0039) to what a real NFOV-unbinned depth engine leaves at depth steps.

The targets are HILO's raw Azure Kinect depth (CC BY 4.0, zenodo 15263380; 162 frames of tabletop scenes at 0.2-1.9 m,
measured with ``depth_stats``' statistics; ADR 0039 has the table). The model sees HILO-like scenes instead: a table with
boxes and upright cylinders and a floor 0.75 m below, ray-cast in the render pinhole the twin renders and resampled onto
the raw grid exactly as the renderer's frames are (``depth_model.to_raw``), from 0.5-1.0 m at 35-65 degrees down. A
coordinate descent over ``blurPx``, ``windowPx``, ``bg``, ``fg``, ``r50Mm``, ``rWidthMm``, ``mixMm`` and ``mixWidthMm`` minimises the squared
relative misfit of each jump bin's gap width, invalid and flying pixels per transition, and the invalid share at 1-3 px
outside an object's silhouette and 1 px inside it.

    python3 depth_fit.py depth_models/femto-nfov.json [--frames 8] [--rounds 2]   # prints the best edges section

Light: a few minutes of one core.
"""

from __future__ import annotations

import argparse
import copy
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from teleop_isaac import depth_model  # noqa: E402
import depth_stats  # noqa: E402

# HILO's raw depth, 162 frames (ADR 0039 "measured" and amendment 1).
TARGET = {
    "byJump": {"40-100": (5.80, 0.221, 3.358), "100-300": (6.34, 0.774, 3.369), "300+": (6.32, 3.268, 0.707)},
    # the table side of objects' outlines, by distance (px) and step, HILO's local floor of 2.5% taken off: what the step
    # rule causes. 0-40 mm (objects standing on the table: contact multipath, not modelled) is left out
    "outline": {(1, "40-100"): 0.034, (2, "40-100"): 0.036, (1, "100-300"): 0.158, (2, "100-300"): 0.113, (3, "100-300"): 0.048,
                (4, "100-300"): 0.021, (1, "300+"): 0.562, (2, "300+"): 0.540, (3, "300+"): 0.204, (4, "300+"): 0.097},
    "inside": {-1: 0.035},
}
GRID = {"blurPx": [2, 3, 4, 5], "windowPx": [5, 7, 9], "bg": [0.6, 0.8, 0.9, 1.0], "fg": [0.0, 0.02, 0.05, 0.1],
        "s50Mm": [250, 300, 350, 400, 450, 500, 600], "sWidth": [0.35, 0.45, 0.55, 0.65, 0.8],
        "reachPx": [1.5, 2.0, 2.5, 3.0, 3.5], "reachWidthPx": [0.3, 0.5, 0.7, 1.0], "mixMm": [100, 150, 250, 400],
        "mixWidthMm": [20, 40, 80]}
V2_START = {"s50Mm": 450, "sWidth": 0.55, "reachPx": 2.5, "reachWidthPx": 0.6}


def scenes(spec, n: int, seed: int = 11):
    import numpy as np

    g = depth_model.geometry(spec.mode)
    intr = {"fx": g.render_f, "fy": g.render_f, "cx": g.render_width / 2, "cy": g.render_height / 2}
    rng = np.random.default_rng(seed)
    out = []
    for k in range(n):
        dist, pitch = rng.uniform(0.5, 1.0), rng.uniform(35, 65)
        az = rng.uniform(0, 2 * math.pi)
        el = math.radians(pitch)
        cam = (dist * math.cos(el) * math.cos(az), dist * math.cos(el) * math.sin(az), dist * math.sin(el))
        boxes, cyls = [], []
        for _ in range(7):
            cx, cy, hgt = rng.uniform(-0.25, 0.25), rng.uniform(-0.25, 0.25), rng.uniform(0.03, 0.25)
            if rng.random() < 0.5:
                sx, sy = rng.uniform(0.02, 0.1), rng.uniform(0.02, 0.1)
                boxes.append(((cx - sx, cy - sy, 0.0), (cx + sx, cy + sy, hgt)))
            else:
                cyls.append(((cx, cy, 0.0), rng.uniform(0.02, 0.07), hgt))
        z, obj = depth_stats.synthetic_depth(intr, (g.render_height, g.render_width), cam, (0.0, 0.0, 0.05), boxes, cyls, 0.0, (0.45, 0.45))
        zf, _ = depth_stats.synthetic_depth(intr, (g.render_height, g.render_width), cam, (0.0, 0.0, 0.05), (), (), -0.75, None)
        table_or_obj = np.isfinite(z)
        z = np.where(table_or_obj, z, zf)  # beyond the table, the floor
        out.append((depth_model.to_raw(spec.mode, z), depth_model.to_raw(spec.mode, obj.astype(np.uint8)).astype(bool)))
    return out


def take_frames(spec, takes, per_take: int = 4):
    """Frames of twin takes for the fit: (exact depth on the raw grid, object mask, ground mask, incidence, reflectance),
    the takes' exact depth, mask and colour warped into the depth sensor through ``spec``'s extrinsic and lens."""
    import cv2
    import numpy as np

    out = []
    for take in takes:
        for camera in ("third-left", "third-right"):
            ts = depth_stats.TakeStreams(take, camera)
            have = [(fno, parts) for fno, parts in ts.frames if "depth" in parts and "mask" in parts]
            for fno, parts in have[:: max(1, len(have) // per_take)][:per_take]:
                exact = ts.read("depth", parts).astype(np.float32) / 1000.0
                exact[exact <= 0] = np.inf
                rgb = cv2.cvtColor(ts.read("rgb", parts, cv2.IMREAD_COLOR), cv2.COLOR_BGR2RGB)
                wg = depth_model.warp_grid(spec, ts.intr)
                cos_c = depth_model._cos_on(exact, wg.x, wg.y, None)
                rho_c = depth_model.reflectance(spec, rgb, cos_c.shape)
                z, src = depth_model.warp_to_raw(spec, exact, ts.intr)
                lab = depth_model.gather(ts.read("mask", parts), src, 0)
                out.append((z, lab >= 100, np.isin(lab, depth_stats.GROUND_IDS), depth_model.gather(cos_c, src, 1.0),
                            depth_model.gather(rho_c, src, 1.0)))
    return out


def evaluate(spec, frames):
    import numpy as np

    edges, outl = [], []
    lit = fr_lit(spec)
    for k, f in enumerate(frames):
        z, obj = f[0], f[1]
        fr = depth_model.sensor_frame(spec, "fit", 3, 0, k)
        if len(f) == 2:  # a synthetic scene: the ground is everything but the objects
            d = depth_model.apply(spec, z, fr)
            ground = ~obj
        else:
            d = depth_model.apply(spec, z, fr, None, cosi=f[3], rho=f[4])
            ground = f[2]
        edges.append(depth_stats.edge_transitions(d))
        with np.errstate(invalid="ignore"):
            hit = np.isfinite(z) & lit
        exact = np.where(hit, z * 1000.0, np.nan).astype(np.float32)
        outl.append(depth_stats.outline_by_step(d, exact, obj & hit, ground & hit))
    s = depth_stats.edge_summary(depth_stats.merge_edges(edges))
    o = depth_stats.merge_outlines(outl)
    prof = {k: (i / t if t else float("nan")) for k, (i, t) in o["ground"].items()}
    prof.update({k: (i / t if t else float("nan")) for k, (i, t) in o["object"].items()})
    return s, prof


def fr_lit(spec):
    g = depth_model.geometry(spec.mode)
    return depth_model._mask_for(spec.polygon, ("raw", spec.mode), g.x, g.y)


def loss(summary, prof) -> float:
    err = 0.0
    for name, (gap, inv, fly) in TARGET["byJump"].items():
        got = summary["byJump"].get(name)
        if not got:
            err += 3.0
            continue
        err += ((got["meanGap"] - gap) / gap) ** 2 + ((got["invalidPerTransition"] - inv) / max(inv, 0.3)) ** 2 \
            + ((got["flyingPerTransition"] - fly) / max(fly, 0.5)) ** 2
    for key, want in TARGET["outline"].items():
        got = prof.get(key)
        err += 3.0 if got is None or got != got else ((got - want) / max(0.05, 0.3 * want)) ** 2
    for key, want in TARGET["inside"].items():
        got = prof.get(key, 0.0)
        err += ((got - want) / 0.05) ** 2
    return err


def with_edges(doc, edges):
    d = copy.deepcopy(doc)
    d["edges"].update(edges)
    return depth_model.parse(d)


def main(argv=None) -> int:
    a = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    a.add_argument("model")
    a.add_argument("--frames", type=int, default=8, help="synthetic scenes")
    a.add_argument("--rounds", type=int, default=2)
    a.add_argument("--take", nargs="*", default=[], help="twin takes whose warped exact depth joins the fit")
    a.add_argument("--per-take", type=int, default=4)
    args = a.parse_args(argv)
    with open(args.model, encoding="utf-8") as f:
        doc = json.load(f)
    if "s50Mm" not in doc["edges"]:  # the first rule's file: start the new rule from HILO's outline profile
        doc["edges"] = {k: v for k, v in doc["edges"].items() if k not in ("r50Mm", "rWidthMm")}
        doc["edges"].update(V2_START)
        doc["edges"]["windowPx"] = max(int(doc["edges"]["windowPx"]), 7)
    spec = depth_model.parse(doc)
    frames = scenes(spec, args.frames) + (take_frames(spec, args.take, args.per_take) if args.take else [])
    best = dict(doc["edges"])
    s, p = evaluate(with_edges(doc, best), frames)
    best_loss = loss(s, p)
    print(f"start {best} loss {best_loss:.3f}", flush=True)
    for rnd in range(args.rounds):
        for key, values in GRID.items():
            for v in values:
                if v == best[key]:
                    continue
                trial = dict(best, **{key: v})
                s, p = evaluate(with_edges(doc, trial), frames)
                lo = loss(s, p)
                if lo < best_loss:
                    best, best_loss = trial, lo
                    print(f"round {rnd} {key}={v}: loss {lo:.3f}", flush=True)
    s, p = evaluate(with_edges(doc, best), frames)
    print(json.dumps({"edges": best, "loss": round(best_loss, 4), "model": s,
                      "outline": {f"{k[0]}px/{k[1]}" if isinstance(k, tuple) else f"{k}px": round(v, 4) for k, v in sorted(p.items(), key=str)},
                      "target": {"byJump": TARGET["byJump"], "outline": {f"{k[0]}px/{k[1]}": v for k, v in TARGET["outline"].items()},
                                 "inside": TARGET["inside"]}}, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
