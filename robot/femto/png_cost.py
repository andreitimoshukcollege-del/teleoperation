#!/usr/bin/env python3
"""What a still's frames cost to write and to copy (docs/femtod-protocol.md png_level; docs/adr/0040 amendment 5):
for a recording's depth PNGs, the bytes per frame and the encode time at zlib levels, encoded the way femto_record and
femtod write them (16-bit grey, big-endian, PNG filter SUB on every row, libpng's default zlib settings); the colour
JPEGs' bytes as recorded; and the copy time of an N-frame still at link rates.

The PNG is rebuilt here with numpy and Python's zlib (the same zlib that libpng calls), so sizes match libpng's to a
few hundred bytes (the check against the recorded files is in the output: recorded_bytes at level 1). Encode times are
this machine's, single-threaded: a proxy. The Jetson Nano's Cortex-A57 is several times slower per core.

  python3 png_cost.py <recording> [--cameras left right] [--frames 20] [--levels 1 6] [--n 30 70] [--json out.json]
"""
import argparse
import json
import os
import struct
import sys
import time
import zlib

import numpy as np

LINKS_MBIT = (20, 50, 100, 300)


def read_png16(path):
    try:
        import cv2
        a = cv2.imread(path, cv2.IMREAD_UNCHANGED)
        if a is not None:
            return a
    except ImportError:
        pass
    from PIL import Image
    return np.asarray(Image.open(path))


def sub_filter(a):
    """PNG filter type 1 (SUB) on 16-bit grey rows, big-endian, each row prefixed with its filter byte: the bytes zlib
    compresses."""
    be = a.astype(">u2").view(np.uint8).reshape(a.shape[0], a.shape[1] * 2)
    out = be.copy()
    out[:, 2:] = (be[:, 2:].astype(np.int16) - be[:, :-2]).astype(np.uint8)   # bpp = 2
    return np.hstack([np.ones((a.shape[0], 1), np.uint8), out]).tobytes()


def png_bytes(a, level):
    """A complete PNG of a uint16 image at a zlib level (SUB filter): (bytes, zlib seconds, filter seconds)."""
    t0 = time.perf_counter()
    raw = sub_filter(a)
    t1 = time.perf_counter()
    comp = zlib.compressobj(level, zlib.DEFLATED, 15, 8, zlib.Z_DEFAULT_STRATEGY)
    idat = comp.compress(raw) + comp.flush()
    t2 = time.perf_counter()

    def chunk(kind, data):
        return struct.pack(">I", len(data)) + kind + data + struct.pack(">I", zlib.crc32(kind + data) & 0xffffffff)
    h, w = a.shape
    png = b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 16, 0, 0, 0, 0)) + chunk(b"IDAT", idat) \
        + chunk(b"IEND", b"")
    return png, t2 - t1, t1 - t0


def frame_files(cam_dir, stream, ext):
    d = os.path.join(cam_dir, stream)
    if not os.path.isdir(d):
        return []
    return sorted(os.path.join(d, f) for f in os.listdir(d) if f.endswith(ext))


def camera(cam_dir, frames=20, levels=(1, 6), reps=3):
    depth = frame_files(cam_dir, "depth", ".png")
    colour = frame_files(cam_dir, "color", ".jpg")
    if not depth:
        return None
    pick = np.unique(np.linspace(0, len(depth) - 1, min(frames, len(depth))).round().astype(int))
    out = {"depth_frames": len(depth), "sampled": len(pick), "levels": {}}
    imgs = [read_png16(depth[i]) for i in pick]
    out["shape"] = list(imgs[0].shape)
    out["recorded_bytes"] = round(float(np.mean([os.path.getsize(depth[i]) for i in pick])))
    for lv in levels:
        size, tz, tf = [], [], []
        for a in imgs:
            best_z = best_f = None
            for _ in range(reps):
                png, z, f = png_bytes(a, lv)
                best_z = z if best_z is None else min(best_z, z)
                best_f = f if best_f is None else min(best_f, f)
            size.append(len(png))
            tz.append(best_z)
            tf.append(best_f)
        out["levels"][str(lv)] = {"bytes": round(float(np.mean(size))), "bytes_sd": round(float(np.std(size))),
                                  "zlib_ms": round(1000 * float(np.mean(tz)), 2),
                                  "filter_ms_numpy": round(1000 * float(np.mean(tf)), 2)}
    if colour:
        cs = [os.path.getsize(p) for p in colour]
        out["colour"] = {"frames": len(colour), "bytes": round(float(np.mean(cs))), "bytes_sd": round(float(np.std(cs)))}
    return out


def copy_table(cams, ns=(30, 70), levels=(1, 6), links=LINKS_MBIT):
    """Per N and level: one still's bytes (every camera, a colour JPEG per depth frame) and its copy seconds per link."""
    out = {}
    for n in ns:
        for lv in levels:
            b = sum(n * (c["levels"][str(lv)]["bytes"] + c.get("colour", {}).get("bytes", 0)) for c in cams.values())
            out[f"n{n}/level{lv}"] = {"MB": round(b / 1e6, 2),
                                      "copy_s": {f"{m} Mbit/s": round(b * 8 / (m * 1e6), 2) for m in links}}
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("recording")
    ap.add_argument("--cameras", nargs="*", default=["left", "right"])
    ap.add_argument("--frames", type=int, default=20)
    ap.add_argument("--levels", type=int, nargs="*", default=[1, 6])
    ap.add_argument("--n", type=int, nargs="*", default=[30, 70])
    ap.add_argument("--json")
    args = ap.parse_args(argv)
    cams = {}
    for c in args.cameras:
        r = camera(os.path.join(args.recording, c), args.frames, args.levels)
        if r is None:
            print(f"{c}: no depth PNGs", file=sys.stderr)
            continue
        cams[c] = r
    if not cams:
        return 2
    rep = {"recording": os.path.abspath(args.recording), "cameras": cams, "copy": copy_table(cams, args.n, args.levels),
           "note": "encode times are this machine's, one thread; the Jetson Nano is several times slower"}
    text = json.dumps(rep, indent=1)
    print(text)
    if args.json:
        with open(args.json, "w", encoding="utf-8") as f:
            f.write(text)
    return 0


if __name__ == "__main__":
    sys.exit(main())
