"""What a build knew when its fits were done, kept in one file for the second pass.

    state.save(path, build)        # right after Build.fit()
    State(path).get("views")       # one entry

A finished scan holds bodies and paint, no pictures; the second pass needs the pictures, the masks and the measured depth again.
The entries:

    scan        whose state it is: scan_id and built_utc_ms, as the scan file has them; a scan's second pass leaves both as they are
    table       plane, median_depth, held_depth, the seeds' ids and centres, what the fit said of each
    views       {name: the picture (jpg), its camera, the scan's own depth in it (depth_png, 0.1 mm)}
    others      the seeds, and the stacks that were split
    arm         the arm's camera, its lined-up depth frames (0.1 mm), for each whether its place was checked sideways too (sure), and the
                fused surface; only with such frames. An unchecked frame is right in height and may stand some mm beside the thing.
                Every second of the checked ones is kept and every second of the others
    seed/<id>   the seed and what its fit was made from (Build.fit_inputs)

Entries are Python pickles, with every large array once in the file however many entries hold it. So a state holds objects of this
package and is read by the version that wrote it; and as reading a pickle can run any code, NOBODY OPENS A STRANGER'S STATE.
"""
import hashlib
import io
import os
import pickle
import weakref
import zipfile
import zlib

import numpy as np

SMALL = 2048             # bytes: a smaller array stays in its entry's pickle
DEPTH_UNITS = 1e4        # depth is kept in 0.1 mm, 16 bits


class StateError(ValueError):
    """The file is no state, is broken or lacks what was asked for."""


class _Writer:
    def __init__(self, path):
        self.zip, self.have = zipfile.ZipFile(path, "w", zipfile.ZIP_STORED), set()

    def put(self, name, x):
        f = io.BytesIO()
        p = pickle.Pickler(f, protocol=4)
        p.persistent_id = self._array
        p.dump(x)
        self.zip.writestr("t/" + name, zlib.compress(f.getvalue(), 6))

    def _array(self, a):
        """A large array goes into the file under its own hash; the pickle only names it."""
        if type(a) is not np.ndarray or a.dtype.hasobject or a.nbytes < SMALL:
            return None
        a = np.ascontiguousarray(a)
        key = hashlib.sha1(repr((a.dtype.str, a.shape)).encode() + a.tobytes()).hexdigest()
        if key not in self.have:
            self.have.add(key)
            b = np.packbits(a) if a.dtype == bool else a
            if b.dtype.itemsize > 1:                    # like bytes together: they pack better
                b = b.reshape(-1).view(np.uint8).reshape(-1, b.dtype.itemsize).T
            self.zip.writestr("a/" + key, zlib.compress(np.ascontiguousarray(b).tobytes(), 6))
        return key, a.dtype.str, a.shape


class State:
    """A kept state, open for reading: get(name), has(name)."""

    def __init__(self, path):
        self.path, self._now = str(path), weakref.WeakValueDictionary()     # arrays in use: two entries share theirs
        try:
            self._zip = zipfile.ZipFile(path)
        except FileNotFoundError:
            raise StateError(f"there is no kept build state at {path}: the scan must be built with its state kept") from None
        except (zipfile.BadZipFile, OSError) as e:
            raise StateError(f"the build state {path} is broken or was not written to its end ({e})") from e
        self._names = set(self._zip.namelist())

    def has(self, name):
        return "t/" + name in self._names

    def get(self, name):
        if not self.has(name):
            raise StateError(f"the build state {self.path} has no entry '{name}'")
        try:
            p = pickle.Unpickler(io.BytesIO(zlib.decompress(self._zip.read("t/" + name))))
            p.persistent_load = self._array
            return p.load()
        except Exception as e:                          # a pickle that doesn't fit can raise anything
            raise StateError(f"entry '{name}' of the build state {self.path} can't be read: broken, or written by another version of "
                             f"this package ({type(e).__name__}: {e})") from e

    def _array(self, key):
        name, dtype, shape = key
        a = self._now.get(name)
        if a is None:
            dtype, b = np.dtype(dtype), np.frombuffer(zlib.decompress(self._zip.read("a/" + name)), np.uint8)
            if dtype == bool:
                a = np.unpackbits(b)[:int(np.prod(shape))].astype(bool).reshape(shape)
            elif dtype.itemsize > 1:
                a = b.reshape(dtype.itemsize, -1).T.copy().view(dtype).reshape(shape)
            else:
                a = b.view(dtype).reshape(shape).copy()
            self._now[name] = a
        return a


def _depth16(d):
    return np.clip(np.rint(np.nan_to_num(d) * DEPTH_UNITS), 0, 65535).astype(np.uint16)


def _view(v):
    import cv2
    out = {k: v[k] for k in ("name", "group", "K", "T", "w", "h", "plate", "valid", "when") if k in v}
    out["jpg"] = cv2.imencode(".jpg", np.asarray(v["img"])[..., ::-1], [cv2.IMWRITE_JPEG_QUALITY, 92])[1].tobytes()
    d = v.get("scene_depth")
    out["depth_png"] = None if d is None else cv2.imencode(".png", _depth16(d))[1].tobytes()
    return out


def save(path, build):
    """Keeps what build knows after its fit() at path. A file at path is whole: it takes its name when all is written."""
    path = str(path)
    part = f"{path}.{os.getpid()}.part"
    try:
        w = _Writer(part)
        with w.zip:
            _entries(w, build)
        os.replace(part, path)
    finally:
        if os.path.exists(part):
            os.remove(part)


def _entries(w, build):
    said = {i: {k: r.get(k) for k in ("accepted", "keep", "describe", "why", "solids", "union", "sil_views", "dep_views")}
            for i, r in build.results.items()}
    w.put("scan", dict(scan_id=build.scan_id, built_utc_ms=int(build.built.timestamp() * 1000)))
    w.put("table", dict(ids=[s.id for s in build.seeds], centres={s.id: s.centre for s in build.seeds}, plane=build.plane, said=said,
                        median_depth=build.median_depth, held_depth=getattr(build, "held_depth", None)))
    w.put("views", {v["name"]: _view(v) for v in build.view_list})
    w.put("others", dict(seeds=build.seeds, stacks=[(whole, [], ids) for whole, _, ids in getattr(build, "stacks", [])]))
    if build.arm_kept:                                  # neighbouring frames show the same: every second one of each kind
        (K, frames), sure = build.arm_kept, np.asarray(build.arm_sure, bool)
        kept = np.sort(np.concatenate([np.flatnonzero(sure)[::2], np.flatnonzero(~sure)[::2]]))
        w.put("arm", dict(K=K, frames=[(frames[i][0], _depth16(frames[i][1])) for i in kept], sure=sure[kept],
                          V=np.asarray(build.V, np.float32), F=np.asarray(build.F, np.int32)))
    for s in build.seeds:
        sil, dep, Tbp = build.fit_inputs(s)
        w.put(f"seed/{s.id}", dict(s=s, sil=sil, dep=dep, Tbp=Tbp))
