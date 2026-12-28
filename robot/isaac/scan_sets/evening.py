"""One evening of the cameras: the numbers in which our own recording days differ (``evening.json``), drawn for a made-up table.

The models' files hold one fitted evening. A description with ``"evening": "drawn"`` draws every row of evening.json from the
range our days span, by the table's seed; ``"evening": {"blur": 1.2, "noise": {"left": 0.9, "right": 1.1}}`` gives some itself and
leaves the rest as fitted; without the entry nothing changes. ``put`` makes an evening the current one, and a model asks
``change`` for its numbers as they are this evening. A row: what it does; "of" which model; which "numbers" of it ("bend.0.1": inside
lists, * = every one); the "way" ("times" or "plus"); the "range", one or one for each depth mode or camera; "each" camera its own, or without it one
for all; "days": which recordings span it. A number of the evening that no model's file has is read with ``value``.
"""
from __future__ import annotations

import copy
import functools
import json
import os

import numpy as np

from .rig import rng

FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "evening.json")
NOW = {}                                # the current evening, {} = as fitted
_caches = []


def cached(maxsize):
    """``lru_cache`` for what is made from a model's numbers: emptied when the evening changes."""
    def wrap(f):
        _caches.append(functools.lru_cache(maxsize=maxsize)(f))
        return _caches[-1]
    return wrap


@functools.lru_cache(maxsize=1)
def rows():
    with open(FILE, encoding="utf-8") as f:
        return json.load(f)


def span(row, mode="narrow", camera=""):
    r = row["range"]
    for k in (mode, camera):
        r = r[k] if isinstance(r, dict) and k in r else r
    return r


def draw(seed, mode="narrow"):
    """{name: number, or {camera: number}}. "times" is drawn evenly in its logarithm. A new row leaves the others' draws alone."""
    out = {}
    for name, row in rows().items():
        r = rng(seed, f"evening {name}")

        def one(camera=""):
            lo, hi = span(row, mode, camera)
            return round(float(np.exp(r.uniform(np.log(lo), np.log(hi))) if row["way"] == "times" and lo > 0 else r.uniform(lo, hi)), 4)
        out[name] = {c: one(c) for c in row["each"]} if "each" in row else one()
    return out


def of(description):
    """The evening a scene description asks for."""
    e = description.get("evening", {})
    if e == "drawn":
        return draw(description["seed"], "wide" if description.get("femto_mode") == "wfov_binned" else "narrow")
    if not isinstance(e, dict):
        raise ValueError(f'evening: "drawn" or numbers by name, not {e!r}')
    for k, v in e.items():
        if k not in rows():
            raise ValueError(f"evening: no number {k!r} ({', '.join(rows())})")
        if isinstance(v, dict) and set(v) != set(rows()[k].get("each", ())):
            raise ValueError(f"evening: {k} wants one number, or one for each of {rows()[k].get('each', [])}")
    return e


def put(e):
    """Make it the current evening of this process (and of those forked from it)."""
    global NOW
    NOW = dict(e)
    for c in _caches:
        c.cache_clear()


def value(name, camera="", fitted=0.0):
    v = NOW.get(name, fitted)
    return v.get(camera, fitted) if isinstance(v, dict) else v


def _set(a, path, way, v):
    for k in range(len(a)) if path[0] == "*" else [int(path[0]) if isinstance(a, list) else path[0]]:
        if len(path) > 1:
            _set(a[k], path[1:], way, v)
        else:
            a[k] = a[k] * v if way == "times" else a[k] + v


def change(n, model, camera=""):
    """A model's numbers {name: value} as they are this evening for one camera ("left", "right", "arm")."""
    mine = [k for k in NOW if rows()[k]["of"] == model and "numbers" in rows()[k]]
    if not mine:
        return n
    n = copy.deepcopy(n)
    for k in mine:
        if isinstance(NOW[k], dict) and camera not in NOW[k]:
            continue
        for path in rows()[k]["numbers"]:
            p = path.split(".")
            if p[0] in n:
                _set(n, p, rows()[k]["way"], value(k, camera))
    return n
