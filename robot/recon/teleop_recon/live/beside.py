"""The search for a thing's new place in a process of its own, so that no report waits for it: one search at a time, with the pictures
of the moment it was asked with."""
from __future__ import annotations

import multiprocessing as mp
import sys
import traceback
from dataclasses import replace

KEPT = ("ref", "spread", "rgb_ref")             # of a View: the same with every picture, so sent once


def _serve(pipe, parts, place):
    from .view import Scene
    if place is None:
        from .place import place
    scene, kept = Scene(parts), {}
    pipe.send(None)
    while True:
        try:
            i, views, T, scene.away, start, more = pipe.recv()
        except EOFError:
            return
        if more:                                # new things' finished parts
            scene.parts += more
            scene.__dict__.pop("_finder", None)
        for p, M in zip(scene.parts, T):
            p.T = M
        for v in views:
            if v.ref is not None:
                kept[v.cam] = {k: getattr(v, k) for k in KEPT}
        try:
            q = place(i, [replace(v, **kept[v.cam]) for v in views], scene, start=start)
        except Exception:                       # the thing stays what it is; the reports go on
            traceback.print_exc(file=sys.stderr)
            q = None
        pipe.send((q,))


class Beside:
    """ask() when free(), then answer() until it is there. place: a function another process can import (None: ``live.place``'s)."""

    def __init__(self, scene, place=None):
        ctx = mp.get_context("spawn")           # torch's CUDA can't be forked
        self.pipe, theirs = ctx.Pipe()
        self.p = ctx.Process(target=_serve, args=(theirs, scene.parts, place), daemon=True)
        self.p.start()
        theirs.close()
        self.task, self.ready, self.sent, self.dead, self.parts = None, False, set(), False, len(scene.parts)

    def _poll(self, wait=0):
        """What the process sent, in a tuple; None: nothing yet."""
        try:
            return (self.pipe.recv(),) if not self.dead and self.pipe.poll(wait) else None
        except (EOFError, OSError):
            print("the search for moved things has ended: no thing is found again from now on", file=sys.stderr)
            self.dead, self.task = True, None

    def free(self, wait=0):
        self.ready = self.ready or self._poll(wait) is not None
        return self.ready and self.task is None and not self.dead

    def ask(self, task, i, views, scene, start):
        """task: anything, comes back with the answer."""
        more = scene.parts[self.parts:]
        if more:                                # what the cameras saw before is another too
            self.sent, self.parts = set(), len(scene.parts)
        views = [replace(v, **dict.fromkeys(KEPT)) if v.cam in self.sent else v for v in views]
        try:
            self.pipe.send((i, views, [p.T for p in scene.parts], set(scene.away), start, more))
        except OSError:
            return self._poll()
        self.sent |= {v.cam for v in views}
        self.task = task

    def answer(self, wait=0):
        """(task, Place or None), or None while it isn't there."""
        got = self._poll(wait) if self.task is not None else None
        if got is None:
            return None
        task, self.task = self.task, None
        return task, got[0][0]

    def close(self):
        self.pipe.close()
        self.p.terminate()
        self.p.join()
