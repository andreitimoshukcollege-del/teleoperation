"""Processes that work for the second pass and never outlive it."""
import multiprocessing as mp
import os
import pickle
import threading
import traceback
from multiprocessing.connection import wait

from ..fitpool import _watch_parent


def _work(pipe, parent, do):
    """A helper: what to start with comes first, then job after job. It says (True, answer) or (False, the error), and first that it is ready."""
    threading.Thread(target=_watch_parent, args=(parent,), daemon=True).start()     # the pass can be killed without a word
    try:
        start, args = pipe.recv()
        start(*args)
        pipe.send((True, None))
        while True:
            pipe.send((True, do(pipe.recv())))
    except (EOFError, ConnectionError):         # the pass is gone
        pass
    except Exception as e:
        traceback.print_exc()
        pipe.send((False, e))


def _through(pipe, *what):
    try:
        return pipe(*what)
    except (EOFError, OSError) as e:
        raise RuntimeError("a helper process of the second pass died") from e


def each(do, jobs, workers, start=os.getpid, *args):
    """[do(job) for every job], by so many new processes, each of which does start(*args) first. They end with this call, at once after
    an exception or a stop: an executor would wait for what they are doing, and for ever for one that was killed while it answered.
    Spawned: a forked one would inherit locks of open3d's and torch's threads."""
    new, first = mp.get_context("spawn"), pickle.dumps((start, args))
    helpers, pipes = [], []
    todo, at, out = iter(enumerate(jobs)), {}, [None] * len(jobs)
    try:
        for _ in range(workers):
            mine, theirs = new.Pipe()
            pipes.append(mine)
            helpers.append(new.Process(target=_work, args=(theirs, os.getpid(), do), daemon=True))
            helpers[-1].start()
            theirs.close()                      # so that a helper that dies ends its pipe
        for pipe in pipes:
            _through(pipe.send_bytes, first)
        busy = list(pipes)
        while busy:
            for pipe in wait(busy):
                fine, answer = _through(pipe.recv)
                if not fine:
                    raise answer
                if pipe in at:
                    out[at.pop(pipe)] = answer
                n, job = next(todo, (None, None))
                if n is None:
                    busy.remove(pipe)
                else:
                    at[pipe] = n
                    _through(pipe.send, job)
        return out
    finally:
        for pipe in pipes:                      # one stopped while it was being started has no number yet: it finds its pipe closed
            pipe.close()
        for p in helpers:
            if p.pid:
                p.kill()
                p.join()
