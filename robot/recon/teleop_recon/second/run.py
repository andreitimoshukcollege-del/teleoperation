"""python -m teleop_recon second --scan X.tscan --state X.state [options]: the second pass over a finished scan.

The things the scan's own pictures speak against are built once more by the shape network (--net); a body of its takes a part's place
only where it explains the pictures clearly better. The new scan takes the scan's place and the first one stays beside it as
X.first.tscan, or the new one goes to --out. It needs the scan's own environment and the machine with the graphics card. A scan whose
arm camera shares no pictures with a fixed camera is declined before any of that: nothing says for sure where its arm stood (gate.py).

Exit 0: done, also when the scan was declined, nothing was doubted or nothing was better. 1: something failed. 2: scan and state don't belong together, or
the scan has had its second pass. 75: the graphics card stayed busy. After anything but 0 every file is as it was.
"""
import argparse
import contextlib
import gc
import hashlib
import json
import os
import re
import shutil
import signal
import tempfile
import threading
import time
import traceback
from pathlib import Path

import numpy as np

from .. import scan_file
from . import ask, bodies, cut, fit, gate, put
from .case import Case
from .state import State, StateError

DONE, FAILED, WRONG, BUSY = 0, 1, 2, 75
OUTLINES_GB, PAINT_GB = 4.0, 4.0            # free on the card before the outlines and before the paint; measured: 2.8 GB at most
PLANE_OFF = 1e-5                            # the manifest rounds the table's plane to five places


class WrongUse(Exception):
    """This scan and this state can't have a second pass."""


class Stopped(BaseException):
    """Somebody ended the program."""


def _args(argv):
    ap = argparse.ArgumentParser(prog="python -m teleop_recon second", description=__doc__.split("\n\n")[1],
                                 epilog=__doc__.split("\n\n")[2], formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--scan", required=True, type=Path, help="a finished scan (.tscan)")
    ap.add_argument("--state", required=True, type=Path, help="what its build knew (build --keep-state). Never open a stranger's: it can run code")
    ap.add_argument("--out", type=Path, help="the new scan's file; the first scan's own bytes when nothing was better. Default: the scan's place")
    ap.add_argument("--net", default=os.environ.get("RECON_SHAPE_NET"),
                    help="the shape network: the folder shape_net/install.sh made, or a whole command (default: $RECON_SHAPE_NET)")
    ap.add_argument("--work", type=Path, help="keep the pictures and the bodies in this folder; a pass that was stopped goes on there")
    ap.add_argument("--wait", type=float, default=float(os.environ.get("RECON_GPU_WAIT_S", 300)), metavar="SECONDS",
                    help="how long to wait for the graphics card in all (default: $RECON_GPU_WAIT_S, else 300)")
    ap.add_argument("--json", type=Path, help="write a summary here, also after a failure")
    ap.add_argument("--workers", type=int, default=8, help="processes of the fit (default 8)")
    return ap.parse_args(argv)


def main(argv=None):
    a = _args(argv)
    start = time.monotonic()
    said = dict(scan=str(a.scan), out=None, first=None, written=False, network=None, declined=None, doubted=[], replaced=[],
                seconds=dict.fromkeys(("read", "doubt", "pictures", "wait", "network", "fit", "put", "write", "all"), 0.0),
                card_gb=dict(network=None, own=None), exit=FAILED, why="")
    try:
        with _stoppable():
            said["why"] = _pass(a, said)
            said["exit"] = DONE
    except WrongUse as e:
        said.update(exit=WRONG, why=str(e))
    except bodies.CardBusy as e:
        said.update(exit=BUSY, why=str(e))
    except (Stopped, KeyboardInterrupt):
        said.update(exit=FAILED, why="it was stopped")
    except Exception as e:
        from ..device import gpu_error
        full, plain = gpu_error(e) == "oom", isinstance(e, (bodies.NetworkError, StateError, scan_file.ScanFormatError, OSError))
        if not plain:
            traceback.print_exc()
        why = "the graphics card was full" if full else " ".join(str(e).split())
        said.update(exit=BUSY if full else FAILED, why=why if full or plain else f"{type(e).__name__}: {why}")
    if said["exit"] != DONE:
        said["replaced"] = []
    said["card_gb"]["own"] = _own_gb()
    said["seconds"]["all"] = time.monotonic() - start
    said["seconds"] = {k: round(v, 1) for k, v in said["seconds"].items()}
    if a.json:
        try:
            _whole(a.json, (json.dumps(said, indent=1) + "\n").encode())
        except OSError as e:                # the scan is done or not done whatever happens to the summary
            _say(f"the summary could not be written: {e}")
    _say(said["why"])
    _say(f"second pass: {len(said['doubted'])} doubted, {len(said['replaced'])} replaced, {said['seconds']['all']:.0f} s")
    return said["exit"]


def _pass(a, said):
    """The steps. Fills said, returns what came of it in plain words."""
    @contextlib.contextmanager
    def step(name):
        t = time.monotonic()
        try:
            yield
        finally:
            said["seconds"][name] += time.monotonic() - t

    if a.out and not a.out.absolute().parent.is_dir():
        raise FileNotFoundError(f"there is no folder {a.out.absolute().parent}")
    net = bodies.command(a.net)             # before minutes of work, not after
    with step("read"):
        first = a.scan.read_bytes()
        scan = scan_file.read_scan(first)
        _not_twice(scan)
        said["declined"] = gate.declined(scan.manifest)
        if said["declined"]:
            return _nothing(a, first, said, said["declined"])
        state = State(a.state)
        case = Case(a.scan, state)
        _together(scan, case, state)
    with step("doubt"):
        said["doubted"] = [dict(name=n, score=round(float(case.scores[i]), 3)) for i, n in case.name.items() if n in case.doubted]
    _say(f"{len(case.name)} things, doubted: " + (", ".join(f"{x['name']} ({x['score']:.2f})" for x in said["doubted"]) or "none"))
    if not said["doubted"]:
        return _nothing(a, first, said, "the pictures speak against nothing in the scan")

    card = bodies.Card(a.wait, _say)
    try:
        with _folder(a.work) as work:
            card.room(OUTLINES_GB, "finding the outlines")
            with step("pictures"):
                made, masks, belongs = _pictures(case, work / "pictures")
                _only_these(work)
            if not made:
                return _nothing(a, first, said, "no picture shows a doubted thing well enough")
            waited, t = card.spent, time.monotonic()
            try:
                bodies.run(net, work / "pictures", work / "bodies", card, _say)
            finally:
                said["seconds"]["network"] = max(0.0, time.monotonic() - t - (card.spent - waited))
            with step("fit"):
                new, missing, facts = bodies.read(work / "bodies", made)
        said["card_gb"]["network"] = bodies.peak_gb(facts)
        if missing:
            _say(f"{len(missing)} bodies are missing or no sound mesh: {', '.join(missing)}")
        if not new:
            raise bodies.NetworkError("the network made no body")
        said["network"] = bodies.name_of(net, facts)
        with step("fit"):
            choices = fit.choose(case, masks, belongs, new, workers=max(1, a.workers), log=_say)
        if not choices:
            return _nothing(a, first, said, "no body explains the pictures clearly better than the scan does")
        card.room(PAINT_GB, "painting")
        with step("put"):
            changed = put.put(scan, case, choices, _say, network=said["network"], masks=masks)
    finally:
        said["seconds"]["wait"] = card.spent
    with step("write"):
        _write(a, first, changed, choices, said)
    said["replaced"] = [dict(name=n, body=c.body, gain=round(float(c.gain), 3), before=round(float(c.before), 3), after=round(float(c.after), 3),
                             stands_for=list(c.gone)) for n, c in choices.items()]
    return f"{', '.join(choices)} replaced, the new scan is {said['out']}"


def _say(text):
    print(text, flush=True)


def _not_twice(scan):
    had = [n for n, m in ((scan.manifest or {}).get("part_meta") or {}).items() if put.FIELD in m]
    if had:
        raise WrongUse(f"the scan has had its second pass already ({', '.join(had)})")


def _together(scan, case, state):
    """The state says whose it is; one kept before it said so is told by the table's plane, which every build measures anew."""
    table = ((scan.manifest or {}).get("scores") or {}).get("support") or {}
    n, d = case.plane
    other = "normal" in table and "d" in table and np.abs(np.subtract([*table["normal"], table["d"]], [*n, d])).max() > PLANE_OFF
    if state.has("scan"):
        other |= state.get("scan") != dict(scan_id=scan.scan_id, built_utc_ms=scan.built_utc_ms)
    if other or (case.parts and not case.name):
        raise WrongUse("the scan and the state don't belong together: they come from two builds")


def _segment():
    """The mask network, on the card (ask.py)."""
    from ..sam import Sam
    return ask.segment_with_sam(Sam())


def _pictures(case, folder):
    """cut.pictures; the mask network's memory is given back, the shape network needs nearly all of the card."""
    try:
        return cut.pictures(case, _segment(), folder)
    finally:
        import torch

        from .. import sam
        sam._LOADED.clear()
        gc.collect()
        if torch.cuda.is_initialized():
            torch.cuda.empty_cache()


def _own_gb():
    """The most this process held of the card; None if it never used it."""
    import torch
    return round(torch.cuda.max_memory_reserved() / 1e9, 2) if torch.cuda.is_initialized() else None


@contextlib.contextmanager
def _folder(work):
    """The folder for the pictures and the bodies: one that stays, or one that goes with the pass."""
    if work is None:
        with tempfile.TemporaryDirectory(prefix="second-pass-") as t:
            yield Path(t)
        return
    for f in (work / "pictures").glob("*.npz"):
        f.unlink()
    work.mkdir(parents=True, exist_ok=True)
    yield work


def _is_json(path):
    try:
        json.loads(path.read_text())
        return True
    except ValueError:
        return False


def _only_these(work):
    """The network takes a body that is there for done. So one stays only if it was made from the very picture that is there now: a pass
    that was stopped goes on, and another table's bodies go. A note the network was stopped in the middle of says nothing is done."""
    note = work / "made_from.json"
    was = json.loads(note.read_text()) if note.is_file() else {}
    now = {f.stem: hashlib.sha256(f.read_bytes()).hexdigest() for f in (work / "pictures").glob("*.npz")}
    for f in [f for kind in ("*.ply", "*.json") for f in (work / "bodies").glob(kind)]:
        picture = re.sub(r"_s\d+$", "", f.stem)
        if picture not in now or was.get(picture) != now[picture] or f.suffix == ".json" and not _is_json(f):
            f.unlink()
    _whole(note, json.dumps(now).encode())


@contextlib.contextmanager
def _stoppable():
    """A polite kill, or a connection that ends, stops the pass as Ctrl+C does: the network's process and the half files go with it."""
    def stop(*_):
        for s in mine:                  # `timeout` sends two: the second must not break into the clearing up
            signal.signal(s, signal.SIG_IGN)
        raise Stopped
    mine = [s for s in (signal.SIGTERM, signal.SIGHUP) if signal.getsignal(s) is signal.SIG_DFL] \
        if threading.current_thread() is threading.main_thread() else []
    for s in mine:
        signal.signal(s, stop)
    try:
        yield
    finally:
        for s in mine:
            signal.signal(s, signal.SIG_DFL)


def _whole(path, data):
    """data as the file path, whole or not at all."""
    part = Path(f"{path}.{os.getpid()}.part")
    try:
        with open(part, "wb") as f:
            f.write(data)
            f.flush()
            os.fsync(f.fileno())
        os.replace(part, path)
    finally:
        part.unlink(missing_ok=True)


def _in_place(a):
    return a.out is None or (a.out.exists() and a.out.samefile(a.scan))


def _nothing(a, first, said, why):
    if not _in_place(a):
        _whole(a.out, first)
        said.update(out=str(a.out), written=True)
        return f"{why}: {a.out} is the first scan"
    return f"{why}: the scan stays as it is"


def _write(a, first, scan, choices, said):
    """The new scan is written beside its place and read once more before it takes it."""
    to = a.scan if _in_place(a) else a.out
    part, kept = Path(f"{to}.{os.getpid()}.part"), None
    try:
        scan_file.save(str(part), scan)
        meta = scan_file.load(str(part)).manifest["part_meta"]
        if not all(put.FIELD in meta[n] for n in choices):
            raise ValueError("the new scan doesn't say what the second pass did")
        if to is a.scan:
            if a.scan.read_bytes() != first:
                raise RuntimeError(f"{a.scan} has changed since the second pass began")
            kept = a.scan.with_name(f"{a.scan.stem}.first{a.scan.suffix}")
            _whole(kept, first)
            shutil.copymode(a.scan, part)
        os.replace(part, to)
    except BaseException:
        if kept:
            kept.unlink(missing_ok=True)
        raise
    finally:
        part.unlink(missing_ok=True)
    said.update(out=str(to), first=str(kept) if kept else None, written=True)
