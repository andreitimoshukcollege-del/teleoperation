"""A simulated recording is dated when it is made (scan_sets/writer.py), and the scan's clocks work out the same seconds from it."""
import csv
import json
import os

import numpy as np

import test_scan_sets_files as files
from scan_sets import errors as E
from scan_sets import timeline as TL
from scan_sets.rig import load_rig
from scan_sets.writer import FOLDER, STAMPS, Writer

data = files.data
MADE = 1_900_000_000


def test_a_recording_carries_the_time_it_was_made(data, tmp_path):
    e = E.draw("1220", 3)
    lines, out = files.timeline(data, e), str(tmp_path / "s")
    w = Writer(out, load_rig(), lines, e, root=data, made=MADE)
    for (r, cam), s in lines.items():
        for k in range(len(s.t)):
            w.put_bytes(r, cam, k, b"x")
    w.close()
    newest = 0
    for (r, cam), s in lines.items():
        if "host_realtime_ns" not in s.stamps:
            continue    # the arm's colour lies in the take, dated by its session.json
        body, stream = cam.split("_")
        with open(os.path.join(out, "rec", w.names[r], FOLDER[body], f"index_{stream}.csv"), encoding="utf-8") as f:
            rows = list(csv.DictReader(f))
        now = {c: np.array([int(row[c]) for row in rows]) for c in STAMPS}
        assert (now["host_mono_ns"] == s.stamps["host_mono_ns"]).all()
        assert (np.diff(now["host_realtime_ns"] - s.stamps["host_realtime_ns"]) == 0).all()
        newest = max(newest, now["host_realtime_ns"].max())
        for c in STAMPS[:3]:
            if s.stamps[c].any():
                assert np.abs(TL.file_time(now, c) - TL.file_time(s.stamps, c)).max() < 1e-6, (r, cam, c)
            else:
                assert not now[c].any()
    assert MADE - 1 < newest / 1e9 <= MADE
    with open(os.path.join(out, w.take, "session.json"), encoding="utf-8") as f:
        assert json.load(f)["startedUtc"] == w.started
    assert w.started.startswith("2030-03-17T")
