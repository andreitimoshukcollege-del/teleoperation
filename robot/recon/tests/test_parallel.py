"""The build's worker threads (device.parallel) change no result: the two cameras' tripods give the same numbers on
worker threads as one after another (TELEOP_RECON_SERIAL=1). The object fits stay on one thread: torch.compile from
two threads at once fails ("Detected that you are using FX to symbolically trace a dynamo-optimized function") and the
object falls back to its hull."""
import numpy as np

from teleop_recon import surroundings as su
from test_surroundings import _bench, _no_sam
from synth import TABLE_Z


def test_the_tripods_fit_on_worker_threads_and_change_nothing(monkeypatch):
    out = {}
    for mode in ("", "1"):
        if mode:
            monkeypatch.setenv("TELEOP_RECON_SERIAL", mode)
        else:
            monkeypatch.delenv("TELEOP_RECON_SERIAL", raising=False)
        sp, plates, depth, scan, _ = _bench()
        lines = []
        S = su.Surroundings(sp, plates, depth, scan, floor_h=-0.75, centre=np.array([0.3, 0.0, TABLE_Z - 0.75]),
                            R=2.5, people=su.PeopleMasker(mode="off"), segmenter=_no_sam,
                            log=lambda *a: lines.append(a))
        parts = S.parts()
        out[mode] = (S.info["tripods"], [(p["name"], p["V"].tobytes(), p["tex"].tobytes()) for p in parts], lines)
    assert out[""][0] == out["1"][0]
    assert out[""][1] == out["1"][1]
    assert out[""][2] == out["1"][2]          # the log lines in the same order
