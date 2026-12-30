"""A full graphics card (nvdiffrast's allocations fail beside torch's) must not cost a scan: the rasteriser starts again with a
new context, and a build that the card failed all the same is repeated once in a new process. No card needed: a stub of nvdiffrast
that behaves as the real one did on the card (a context whose allocation failed gives error 700 from then on)."""
import os
import weakref
from types import SimpleNamespace

import numpy as np
import pytest
import torch

from teleop_recon import build, build_cli, raster, warm
from teleop_recon.device import gpu_error

FULL, BROKEN = "Cuda error: 2[cudaMalloc(&m_gpuPtr, bytes);]", "Cuda error: 700[cudaStreamSynchronize(stream);]"
ARGS = ["--recording", "r", "--calib", "c", "--out", "o"]


class Context:
    bad = False


def stub(monkeypatch, fails, error=FULL):
    """nvdiffrast whose first `fails` rasterize calls raise error; the contexts it was called with, and whether the one
    before was gone by then."""
    calls = []

    def rasterize(ctx, clip, F, size):
        gone = not calls or calls[-1][0]() is None
        calls.append((weakref.ref(ctx), gone))
        if ctx.bad:
            raise RuntimeError(BROKEN)
        if len(calls) <= fails:
            ctx.bad = True
            raise RuntimeError(error)
        return torch.ones((clip.shape[0], *size, 4)), None
    monkeypatch.setattr(raster, "dr", SimpleNamespace(RasterizeCudaContext=Context, rasterize=rasterize,
                                                      interpolate=lambda a, rast, F: (torch.full((*rast.shape[:3], 1), 2.0), None)))
    monkeypatch.setattr(raster._CTX, "ctx", None, raising=False)
    return calls


def render():
    return raster.render(np.eye(3), np.array([[0, 1, 2]]), np.eye(4), np.eye(3), 4, 3)


def test_the_rasteriser_gets_over_a_full_card_with_a_new_context(monkeypatch):
    calls = stub(monkeypatch, 1)
    assert (render()[0] == 2).all() and (render()[0] == 2).all()
    assert len(calls) == 3 and calls[1][1]          # the failed context and its buffers were gone before the second try


def test_a_card_that_stays_full_is_out_of_memory_and_leaves_no_broken_context(monkeypatch):
    calls = stub(monkeypatch, 2)
    with pytest.raises(RuntimeError) as e:
        render()
    assert gpu_error(e.value) == "oom" and len(calls) == 2
    assert (render()[0] == 2).all()                 # a step the scan can do without failed: the next one draws


def test_the_rasteriser_repeats_nothing_after_another_error(monkeypatch):
    calls = stub(monkeypatch, 1, BROKEN)
    with pytest.raises(RuntimeError, match="700"):
        render()
    assert len(calls) == 1


class Exec(Exception):
    pass


def cold(monkeypatch, *errors):
    """Builds that end with these errors in turn (None: a scan), and a new process that is only noted."""
    left, ran = list(errors), []

    class Build:
        def __init__(self, *a, **k):
            pass

        def run(self):
            ran.append("build")
            ex = left.pop(0)
            if ex:
                raise ex
            return dict(out="o", format="v1", bytes=1, recon_scan_build_s=1, stages_s={}, parts=[])

    def execv(path, args):
        ran.append(args[1:])
        raise Exec
    monkeypatch.setattr(build, "Build", Build)
    monkeypatch.setattr(os, "execv", execv)
    monkeypatch.setattr(warm, "wait_gpu", lambda log: ran.append("room") or True)
    monkeypatch.setenv(build_cli.GPU_FAILED, "")    # so that monkeypatch puts back what the build sets
    monkeypatch.delenv(build_cli.GPU_FAILED)
    return ran


@pytest.mark.parametrize("error", [FULL, BROKEN])
def test_a_build_the_card_failed_is_repeated_once_in_a_new_process(monkeypatch, capsys, error):
    ran = cold(monkeypatch, RuntimeError(error), None)
    with pytest.raises(Exec):
        build_cli.build(ARGS)
    assert ran == ["build", ["-m", "teleop_recon", "build", *ARGS]]
    capsys.readouterr()
    assert build_cli.build(ARGS) == 0 and ran[2:] == ["room", "build"]      # what the new process does
    assert capsys.readouterr().out.splitlines()[0] == \
        f"recon: the graphics card failed (RuntimeError: {error}): the build is repeated once in a new process"


def test_a_repeated_build_is_never_repeated_again_and_waits_for_room(monkeypatch):
    ran = cold(monkeypatch, RuntimeError(FULL), RuntimeError(BROKEN))
    monkeypatch.setenv(build_cli.GPU_FAILED, "x")
    assert build_cli.build(ARGS) == build_cli.EXIT_GPU_BUSY
    monkeypatch.setenv(build_cli.GPU_FAILED, "x")
    with pytest.raises(RuntimeError, match="700"):
        build_cli.build(ARGS)
    assert ran == ["room", "build"] * 2
    monkeypatch.setattr(warm, "wait_gpu", lambda log: False)
    monkeypatch.setenv(build_cli.GPU_FAILED, "x")
    assert build_cli.build(ARGS) == build_cli.EXIT_GPU_BUSY and len(ran) == 4       # no room: no build


@pytest.mark.parametrize("error", [ValueError("bad recording"), KeyboardInterrupt()])
def test_an_ordinary_error_and_ctrl_c_are_not_repeated(monkeypatch, error):
    ran = cold(monkeypatch, error)
    with pytest.raises(type(error)):
        build_cli.build(ARGS)
    assert ran == ["build"]
