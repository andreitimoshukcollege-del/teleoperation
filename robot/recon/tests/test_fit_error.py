"""A fit that raises (a torch or compile error, not a data reason) still keeps a measured mesh, but never silently: a
WARNING line with the traceback in the log, the error in the object's `why`, and a line in the build's warnings (the
manifest's scores.warnings, the summary). Seen when two threads compiled at once: the teal box became its hull and the
build exited 0 with nothing to show for it."""
import datetime
import json
from types import SimpleNamespace

import numpy as np

from teleop_recon import build, heldout, hull


def _build(lines):
    b = object.__new__(build.Build)
    pv = SimpleNamespace(group="left", name="left plate")
    seed = SimpleNamespace(id=2, P=np.zeros((5, 3)), core=np.ones(5, bool), platform=True)      # so no solids are tried
    b.seeds, b.seed, b.mode, b.log, b.warnings = [seed], 0, "fixed", lines.append, []
    b.fit_last = lambda *a: None         # the last try for a raw surface: test_lasttry.py
    b.fit_inputs = lambda s: ([(pv, None, None), (pv, None, None)],
                              [(None, None, np.ones((1, 1), bool), np.ones((1, 1), bool))], np.eye(4))
    b.measured_mesh = lambda s: (np.zeros((3, 3)), np.zeros((1, 3), int))
    b.depth_judge = lambda s: (lambda alts: {})
    return b


def test_a_fit_that_raises_keeps_its_hull_and_says_so(monkeypatch):
    monkeypatch.setattr(hull, "carve", lambda *a, **k: (np.zeros((3, 3)), np.zeros((1, 3), int)))
    monkeypatch.setattr(build.depthcheck, "choose", lambda accepted, scores, **k: ("hull",))

    def boom(*a, **k):
        raise RuntimeError("Detected that you are using FX to symbolically trace a dynamo-optimized function")
    monkeypatch.setattr(heldout, "fit_and_test", boom)
    lines = []
    b = _build(lines)
    b.fit()
    r = b.results[2]
    assert r["keep"] == "hull" and r["accepted"] is False
    assert r["why"] == "fit error: RuntimeError: Detected that you are using FX to symbolically trace a " \
                       "dynamo-optimized function; kept hull"
    assert b.warnings == ["[object_2] " + r["why"]]
    assert any(str(x).startswith("WARNING [object_2] fit error: RuntimeError") for x in lines)
    assert any("Traceback" in str(x) and "boom" in str(x) for x in lines)


def test_a_clean_fit_adds_no_warning(monkeypatch):
    monkeypatch.setattr(hull, "carve", lambda *a, **k: None)
    monkeypatch.setattr(heldout, "fit_and_test", lambda *a, **k: dict(res={}, accepted=True, keep="shape"))
    monkeypatch.setattr(build, "describe", lambda res: "box")
    lines = []
    b = _build(lines)
    b.fit()
    assert b.warnings == [] and b.results[2]["keep"] == "shape"
    assert not any("WARNING" in str(x) for x in lines)


def test_a_hull_that_raises_is_a_warning_too(monkeypatch):
    def boom(*a, **k):
        raise ValueError("bad carve")
    monkeypatch.setattr(hull, "carve", boom)
    monkeypatch.setattr(heldout, "fit_and_test", lambda *a, **k: dict(res={}, accepted=True, keep="shape"))
    monkeypatch.setattr(build, "describe", lambda res: "box")
    lines = []
    b = _build(lines)
    b.fit()
    assert b.warnings == ["[object_2] hull error: ValueError: bad carve; no hull"]


def test_a_gpu_error_in_a_fit_fails_the_build_never_a_hull(monkeypatch):
    """Out of GPU memory (someone else's job on the shared GPU) or a CUDA error is not the object's fault: no hull
    and exit 0, but the build fails (exit 75 for memory: GPU busy)."""
    import pytest
    import torch
    monkeypatch.setattr(hull, "carve", lambda *a, **k: (np.zeros((3, 3)), np.zeros((1, 3), int)))
    for ex in (torch.OutOfMemoryError("CUDA out of memory. Tried to allocate 2.00 GiB"),
               RuntimeError("CUDA error: an illegal memory access was encountered")):
        def boom(*a, **k):
            raise ex
        monkeypatch.setattr(heldout, "fit_and_test", boom)
        b = _build([])
        with pytest.raises(type(ex)):
            b.fit()


def test_a_gpu_error_in_a_hull_fails_the_build(monkeypatch):
    import pytest
    import torch

    def boom(*a, **k):
        raise torch.OutOfMemoryError("CUDA out of memory")
    monkeypatch.setattr(hull, "carve", boom)
    monkeypatch.setattr(heldout, "fit_and_test", lambda *a, **k: dict(res={}, accepted=True, keep="shape"))
    with pytest.raises(torch.OutOfMemoryError):
        _build([]).fit()


def test_gpu_error_tells_memory_cuda_and_ordinary_errors_apart():
    import torch
    from teleop_recon.device import gpu_error
    assert gpu_error(torch.OutOfMemoryError("x")) == "oom"
    assert gpu_error(RuntimeError("CUDA error: out of memory")) == "oom"
    assert gpu_error(RuntimeError("CUDA error: device-side assert triggered")) == "cuda"
    assert gpu_error(RuntimeError("CUBLAS_STATUS_EXECUTION_FAILED when calling cublasSgemm")) == "cuda"
    assert gpu_error(RuntimeError("Detected that you are using FX to symbolically trace")) is None
    assert gpu_error(ValueError("CUDA error")) is None
    assert gpu_error(RuntimeError("Cuda error: 2[cudaMalloc(&m_gpuPtr, bytes);]")) == "oom"        # nvdiffrast's own texts
    assert gpu_error(RuntimeError("Cuda error: 700[cudaStreamSynchronize(stream);]")) == "cuda"
    assert gpu_error(RuntimeError("cuFFT error: CUFFT_ALLOC_FAILED")) == "oom"
    assert gpu_error(RuntimeError("cusolver error: 7, when calling `cusolverDnCreate(handle)`")) == "cuda"
    assert gpu_error(torch.AcceleratorError("CUDA error: out of memory")) == "oom"
    assert gpu_error(RuntimeError('NVML_SUCCESS == DriverAPI::get()->nvmlInit_v2_() INTERNAL ASSERT FAILED at '     # a full card too
                                  '"/pytorch/c10/cuda/CUDACachingAllocator.cpp":1135, please report a bug to PyTorch. ')) == "oom"
    assert gpu_error(torch.AcceleratorError("CUDA error: an illegal memory access was encountered")) == "cuda"


def test_a_build_out_of_gpu_memory_exits_75_and_writes_nothing(monkeypatch, capsys, tmp_path):
    import torch
    from teleop_recon import build_cli

    class Oom:
        def __init__(self, *a, **k):
            pass

        def run(self):
            raise torch.OutOfMemoryError("CUDA out of memory. Tried to allocate 2.00 GiB")
    monkeypatch.setattr(build, "Build", Oom)
    out = tmp_path / "x.tscan"
    code = build_cli.main(["build", "--recording", str(tmp_path), "--calib", str(tmp_path / "c.json"),
                           "--out", str(out)])
    assert code == build_cli.EXIT_GPU_BUSY == 75 and not out.exists()
    assert "the GPU ran out of memory during the build" in capsys.readouterr().err


def test_any_other_build_error_still_raises(monkeypatch, tmp_path):
    import pytest
    from teleop_recon import build_cli

    class Bad:
        def __init__(self, *a, **k):
            pass

        def run(self):
            raise ValueError("bad recording")
    monkeypatch.setattr(build, "Build", Bad)
    with pytest.raises(ValueError):
        build_cli.main(["build", "--recording", str(tmp_path), "--calib", "c.json", "--out", str(tmp_path / "x")])


def test_a_skipped_step_is_in_the_builds_summary(monkeypatch, tmp_path):
    """run() with every stage empty but objects(), where a step the scan can do without raises (Build._optional)."""
    lines = []
    b = _build(lines)
    b.masks, b.stacks, b.plate, b.keys, b.wires, b.debug, b.T = {}, [], {}, [], False, str(tmp_path), build.Timer(lines.append)
    b.calib_path = b.rig = b.registration = b.tubes = b.scan_id = b.environment = b.fmt = b.out = None
    b.scores, b.built = {}, datetime.datetime.now()
    for name in "load arm_frames arm_begin plates pair register fuse keyframes mesh arm_fix give_wires fit texture parts_geometry " \
                "name_parts joints manifest captured_utc_ms".split():
        monkeypatch.setattr(b, name, lambda *a: [], raising=False)
    monkeypatch.setattr(b, "split_stacks", lambda: 1 / 0, raising=False)
    monkeypatch.setattr(b, "objects", lambda: b._optional("stacks", b.split_stacks), raising=False)
    monkeypatch.setattr(build, "Ahead", lambda: SimpleNamespace(encode=lambda x: None))
    monkeypatch.setattr(build.calib_io, "used_dict", lambda *a: {})
    monkeypatch.setattr(build.export, "write", lambda *a, **k: ("glb", 0))
    b.run()
    text = "[stacks] ZeroDivisionError: division by zero; the scan goes on as before this step"
    assert json.load(open(tmp_path / "build_summary.json"))["warnings"] == [text] and "WARNING " + text in lines
