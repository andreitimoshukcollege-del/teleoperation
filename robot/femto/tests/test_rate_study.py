"""The depth-rate study (robot/femto/rate-study.sh, rate_study_analysis.py): the refusal without confirm=parked, the
capture-health summary over a synthetic recording, and the decision rule over a synthetic grid report. No robot, no
recon library."""
import json
import os
import subprocess

import rate_study_analysis as rsa

HERE = os.path.dirname(os.path.abspath(__file__))
FEMTO = os.path.dirname(HERE)


def test_refuses_without_parked(tmp_path):
    for confirm in ("", "yes", "Parked"):
        p = subprocess.run(["bash", os.path.join(FEMTO, "rate-study.sh"), "192.0.2.1", confirm],
                           capture_output=True, text=True, cwd=tmp_path, timeout=20)
        assert p.returncode == 2, p.stderr
        assert "confirm=parked" in p.stderr
    p = subprocess.run(["bash", os.path.join(FEMTO, "rate-study.sh"), "192.0.2.1", "parked", "24", "5 12"],
                       capture_output=True, text=True, cwd=tmp_path, timeout=20)
    assert p.returncode == 2 and "5, 15, 25 or 30" in p.stderr


def test_scripts_parse():
    for s in ("rate-study.sh", "rate-study-monitor.sh"):
        assert subprocess.run(["bash", "-n", os.path.join(FEMTO, s)]).returncode == 0


def _recording(root, fps=30, gap_at=None, drops=0, kernel_after=False):
    d = root / "20261218T000000Z-rs-1-f30"
    period = int(1e6 / fps)
    cams = {}
    for cam in ("left", "right"):
        (d / cam).mkdir(parents=True)
        t, rows = 1_000_000, []
        for i in range(60):
            rows.append(f"{i},{i + 1},{t},0,0,0,0,524288,depth/{i:06d}.png,")
            t += period * (3 if gap_at == i and cam == "left" else 1)
        (d / cam / "index_depth.csv").write_text(
            "seq,sdk_index,device_ts_us,system_ts_us,global_ts_us,host_mono_ns,host_realtime_ns,bytes,file,note\n"
            + "\n".join(rows) + "\n")
        cams[cam] = dict(temperature_first=dict(cpu=40), temperature_last=dict(cpu=44),
                         streams=dict(depth=dict(delivered=60, written=60, queue_drops=drops if cam == "right" else 0,
                                                 index_gaps=0, missed_frames=0),
                                      color=dict(written=60, queue_drops=0, index_gaps=0)))
    (d / "summary.json").write_text(json.dumps(dict(fps=fps, depth_mode="wfov_binned", stopped_early=False,
                                                    writer_failures=0, writer_max_queue=2, cameras=cams)))
    (d / "cpu.log").write_text("t_s,cpu_busy_pct,recorder_cpu_pct_one_core,disk_write_mb_s,free_gb,load1\n"
                               "5,40.0,120.0,10.5,6.1,2.0\n10,60.0,140.0,11.5,6.0,2.5\n")
    m = d / "monitor"
    m.mkdir()
    (m / "monitor.log").write_text("monitor started 2026-12-18T00:00:10Z, tegrastats: /usr/bin/tegrastats\n")
    (m / "tegrastats.log").write_text(
        "12-18-2026 00:00:11 RAM 2345/7620MB (lfb 3x4MB) SWAP 0/3810MB CPU [40%@1510,60%@1510,20%@1510,30%@1510] "
        "EMC_FREQ 0% GR3D_FREQ 0% cpu@45.5C soc2@44.1C tj@46.2C VDD_IN 5200mW/5200mW\n"
        "12-18-2026 00:00:12 RAM 2400/7620MB CPU [50%@1510,70%@1510,20%@1510,30%@1510] cpu@47.0C tj@48.5C "
        "VDD_IN 5600mW/5300mW\n")
    lines = ["2026-12-17T23:59:00,000000+00:00 usb 1-1.4.3: reset high-speed USB device number 7",   # before: ignored
             "2026-12-18T00:00:20,000000+00:00 random unrelated line"]
    if kernel_after:
        lines.append("2026-12-18T00:00:21,500000+00:00 usb 1-1.4.2: USB disconnect, device number 8")
    (m / "dmesg.log").write_text("\n".join(lines) + "\n")
    (m / "free.log").write_text("2026-12-18T00:00:10Z\n               total        used        free      shared  "
                                "buff/cache   available\nMem:            7620        2345        3000          10"
                                "        2000        5100\nMem:            7620        2400        2900          10"
                                "        2000        4900\n")
    (m / "top.log").write_text("top - 00:00:12 up 1 day\n    PID USER      PR  NI    VIRT    RES    SHR S  %CPU  %MEM"
                               "     TIME+ COMMAND\n   1234 root      20   0  900000  80000  10000 S 135.0   1.0"
                               "   0:10.00 femto_record_v1\n   1234 root      20   0  900000  80000  10000 S 150.5"
                               "   1.0   0:12.00 femto_record_v1\n")
    (m / "pull.txt").write_text("femto-record rc=0; monitor pulled in 0.42 s\n")
    return d


def test_health_clean(tmp_path):
    h = rsa.recording_health(str(_recording(tmp_path)), 30)
    assert h["ok"], h["issues"]
    assert h["cameras"]["left"]["achieved_fps"] == 30.0 and h["cameras"]["left"]["stamp_gaps"] == 0
    assert h["cpu_log"]["busy_max"] == 60.0 and h["cpu_log"]["recorder_mean"] == 130.0
    assert h["tegrastats"]["temps_c"]["tj"]["max"] == 48.5 and h["tegrastats"]["cpu_core_max_pct"] == 70
    assert h["tegrastats"]["ram_used_max_mb"] == 2400 and h["tegrastats"]["vdd_in_max_mw"] == 5600
    assert h["dmesg"] == dict(lines=1, matching=0, first=[])        # the pre-start reset line is not this run's
    assert h["free"]["available_min_mb"] == 4900
    assert h["top"]["recorder_max_pct"] == 150.5
    assert "0.42 s" in h["monitor_pull"]
    assert "| yes |" in rsa.summary_markdown([h])


def test_health_flags_problems(tmp_path):
    h = rsa.recording_health(str(_recording(tmp_path, gap_at=10, drops=3, kernel_after=True)), 30)
    assert not h["ok"]
    joined = "; ".join(h["issues"])
    assert "left: stamp_gaps 1" in joined and "right: depth_queue_drops 3" in joined and "kernel lines" in joined
    assert h["cameras"]["left"]["max_interval_ms"] == 100.0


def test_read_list(tmp_path):
    p = tmp_path / "l.txt"
    p.write_text("5 recordings/depth/a\n30 MISSING rs-3-f30\n15 recordings/depth/b\n")
    assert rsa.read_list(str(p)) == [(5.0, "recordings/depth/a"), (15.0, "recordings/depth/b")]


def test_cells():
    assert rsa.cell_span_s("n60", 30) == 2.0
    assert rsa.cell_span_s("n30s2", 30) == 1.967
    assert rsa.cell_span_s("n70", 5) == 14.0
    assert rsa.fits("n50s2", 99) and not rsa.fits("n50s2", 98)
    assert rsa.parse_result_name("f30r2-n60s2-a") == (30.0, 2, "n60s2", "a")
    assert rsa.parse_result_name("ref") is None and rsa.parse_result_name("ctl1") is None


def _rep(entries):
    return {n: dict(judge=dict(ok=ok, fails=[] if ok else ["x"])) for n, ok in entries.items()}


def test_decide():
    rep = _rep({"ref": True, "ctl1": True,
                "f5r0-n70-a": True, "f5r0-n70-b": True, "f5r0-n30-a": False, "f5r0-n30-b": True,
                "f30r1-n60-a": True, "f30r1-n60-b": True, "f30r1-n30-a": True, "f30r1-n30-b": False,
                "f15r2-n30-a": True, "f15r2-n30-b": True})
    d = rsa.decide(rep, {0: True, 1: True, 2: True})
    # 30 fps n60 spans 2.0 s, 15 fps n30 spans 2.0 s too: the tie goes to the lower rate
    assert d["verdict"] == "decided" and d["depth_fps"] == 15 and d["frames"] == 30 and d["stride"] == 1
    assert d["best_per_rate"]["5"]["spec"] == "n70" and d["best_per_rate"]["30"]["spec"] == "n60"
    d = rsa.decide(rep, {0: True, 1: True, 2: False})                 # 15 fps unhealthy: 30 fps wins
    assert d["depth_fps"] == 30 and d["frames"] == 60
    rep["ctl1"]["judge"]["ok"] = False
    assert rsa.decide(rep, {0: True, 1: True, 2: True})["verdict"] == "inconclusive"
    assert rsa.decide(_rep({"ref": True, "ctl1": True, "f30r1-n60-a": False}), {1: True})["verdict"] == "inconclusive"


def test_motion_floor():
    quiet = [dict(mean_mm=None, changed_frac=None)] + [dict(mean_mm=2.0, changed_frac=0.002)] * 30
    m = rsa.motion_floor({"left": quiet, "right": quiet}, ring=20)
    assert m["ok"] and m["cameras"]["left"]["pairs"] == 30 and m["cameras"]["left"]["false_moves"] == 0
    assert m["cameras"]["left"]["ring_windows_broken"] == "0/11"
    close = quiet[:-1] + [dict(mean_mm=2.5, changed_frac=0.002)]        # 2.5 * 1.25 > 3.0: margin lost, no false move
    m = rsa.motion_floor({"left": close}, ring=20)
    assert not m["ok"] and m["cameras"]["left"]["false_moves"] == 0
    noisy = quiet[:10] + [dict(mean_mm=2.0, changed_frac=0.006)] + quiet[11:]
    m = rsa.motion_floor({"left": noisy}, ring=20)
    assert m["cameras"]["left"]["false_moves"] == 1 and m["cameras"]["left"]["ring_windows_broken"] == "10/11"
