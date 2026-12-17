"""The scene watch's re-scan policy (docs/recon-scan-watch.md): a state machine over the detector's verdicts, the arm's
joints and RobotHost's robothost.json, with the clock passed in (nothing here reads the time or does I/O).

What it decides, every tick:

- **watch.json** (docs/recon-scan-delivery.md section 1, v 1): the document to write, rewritten at least every
  ``heartbeat_s`` (D3: RobotHost shows Watching while the file is under 10 s old). ``changed`` is about the scan whose
  sha256 is in ``scan_sha256``, and that field stays empty until the startup check of that scan has answered (D4).
  ``changed_parts`` holds at most 4 part indices (D6). ``auto_rescan_in_s`` is there only while a countdown runs (D2).
- **an auto re-scan** (D2): once a change has persisted ``persist_s`` and the arm has been idle ``idle_s``, with auto
  re-scan on in robothost.json (RobotHost's own setting, off at every start, changed only by the headset), a countdown
  of ``countdown_s`` starts. Auto turned off, robothost.json going stale, any arm motion, the change going away or a
  pipeline run starting cancels it. At zero the policy asks for ``just recon-rescan auto=watch why="<text>"``; the
  caller runs it and reports its exit code (75: another run holds the lock, so busy). No second auto re-scan starts
  within ``cooldown_s`` of the last.
- **a new place** never triggers anything: it is written as ``new_place`` (RobotHost shows ScanNeeded) and the
  session-start flow (``just recon-scan``, which sweeps the arm) waits for the operator.
- **pauses**: while robothost.json's ``pipeline_state`` is scanning..delivering (the Femto senders stop during a
  scan), while the policy's own re-scan runs, and for ``after_run_s`` after either ends.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional

import numpy as np

BUSY_STATES = ("scanning", "copying", "calibrating", "building", "delivering")
EX_TEMPFAIL = 75
MAX_PARTS = 4
TEXT_MAX = 62


@dataclass
class PolicyConfig:
    persist_s: float = 10.0         # T: a change must have been reported this long ...
    idle_s: float = 5.0             # I: ... and the arm idle this long, before a countdown starts (D2)
    idle_deg: float = 0.5           # the arm is idle while every joint stays within this of where it settled
    joints_stale_s: float = 2.0     # no joint reading for this long: the arm's state is unknown (no auto re-scan)
    countdown_s: float = 5.0        # D2's countdown, shown on the headset as AutoRescanSoon
    cooldown_s: float = 300.0       # at most one auto re-scan per this long
    after_run_s: float = 5.0        # after a pipeline run, wait this long for the Femtos to stream again
    heartbeat_s: float = 4.0        # watch.json rewritten at least this often (D3: at most 5)
    robothost_stale_s: float = 5.0  # robothost.json older than this: RobotHost is not running (auto treated as off)


class ArmIdle:
    """Whether the arm is still: every joint within idle_deg of the reading it settled at. Fed joint readings (radians,
    any order, the same every time) with their times."""

    def __init__(self, cfg: PolicyConfig = None):
        self.cfg = cfg or PolicyConfig()
        self.anchor = None
        self.settled_t = None       # when the arm last moved (or the first reading)
        self.last_t = None

    def feed(self, t, q):
        q = np.asarray(q, float)
        if self.anchor is None or self.anchor.shape != q.shape or \
                np.max(np.abs(np.degrees(q - self.anchor))) > self.cfg.idle_deg:
            self.anchor, self.settled_t = q.copy(), t
        self.last_t = t

    def idle_for(self, now) -> Optional[float]:
        """Seconds the arm has been still, or None when no recent reading says (no observer, RobotHost down)."""
        if self.last_t is None or now - self.last_t > self.cfg.joints_stale_s:
            return None
        return max(now - self.settled_t, 0.0)


@dataclass
class RobotHostView:
    """What the policy reads from robothost.json (None for the whole view when it is missing)."""
    age_s: float
    auto_rescan: bool = False
    offer_sha256: str = ""
    pipeline_state: str = "none"
    state: str = "idle"

    @staticmethod
    def from_doc(doc, age_s):
        if not isinstance(doc, dict) or doc.get("v") != 1 or age_s is None:
            return None
        return RobotHostView(age_s=float(age_s), auto_rescan=bool(doc.get("auto_rescan")),
                             offer_sha256=str(doc.get("offer_sha256") or ""),
                             pipeline_state=str(doc.get("pipeline_state") or "none"), state=str(doc.get("state") or ""))


@dataclass
class Tick:
    """One tick's inputs. verdict: a watch_detect.Verdict (or None before the first frame); scan_sha256: the sha256 of
    the scan the detector compares against (empty without one); cams: per-camera diagnostics for watch.json."""
    now: float
    verdict: object = None
    scan_sha256: str = ""
    robothost: Optional[RobotHostView] = None
    arm_idle_s: Optional[float] = None
    cams: Dict[str, dict] = field(default_factory=dict)
    auto_local: bool = True         # the CLI's --auto off forbids auto re-scans whatever RobotHost says


@dataclass
class Decision:
    write: Optional[dict] = None    # watch.json to write now, or None
    trigger: Optional[str] = None   # start `just recon-rescan auto=watch why=<this>` now
    state: str = "starting"         # starting, watching, changed, countdown, rescanning, paused, new_place
    note: str = ""                  # one line for the log when the state changes


def clip_text(s):
    return "".join(c if 32 <= ord(c) < 127 else "?" for c in (s or ""))[:TEXT_MAX]


class Policy:
    def __init__(self, cfg: PolicyConfig = None, log=None):
        self.cfg = cfg or PolicyConfig()
        self.log = log or (lambda *a: None)
        self.changed_since = None       # first tick of the current run of "changed" verdicts
        self.countdown_end = None
        self.countdown_start = None
        self.running_since = None       # our own re-scan, until on_trigger_done
        self.last_trigger_t = None
        self.busy_until = None          # paused until this time (after a run ends)
        self.wait_pipeline_idle = False # a trigger came back busy (75): wait for the pipeline to finish first
        self.last_doc = None
        self.last_write_t = None
        self.state = "starting"
        self.cancelled = []             # (time, why) of every cancelled countdown, for tests and the log

    # ------------------------------------------------------------------ events from the caller
    def on_trigger_done(self, now, code):
        """The re-scan the policy asked for has exited with code."""
        self.running_since = None
        if code == EX_TEMPFAIL:
            self.log(f"recon-rescan busy (exit {code}): another run holds the lock; waiting for it to finish")
            self.wait_pipeline_idle = True
        elif code != 0:
            self.log(f"recon-rescan failed (exit {code})")
        self.busy_until = now + self.cfg.after_run_s

    def on_new_scan(self):
        """The offered scan changed (a delivery): forget the change and the countdown; the detector starts over."""
        self.changed_since = None
        self._cancel(None, "a new scan was offered")

    # ------------------------------------------------------------------ the tick
    def tick(self, k: Tick) -> Decision:
        cfg, now, v = self.cfg, k.now, k.verdict
        rh = k.robothost if (k.robothost is not None and k.robothost.age_s <= cfg.robothost_stale_s) else None
        pipeline_busy = rh is not None and rh.pipeline_state in BUSY_STATES
        if pipeline_busy:
            self.busy_until = now + cfg.after_run_s
            self.wait_pipeline_idle = False
        elif self.wait_pipeline_idle and rh is None:
            pass                         # RobotHost down: keep waiting, nothing can show the run ended
        elif self.wait_pipeline_idle:
            self.wait_pipeline_idle = False
            self.busy_until = now + cfg.after_run_s
        paused = (pipeline_busy or self.running_since is not None or self.wait_pipeline_idle
                  or (self.busy_until is not None and now < self.busy_until))

        st = getattr(v, "state", "starting") if v is not None else "starting"
        checked = bool(v is not None and getattr(v, "scan_checked", False) and k.scan_sha256)
        changed = st == "changed" and not paused
        if changed:
            self.changed_since = now if self.changed_since is None else self.changed_since
        else:
            self.changed_since = None
        auto_on = bool(k.auto_local and rh is not None and rh.auto_rescan)
        offered = rh is None or not rh.offer_sha256 or rh.offer_sha256 == k.scan_sha256

        trigger = None
        # ---- a countdown that runs: cancel, or fire
        if self.countdown_end is not None:
            why = None
            if paused:
                why = "a pipeline run started"
            elif not auto_on:
                why = "auto re-scan turned off" if rh is not None else "robothost.json is stale"
            elif not changed:
                why = "the change went away"
            elif k.arm_idle_s is None or k.arm_idle_s < now - self.countdown_start:
                why = "the arm moved"
            if why:
                self._cancel(now, why)
            elif now >= self.countdown_end:
                trigger = clip_text("scene changed: " + (getattr(v, "text", "") or "parts moved"))
                self.countdown_end = self.countdown_start = None
                self.running_since = self.last_trigger_t = now
                self.changed_since = None
                self.log(f"auto re-scan: {trigger}")
        # ---- start one
        elif (changed and checked and offered and auto_on and now - self.changed_since >= cfg.persist_s
              and k.arm_idle_s is not None and k.arm_idle_s >= cfg.idle_s
              and (self.last_trigger_t is None or now - self.last_trigger_t >= cfg.cooldown_s)):
            self.countdown_start, self.countdown_end = now, now + cfg.countdown_s
            self.log(f"auto re-scan in {cfg.countdown_s:.0f} s unless the arm moves or auto is turned off")

        # ---- state and the document
        if trigger or self.running_since is not None:
            state = "rescanning"
        elif paused:
            state = "paused"
        elif self.countdown_end is not None:
            state = "countdown"
        elif st == "new_place":
            state = "new_place"
        elif st == "changed":
            state = "changed"
        elif st == "unchanged":
            state = "watching"
        else:
            state = "starting"
        note = ""
        if state != self.state:
            note = f"{self.state} -> {state}"
            self.state = state

        doc = self._doc(k, v, checked, paused, state, auto_on)
        write = None
        if (self.last_doc is None or self._key(doc) != self._key(self.last_doc)
                or now - self.last_write_t >= cfg.heartbeat_s):
            write, self.last_doc, self.last_write_t = doc, doc, now
        return Decision(write=write, trigger=trigger, state=state, note=note)

    # ------------------------------------------------------------------ helpers
    def _cancel(self, now, why):
        if self.countdown_end is not None:
            self.cancelled.append((now, why))
            self.log(f"auto re-scan cancelled: {why}")
        self.countdown_end = self.countdown_start = None

    @staticmethod
    def _key(doc):
        return {k: v for k, v in doc.items() if k != "cams"}

    def _doc(self, k: Tick, v, checked, paused, state, auto_on):
        st = getattr(v, "state", "starting") if v is not None else "starting"
        evidence = checked and not paused
        changed = evidence and st == "changed"
        new_place = (not paused) and st == "new_place"
        parts = list(getattr(v, "changed_parts", []) or [])[:MAX_PARTS] if changed else []
        if changed or new_place:
            text = clip_text(getattr(v, "text", ""))
        elif paused:
            text = "paused: a scan is running"
        elif not checked:
            text = "comparing the views with the scan" if k.scan_sha256 else "no scan to compare with"
        else:
            text = "no change"
        doc = {"v": 1, "changed": bool(changed), "new_place": bool(new_place),
               "scan_sha256": k.scan_sha256 if checked else "",
               "score": round(float(getattr(v, "score", 0.0) or 0.0), 3) if (changed or new_place) else 0.0,
               "text": text, "changed_parts": [int(p) for p in parts]}
        if self.countdown_end is not None:
            doc["auto_rescan_in_s"] = max(int(math.ceil(self.countdown_end - k.now)), 0)
        doc["cams"] = k.cams
        doc["watch_auto"] = bool(auto_on)
        doc["camera_moved"] = (getattr(v, "camera_moved", "") or "") if new_place else ""
        doc["watch_state"] = state
        return doc
