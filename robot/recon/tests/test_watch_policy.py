"""The scene watch's re-scan policy (watch_policy): countdown, its cancel paths, the heartbeat, D4's sha rule, D6's parts
cap, new place, the pauses and the cooldown. Pure: the clock is the test's."""
from dataclasses import dataclass, field
from typing import Dict, List

import numpy as np

from teleop_recon.watch_policy import ArmIdle, Policy, PolicyConfig, RobotHostView, Tick, EX_TEMPFAIL

SHA = "ab" * 32


@dataclass
class V:                      # a watch_detect.Verdict's fields the policy reads
    state: str = "unchanged"
    changed_parts: List[int] = field(default_factory=list)
    text: str = ""
    score: float = 0.0
    camera_moved: str = ""
    scan_checked: bool = True


def rh(auto=True, pipeline="delivered", age=0.5, offer=SHA):
    return RobotHostView(age_s=age, auto_rescan=auto, offer_sha256=offer, pipeline_state=pipeline)


CHANGED = V("changed", [3], "box 3 moved", 0.2)


class Sim:
    """Ticks the policy at 2 Hz; returns every decision."""

    def __init__(self, cfg=None):
        self.cfg = cfg or PolicyConfig()
        self.p = Policy(self.cfg)
        self.t = 0.0
        self.out = []

    def run(self, seconds, verdict, robothost=None, idle=60.0, dt=0.5, **kw):
        for _ in range(int(round(seconds / dt))):
            idle_s = idle(self.t) if callable(idle) else idle
            d = self.p.tick(Tick(self.t, verdict, SHA, robothost, idle_s, **kw))
            self.out.append((self.t, d))
            self.t += dt
        return [d for _, d in self.out]

    def triggers(self):
        return [(t, d.trigger) for t, d in self.out if d.trigger]

    def last_doc(self):
        return [d.write for _, d in self.out if d.write][-1]


def test_auto_rescan_after_persist_idle_and_countdown():
    s = Sim()
    s.run(30, CHANGED, rh())
    tr = s.triggers()
    assert len(tr) == 1
    t, why = tr[0]
    # persisted 10 s (from t=0), then 5 s of countdown
    assert abs(t - (s.cfg.persist_s + s.cfg.countdown_s)) < 0.01
    assert why.startswith("scene changed: box 3 moved") and len(why) <= 62
    # the countdown was written while it ran, counting down
    cds = [d.write["auto_rescan_in_s"] for _, d in s.out if d.write and "auto_rescan_in_s" in d.write]
    assert cds and cds[0] == 5 and min(cds) <= 1 and cds == sorted(cds, reverse=True)


def test_countdown_waits_for_the_arm_to_be_idle():
    s = Sim()
    s.run(32, CHANGED, rh(), idle=lambda t: max(t - 20.0, 0.0))   # the arm stops at t=20
    (t, _), = s.triggers()
    assert abs(t - (20 + s.cfg.idle_s + s.cfg.countdown_s)) < 0.01


def test_countdown_cancelled_by_arm_motion():
    s = Sim()
    s.run(12, CHANGED, rh())                                       # countdown started at 10
    assert s.p.countdown_end is not None
    s.run(1, CHANGED, rh(), idle=0.0)                              # the arm moves
    assert s.p.countdown_end is None and s.p.cancelled[-1][1] == "the arm moved"
    assert not s.triggers()
    s.run(4, CHANGED, rh(), idle=lambda t: t - 13.0)               # idle again from t=13
    assert not s.triggers()                                        # not idle 5 s yet
    s.run(10, CHANGED, rh(), idle=lambda t: t - 13.0)
    (t, _), = s.triggers()
    assert abs(t - (13 + 5 + 5)) < 0.01


def test_countdown_cancelled_by_auto_off():
    s = Sim()
    s.run(12, CHANGED, rh())
    d = s.run(0.5, CHANGED, rh(auto=False))[-1]
    assert s.p.cancelled[-1][1] == "auto re-scan turned off"
    assert d.write is not None and "auto_rescan_in_s" not in d.write and d.write["watch_auto"] is False
    s.run(30, CHANGED, rh(auto=False))
    assert not s.triggers()


def test_countdown_cancelled_by_stale_robothost_and_by_the_change_going():
    s = Sim()
    s.run(12, CHANGED, rh())
    s.run(0.5, CHANGED, rh(age=6.0))
    assert s.p.cancelled[-1][1] == "robothost.json is stale"
    s = Sim()
    s.run(12, CHANGED, rh())
    s.run(0.5, V("unchanged"), rh())
    assert s.p.cancelled[-1][1] == "the change went away"
    assert not s.triggers()


def test_auto_is_off_without_robothost_and_by_the_local_switch():
    s = Sim()
    s.run(40, CHANGED, None)
    assert not s.triggers()
    s = Sim()
    s.run(40, CHANGED, rh(), auto_local=False)
    assert not s.triggers()


def test_no_auto_without_joints():
    s = Sim()
    s.run(40, CHANGED, rh(), idle=None)
    assert not s.triggers()


def test_cooldown_and_pause_after_a_run():
    s = Sim()
    s.run(15.5, CHANGED, rh())
    (t0, _), = s.triggers()
    assert s.p.tick(Tick(s.t, CHANGED, SHA, rh(), 60)).state == "rescanning"
    s.t += 0.5
    s.p.on_trigger_done(s.t, 0)
    s.run(4, CHANGED, rh())
    assert all(d.state == "paused" for _, d in s.out[-8:])         # after_run_s
    s.run(60, CHANGED, rh())                                       # still changed (same scan): cooldown holds
    assert len(s.triggers()) == 1
    s.run(s.cfg.cooldown_s, CHANGED, rh())
    assert len(s.triggers()) == 2 and s.triggers()[1][0] - t0 >= s.cfg.cooldown_s


def test_pause_on_pipeline_states():
    for st in ("scanning", "copying", "calibrating", "building", "delivering"):
        s = Sim()
        d = s.run(30, CHANGED, rh(pipeline=st))
        assert not s.triggers() and d[-1].state == "paused"
        assert s.last_doc()["changed"] is False                    # no evidence while the Femtos are stopped
        d = s.run(4.5, CHANGED, rh(pipeline="delivered"))          # after_run_s after the run
        assert d[-1].state == "paused"
        s.run(1, CHANGED, rh(pipeline="delivered"))
        assert s.p.state != "paused"


def test_busy_exit_75_waits_for_the_pipeline():
    s = Sim()
    s.run(15.5, CHANGED, rh())
    assert len(s.triggers()) == 1
    s.p.on_trigger_done(s.t, EX_TEMPFAIL)
    s.run(20, CHANGED, rh(pipeline="building"))
    assert s.p.state == "paused"
    s.run(3, CHANGED, rh(pipeline="delivered"))
    assert s.p.state == "paused"                                   # after_run_s
    s.run(3, CHANGED, rh(pipeline="delivered"))
    assert s.p.state in ("changed", "countdown")
    assert len(s.triggers()) == 1                                  # the cooldown counts from the busy trigger


def test_heartbeat_rewrites_at_least_every_4_s():
    s = Sim()
    s.run(60, V("unchanged"), rh())
    ts = [t for t, d in s.out if d.write]
    gaps = np.diff(ts)
    assert len(ts) >= 14 and gaps.max() <= s.cfg.heartbeat_s + 1e-9 and gaps.max() <= 5.0


def test_d4_no_sha_until_checked_then_the_answer_for_that_sha():
    s = Sim()
    s.run(2, V("starting", scan_checked=False), rh())
    doc = s.last_doc()
    assert doc["scan_sha256"] == "" and doc["changed"] is False
    s.run(0.5, V("unchanged"), rh())
    doc = s.last_doc()
    assert doc["scan_sha256"] == SHA and doc["changed"] is False
    s.run(0.5, CHANGED, rh())
    doc = s.last_doc()
    assert doc["scan_sha256"] == SHA and doc["changed"] is True and doc["changed_parts"] == [3]


def test_d6_parts_capped_at_four_and_text_clipped():
    s = Sim()
    s.run(0.5, V("changed", [1, 2, 3, 4, 5, 6], "x" * 100, 0.3), rh(auto=False))
    doc = s.last_doc()
    assert doc["changed_parts"] == [1, 2, 3, 4] and len(doc["text"]) <= 62


def test_new_place_never_triggers():
    s = Sim()
    s.run(60, V("new_place", text="the views don't match the scan: a new place, scan needed", score=1.0), rh())
    assert not s.triggers()
    doc = s.last_doc()
    assert doc["new_place"] is True and doc["changed"] is False and s.p.state == "new_place"


def test_a_scan_not_offered_does_not_trigger():
    s = Sim()
    s.run(40, CHANGED, rh(offer="cd" * 32))
    assert not s.triggers()


def test_new_scan_cancels_the_countdown():
    s = Sim()
    s.run(12, CHANGED, rh())
    s.p.on_new_scan()
    assert s.p.countdown_end is None and s.p.cancelled[-1][1] == "a new scan was offered"


def test_arm_idle_tracker():
    a = ArmIdle()
    assert a.idle_for(0) is None
    q = np.zeros(6)
    a.feed(0.0, q)
    a.feed(3.0, q + np.radians(0.4))          # within 0.5 deg of where it settled
    assert abs(a.idle_for(3.0) - 3.0) < 1e-9
    a.feed(4.0, q + np.radians(0.6))          # moved
    assert a.idle_for(4.0) == 0.0
    a.feed(9.0, q + np.radians(0.6))
    assert abs(a.idle_for(9.0) - 5.0) < 1e-9
    assert a.idle_for(12.0) is None           # no reading for over 2 s: unknown


def test_robothost_view_from_doc():
    assert RobotHostView.from_doc({"v": 2}, 0.1) is None
    assert RobotHostView.from_doc(None, 0.1) is None
    v = RobotHostView.from_doc({"v": 1, "auto_rescan": True, "offer_sha256": SHA, "pipeline_state": "building"}, 1.2)
    assert v.auto_rescan and v.offer_sha256 == SHA and v.pipeline_state == "building" and v.age_s == 1.2
