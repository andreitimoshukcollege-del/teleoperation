"""The search for moved things in its own process (live.beside), and what the states do with an answer that comes later."""
import os
import time
from functools import partial
from types import SimpleNamespace

import numpy as np
import pytest

from teleop_recon.live import beside, run
from teleop_recon.live.view import Place
from test_live_state import BOX, CAN, CARD, World, shift, table

TO = shift(0.0, 0.10)
CAN_AT = 3                      # in table()
MISS = "nothing found"


def search(go, i, views, scene, start=None):
    """In the other process: slow (until the file go is there), fails when given a start, and dies with the box; what it was given comes back in why."""
    while not os.path.exists(go):
        time.sleep(0.01)
    if start is not None:
        raise ValueError("a search that fails")
    if i != CAN_AT:
        os._exit(3)
    return Place(TO, 1.0, 0.5, why=f"{sorted(scene.away)} {all(v.ref is not None for v in views)} {float(views[0].depth.sum()):.0f}")


class Later:
    """A Beside whose answers come when the test says so. result: a Place, or MISS."""
    dead = False

    def __init__(self):
        self.asked, self.task, self.result = [], None, None

    def free(self, wait=0):
        return self.task is None

    def ask(self, task, i, views, scene, start):
        self.task = task
        self.asked.append((i, start is None))

    def answer(self, wait=0):
        if self.task is None or self.result is None:
            return None
        r, self.task, self.result = (self.task, None if self.result is MISS else self.result), None, None
        return r


def world():
    w = World()
    w.states.beside = Later()
    w.step()
    return w, w.states.beside


def test_the_process_answers_later_and_lives_through_a_search_that_fails(capfd, tmp_path):
    b = beside.Beside(table(), partial(search, str(tmp_path / "go")))
    try:
        assert b.free(30)
        w = World()
        w.step()
        w.states.beside = b
        w.put(CAN, TO)
        assert w.step(n=6)[CAN] == "unsure" and b.task is not None                # reports go on while it searches
        (tmp_path / "go").touch()
        t0 = time.monotonic()
        while w.step()[CAN] != "moved" and time.monotonic() - t0 < 10:
            time.sleep(0.02)
        assert w.things[CAN].state == "moved"
        w.states.beside = None
        while b.task is not None:                                               # another look, asked in that same step
            b.answer(1)
        for start, good in ((np.eye(4), False), (None, True)):                  # pictures again: what was sent before needn't be
            assert b.free()
            v = _views(w)
            (tmp_path / "go").unlink()                                          # it holds its answer back, however busy the machine is ...
            b.ask("task", CAN_AT, v, w.states.scene, start)
            assert not b.free() and b.answer() is None                          # one at a time
            (tmp_path / "go").touch()                                           # ... until now
            task, q = b.answer(5)
            assert task == "task" and (q is not None) == good
        assert q.why == f"[] True {float(v[0].depth.sum()):.0f}"
        w.states.beside = b
        b.ask("task", 1, _views(w), w.states.scene, None)                       # the process dies
        assert b.answer(5) is None and not b.free() and b.answer() is None
        assert w.step(n=2)[CAN] == "moved"                                      # the reports don't
        assert "no thing is found again" in capfd.readouterr().err
    finally:
        b.close()


def _views(w):
    return [c.v for c in w.states.cams.values()]


def test_it_stays_unsure_until_the_answer_and_the_answer_counts():
    w, b = world()
    w.put(CAN, TO)
    said = [w.step()[CAN] for _ in range(20)]                   # 4 s
    assert said[0] == "there" and set(said[1:]) == {"unsure"} and w.states.sought() == {CAN_AT} and b.asked == [(CAN_AT, True)]        # asked once
    b.result = Place(TO, 1.0, 0.5)
    assert w.step()[CAN] == "unsure" and np.allclose(w.states.found[2].T, TO)
    for _ in range(6):                                          # asked again, and the same (a box beside it may be asked for first: no)
        b.result = Place(TO, 1.0, 0.5) if b.task else None
        w.step()
    assert w.things[CAN].state == "moved" and b.asked.count((CAN_AT, True)) == 2 and w.things[BOX].state == "there"


def test_a_search_that_never_answers_keeps_nothing_for_good():
    w, b = world()
    w.put(CAN, TO)
    said = [w.step()[CAN] for _ in range(60)]
    assert 35 <= said.index("gone") <= 45 and said[-1] == "gone"


def test_one_search_in_vain_is_no_answer_yet():
    """The depth's noise alone can make a miss, however late it comes."""
    w, b = world()
    w.put(CAN, TO)
    said = [w.step()[CAN] for _ in range(15)]
    b.result = MISS
    for _ in range(12):
        said.append(w.step()[CAN])
        if b.task is not None:
            b.result = Place(TO, 1.0, 0.5)
    assert "gone" not in said and said[-1] == "moved", said


def test_no_thing_waits_for_another_that_is_looked_for_again_and_again():
    w, b = world()
    w.take(CAN)
    w.take(CARD)
    w.put(BOX, shift(-0.10, -0.15))
    for k in range(40):
        b.result = MISS if b.task is not None and k % 6 == 0 else None
        w.step()
    asked = [i for i, _ in b.asked]
    assert set(asked[:3]) == set(asked[3:6]) == {1, 2, CAN_AT}, asked


def test_an_answer_about_a_thing_that_came_back_is_dropped():
    w, b = world()
    w.put(CAN, TO)
    w.step(n=3)
    w.put(CAN, np.eye(4))
    assert w.step(n=3)[CAN] == "there"
    b.result = Place(TO, 1.0, 0.5)
    assert w.step()[CAN] == "there" and w.step(n=3)[CAN] == "there"


def test_an_answer_about_where_it_no_longer_is_is_dropped():
    w, b = world()
    w.put(CAN, TO)
    w.step(n=3)
    w.take(CAN)
    w.step(n=2)
    b.result = Place(TO, 1.0, 0.5)
    assert w.step()[CAN] == "gone" and w.step(n=2)[CAN] == "gone"


def test_a_step_found_twice_beside_the_loop_is_a_move():
    w, b = world()
    T = shift(0.012, 0.0)
    w.put(BOX, T)
    said = []
    for _ in range(25):
        if b.task is not None:
            b.result = Place(T, 1.0, 0.5)
        said.append(w.step()[BOX])
        if said[-1] == "moved":
            break
    assert said[-1] == "moved" and len(b.asked) == 2


@pytest.mark.parametrize("work, left", [(0.0, 10), (0.12, 5)])
def test_pictures_come_when_they_came_and_late_ones_are_dropped(work, left):
    pairs = ([SimpleNamespace(t=5.0 + 0.04 * k)] for k in range(10))
    t0, got = time.monotonic(), []
    for p in run.due(pairs):
        got.append(p[0].t)
        time.sleep(work)
    assert got[0] == 5.0 and got[-1] == pytest.approx(5.36) and got == sorted(got)      # the last one always
    assert len(got) == 10 if left == 10 else len(got) <= left
    assert time.monotonic() - t0 > 0.35


@pytest.mark.parametrize("every", [0.2, 3.0])
def test_with_slow_pictures_a_missing_thing_is_looked_for_before_one_that_made_a_step(every):
    """One search for each picture: others that always had something to ask left a thing that stood free again without its look until it was told gone."""
    w, b = world()
    w.every = every
    w.put(BOX, shift(0.012, 0.0))
    w.put(CAN, shift(0.0, 0.012))
    for _ in range(6 if every > 1 else 25):
        b.result = MISS if b.task is not None else None
        w.step()
    assert {i for i, _ in b.asked} == {1, CAN_AT}
    w.put(CARD, shift(-0.25, -0.15))
    while b.asked[-1][0] != 2:
        b.result = MISS if b.task is not None else None
        w.step()
    n = len(b.asked)
    for _ in range(3 if every > 1 else 15):
        b.result = MISS if b.task is not None else None
        w.step()
    asked = [i for i, _ in b.asked[n:]]
    if every > 1:
        assert asked.index(2) == 1, asked                       # not at once again: another has its look in between
    else:
        assert {1, CAN_AT} <= set(asked), asked
