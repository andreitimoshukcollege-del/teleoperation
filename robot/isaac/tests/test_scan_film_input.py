"""What the film player is given of a run: RobotHost's own datagrams, the last look at the real table (0x98) among them, with the second each came."""

import base64
import json
import os
import sys

import pytest

import scan_film_input as film

HERE = os.path.dirname(os.path.abspath(__file__))
S = 1_000_000_000


@pytest.fixture
def folder(tmp_path):
    (tmp_path / "robothost.jlog").write_text(
        f"WO|0|{5 * S}|x|1:0:0:0:1:0:0:0\nRI|{5 * S}|" + ";".join(f"{m}:1:500" for m in (1, 2, 3, 4, 5, 10)) + f"\nWO|0|{9 * S}|x|1:0:0:0:1:0:0:0\n")
    return tmp_path


def golden():
    with open(os.path.join(HERE, "../../recon/golden/last-look-v1.json"), encoding="utf-8") as f:
        return [bytes.fromhex(m["hex"]) for m in json.load(f)["messages"]]


def rx(at, data):
    return f"{at}|rx|{base64.b64encode(data).decode()}\n"


def test_the_last_looks_of_the_run_are_there_with_their_times(folder):
    looks = golden()
    assert len(looks) > 1
    lines = [rx(5 * S + S // 10, b"\x87status"), rx(5 * S + S // 5, b"\x86frame")]
    lines += [rx(6 * S + i * S // 5, m) for i, m in enumerate(looks)] + [f"{7 * S}|motion|1\n", rx(8 * S, b"\x86frame")]
    (folder / "received.txt").write_text("".join(lines))
    doc = film.session(str(folder))
    got = [(r["t"], base64.b64decode(r["data"])) for r in doc["received"]]
    assert [(t, d) for t, d in got if d[0] == 0x98] == [(pytest.approx(1 + i / 5), m) for i, m in enumerate(looks)]
    assert len(got) == len(looks) + 3 and doc["motion"] == [{"t": 2.0, "on": True}]
    assert (doc["from"], doc["to"]) == (1.0, 3.0)                         # from the first look on, to the last datagram


@pytest.mark.parametrize("missing", [0x86, 0x87, 0x98])
def test_a_run_where_robothost_never_sent_one_of_them_is_refused(folder, missing):
    (folder / "received.txt").write_text("".join(rx(6 * S, bytes([tag, 0])) for tag in (0x86, 0x87, 0x98) if tag != missing))
    with pytest.raises(SystemExit, match=f"0x{missing:02X}"):
        film.session(str(folder))


def test_an_older_session_has_no_datagrams(folder):
    doc = film.session(str(folder))
    assert doc["received"] == [] and doc["from"] == 0.0 and doc["to"] == 4.0


def test_the_robots_session_is_on_the_copys_seconds(folder, tmp_path_factory):
    robot = tmp_path_factory.mktemp("robot")
    pulses = ";".join(f"{m}:1:500" for m in (1, 2, 3, 4, 5, 10))
    (robot / "robothost.jlog").write_text(f"WO|0|{4 * S}|x|1:0.5:0:0:1:0:0:0\nRI|{4 * S}|{pulses}\nRI|{8 * S}|{pulses}\n")
    (folder / "robothost.jlog").write_text((folder / "robothost.jlog").read_text() + f"RI|{9 * S}|{pulses}\n")
    assert "robot" not in film.session(str(folder))
    doc = film.session(str(folder), beside=str(robot))
    assert doc["zero"] == 5 * S
    assert [r["t"] for r in doc["robot"]["arm"]] == [-1.0, 3.0] and [f["t"] for f in doc["robot"]["frames"]] == [-1.0]
    assert doc["to"] == 3.0 and doc["robot"]["received"] == []            # to the last reading of the first arm to end


def test_a_robots_session_of_another_run_is_refused(folder, tmp_path_factory):
    robot = tmp_path_factory.mktemp("robot")
    (robot / "robothost.jlog").write_text(f"WO|0|{900 * S}|x|1:0:0:0:1:0:0:0\nRI|{900 * S}|" + ";".join(f"{m}:1:500" for m in (1, 2, 3, 4, 5, 10)) + "\n")
    with pytest.raises(SystemExit, match="not of one run"):
        film.session(str(folder), beside=str(robot))
