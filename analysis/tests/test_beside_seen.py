import math

import pytest

import beside_seen

HEAD = "kind,line,delay_ms,t_s,events,median_mm,worst_mm\n"


def test_reads_only_the_delay_asked_for_and_leaves_a_gap_where_there_is_no_place(tmp_path):
    f = tmp_path / "seen-curves.csv"
    f.write_text(HEAD + "push,copy-corrected,300.00,0.00,4,5.00,9.00\npush,copy-corrected,300.00,0.05,3,one-world,one-world\n"
                 "push,copy-corrected,100.00,0.00,4,1.00,2.00\npush,copy-corrected,as-recorded,0.00,4,2.00,2.00\n", encoding="utf-8")
    t, mm, n = beside_seen.read(f, 300)[("push", "copy-corrected")]
    assert (t, mm[0], n) == ([0.0, 0.05], 5.0, 4) and math.isnan(mm[1])


def test_a_delay_the_file_does_not_have_is_an_error(tmp_path):
    f = tmp_path / "seen-curves.csv"
    f.write_text(HEAD + "push,copy-corrected,300.00,0.00,4,5.00,9.00\n", encoding="utf-8")
    with pytest.raises(SystemExit):
        beside_seen.read(f, 200)


def test_each_measure_is_read_by_itself(tmp_path):
    f = tmp_path / "seen-curves.csv"
    f.write_text(HEAD.strip() + ",against\npush,copy-corrected,300.00,0.00,4,5.00,9.00,now\npush,copy-corrected,300.00,0.00,4,1.00,2.00,on-arrival\n", encoding="utf-8")
    key = ("push", "copy-corrected")
    assert (beside_seen.read(f, 300)[key][1], beside_seen.read(f, 300, "on-arrival")[key][1]) == ([5.0], [1.0])


def test_the_first_seconds_are_the_nearest_rank_median_of_the_events_at_each_delay(tmp_path):
    f = tmp_path / "seen-events.csv"
    rows = [("lan", "0.00", "4.00"), ("lan", "0.00", "8.00"), ("lan", "300.00", ""), ("lan", "300.00", ""), ("lan", "300.00", "2.00"), ("lan", "as-recorded", "1.00"), ("slow", "0.00", "1.00")]
    f.write_text("network,kind,line,delay_ms,against,first_mean_mm\n" + "".join(f"{n},push,copy-corrected,{d},now,{mm}\n" for n, d, mm in rows), encoding="utf-8")
    values = beside_seen.first_seconds(f, "lan", [0, 300])[("now", "push", "copy-corrected")]
    assert values[0] == 4.0 and math.isnan(values[1])
