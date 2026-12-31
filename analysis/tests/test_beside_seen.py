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
