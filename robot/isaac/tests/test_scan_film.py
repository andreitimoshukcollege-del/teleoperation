"""What scan_film.py makes of its tables' results."""
import pytest

pytest.importorskip("scipy")  # the arm's convex hulls

import scan_film as film


@pytest.mark.parametrize("wrongs, code", [
    ([None, None], 0), ([], 1), ([None, "the start failed"], 1), ([None, film.NothingToPush("x")], 3), ([film.NothingToPush("x"), "the start failed"], 1)])
def test_a_table_with_nothing_to_push_is_no_pass_and_no_fail(wrongs, code):
    assert film.ended(wrongs)[0] == code
