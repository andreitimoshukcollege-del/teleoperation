"""SAM's encodings, made ahead of the objects stage (sam.Ahead)."""
import numpy as np
import pytest

from teleop_recon import sam


def test_encodings_made_ahead_reach_the_views_of_their_pictures(monkeypatch):
    class Fake:
        def encode(self, im):
            if im.max() == 9:
                raise RuntimeError("bad picture")
            return int(im.max())
    monkeypatch.setattr(sam, "Sam", Fake)
    pics = [np.full((4, 4, 3), k, np.uint8) for k in range(3)]
    a = sam.Ahead()
    a.encode(pics)
    views = [dict(img=pics[2]), dict(img=pics[0]), dict(img=pics[2].copy())]
    a.give(views)
    assert [v.get("sam_encoding") for v in views] == [2, 0, None]       # a picture it never saw: encoded when asked
    a = sam.Ahead()
    a.encode([np.full((4, 4, 3), 9, np.uint8)])
    with pytest.raises(RuntimeError, match="bad picture"):
        a.give([dict(img=a.pics[0][0])])
