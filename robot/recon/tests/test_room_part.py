"""The room's parts (backdrop, floor) mark exactly the texels a view measured, in the texture's orientation."""
import numpy as np

from teleop_recon import room, export


def test_room_part_class_texture_marks_the_seen_texels():
    H, W = 6, 8
    tex = np.zeros((H, W, 3), np.uint8)
    seen = np.zeros((H, W), bool)
    seen[0, :3] = True          # top row, left: row 0 is the texture's top
    seen[4:, 6:] = True
    V = np.array([[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0.0]])
    p = room.Room._part("floor", "floor", V, np.tile([0, 0, 1.0], (4, 1)), np.array([[0, 0], [1, 0], [1, 1], [0, 1.0]]),
                        np.array([[0, 1, 2], [0, 2, 3]]), tex, seen, {})
    ct = p["cls_tex"]
    assert ct.shape == (H, W) and ct.dtype == np.uint8
    assert (ct[seen] == 0).all() and (ct[~seen] == 255).all()
    assert ct[0, 0] == 0 and ct[-1, 0] == 255 and ct[-1, -1] == 0
    assert np.isclose(p["texel_completed_share"], 1 - seen.mean())
    assert p["optional"] and p["unlit"]
    # the tag stays completed though some texels were measured (assumed geometry)
    p["tag"] = p.get("tag") or export.tag_of(p["cls"], p["texel_completed_share"])
    assert p["tag"] == "completed"
    assert export.tag_of(p["cls"], p["texel_completed_share"]) == "mixed"   # what it would be without the fix
