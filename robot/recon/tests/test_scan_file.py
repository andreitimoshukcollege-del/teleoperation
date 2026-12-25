"""Tests of the headset scan file (docs/recon-scan-format.md). Standard library only.

    cd robot/recon && python3 -m unittest discover -s tests
"""

import math
import os
import struct
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

from teleop_recon import scan_file as sf  # noqa: E402

GOLDEN = os.path.join(os.path.dirname(HERE), "golden")
V0_EXPORT = os.environ.get("TELEOP_RECON_V0_EXPORT", os.path.expanduser("~/work/recon-scan-export/12-03-v6"))


class GoldenTests(unittest.TestCase):
    def test_golden_file_is_what_this_writer_writes(self):
        data = sf.write_scan(sf.golden_scan())
        with open(os.path.join(GOLDEN, sf.GOLDEN_SCAN), "rb") as f:
            self.assertEqual(f.read(), data, "the golden scan changed: run `just gen-recon-scan-golden` if deliberate")
        with open(os.path.join(GOLDEN, sf.GOLDEN_JSON), encoding="utf-8") as f:
            self.assertEqual(f.read(), sf.golden_expectation(data))

    def test_golden_round_trips(self):
        scan = sf.golden_scan()
        s = sf.read_scan(sf.write_scan(scan))
        self.assertEqual((s.scan_id, s.frame, s.environment, s.built_utc_ms, s.captured_utc_ms),
                         (scan.scan_id, scan.frame, scan.environment, scan.built_utc_ms, scan.captured_utc_ms))
        self.assertEqual(sf.HEADER_BYTES, 48)
        self.assertEqual([(j.motor_id, j.role) for j in s.joints], [(1, "base_yaw"), (2, "proximal")])
        self.assertAlmostEqual(s.joints[1].profile_zero_deg - s.joints[1].offset_deg, -29.779, places=4)
        box, floor = s.parts
        self.assertEqual((box.tag, box.optional, box.unlit, box.max_mip_levels), ("mixed", False, False, 4))
        self.assertEqual((floor.tag, floor.optional, floor.unlit, floor.max_mip_levels), ("completed", True, True, 1))
        self.assertIsNone(floor.classes)
        self.assertEqual(floor.class_texture_png, b"")
        self.assertTrue(math.isnan(floor.texel_completed_share))
        self.assertEqual(box.texel_completed_share, 0.375)
        self.assertEqual(floor.label, "floor, assumed (é)")
        self.assertEqual(list(box.classes), [0] * 16 + [1] * 4 + [2] * 4)
        self.assertEqual(box.bbox_min, [sf._f32(0.24), sf._f32(-0.14), sf._f32(0.0)])
        m = s.manifest
        self.assertEqual((m["format"], m["version"], m["scan_id"], m["built_utc"]),
                         ("teleop-recon-scan", 1, "golden-v1", "2026-12-15T19:31:35.123Z"))
        self.assertEqual(m["captured_utc"], "2026-12-15T17:20:34.567Z")
        self.assertEqual(m["robot"], "jetrover")
        self.assertEqual([p["name"] for p in m["parts"]], ["box", "floor"])

    def test_blobs_are_aligned_and_padding_is_zero(self):
        data = sf.write_scan(sf.golden_scan())
        _, _, _, total, _, _, m_off, m_len, _, _, _ = sf._HEADER.unpack_from(data)
        self.assertEqual(m_off % 16, 0)
        s = sf.read_scan(data)
        self.assertEqual(total, len(data))
        self.assertEqual(s.manifest_json.encode("utf-8"), data[m_off:m_off + m_len])

    def test_box_winds_counter_clockwise_seen_from_outside(self):
        s = sf.read_scan(sf.write_scan(sf.golden_scan()))
        for part in s.parts:
            p, n, idx = part.positions, part.normals, part.indices
            for t in range(0, len(idx), 3):
                a, b, c = idx[t], idx[t + 1], idx[t + 2]
                ab = [p[3 * b + k] - p[3 * a + k] for k in range(3)]
                ac = [p[3 * c + k] - p[3 * a + k] for k in range(3)]
                cross = [ab[1] * ac[2] - ab[2] * ac[1], ab[2] * ac[0] - ab[0] * ac[2], ab[0] * ac[1] - ab[1] * ac[0]]
                self.assertGreater(sum(cross[k] * n[3 * a + k] for k in range(3)), 0, f"{part.name} triangle {t // 3}")


class RefusalTests(unittest.TestCase):
    def setUp(self):
        self.data = bytearray(sf.write_scan(sf.golden_scan()))

    def refused(self, data, text):
        with self.assertRaises(sf.ScanFormatError) as e:
            sf.read_scan(bytes(data))
        self.assertIn(text, str(e.exception))

    def test_truncated(self):
        self.refused(self.data[:-1], "cut short")
        self.refused(self.data[:20], "header")

    def test_magic_version_flags(self):
        d = bytearray(self.data); d[0:4] = b"TSCX"; self.refused(d, "magic")
        d = bytearray(self.data); struct.pack_into("<H", d, 4, 2); self.refused(d, "version 2")
        d = bytearray(self.data); struct.pack_into("<H", d, 6, 1); self.refused(d, "flags")

    def test_capture_times(self):
        d = bytearray(self.data); struct.pack_into("<q", d, 40, 0); self.refused(d, "after 1970")
        d = bytearray(self.data); struct.pack_into("<q", d, 32, -5); self.refused(d, "after 1970")
        built = sf.golden_scan().built_utc_ms
        d = bytearray(self.data); struct.pack_into("<q", d, 40, built + sf.CLOCK_SKEW_MS + 1)
        self.refused(d, "after built_utc_ms")
        d = bytearray(self.data); struct.pack_into("<q", d, 40, built + sf.CLOCK_SKEW_MS)
        self.assertEqual(sf.read_scan(bytes(d)).captured_utc_ms, built + sf.CLOCK_SKEW_MS)  # within the clock allowance
        scan = sf.golden_scan()
        scan.captured_utc_ms = scan.built_utc_ms + 3_600_000
        with self.assertRaises(sf.ScanFormatError):
            sf.write_scan(scan)

    def test_index_out_of_range(self):
        s = sf.read_scan(bytes(self.data))
        floor = s.parts[1]
        # the floor's indices are the last 24 bytes of its geometry; find them through the table
        cur = sf._Cursor(bytes(self.data), sf.HEADER_BYTES, len(self.data))
        for _ in range(3):
            cur.string("s")
        for _ in s.joints:
            cur.take(sf._JOINT.size, "j"); cur.string("r")
        records = []
        for _ in s.parts:
            cur.string("n"); cur.string("l")
            records.append(sf._PART.unpack(cur.take(sf._PART.size, "p")))
        g_off, g_len = records[1][13], records[1][14]
        struct.pack_into("<I", self.data, g_off + g_len - 4, floor.vertex_count)
        self.refused(self.data, "index")

    def test_writer_refuses_bad_parts(self):
        scan = sf.golden_scan()
        scan.parts[0].indices = [0, 1]
        with self.assertRaises(sf.ScanFormatError):
            sf.write_scan(scan)
        scan = sf.golden_scan()
        scan.parts[0].positions = [[0, 0, float("nan")]] + [[0, 0, 0]] * 23
        with self.assertRaises(sf.ScanFormatError):
            sf.write_scan(scan)
        scan = sf.golden_scan()
        scan.parts[1].name = "box"
        with self.assertRaises(sf.ScanFormatError):
            sf.write_scan(scan)
        scan = sf.golden_scan()
        scan.parts[0].class_texture_png = sf.png_bytes(2, 2, 1, b"\x00" * 4)
        with self.assertRaises(sf.ScanFormatError):
            sf.write_scan(scan)

    def test_save_writes_atomically(self):
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "current.tscan")
            n = sf.save(path, sf.golden_scan())
            self.assertEqual(os.listdir(d), ["current.tscan"])
            self.assertEqual(sf.load(path).total_bytes, n)


class ArrayInputTests(unittest.TestCase):
    def test_bytes_arrays_and_sequences_agree(self):
        from array import array
        scan = sf.golden_scan()
        reference = sf.write_scan(scan)
        p = scan.parts[0]
        p.positions = array("f", [v for xyz in p.positions for v in xyz])
        p.indices = sf._array_bytes(p.indices, "<u4", sf._U32, "indices")
        p.classes = bytes(p.classes)
        self.assertEqual(sf.write_scan(scan), reference)


@unittest.skipUnless(os.path.exists(os.path.join(V0_EXPORT, "manifest.json")), f"no version 0 export at {V0_EXPORT}")
class ConvertV0Tests(unittest.TestCase):
    def test_conversion_keeps_every_array_and_texture(self):
        import json
        with open(os.path.join(V0_EXPORT, "manifest.json"), encoding="utf-8") as f:
            v0 = json.load(f)
        s = sf.read_scan(sf.write_scan(sf.convert_v0(V0_EXPORT)))
        self.assertEqual(s.scan_id, v0["scan_id"])
        self.assertEqual(sf._iso_utc(s.built_utc_ms), v0["built_utc"])
        if "captured_utc_ms" not in v0 and "captured_utc" not in v0:
            self.assertEqual(s.captured_utc_ms, s.built_utc_ms)
            self.assertIn("built_utc", s.manifest["captured_utc_source"])
        self.assertEqual({j.role: j.motor_id for j in s.joints}, v0["joint_motor_ids"])
        for j in s.joints:
            self.assertEqual(j.offset_deg, sf._f32(v0["joint_offsets_deg"][j.role]))
        zeros = {j.role: j.profile_zero_deg for j in s.joints}
        with open(os.path.join(HERE, "..", "..", "..", "core", "RobotProfiles", "jetrover.json"), encoding="utf-8") as f:
            profile = {j["role"]: j.get("zeroOffsetRadians", 0.0) for j in json.load(f)["joints"]}
        self.assertAlmostEqual(zeros["proximal"], math.degrees(profile["Proximal"]), places=4)
        self.assertAlmostEqual(zeros["base_yaw"], math.degrees(profile["BaseYaw"]), places=4)
        self.assertEqual([p.name for p in s.parts], [p["name"] for p in v0["parts"]])
        for part, p in zip(s.parts, v0["parts"]):
            with open(os.path.join(V0_EXPORT, p["file"]), "rb") as f:
                blob = f.read()
            n = part.vertex_count
            rebuilt = (part.positions.tobytes() + part.normals.tobytes() + part.uvs.tobytes()
                       + (part.classes or b"") + part.indices.tobytes())
            if sys.byteorder == "little":
                self.assertEqual(rebuilt, blob, part.name)
            self.assertEqual((n, part.index_count, part.tag, part.optional), (p["vertex_count"], p["index_count"],
                                                                              p["tag"], p["optional"]))
            for key, got in (("texture", part.texture_png), ("class_texture", part.class_texture_png)):
                with open(os.path.join(V0_EXPORT, p[key]), "rb") as f:
                    self.assertEqual(got, f.read(), f"{part.name} {key}")
            self.assertEqual(part.unlit, p["shading"] == "unlit")
            self.assertEqual(part.max_mip_levels, 1 if p["name"] == "residual_mesh" else 4)
            for k in range(3):
                self.assertAlmostEqual(part.bbox_min[k], p["bbox_min"][k], places=4)
                self.assertAlmostEqual(part.bbox_max[k], p["bbox_max"][k], places=4)
        m = s.manifest
        self.assertEqual(m["calibration"], v0["calibration"])
        self.assertEqual(m["check_points"], v0["check_points"])
        self.assertNotIn("file", m["parts"][0])
        self.assertEqual(m["parts"][0]["tag_note"], v0["parts"][0]["tag_note"])

    def test_capture_time_comes_from_the_export_when_it_has_one(self):
        import json
        with open(os.path.join(V0_EXPORT, "manifest.json"), encoding="utf-8") as f:
            v0 = json.load(f)
        built = sf.parse_iso_utc_ms(v0["built_utc"])
        with tempfile.TemporaryDirectory() as d:
            for name in os.listdir(V0_EXPORT):
                if name != "manifest.json":
                    os.symlink(os.path.join(V0_EXPORT, name), os.path.join(d, name))
            for key, value, expected in (("captured_utc_ms", built - 7_800_000, built - 7_800_000),
                                         ("captured_utc", sf._iso_utc(built - 600_000), built - 600_000)):
                m = {k: v for k, v in v0.items() if k not in ("captured_utc_ms", "captured_utc")}
                m[key] = value
                with open(os.path.join(d, "manifest.json"), "w", encoding="utf-8") as f:
                    json.dump(m, f)
                s = sf.read_scan(sf.write_scan(sf.convert_v0(d)))
                self.assertEqual(s.captured_utc_ms, expected, key)
                self.assertEqual(s.manifest["captured_utc_source"], f"the export's {key}")
                self.assertNotIn("captured_utc_ms", s.manifest)


if __name__ == "__main__":
    unittest.main()
