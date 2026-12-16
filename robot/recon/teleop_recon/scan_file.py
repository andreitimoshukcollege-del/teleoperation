"""The headset scan file, version 1 (``.tscan``): writer, reader, version 0 converter and golden generator.

The layout is in docs/recon-scan-format.md. Core's decoder (core/Teleop.Core/Reconstruction/ReconScanDecoder.cs)
reads what this module writes, and both are pinned by robot/recon/golden/scan-v1.tscan (``just gen-recon-scan-golden``).

Standard library only, so the golden can be made and checked anywhere, CI included. Arrays may be numpy arrays
(anything with ``astype`` and ``tobytes``), ``array.array``, little-endian ``bytes``, or (nested) sequences of numbers.

Writing a scan::

    from teleop_recon.scan_file import Joint, Part, Scan, save
    scan = Scan(scan_id="2026-12-16-a", built_utc_ms=1765900000000, captured_utc_ms=1765896400000,
                environment="lab bench",
                joints=[Joint(1, "base_yaw", 2.35, 0.0), Joint(2, "proximal", -7.17, -36.953)],
                parts=[Part("table_top", "work table, top", "mixed", positions, normals, uvs, indices,
                            texture_png=png, class_texture_png=class_png, classes=classes, max_mip_levels=4)],
                manifest={"robot": "jetrover", "calibration": {...}})
    save("current.tscan", scan)

Command line (from robot/recon)::

    python3 -m teleop_recon.scan_file convert <v0 folder> <out.tscan> [--profile jetrover.json] [--environment NAME]
    python3 -m teleop_recon.scan_file info <file.tscan>
    python3 -m teleop_recon.scan_file golden <folder>
"""

from __future__ import annotations

import argparse
import datetime as _dt
import json
import math
import os
import struct
import sys
import zlib
from array import array
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Sequence

MAGIC = b"TSCN"
VERSION = 1
FORMAT_NAME = "teleop-recon-scan"
HEADER_BYTES = 48
# How far captured_utc_ms may run ahead of built_utc_ms: the recording host and the build host keep separate clocks.
CLOCK_SKEW_MS = 60_000
BLOB_ALIGN = 16
MAX_PARTS = 1024
MAX_JOINTS = 64
MAX_TEXTURE_SIDE = 4096

TAGS = ("measured", "completed", "mixed")
PART_OPTIONAL = 1
PART_HAS_CLASS = 2
PART_UNLIT = 4

CLASS_MEASURED = 0
CLASS_COMPLETED = 1
CLASS_ASSUMED = 2

_HEADER = struct.Struct("<4sHHIIIIIIqq")
_JOINT = struct.Struct("<iff")
_PART = struct.Struct("<BBBBII3f3ffIIIIII")
_PNG_SIGNATURE = b"\x89PNG\r\n\x1a\n"

assert _HEADER.size == HEADER_BYTES
assert _PART.size == 64


class ScanFormatError(ValueError):
    """A scan that breaks docs/recon-scan-format.md."""


@dataclass
class Joint:
    """One joint the scan's forward kinematics used.

    ``offset_deg`` is the calibration offset (FK angle = reading + offset). ``profile_zero_deg`` is the robot profile's
    ``zeroOffsetRadians`` for this motor, in degrees, when the readings were taken. The scan's effective zero is
    ``profile_zero_deg - offset_deg``; the headset warns when it differs from its own profile's zero by more than 0.5°.
    """

    motor_id: int
    role: str
    offset_deg: float
    profile_zero_deg: float = 0.0


@dataclass
class Part:
    """One mesh, in the scan's frame (ROS axes, metres), counter-clockwise seen from the side its normals point to.

    ``positions`` and ``normals`` hold 3 floats a vertex, ``uvs`` 2 (v = 0 is the PNG's bottom row), ``classes`` one
    byte a vertex (0 measured, 1 completed, 2 assumed) or None, ``indices`` 3 a triangle. ``tag`` is one of
    measured, completed, mixed. ``max_mip_levels``: 0 no limit, 1 no mipmaps, n at most n levels.
    ``texel_completed_share`` is NaN when unknown. The bounding box is computed from the positions.
    """

    name: str
    label: str
    tag: str
    positions: Any
    normals: Any
    uvs: Any
    indices: Any
    texture_png: bytes = b""
    class_texture_png: bytes = b""
    classes: Any = None
    optional: bool = False
    unlit: bool = False
    max_mip_levels: int = 0
    texel_completed_share: float = float("nan")


@dataclass
class Scan:
    """A whole scan. ``manifest`` is free JSON for people and the Bridge; the writer sets the keys the table owns
    (format, version, scan_id, frame, environment, built_utc, captured_utc, joint_* and the parts' summaries).

    ``captured_utc_ms`` is when the scene was recorded: the newest camera frame the scan used, Unix ms UTC (from
    femto_record's host_realtime_ns). The headset counts the scan's age from it; ``built_utc_ms`` is when it was built."""

    scan_id: str
    built_utc_ms: int
    captured_utc_ms: int
    joints: List[Joint]
    parts: List[Part]
    environment: str = ""
    frame: str = "base_link"
    manifest: Dict[str, Any] = field(default_factory=dict)


@dataclass
class DecodedPart:
    name: str
    label: str
    tag: str
    optional: bool
    unlit: bool
    max_mip_levels: int
    vertex_count: int
    index_count: int
    bbox_min: List[float]
    bbox_max: List[float]
    texel_completed_share: float
    positions: array
    normals: array
    uvs: array
    classes: Optional[bytes]
    indices: array
    texture_png: bytes
    class_texture_png: bytes


@dataclass
class DecodedScan:
    version: int
    total_bytes: int
    built_utc_ms: int
    captured_utc_ms: int
    scan_id: str
    frame: str
    environment: str
    joints: List[Joint]
    parts: List[DecodedPart]
    manifest_json: str

    @property
    def manifest(self) -> Dict[str, Any]:
        return json.loads(self.manifest_json)


# ---------------------------------------------------------------------------------------------------------------------
# arrays


def _f32(x: float) -> float:
    return struct.unpack("<f", struct.pack("<f", x))[0]


def _flatten(values: Any) -> List[Any]:
    out: List[Any] = []
    stack = [iter(values)]
    while stack:
        try:
            v = next(stack[-1])
        except StopIteration:
            stack.pop()
            continue
        if isinstance(v, (list, tuple)):
            stack.append(iter(v))
        else:
            out.append(v)
    return out


def _array_bytes(values: Any, numpy_dtype: str, typecode: str, what: str) -> bytes:
    """Little-endian bytes of ``values`` as the given element type."""
    if values is None:
        raise ScanFormatError(f"{what} is missing")
    if hasattr(values, "astype") and hasattr(values, "tobytes"):
        return values.astype(numpy_dtype).tobytes()
    if isinstance(values, (bytes, bytearray, memoryview)):
        return bytes(values)
    if isinstance(values, array):
        a = values if values.typecode == typecode else array(typecode, values)
    else:
        a = array(typecode, _flatten(values))
    if sys.byteorder == "big":
        a = array(typecode, a)
        a.byteswap()
    return a.tobytes()


def _u32_typecode() -> str:
    for code in ("I", "L"):
        if array(code).itemsize == 4:
            return code
    raise RuntimeError("no 4-byte unsigned array type on this platform")


_U32 = _u32_typecode()


def _from_le(typecode: str, data: bytes) -> array:
    a = array(typecode)
    a.frombytes(data)
    if sys.byteorder == "big":
        a.byteswap()
    return a


def _png_size(png: bytes, what: str):
    if len(png) < 33 or png[:8] != _PNG_SIGNATURE or png[12:16] != b"IHDR":
        raise ScanFormatError(f"{what} is not a PNG")
    width, height = struct.unpack(">II", png[16:24])
    if not (1 <= width <= MAX_TEXTURE_SIDE and 1 <= height <= MAX_TEXTURE_SIDE):
        raise ScanFormatError(f"{what} is {width}x{height}: each side must be 1 to {MAX_TEXTURE_SIDE} px")
    return width, height


def png_bytes(width: int, height: int, channels: int, pixels: bytes) -> bytes:
    """A deterministic 8-bit PNG: ``channels`` 1 (grey), 3 (RGB) or 4 (RGBA); ``pixels`` row by row from the top."""
    color_type = {1: 0, 3: 2, 4: 6}[channels]
    stride = width * channels
    if len(pixels) != stride * height:
        raise ValueError("pixel count does not match the size")
    raw = b"".join(b"\x00" + pixels[y * stride:(y + 1) * stride] for y in range(height))

    def chunk(kind: bytes, body: bytes) -> bytes:
        return struct.pack(">I", len(body)) + kind + body + struct.pack(">I", zlib.crc32(kind + body) & 0xFFFFFFFF)

    return (_PNG_SIGNATURE + chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8, color_type, 0, 0, 0))
            + chunk(b"IDAT", zlib.compress(raw, 9)) + chunk(b"IEND", b""))


# ---------------------------------------------------------------------------------------------------------------------
# writing


def _str(s: str, what: str) -> bytes:
    b = s.encode("utf-8")
    if len(b) > 0xFFFF:
        raise ScanFormatError(f"{what} is longer than 65535 bytes")
    return struct.pack("<H", len(b)) + b


def _align(n: int) -> int:
    return (n + BLOB_ALIGN - 1) // BLOB_ALIGN * BLOB_ALIGN


def _iso_utc(ms: int) -> str:
    t = _dt.datetime.fromtimestamp(ms // 1000, tz=_dt.timezone.utc).strftime("%Y-%m-%dT%H:%M:%S")
    return t + (f".{ms % 1000:03d}Z" if ms % 1000 else "Z")


def parse_iso_utc_ms(text: str) -> int:
    """``2026-12-15T19:31:35Z`` (or with milliseconds, or an offset) as Unix milliseconds."""
    t = _dt.datetime.fromisoformat(text.replace("Z", "+00:00"))
    if t.tzinfo is None:
        t = t.replace(tzinfo=_dt.timezone.utc)
    return int(round(t.timestamp() * 1000))


class _PreparedPart:
    def __init__(self, p: Part):
        if not p.name:
            raise ScanFormatError("a part has no name")
        if p.tag not in TAGS:
            raise ScanFormatError(f"part {p.name}: tag {p.tag!r} is not one of {TAGS}")
        if not 0 <= int(p.max_mip_levels) <= 255:
            raise ScanFormatError(f"part {p.name}: max_mip_levels must be 0 to 255")
        self.part = p
        pos = _array_bytes(p.positions, "<f4", "f", f"part {p.name} positions")
        nrm = _array_bytes(p.normals, "<f4", "f", f"part {p.name} normals")
        uv = _array_bytes(p.uvs, "<f4", "f", f"part {p.name} uvs")
        idx = _array_bytes(p.indices, "<u4", _U32, f"part {p.name} indices")
        if len(pos) % 12:
            raise ScanFormatError(f"part {p.name}: positions are not 3 floats a vertex")
        n = len(pos) // 12
        m = len(idx) // 4
        if n < 3:
            raise ScanFormatError(f"part {p.name}: fewer than 3 vertices")
        if len(nrm) != 12 * n or len(uv) != 8 * n:
            raise ScanFormatError(f"part {p.name}: normals or uvs do not match {n} vertices")
        if len(idx) % 4 or m < 3 or m % 3:
            raise ScanFormatError(f"part {p.name}: index count {m} is not a positive multiple of 3")
        cls = b""
        if p.classes is not None:
            cls = _array_bytes(p.classes, "u1", "B", f"part {p.name} classes")
            if len(cls) != n:
                raise ScanFormatError(f"part {p.name}: {len(cls)} classes for {n} vertices")
            if max(cls) > CLASS_ASSUMED:
                raise ScanFormatError(f"part {p.name}: a vertex class is above {CLASS_ASSUMED}")
        floats = _from_le("f", pos + nrm + uv)
        if not all(math.isfinite(v) for v in floats):
            raise ScanFormatError(f"part {p.name}: a position, normal or uv is NaN or infinite")
        indices = _from_le(_U32, idx)
        if max(indices) >= n:
            raise ScanFormatError(f"part {p.name}: an index is not below the vertex count {n}")
        xs, ys, zs = floats[0:3 * n:3], floats[1:3 * n:3], floats[2:3 * n:3]
        self.bbox_min = (min(xs), min(ys), min(zs))
        self.bbox_max = (max(xs), max(ys), max(zs))
        self.n, self.m = n, m
        self.geometry = pos + nrm + uv + cls + idx
        self.texture = bytes(p.texture_png or b"")
        self.class_texture = bytes(p.class_texture_png or b"")
        if self.texture:
            size = _png_size(self.texture, f"part {p.name} texture")
            if self.class_texture and _png_size(self.class_texture, f"part {p.name} class texture") != size:
                raise ScanFormatError(f"part {p.name}: the class texture is not the colour texture's size")
        elif self.class_texture:
            raise ScanFormatError(f"part {p.name}: a class texture without a colour texture")
        share = float(p.texel_completed_share)
        if not (math.isnan(share) or 0.0 <= share <= 1.0):
            raise ScanFormatError(f"part {p.name}: texel_completed_share must be 0 to 1, or NaN")
        self.share = share
        self.flags = ((PART_OPTIONAL if p.optional else 0) | (PART_HAS_CLASS if cls else 0)
                      | (PART_UNLIT if p.unlit else 0))

    def record(self, geometry_offset: int, texture_offset: int, class_offset: int) -> bytes:
        p = self.part
        return (_str(p.name, "a part name") + _str(p.label, f"part {p.name} label")
                + _PART.pack(TAGS.index(p.tag), self.flags, int(p.max_mip_levels), 0, self.n, self.m,
                             *self.bbox_min, *self.bbox_max, self.share,
                             geometry_offset, len(self.geometry),
                             texture_offset if self.texture else 0, len(self.texture),
                             class_offset if self.class_texture else 0, len(self.class_texture)))


def _manifest_json(scan: Scan, prepared: List[_PreparedPart]) -> bytes:
    m = dict(scan.manifest or {})
    supplied = {}
    for entry in m.get("parts", []) or []:
        if isinstance(entry, dict) and "name" in entry:
            supplied[entry["name"]] = entry
    parts = []
    for pp in prepared:
        p = pp.part
        entry = dict(supplied.get(p.name, {}))
        entry.update(name=p.name, label=p.label, tag=p.tag, optional=bool(p.optional), unlit=bool(p.unlit),
                     has_class=bool(pp.flags & PART_HAS_CLASS), vertex_count=pp.n, index_count=pp.m,
                     bbox_min=list(pp.bbox_min), bbox_max=list(pp.bbox_max))
        if math.isnan(pp.share):
            entry.pop("texel_completed_share", None)
        else:
            entry["texel_completed_share"] = _f32(pp.share)
        parts.append(entry)
    m.update(format=FORMAT_NAME, version=VERSION, scan_id=scan.scan_id, frame=scan.frame,
             environment=scan.environment, built_utc=_iso_utc(int(scan.built_utc_ms)),
             captured_utc=_iso_utc(int(scan.captured_utc_ms)), parts=parts,
             joint_offsets_deg={j.role: _f32(j.offset_deg) for j in scan.joints},
             joint_motor_ids={j.role: int(j.motor_id) for j in scan.joints},
             joint_profile_zero_deg={j.role: _f32(j.profile_zero_deg) for j in scan.joints})
    try:
        text = json.dumps(m, sort_keys=True, indent=1, ensure_ascii=False, allow_nan=False)
    except ValueError as e:
        raise ScanFormatError(f"the manifest is not plain JSON: {e}") from None
    return text.encode("utf-8")


def write_scan(scan: Scan) -> bytes:
    """The scan's file contents. Raises ScanFormatError when the scan breaks the format."""
    if not 1 <= len(scan.parts) <= MAX_PARTS:
        raise ScanFormatError(f"a scan has 1 to {MAX_PARTS} parts, not {len(scan.parts)}")
    if len(scan.joints) > MAX_JOINTS:
        raise ScanFormatError(f"a scan has at most {MAX_JOINTS} joints")
    names = [p.name for p in scan.parts]
    if len(set(names)) != len(names):
        raise ScanFormatError("part names are not unique")
    if not scan.frame:
        raise ScanFormatError("the frame is empty")
    _check_times(int(scan.built_utc_ms), int(scan.captured_utc_ms))
    for j in scan.joints:
        if not (math.isfinite(j.offset_deg) and math.isfinite(j.profile_zero_deg)):
            raise ScanFormatError(f"joint {j.role}: offset or profile zero is not finite")
        if not -2**31 <= int(j.motor_id) < 2**31:
            raise ScanFormatError(f"joint {j.role}: motor id out of range")
    prepared = [_PreparedPart(p) for p in scan.parts]
    manifest = _manifest_json(scan, prepared)

    head = (_str(scan.scan_id, "scan_id") + _str(scan.frame, "frame") + _str(scan.environment, "environment")
            + b"".join(_JOINT.pack(int(j.motor_id), j.offset_deg, j.profile_zero_deg) + _str(j.role, "a joint role")
                       for j in scan.joints))
    table_bytes = len(head) + sum(len(pp.record(0, 0, 0)) for pp in prepared)

    blobs: List[bytes] = []
    offset = _align(HEADER_BYTES + table_bytes)
    manifest_offset = offset

    def place(blob: bytes) -> int:
        nonlocal offset
        start = offset
        blobs.append(b"\x00" * (start - (HEADER_BYTES + table_bytes + sum(len(b) for b in blobs))) + blob)
        offset = _align(start + len(blob)) if blob else start
        return start

    place(manifest)
    records = []
    for pp in prepared:
        g = place(pp.geometry)
        t = place(pp.texture) if pp.texture else 0
        c = place(pp.class_texture) if pp.class_texture else 0
        records.append(pp.record(g, t, c))
    body = b"".join(blobs)
    total = HEADER_BYTES + table_bytes + len(body)
    if total > 0xFFFFFFFF:
        raise ScanFormatError("the scan is larger than 4 GiB")
    header = _HEADER.pack(MAGIC, VERSION, 0, total, len(prepared), len(scan.joints), manifest_offset,
                          len(manifest), 0, int(scan.built_utc_ms), int(scan.captured_utc_ms))
    out = header + head + b"".join(records) + body
    assert len(out) == total
    return out


def _check_times(built: int, captured: int) -> None:
    if built <= 0 or captured <= 0:
        raise ScanFormatError("built_utc_ms and captured_utc_ms must be after 1970")
    if captured > built + CLOCK_SKEW_MS:
        raise ScanFormatError(f"captured_utc_ms is {(captured - built) / 1000:.0f} s after built_utc_ms: a scan is built "
                              f"from frames recorded before it")


def save(path: str, scan: Scan) -> int:
    """Write the scan to ``path`` through a temporary file and a rename, so a reader never sees half a file.
    Returns the byte count."""
    data = write_scan(scan)
    tmp = f"{path}.tmp-{os.getpid()}"
    with open(tmp, "wb") as f:
        f.write(data)
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp, path)
    return len(data)


# ---------------------------------------------------------------------------------------------------------------------
# reading (the same checks as Core's decoder)


class _Cursor:
    def __init__(self, data: bytes, pos: int, end: int):
        self.data, self.pos, self.end = data, pos, end

    def take(self, n: int, what: str) -> bytes:
        if n < 0 or self.pos + n > self.end:
            raise ScanFormatError(f"{what} runs past the table")
        b = self.data[self.pos:self.pos + n]
        self.pos += n
        return b

    def string(self, what: str) -> str:
        (n,) = struct.unpack("<H", self.take(2, what))
        try:
            return self.take(n, what).decode("utf-8")
        except UnicodeDecodeError:
            raise ScanFormatError(f"{what} is not UTF-8") from None


def read_scan(data: bytes) -> DecodedScan:
    """Decode and check a scan file. Raises ScanFormatError with the reason when it breaks the format."""
    data = bytes(data)
    if len(data) < HEADER_BYTES:
        raise ScanFormatError("shorter than the header")
    (magic, version, flags, total, part_count, joint_count, m_off, m_len, reserved, built,
     captured) = _HEADER.unpack_from(data)
    if magic != MAGIC:
        raise ScanFormatError("not a scan file (magic)")
    if version != VERSION:
        raise ScanFormatError(f"version {version}; this reader reads {VERSION}")
    if flags != 0 or reserved != 0:
        raise ScanFormatError("header flags or reserved field not zero")
    if total != len(data):
        raise ScanFormatError(f"the header says {total} bytes, the file has {len(data)} (cut short?)")
    if not 1 <= part_count <= MAX_PARTS or joint_count > MAX_JOINTS:
        raise ScanFormatError("part or joint count out of range")
    _check_times(built, captured)

    blob_ranges = [(m_off, m_len, "the manifest")]
    first_blob = m_off
    cur = _Cursor(data, HEADER_BYTES, len(data))
    scan_id = cur.string("scan_id")
    frame = cur.string("frame")
    environment = cur.string("environment")
    if not frame:
        raise ScanFormatError("the frame is empty")
    joints = []
    for i in range(joint_count):
        motor_id, offset, zero = _JOINT.unpack(cur.take(_JOINT.size, f"joint {i}"))
        role = cur.string(f"joint {i} role")
        if not (math.isfinite(offset) and math.isfinite(zero)):
            raise ScanFormatError(f"joint {role}: not finite")
        joints.append(Joint(motor_id, role, offset, zero))
    records = []
    names = set()
    for i in range(part_count):
        name = cur.string(f"part {i} name")
        label = cur.string(f"part {i} label")
        r = _PART.unpack(cur.take(_PART.size, f"part {i} record"))
        if not name or name in names:
            raise ScanFormatError(f"part {i}: name empty or repeated")
        names.add(name)
        records.append((name, label, r))
    table_end = cur.pos
    if m_len < 1 or m_off < table_end:
        raise ScanFormatError("the manifest is empty or overlaps the table")

    parts = []
    for name, label, r in records:
        (tag, pflags, mips, preserved, n, m, x0, y0, z0, x1, y1, z1, share,
         g_off, g_len, t_off, t_len, c_off, c_len) = r
        if tag >= len(TAGS) or pflags & ~(PART_OPTIONAL | PART_HAS_CLASS | PART_UNLIT) or preserved:
            raise ScanFormatError(f"part {name}: tag, flags or reserved byte invalid")
        has_class = bool(pflags & PART_HAS_CLASS)
        if n < 3 or m < 3 or m % 3:
            raise ScanFormatError(f"part {name}: vertex or index count invalid")
        if g_len != 32 * n + (n if has_class else 0) + 4 * m:
            raise ScanFormatError(f"part {name}: geometry size does not match its counts")
        if not (math.isnan(share) or 0.0 <= share <= 1.0):
            raise ScanFormatError(f"part {name}: texel_completed_share out of range")
        if not all(math.isfinite(v) for v in (x0, y0, z0, x1, y1, z1)):
            raise ScanFormatError(f"part {name}: bounding box not finite")
        if (t_len == 0 and t_off) or (c_len == 0 and c_off) or (c_len and not t_len):
            raise ScanFormatError(f"part {name}: texture fields invalid")
        blob_ranges.append((g_off, g_len, f"part {name} geometry"))
        if t_len:
            blob_ranges.append((t_off, t_len, f"part {name} texture"))
        if c_len:
            blob_ranges.append((c_off, c_len, f"part {name} class texture"))
        geometry = data[g_off:g_off + g_len]
        floats = _from_le("f", geometry[:32 * n]) if len(geometry) == g_len else array("f")
        parts.append((name, label, tag, pflags, mips, n, m, (x0, y0, z0), (x1, y1, z1), share,
                      g_off, g_len, t_off, t_len, c_off, c_len, floats))

    for off, length, what in blob_ranges:
        if off < table_end or off + length > len(data):
            raise ScanFormatError(f"{what} is outside the file or overlaps the table")
        first_blob = min(first_blob, off)

    try:
        manifest = data[m_off:m_off + m_len].decode("utf-8")
    except UnicodeDecodeError:
        raise ScanFormatError("the manifest is not UTF-8") from None

    decoded = []
    for (name, label, tag, pflags, mips, n, m, bmin, bmax, share, g_off, g_len, t_off, t_len, c_off, c_len,
         floats) in parts:
        if not all(math.isfinite(v) for v in floats):
            raise ScanFormatError(f"part {name}: a position, normal or uv is NaN or infinite")
        has_class = bool(pflags & PART_HAS_CLASS)
        p = g_off + 32 * n
        classes = data[p:p + n] if has_class else None
        if classes is not None and max(classes) > CLASS_ASSUMED:
            raise ScanFormatError(f"part {name}: a vertex class is above {CLASS_ASSUMED}")
        if has_class:
            p += n
        indices = _from_le(_U32, data[p:p + 4 * m])
        if max(indices) >= n:
            raise ScanFormatError(f"part {name}: an index is not below the vertex count")
        texture = data[t_off:t_off + t_len]
        class_texture = data[c_off:c_off + c_len]
        if texture:
            size = _png_size(texture, f"part {name} texture")
            if class_texture and _png_size(class_texture, f"part {name} class texture") != size:
                raise ScanFormatError(f"part {name}: the class texture is not the colour texture's size")
        decoded.append(DecodedPart(
            name=name, label=label, tag=TAGS[tag], optional=bool(pflags & PART_OPTIONAL),
            unlit=bool(pflags & PART_UNLIT), max_mip_levels=mips, vertex_count=n, index_count=m,
            bbox_min=list(bmin), bbox_max=list(bmax), texel_completed_share=share,
            positions=floats[0:3 * n], normals=floats[3 * n:6 * n], uvs=floats[6 * n:8 * n],
            classes=classes, indices=indices, texture_png=texture, class_texture_png=class_texture))

    return DecodedScan(version=version, total_bytes=total, built_utc_ms=built, captured_utc_ms=captured,
                       scan_id=scan_id, frame=frame,
                       environment=environment, joints=joints, parts=decoded, manifest_json=manifest)


def load(path: str) -> DecodedScan:
    with open(path, "rb") as f:
        return read_scan(f.read())


# ---------------------------------------------------------------------------------------------------------------------
# version 0 (the folder export) to version 1


def _repo_root() -> Optional[str]:
    here = os.path.dirname(os.path.abspath(__file__))
    for _ in range(6):
        if os.path.isdir(os.path.join(here, "core", "RobotProfiles")):
            return here
        here = os.path.dirname(here)
    return None


def profile_zeros_deg(profile_path: str) -> Dict[int, float]:
    """Motor id to the profile's ``zeroOffsetRadians`` in degrees (0 where the profile has none)."""
    with open(profile_path, encoding="utf-8") as f:
        profile = json.load(f)
    return {int(j["motorId"]): math.degrees(float(j.get("zeroOffsetRadians", 0.0))) for j in profile["joints"]}


def _v0_max_mips(part: Dict[str, Any]) -> int:
    # FORMAT.md v0: residual_mesh bakes each triangle into its own 16 px cell (no mipmaps, or cells bleed); the other
    # atlases are padded by 8 texels, which holds for about 4 levels.
    return 1 if part["name"] == "residual_mesh" else 4


def convert_v0(folder: str, profile_path: Optional[str] = None, environment: Optional[str] = None) -> Scan:
    """A version 0 export folder (manifest.json, <part>.bin, <part>.png, <part>_class.png) as a Scan.

    The joints' profile zeros come from the manifest's ``joint_profile_zero_deg`` when it has one, else from
    ``profile_path`` (default: the repo's core/RobotProfiles/jetrover.json), else 0. The capture time comes from the
    export's ``captured_utc_ms`` or ``captured_utc`` (ISO 8601) when it has one, else it is the build time; the
    manifest's ``captured_utc_source`` says which, and ``info`` prints it."""
    with open(os.path.join(folder, "manifest.json"), encoding="utf-8") as f:
        v0 = json.load(f)
    if v0.get("version") != 0:
        raise ScanFormatError(f"{folder}: manifest version {v0.get('version')!r}, expected 0")
    if v0.get("frame", "base_link") != "base_link":
        # The headset places the scan at the arm's base; any other frame would be drawn in the wrong place.
        raise ScanFormatError(f"{folder}: frame {v0.get('frame')!r}, expected base_link")

    zeros_by_role = v0.get("joint_profile_zero_deg") or {}
    zeros_by_motor: Dict[int, float] = {}
    if not zeros_by_role:
        if profile_path is None and _repo_root():
            profile_path = os.path.join(_repo_root(), "core", "RobotProfiles", "jetrover.json")
        if profile_path and os.path.exists(profile_path):
            zeros_by_motor = profile_zeros_deg(profile_path)
    motor_ids = v0.get("joint_motor_ids", {})
    joints = []
    for role, offset in v0.get("joint_offsets_deg", {}).items():
        if role not in motor_ids:
            raise ScanFormatError(f"{folder}: joint {role} has no motor id")
        motor = int(motor_ids[role])
        zero = float(zeros_by_role.get(role, zeros_by_motor.get(motor, 0.0)))
        joints.append(Joint(motor, role, float(offset), zero))

    parts = []
    manifest_parts = []
    for p in v0["parts"]:
        with open(os.path.join(folder, p["file"]), "rb") as f:
            blob = f.read()
        n, m, has_class = int(p["vertex_count"]), int(p["index_count"]), bool(p.get("has_class"))
        if len(blob) != 32 * n + (n if has_class else 0) + 4 * m:
            raise ScanFormatError(f"{p['file']}: {len(blob)} bytes do not match its counts")
        cls_end = 32 * n + (n if has_class else 0)

        def png(key: str) -> bytes:
            if not p.get(key):
                return b""
            with open(os.path.join(folder, p[key]), "rb") as fpng:
                return fpng.read()

        share = p.get("texel_completed_share")
        parts.append(Part(
            name=p["name"], label=p.get("label", ""), tag=p["tag"],
            positions=blob[0:12 * n], normals=blob[12 * n:24 * n], uvs=blob[24 * n:32 * n],
            classes=blob[32 * n:cls_end] if has_class else None, indices=blob[cls_end:],
            texture_png=png("texture"), class_texture_png=png("class_texture"),
            optional=bool(p.get("optional")), unlit=p.get("shading") == "unlit", max_mip_levels=_v0_max_mips(p),
            texel_completed_share=float("nan") if share is None else float(share)))
        manifest_parts.append({k: v for k, v in p.items() if k not in ("file", "texture", "class_texture")})

    built = parse_iso_utc_ms(v0["built_utc"])
    if v0.get("captured_utc_ms") is not None:
        captured, source = int(v0["captured_utc_ms"]), "the export's captured_utc_ms"
    elif v0.get("captured_utc"):
        captured, source = parse_iso_utc_ms(v0["captured_utc"]), "the export's captured_utc"
    else:
        captured, source = built, "built_utc: the version 0 export has no capture time"

    manifest = {k: v for k, v in v0.items() if k not in ("parts", "version", "format", "captured_utc_ms")}
    manifest["parts"] = manifest_parts
    manifest["converted_from"] = {"format": v0.get("format"), "version": 0}
    manifest["captured_utc_source"] = source
    return Scan(scan_id=v0["scan_id"], built_utc_ms=built, captured_utc_ms=captured, joints=joints, parts=parts,
                environment=environment if environment is not None else v0.get("environment", ""),
                frame="base_link", manifest=manifest)


# ---------------------------------------------------------------------------------------------------------------------
# the golden scan (robot/recon/golden), pinned by the Python and the C# tests


def _box(cx: float, cy: float, cz: float, sx: float, sy: float, sz: float):
    """A box with per-face vertices, counter-clockwise seen from outside, normals outward."""
    faces = [  # (normal, u axis, v axis): u x v = normal, so (0,0),(1,0),(1,1),(0,1) runs counter-clockwise
        ((1, 0, 0), (0, 1, 0), (0, 0, 1)), ((-1, 0, 0), (0, 0, 1), (0, 1, 0)),
        ((0, 1, 0), (0, 0, 1), (1, 0, 0)), ((0, -1, 0), (1, 0, 0), (0, 0, 1)),
        ((0, 0, 1), (1, 0, 0), (0, 1, 0)), ((0, 0, -1), (0, 1, 0), (1, 0, 0)),
    ]
    half = (sx / 2, sy / 2, sz / 2)
    centre = (cx, cy, cz)
    pos, nrm, uv, idx = [], [], [], []
    for f, (n, u, v) in enumerate(faces):
        base = len(pos)
        for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
            pos.append([centre[k] + half[k] * (n[k] + a * u[k] + b * v[k]) for k in range(3)])
            nrm.append(list(n))
            uv.append([(f + (a + 1) / 2) / 6.0, (b + 1) / 2])
        idx += [base, base + 1, base + 2, base, base + 2, base + 3]
    return pos, nrm, uv, idx


def golden_scan() -> Scan:
    """A tiny scan that uses every field: two joints, a mixed box with vertex classes and a completion texture, and a
    completed, optional, unlit quad with no class data. Built from fixed numbers only, so it is identical anywhere."""
    pos, nrm, uv, idx = _box(0.30, -0.10, 0.05, 0.12, 0.08, 0.10)
    classes = [CLASS_MEASURED] * 16 + [CLASS_COMPLETED] * 4 + [CLASS_ASSUMED] * 4  # top completed, bottom assumed
    tex = bytes([(37 * i + 11) % 256 for i in range(4 * 2 * 3)])
    cls_tex = bytes([255 if (x + y) % 3 == 0 else 0 for y in range(2) for x in range(4)])
    box = Part("box", "a box, mixed", "mixed", pos, nrm, uv, idx,
               texture_png=png_bytes(4, 2, 3, tex), class_texture_png=png_bytes(4, 2, 1, cls_tex),
               classes=classes, max_mip_levels=4, texel_completed_share=0.375)
    quad = Part("floor", "floor, assumed (é)", "completed",
                [[-0.5, -0.5, -0.2], [0.5, -0.5, -0.2], [0.5, 0.5, -0.2], [-0.5, 0.5, -0.2]],
                [[0, 0, 1]] * 4, [[0, 0], [1, 0], [1, 1], [0, 1]], [0, 1, 2, 0, 2, 3],
                texture_png=png_bytes(2, 2, 4, bytes(range(200, 216))), optional=True, unlit=True,
                max_mip_levels=1)
    return Scan(scan_id="golden-v1", built_utc_ms=1797363095123, captured_utc_ms=1797355234567,
                environment="golden bench",
                joints=[Joint(1, "base_yaw", 2.354, 0.0), Joint(2, "proximal", -7.174, -36.952998)],
                parts=[box, quad], manifest={"robot": "jetrover", "note": "the format's golden file"})


def golden_expectation(data: bytes) -> str:
    """Everything a decoder must produce from ``data``, as JSON (floats exact in float32; NaN as null; PNGs as hex)."""
    s = read_scan(data)

    def nan_none(x: float):
        return None if math.isnan(x) else x

    doc = {
        "version": s.version, "total_bytes": s.total_bytes, "built_utc_ms": s.built_utc_ms,
        "captured_utc_ms": s.captured_utc_ms,
        "scan_id": s.scan_id, "frame": s.frame, "environment": s.environment,
        "joints": [{"motor_id": j.motor_id, "role": j.role, "offset_deg": j.offset_deg,
                    "profile_zero_deg": j.profile_zero_deg} for j in s.joints],
        "parts": [{
            "name": p.name, "label": p.label, "tag": p.tag, "optional": p.optional, "unlit": p.unlit,
            "max_mip_levels": p.max_mip_levels, "vertex_count": p.vertex_count, "index_count": p.index_count,
            "bbox_min": p.bbox_min, "bbox_max": p.bbox_max, "texel_completed_share": nan_none(p.texel_completed_share),
            "positions": list(p.positions), "normals": list(p.normals), "uvs": list(p.uvs),
            "classes": None if p.classes is None else list(p.classes), "indices": list(p.indices),
            "texture_png_hex": p.texture_png.hex(), "class_texture_png_hex": p.class_texture_png.hex(),
        } for p in s.parts],
        "manifest_json": s.manifest_json,
    }
    return json.dumps(doc, indent=1, ensure_ascii=False) + "\n"


GOLDEN_SCAN = "scan-v1.tscan"
GOLDEN_JSON = "scan-v1.json"


def write_golden(folder: str) -> None:
    data = write_scan(golden_scan())
    os.makedirs(folder, exist_ok=True)
    with open(os.path.join(folder, GOLDEN_SCAN), "wb") as f:
        f.write(data)
    with open(os.path.join(folder, GOLDEN_JSON), "w", encoding="utf-8", newline="\n") as f:
        f.write(golden_expectation(data))


# ---------------------------------------------------------------------------------------------------------------------


def _info(path: str) -> str:
    s = load(path)
    source = s.manifest.get("captured_utc_source")
    lines = [f"{path}: scan {s.scan_id!r}, {s.total_bytes} bytes, frame {s.frame}, environment {s.environment!r}",
             f"  recorded {_iso_utc(s.captured_utc_ms)}" + (f" (from {source})" if source else "")
             + f", built {_iso_utc(s.built_utc_ms)} ({(s.built_utc_ms - s.captured_utc_ms) / 60000:.0f} min later)"]
    for j in s.joints:
        lines.append(f"  joint {j.role:<9} motor {j.motor_id:>2}  offset {j.offset_deg:+8.3f} deg  profile zero "
                     f"{j.profile_zero_deg:+8.3f} deg  effective zero {j.profile_zero_deg - j.offset_deg:+8.3f} deg")
    for p in s.parts:
        flags = ",".join(f for f, on in (("optional", p.optional), ("unlit", p.unlit),
                                          ("class", p.classes is not None)) if on)
        tex = f"{_png_size(p.texture_png, 'texture')}" if p.texture_png else "none"
        lines.append(f"  part {p.name:<14} {p.tag:<9} {p.vertex_count:>7} verts {p.index_count // 3:>7} tris  "
                     f"texture {tex}  mips {p.max_mip_levels}  {flags}")
    return "\n".join(lines)


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(prog="python3 -m teleop_recon.scan_file", description=__doc__.split("\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    c = sub.add_parser("convert", help="a version 0 export folder to one .tscan file")
    c.add_argument("folder")
    c.add_argument("out")
    c.add_argument("--profile", help="robot profile for the joints' zeros (default: core/RobotProfiles/jetrover.json)")
    c.add_argument("--environment", help="the place's name, recorded in the scan")
    i = sub.add_parser("info", help="check a .tscan file and print what it holds")
    i.add_argument("file")
    g = sub.add_parser("golden", help="write the golden scan and its expected decoding")
    g.add_argument("folder")
    a = ap.parse_args(argv)
    try:
        if a.cmd == "convert":
            n = save(a.out, convert_v0(a.folder, a.profile, a.environment))
            print(f"wrote {a.out} ({n} bytes)")
            print(_info(a.out))
        elif a.cmd == "info":
            print(_info(a.file))
        else:
            write_golden(a.folder)
            print(f"wrote {os.path.join(a.folder, GOLDEN_SCAN)} and {GOLDEN_JSON}")
    except ScanFormatError as e:
        print(f"scan_file: {e}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
