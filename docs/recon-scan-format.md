# The headset scan file, version 1 (`.tscan`)

One file holds one scan: the static scene around the robot at one moment (ADR 0040 amendment 3, item 1). The PC
pushes it to the Galaxy XR app (`just push-galaxy-scene`). The app loads it while it runs, with no rebuild (item 6).

What changes on the table after the scan is reported beside it, not in it: docs/recon-live-format.md.

| Side | Code |
|---|---|
| writer | `robot/recon/teleop_recon/scan_file.py` (Python standard library only) |
| decoder | `core/Teleop.Core/Reconstruction/ReconScanDecoder.cs` (pure: bytes in, arrays out) |
| drawing | `unity/Teleop.Bridge/Runtime/ReconSceneBridge.cs` (file, threads, swap) and `ReconSceneMeshes.cs` (meshes, textures) |
| on the headset | `files/recon/current.tscan` in the app's storage; `just push-galaxy-scene <file> [robot\|sim]` |
| preview without a headset | `just unity-preview-recon-xr <file>`: the same loading code in the editor, three views and a frame-time stand-in; with a fourth argument (`moved`, a JSON of part poses) the scan with those parts moved, and a check of how they are drawn |
| golden | `robot/recon/golden/scan-v1.tscan` and `scan-v1.json`, from `just gen-recon-scan-golden` |

Version 0 is the folder export of 2026-12-15 (one `.bin` and `.png` per part, plus `manifest.json`;
`~/work/recon-scan-export/FORMAT.md` on the PC). Version 1 puts that folder in one file:
- the geometry blocks are version 0's `.bin`, byte for byte;
- the textures are version 0's PNGs;
- a binary table carries everything the decoder needs, so Core needs no JSON parser;
- the manifest rides along as JSON for people and the Bridge.

`python3 -m teleop_recon.scan_file convert <v0 folder> <out.tscan>` converts version 0 to version 1. Its capture time
is the export's `captured_utc_ms` (or ISO `captured_utc`) when it has one, otherwise its `built_utc`; the manifest's
`captured_utc_source` says which, and `info` prints it.

## Writing one from Python

`robot/recon/teleop_recon/scan_file.py` needs only the standard library. Arrays may be numpy arrays, `array.array`,
little-endian `bytes` or nested sequences.

```python
from teleop_recon.scan_file import Joint, Part, Scan, save, png_bytes

scan = Scan(
    scan_id="2026-12-16-0912", built_utc_ms=1797412320000, environment="lab bench",
    captured_utc_ms=1797411905000,    # the newest camera frame used: femto_record's host_realtime_ns // 1_000_000
    joints=[Joint(motor_id=1, role="base_yaw", offset_deg=2.35, profile_zero_deg=0.0),
            Joint(motor_id=2, role="proximal", offset_deg=-7.17, profile_zero_deg=-36.953)],
    parts=[Part(name="table_top", label="work table, top", tag="mixed",
                positions=pos, normals=nrm, uvs=uv, indices=idx,    # (N,3) (N,3) (N,2) float, (M,) or (T,3) uint
                classes=cls,                                        # (N,) uint8 or None
                texture_png=png, class_texture_png=class_png,       # PNG file bytes, b"" for none
                max_mip_levels=4, optional=False, unlit=False, texel_completed_share=0.57)],
    manifest={"robot": "jetrover", "calibration": {...}, "check_points": [...]})
save("current.tscan", scan)    # write_scan(scan) returns the bytes; save writes through a temporary file and a rename
```

`write_scan` checks everything the decoder checks and raises `ScanFormatError` with the reason. `read_scan(bytes)` and
`load(path)` decode and check a file. `python3 -m teleop_recon.scan_file info <file>` prints what a file holds,
including each joint's effective zero.

## Frame, units, winding

- **Positions** are in metres, in the frame the table names. It is always `base_link`: the robot's calibrated URDF
  `base_link`, which forward kinematics starts from. Axes are ROS: x forward, y left, z up, right-handed.
- **Normals** are unit length and point out of closed parts, and up on support surfaces. Use them as they are.
- **Winding: counter-clockwise in ROS.** Seen from the side the normal points to, every triangle (a, b, c) runs
  counter-clockwise, so (b − a) × (c − a) agrees with the vertex normals.
- **Unity reverses it.** `CoordConversion.ToUnity` has determinant −1. After it, the Bridge swaps every triangle's 2nd
  and 3rd index, and puts the normals through the same conversion. Nothing else converts coordinates (root
  `CLAUDE.md`, "Coordinate handedness").
- **UVs** are in [0, 1]. v = 0 is the PNG's bottom row, which is Unity's convention.
- **The robot's own body is never in a scan** (ADR 0040 decision 2).

## Layout

The file is little-endian. Offsets count bytes from the file's first byte. `str` is a `u16` byte count followed by that
many UTF-8 bytes, with no terminator.

### Header, 48 bytes

| offset | type | field | rule |
|---|---|---|---|
| 0 | 4 bytes | magic | `TSCN` |
| 4 | u16 | version | 1. A decoder refuses any other version |
| 6 | u16 | flags | 0. A decoder refuses any other value |
| 8 | u32 | total_bytes | the file's length. A file cut short by a push still in progress fails here |
| 12 | u32 | part_count | P, 1 to 1024 |
| 16 | u32 | joint_count | J, 0 to 64 |
| 20 | u32 | manifest_offset | where the manifest's JSON starts |
| 24 | u32 | manifest_bytes | its length, 1 or more |
| 28 | u32 | reserved | 0 |
| 32 | i64 | built_utc_ms | when the scan was built: Unix time in milliseconds, UTC, 1 or more |
| 40 | i64 | captured_utc_ms | when the scene was recorded: the newest camera frame the scan used, Unix ms UTC (from femto_record's `host_realtime_ns`), 1 or more, and at most 60 s after built_utc_ms (the recording and build hosts keep separate clocks) |

The headset counts the scan's age from `captured_utc_ms`, not from the build: "scene recorded 2 h 10 min ago". It
names the build too only when the build came more than 10 minutes after the capture.

### Table, from byte 48

1. `str scan_id`, `str frame`, `str environment`. `frame` is `base_link`. `environment` names the place, and may be
   empty.
2. **J joint records,** one per joint the scan's forward kinematics used:

   | type | field | meaning |
   |---|---|---|
   | i32 | motor_id | the joint's motor id, as `JointSample` and the robot profile key it |
   | f32 | offset_deg | the calibration offset the scan used: FK angle = reading + offset |
   | f32 | profile_zero_deg | the robot profile's `zeroOffsetRadians` for this motor when the readings were taken, in degrees |
   | str | role | the URDF joint's role: `base_yaw`, `proximal`, `distal`, `wrist`, `roll`, `gripper` |

   RobotHost reports a reading as the servo's angle minus the profile's zero (`GenericArmPlant`). So the scan's
   effective zero for a joint is `profile_zero_deg − offset_deg`. The headset compares that with its own profile's zero,
   and warns when a joint differs by more than 0.5° (item 6's precondition): it draws the arm 3 to 4 cm away from the
   scanned surfaces otherwise.
3. **P part records:**

   | type | field | meaning |
   |---|---|---|
   | str | name | a plain identifier, unique in the file |
   | str | label | human-readable, may be empty |
   | u8 | tag | 0 measured, 1 completed, 2 mixed (below) |
   | u8 | flags | bit 0 optional; bit 1 has_class; bit 2 unlit (the colour carries its shading). Other bits 0 |
   | u8 | max_mip_levels | 0 no limit; 1 no mipmaps; n at most n levels. An atlas padded by 8 texels takes 4 |
   | u8 | reserved | 0 |
   | u32 | vertex_count | N, 3 or more |
   | u32 | index_count | M, a multiple of 3, 3 or more |
   | f32 ×3 | bbox_min | metres, in `frame` |
   | f32 ×3 | bbox_max | |
   | f32 | texel_completed_share | the texture's share of completed texels, 0 to 1; NaN when unknown |
   | u32, u32 | geometry_offset, geometry_bytes | the geometry block |
   | u32, u32 | texture_offset, texture_bytes | the colour PNG; 0, 0 when the part has none |
   | u32, u32 | class_texture_offset, class_texture_bytes | the completion PNG; 0, 0 when the part has none |

### Blobs, after the table

The manifest's JSON, then for each part its geometry, colour PNG and completion PNG, in part order. Each blob starts at
a multiple of 16; the gaps are zero bytes. `total_bytes` is the last blob's end.

**Geometry block**, N vertices and M indices. It is version 0's `.bin`:

| block | type | count |
|---|---|---|
| positions | f32 | 3N |
| normals | f32 | 3N |
| uv | f32 | 2N |
| class (only if has_class) | u8 | N |
| indices | u32 | M |

`geometry_bytes` = 32N + (N if has_class) + 4M. Every index is below N. No value is NaN or infinite.

- **Class, per vertex:** 0 measured (a camera saw the colour there); 1 completed (the colour was invented, or the
  geometry there was not measured); 2 assumed (the geometry itself is assumed).
- **Colour PNG:** 8-bit sRGB, RGB or RGBA, at most 4096 px a side. Use clamp wrap.
- **Completion PNG:** 8-bit grey, the colour PNG's size. 255 means the texel was completed, 0 means a camera saw it.

### The manifest

UTF-8 JSON, one object. The writer sets these keys from the table, so they cannot disagree with it:
`format` (`"teleop-recon-scan"`), `version` (1), `scan_id`, `frame`, `environment`, `built_utc` and `captured_utc` (ISO 8601, from
`built_utc_ms` and `captured_utc_ms`), `joint_offsets_deg`, `joint_motor_ids` and `joint_profile_zero_deg` (each keyed by role), and
`parts`. Each `parts` entry gets name, label, tag, optional, unlit, has_class, vertex_count, index_count, bbox_min,
bbox_max and texel_completed_share; any other keys the build gave the part are kept. Everything
else is the build's: the robot, the source recordings and cameras, the calibration and its checks, the build's scores,
check points (as version 0's), render hints. The decoder keeps the JSON as a string and never parses it. **The table is
authoritative.**

The build corrects the fixed cameras' poses and writes what it did under `registration`; the calibration file keeps its own
poses. A reader that draws the scan into a camera's picture must apply these first (`calib_io.apply_registration`). Old
scans may lack an entry, or all of them.

| `registration` entry | what it moves |
|---|---|
| `pair` | both Femtos, colour and depth together: `moves` maps each camera id to a 4x4 transform, base to base. First |
| a camera's id | that camera's `stream` (`depth`: its depth alone; `pose`: colour and depth) by `T_correction`. After `pair` |

An entry counts only when its `applied` is true; `why` gives the reason either way.

### Physics blocks, version 1

What a simulation needs to use the scan as its world (docs/adr/0041, decision 1). They stand in the manifest alone, so the binary format
stays version 1 and a reader that doesn't know them skips them. The build writes them as its last step; if it can't, the scan is written
without them and the log says why. For older scans: `just recon-physics scan.tscan scan-physics.tscan` (a new file, with a new sha256).
Written and checked by `robot/recon/teleop_recon/physics.py`. Metres, kilograms, unit vectors; lengths are rounded to 0.01 mm, axes to 6
decimals. Readers skip keys they don't know.

**The whole scan:** `manifest["physics"]`

| key | value |
|---|---|
| `version` | 1; a reader refuses another number |
| `tool` | which code wrote it, for people |
| `table` | `normal` [3] and `d`: a point's height over the table is normal . p + d. **Gravity points along -normal.** `pieces`: the slab, fixed, in `base_link`, its top on the plane, with the drawn table's outline (`outline` in the `support` part's meta), in as many convex pieces as that takes; in a scan without that note one piece, the convex outline of the table and the things on it |
| `floor` | `height`: how far the floor lies under the table's plane, along the normal (from the scan's `floor` part, else 0.75) |
| `friction` | `static`, `dynamic`, `restitution`: the default for everything |
| `friction_source`, `mass_source` | `assumed` or `measured`. Today always `assumed`: mass is the pieces' volume times 300 kg/m3, between 10 g and 1 kg |

**Each part:** `manifest["part_meta"][name]["physics"]`, for parts of kind `object` and `obstacle` only. A part without it is drawn and is
not solid.

| key | value |
|---|---|
| `movable` | true for an `object`, false for an `obstacle` |
| `pieces` | the collision shape: 1 to 32 convex pieces, in the thing's own frame |
| `mass_kg`, `com` | mass, and centre of mass [3] in the thing's own frame. Movable parts only, like the keys below |
| `friction` | `static` and `dynamic`, only where they differ from the default |
| `stands_on` | `support` or a part's name, found from the shapes. It can differ from the build's own `stands_on` beside it |
| `start` | [3], in `base_link`'s axes: where the body starts, relative to where the scan has the thing. At most 2 mm long |
| `notes` | for people: the sort of shape, how far the pieces are from the mesh (`fit_p95_mm`), the overlap found and with what, how much was cut away, how far the centre of mass lay inside the foot and how far it was moved, whether it got an unseen wider foot (`prop`) |

- **The thing's own frame:** the origin is the middle of the part's bounding box in the file's table (its float32 numbers, the middle in
  double), the axes are those of `base_link`. So "at that middle, not turned" means "as scanned".
- **A piece** is `{"box": {"center": [3], "axes": [[3],[3],[3]], "half": [3]}}` (axes as rows, right-handed) or `{"hull": [[3], ...]}`, 4 to
  64 points of a convex body. Either may carry `"unseen": true`: a foot or plate that is not part of the drawn thing.
- **`start` is a constant offset,** however the thing is turned later. The body stands at the reported position + `start`. An untouched thing
  is therefore reported exactly as scanned, and one carried elsewhere is off by at most 2 mm.
- **An id** is the part's place in the file's binary table, counted from 0, plus 1. It is not written into the file.

**The pieces are not the drawn mesh.** Scanned things reach into each other by up to 3 cm. Each thing is moved by at most 1.5 mm to lay its
foot on what it stands on. What still overlaps is cut off the pieces, so a piece can be smaller than the thing looks. The drawn mesh never
changes.

**A thing too thin for a piece** (paper, a sliver), or one whose shape could not be worked out, has its box instead, at least 2 mm thick; `notes`
says so and why (`stand_in`, on fixed parts too).

**Refused, each with a text that says what is wrong:** no `physics` block (the text names the command that adds it); another version; a table
normal more than 5 degrees off `base_link`'s z; a movable part without pieces or mass; a piece with fewer than 4 points or no volume
(its corners within 0.01 mm of one plane, root mean square); a `start` longer than 2 mm; a movable part at place 199 or later; more than 32
movable parts.

## Tags, and how the headset draws them

A part's tag covers both its geometry and its colour:
- `measured`: geometry and colour both from the cameras;
- `completed`: colour invented and geometry not measured;
- `mixed`: anything in between. The completion PNG says which texels.

The headset never draws completed surface as measured ("What this decides", item 5). Parts are drawn double-sided at
unlit cost (TeleopXR's shader `Teleop/ReconScene`): the colour times a shade from the file's normals, a fixed light
direction over an ambient floor of 0.55, so shapes do not read as flat slabs; a part whose `unlit` flag is set is drawn
flat. An `optional` part is not drawn, unless it is part of the room (below).

Completed texels are the whole of a `completed` part, and the completion PNG's texels of the others. The Bridge
carries the completion in the texture's alpha (255 seen, 0 completed; the colour PNG's own alpha is not used), and the
shader draws completed texels muted, under thin diagonal lines in world space (3 cm period) in decision 8's violet. So
invented surface reads as "not seen" without a flat violet wash. Decision 8 names the colour but gives no value; the
Bridge's is sRGB **(143, 92, 245)** (`ReconSceneMeshes.CompletedTint`). A part without a colour PNG is drawn flat grey,
and hatched all over when it is `completed`.

A part whose colour is almost all invented (tag `completed`, or `texel_completed_share` at least 0.9) is a **ghost**:
its completed texels are drawn see-through (opacity 0.2, the lines a little more), after the opaque scene, without
writing depth. A big invented shape, such as a column the cameras saw only in part, then never hides the console,
the arm or the camera screen.

A new scan replaces the one shown over 0.5 s by a dither dissolve (each pixel shows the old or the new scan, never
both, so there is no transparency sorting and depth stays right); the first scan dissolves in the same way. The app
then shows a short notice, "Scene updated · recorded N s ago". When the robot's change detector names parts that
changed, those parts pulse yellow until the next scan.

While a scan is shown the app hides the lab model's bench top and ESD mat, which the scanned table replaces; the bench's
controls stay, each raised onto the scanned surface under it (the 90th percentile height of the scan's upward-facing
vertices in its footprint, plus 3 mm, at most 4 cm, never lowered) so the table never buries their labels. The scan
itself is never moved or clipped: its placement is the calibration's.

The app's scan card, beside its SCAN switch, warns when a joint's effective zero (`profile_zero_deg − offset_deg`)
differs from the app's own profile by more than 0.5 degrees, and when the manifest's `calibration.failed_checks` is not
empty (the worst check, its value and limit, and how many more).

### A new thing's own file

RobotHost writes a small file of one part for each thing that the live scan finds on the table and the scan doesn't have
(`NewThingFile.cs`; ADR 0041 section 11), until the live scan's finished part takes its place:

- **The solid one**, of a thing in the simulation: the rough hull, tag `measured`, share 0, so it is drawn like any other part and
  hides what is behind it. Its 64 x 64 colour PNG has one square for each triangle; each texel has the colour of the nearest
  point the live scan reported (`colours` in `docs/recon-live-format.md`). A report without colours gives a plain turquoise,
  sRGB (0, 170, 190). The hull is a guess at the shape between the points; its colours are the camera's.
- **The outline**, of a thing that may be a known one that is missing: the same hull, tag `completed`, share 1. The headset
  draws it as the ghost above, with "new?" over it. It is in no simulation.

### The room

Parts of kind `backdrop`, `floor`, `surroundings`, `rig` and `support_extension` are the **room**: the lab around
the bench, drawn as context (`ReconPartMeta.IsRoom`; "Part kinds" below says what each is). The kind is the
manifest part's `kind`; a part without one counts as room when its name is `backdrop`, `floor` or `surroundings`.
The headset draws the room even when the part is `optional`, and draws it differently from the bench scene:
- **Not clipped** to the bench volume, and flat when the part is `unlit` (the build sets it on every room part).
- **Per texel for every room kind.** The completion PNG decides which texels are invented, even when the tag is
  `completed`: the build tags the backdrop and floor `completed` because their geometry is assumed (a cylinder and a
  plane), but their seen texels are real colour. Seen texels are drawn in true colour. Invented ones are greyed (85 %
  toward their own luminance) and dimmed to 62 %, with the edge between the two softened over about five texels. No
  violet lines: the room is context, and fog grey around coloured walls reads like the orbit renders rather than like
  a debug view. A room part with no completion PNG and tag `completed` is toned down all over; `measured` texels, such
  as most of `surroundings`, are drawn as measured.
- **Not a ghost:** room parts are opaque, drawn before the bench scene's ghosts.
- **Kept in the robot's frame.** Surroundings and the rig stand on the floor the cameras measured, so the room is not
  flattened onto the app's floor. Only if the floor's highest vertex would rise above the app's floor (y = 0, less
  2 mm) is the floor moved straight down by that much, so it never shows above the operator's feet. On the scans of
  2026-12-03 and 12-15 it lies about 0.1 m below the app's floor and is not moved.
- **Kept off the operator:** nothing of the room except the floor is drawn within 0.4 m of the head, measured
  horizontally at any height and fading over 0.1 m, so the operator never stands inside a tripod. Room geometry the
  eye sees in front of the bench volume (the bench, the robot and the controls on it) is drawn faint (30 % dither),
  except at table height: up to 3 cm over the bench top it stays solid, because there the support extension takes the
  place of the hidden virtual bench top. Room geometry in front of, or inside, any protected box (the camera screens,
  the card, every control's box) is not drawn at all, so a control is never behind the room.

Measured on 2026-12-17 (round 6 previews of `12-03-r11a03` and `12-15-r11a`, `just unity-preview-recon-xr`, the
editor on an RTX 4060 Laptop at 2048 x 2048 with 4x MSAA, default eye; the device was not measured):
- **Checks pass on both.** Screens and card 0 px occluded; the right console 1 and 10 px of about 46 500 (the
  12-03 surroundings stand where that console is, which is why every box now drops the room in front of it). Room in
  front of the guarded bench and robot: 26 % and 20 % of their pixels, under the 45 % limit, all of it faint. A test
  tripod 0.56 m from the eye: 16 % in front of the guarded pixels; a test tripod inside 0.4 m: 0 px (about 1 790 px
  with the clearance off).
- **The rigs at the operator.** Both 12-03 camera bodies (no tripods) lie wholly inside 0.4 m of the default eye
  (nearest 0.21 m) and are not drawn; seen from farther back they would read as small light-grey boxes floating about
  0.4 m over the bench's near edge. On 12-15 the left rig is 87 % inside (not drawn from the default eye) and the
  right rig stands 0.9 m away on the far right of the bench, tripod and all.
- **The support extension** (12-15: 0.84 to 0.86 m, out past the virtual bench's right and far edges) neither
  z-fights nor cuts: the virtual top and mat are hidden while a scan shows, and the bench frame stops at 0.81 m.
- **Cost:** bench scene +0.34 and +0.45 ms over no scan; the room adds +0.46 and +0.50 ms more (frame 3.98 and 4.41 ms
  with the room, p90 4.23 and 5.00 ms).

While the room is shown and the scan has a backdrop, the app hides the virtual lab's decorative shell: walls, ceiling,
sign, arena and cones, decor, side room (`ReconSceneBridge.hideWithRoom`); when the scan has a floor, it hides the
lab's floor too (`floorWithRoom`). The bench,
the robot, the camera screens, the consoles and every control stay. The SCAN switch cycles SCAN: ROOM (bench scene and
room), SCAN: BENCH (bench scene with the virtual lab), SCAN: OFF; a scan without room parts keeps a plain on/off SCAN.
The room's switch never affects how the bench scene is drawn.

## Part kinds

The manifest's `part_meta` maps each part's name to the build's notes on it; their `kind` says what the part is. The
format does not depend on it (the table's tag and flags are what a decoder uses), but a reader that wants to treat,
say, the cameras differently should key on `kind`, not on the name.

| kind | name | what it is | flags |
|---|---|---|---|
| `object` | its label's words | a movable thing on the table, or one level of a stack: fitted or measured | drawn |
| `object` with `outside_workspace` | its label's words | a round thing or a box standing on the table past the workspace box, fitted (below) | drawn, unlit, `mixed` |
| `obstacle` | its label's words | a tall fixed thing in the workspace box: an upright box from the table up (`..._column`), or one that hangs with free space under it (`..._overhang`), from its own lower edge up (`bottom_m` in its meta) | drawn |
| `support` | `support` | the table inside the workspace box | drawn |
| `scene` | `scene` | the rest of what the cameras measured inside the box | drawn |
| `wire` | `wires` | every cable found in the colour pictures, as round tubes in one part with its own small texture (one strip per wire); `--no-wires` drops it | drawn, unlit, `mixed` |
| `rig` | `rig_<camera id>` | a fixed Femto Bolt at its calibrated colour pose, sized from Orbbec's drawing, and its tripod fitted to the views (or none) | drawn, unlit |
| `surroundings` | `surroundings_<camera id>` | what that camera's depth measured around the bench that no rig explains (cables, clutter over the edge) | drawn, unlit |
| `support_extension` | `support_extension` | the table past the workspace box, where a found side or a measured edge ends it | drawn, unlit |
| `floor`, `backdrop` | `floor`, `backdrop` | the room's assumed floor and backdrop cylinder | optional, unlit, `completed` |

The last four kinds and the objects with `outside_workspace` come from the room step; `--no-room` drops them all, and
`--no-surroundings` drops all but `floor` and `backdrop`. They are added after the texture atlas and textured outside
it, so the workspace box's object, obstacle and scene parts are byte for byte what they would be without them. The
support's colour can differ only where its matte rule now keeps a dark blob that the depth says rises off the table (a cable heap), rather than
flattening it.

- **`object` with `outside_workspace`.** A thing on the table outside the workspace box (a tape roll, a small box) whose
  shape one fixed camera's picture and depth explain. One part each, taken out of the `surroundings`; what no shape
  explains stays there. It has no wrist views and is not in the atlas.
  - *Name.* The next free `object_<n>`, given a name by colour and shape like every object (`grey_cylinder`); the old
    name stays in `id`.
  - *Classes.* Vertex class 0 is the side its camera sees, 1 the assumed back. A texel's completion is 0 where that
    camera's picture shows it and 255 where it is filled in from the seen ones.
  - *Meta.* `outside_workspace` (true; no other object has the key), `stands_on` (`support`), `accepted` (true),
    `camera` (the id of the camera it was fitted in), `shape` (`cylinder` or `box`), `hollow` (true for an open top with
    an inside, like a roll's), `fit` (the fit's numbers: size, place, scores) and `seen_texel_share` (0 to 1).
  - A reader that means "the things the arm works on" should leave out the objects with `outside_workspace`.
- **`rig`.** One part per fixed camera, holding its body and its tripod in one mesh and one texture atlas (the body's
  192 x 192 texels on the left, the tripod's tube strips beside it). The name says which camera (the calibration's id),
  because a reader may want to hide the camera it is looking through. Kind `rig` replaced `camera` on 2026-12-17; a
  reader must accept kinds it does not know.
  - *Body.* Assumed geometry (vertex class 2): the calibration says where the camera is, and Orbbec's drawing says what
    it is. One lens rule for every camera: the colour lens is the drawing's end lens (labelled "RGB camera"), which also
    puts the depth lens on the colour camera's -x side, as the calibration's depth-to-colour extrinsic says. Where
    another camera's plate sees the body, more than 4 pixels inside its silhouette there (the drawn body sits a few
    pixels off the real one), that is its colour (completion 0). The rest is the median colour of the same face as
    seen on any body, marked completed (255).
  - *Tripod.* A model, not meshed depth: a hub at the body's 1/4-20 mount (36.9 mm behind the front face, from the
    drawing), a centre column, three tapered tube legs to feet on the table's plane (or the floor's, when the tripod's
    depth reaches below the table), and three spreader bars. Its parameters (hub height, the feet's directions and
    distances, column length, leg radius) are fitted in another camera's view to the SAM 2.1 mask of the rig
    (pretrained, prompted from that camera's depth points of the tripod), to that camera's steady depth points of the
    upper legs, and to the plane. Fitted geometry is vertex class 0 within 8 mm of a depth point of the tripod and 1
    elsewhere. Its colour is sampled along the legs where the view's mask (eroded 1 px) covers a texel and nothing
    drawn stands in front; the rest is completed (255) from the seen texels along the same strip (a strip nobody sees takes the median of the
    seen texels). A tripod with too
    little evidence (no view with 100 of its depth points, a fitted silhouette under 800 pixels, or a final IoU under
    0.45) is not drawn: the part is then the body alone, and the meta says why. A guessed tripod is never drawn.
  - *Meta.* The drawing, the size, where the front face sits relative to the colour optical centre (assumed 3 mm
    ahead), the lens and the evidence for it, and the tripod's parameters, view, IoU and number of depth points (or
    `tripod: null` and the reason).
- **`surroundings`.** It is per camera because each one is that camera's depth as a mesh, textured from that camera's
  plate. What a rig explains is the rig's, not this part's: depth pixels within 3 px of another rig's drawn silhouette
  from 3 cm in front of its surface to 25 cm behind it, and depth pixels inside the tripod's SAM mask in this camera's
  own plate (grown 4 px) within 10 cm of the fitted tripod (a real leg the model misses by a few cm). It holds only
  what is near the bench: within 0.45 m of a camera across the table's plane (its tripod), or
  within 0.10 m of the table. It also holds only what is nearer to its camera than the backdrop's 1.6 m far rule;
  beyond that the backdrop still paints what the camera sees, and its texture loses exactly the pixels this part
  covers. The robot and people are removed, and so is anything the scan already draws. Over the workspace's table,
  farther than 0.30 m from a camera, it holds only low clutter (at most 0.10 m above the table): what stands taller
  there is the scan's or the arm's. A depth pixel is kept only where at least 80 % of the frames with depth there agree
  with the median, so what moved during the recording (the arm's cables, which the robot model does not have, a
  person) is not drawn. Three kinds of point are
  dropped as not really there: flying depth pixels across an edge, points another camera sees past, and points in
  front of a drawn part. After the mesh is simplified, its faces are checked once more: a face that a fixed camera
  sees past, or that would stand between a fixed camera and an object or obstacle, is dropped, as are loose pieces
  under 6 cm across. Last, every piece (pieces nearer than 2 cm to each other are one) must rest on something: within
  2 cm of the table, the floor or a rig, or within 5 cm of the backdrop. A piece that rests on nothing is dropped unless
  it is at least 0.40 m across, as only a large surface whose support no camera sees would be. On the 12-03 and 12-15
  recordings the floating pieces measured 0.06 to 0.27 m (flakes by the column, in mid-air over the floor) and the
  largest resting piece 0.40 m. Thin legs that the quad mesh cannot hold become one footprint quad per pixel. Geometry is
  measured (vertex class 0). A texel that the camera's own measured depth agrees with is seen (0). The rest
  (occluded, robot, person, and texels at a depth step, whose pixel mixes both sides' colour) is completed (255),
  coloured from the seen texels beside it.
- **`support_extension`.** It is a separate part, not a larger `support`, and reaches one cell (1 cm) under it. It is
  there only where a found side or a measured edge ends the table past the box, or a thing stands on it there; elsewhere the table ends at the box. It lies 1 mm under the support's plane so the two never fight where they overlap.
  Its colour is winner-takes-all from the plates and made matte as the support's is. Texels no plate sees are
  completed.

These three are not optional: they are measured things a viewer should see, and the headset's tint shows what in them
was completed. They are unlit because, as on every other part, the plates' colour already carries the room's light.

### Where the table ends

`manifest["part_meta"]["support"]["outline"]` says for every piece of the drawn table's edge (`support` and
`support_extension` together) how it is known. A list of straight pieces in order, in `base_link`, metres, the table to
their left seen from above. A piece that does not begin where the one before it ends begins another loop: the largest
comes first, then other pieces of table and holes. Older scans don't have it.

| key | value |
|---|---|
| `kind` | `found`: a straight side the fixed cameras saw, the drawn edge lies on its line. `measured`: the table was seen to end about there, on no straight line. `not_seen`: no camera saw an end there; the drawn table stops at the workspace box, or where its measured surface stops, and **the real one may go on** |
| `why` | some `not_seen` pieces only, why the drawn table ends there: `carried on under <thing>`: something stands past the box (or within 2 cm of its edge), so the table goes on 2 cm past the foot of the farthest such thing, straight over the whole side. `straight on from the found side`: the stretch of a found side's line that no camera saw, up to where the table is cut |
| `from`, `to` | [3] each |
| `seen_m` | how much of the piece was seen; the rest of a `found` one runs along the same line, up to the corner |
| `by` | `found` only: camera id to `depth` or `colour`, which of its pictures the line is from (`{}` for the others) |
| `sd_mm` | `found` only: how far off the line may be, one sigma (null for the others). Sides over 10 mm count as not found |
| `apart_mm` | how far apart two cameras' lines for this side are; not there when one camera alone saw it |

## Limits the decoder enforces

- the header's rules above, and `total_bytes` equal to the bytes given;
- every string and record inside the table, the table before the first blob, and every blob inside the file and after
  the table;
- names unique and non-empty; tags and flags as defined;
- the geometry rules: sizes, finite values, vertex classes 0 to 2, indices below N;
- each PNG starts with the PNG signature and an IHDR of 1 to 4096 px a side; the completion PNG has the colour PNG's
  size, and a part has no completion PNG without a colour PNG.

A file that breaks any of them is refused whole, with the reason. The Bridge keeps drawing the scan it had.

## Changing the format

A change that a version 1 decoder would misread raises `version`. Then update the writer, the decoder and this file
together, run `just gen-recon-scan-golden`, and check that `cd core && dotnet test --filter ReconScan` and
`python3 -m unittest discover -s robot/recon/tests` pass.
