# 14. Camera frames travel as a second, timestamped downlink of JPEG chunks over UDP

## Status

Accepted. The two questions left open in the first draft are recorded under "Resolved questions".

## Context

Root `CLAUDE.md` is explicit that **nothing in this system observes the environment today**: the
robot reports a 57-byte `RobotStateFrame` (`core/Teleop.Core/Pipeline/RobotStateFrameCodec.cs`) and
nothing else. That is no longer true of the hardware. The JetRover carries an **Orbbec DaBai DCW**
depth camera whose colour stream enumerates as an ordinary UVC device, `/dev/video0`, and
`just robot-camera-check` captured a 640×480 frame from it on 2026-10-01. Nothing streams it yet.

Two things want that stream:

1. **An operator view.** The immediate ask: show the robot's camera in the Unity scene.
2. **The research direction.** `docs/proposals/2026-09-29-learned-model-mediated-teleoperation.md`
   puts this ADR first in its plan. Its slow loop needs camera frames whose capture time is known on
   the same clock as every pose, and its classical-predictive-display baseline (delayed video with
   the predicted arm overlaid) needs the same thing.

Requirement 2 is what rules out the easy options. A video player in Unity that shows "the feed"
would satisfy 1 and produce no number. This project's rule is that a figure which cannot be traced
to a stamped, recorded measurement does not count, and `docs/metrics.md` §1 already defines the
stamps (`t_capture`, `t_send`, `t_recv`, `t_playout`, `t_render`, `t_photon`) every sample must
carry. A camera frame is a sample.

Facts about the existing system that shape the decision:

- **The ports in use.** `Teleop.RobotHost` listens on UDP 6000 (Cartesian commands) and 6002
  (joint-angle commands, uplink only); the operator receives state replies on 6001.
- **Reply targets.** As of branch `robothost-reply-to-sender` (not yet on `main`), RobotHost replies
  to the source address of the latest command instead of a configured `--remote-host`. This ADR
  reuses that model rather than inventing a second one.
- **The robot clock.** `Teleop.RobotHost/Time/MonotonicClock.cs` is `Stopwatch`, which on Linux is
  `CLOCK_MONOTONIC` at 1 GHz. V4L2 drivers stamp each captured buffer on `CLOCK_MONOTONIC` as well
  (`V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC`). A frame's capture time is therefore available in exactly
  the clock domain `ClockSync` already relates to the operator's, without a second synchronisation.
- **Clock sync is a property of the pose path.** `Time/ClockSync.cs` builds its offset estimate
  from four-timestamp round trips on the command/state exchange (ADR 0002, ADR 0008). A one-way
  video stream produces no round trips of its own.
- **`.tlog` is a line-oriented text format** with a 512-byte line limit
  (`Recording/RecordFormat.cs`, `Recording/CLAUDE.md`). Readers skip unknown tags while still
  folding them into the checksum, so adding a tag is forward-compatible. A JPEG does not fit in a
  line and should not try.
- **Core may not do I/O, threads or allocation on the hot path** (invariants 3 and 8). Sockets and
  texture upload belong to the hosts; anything pure (wire encoding, reassembly) can live in Core and
  be tested headlessly.

## Decision

### 1. A separate stream on its own port, never multiplexed into `RobotStateFrame`

Frames go robot → operator on their own UDP flow. The pose downlink stays exactly as it is.

The pose stream is 57 bytes per reply and every latency figure in the project rides on it. Putting
tens of kilobytes per frame on the same flow would make pose loss and pose delay depend on picture
content, and would break the reply-per-command invariant `RobotEndpoint` relies on. Separate flows
keep each stream's loss and delay attributable to itself.

**Ports:** the robot-side camera sender listens on **UDP 6003**. The operator binds a local port of
its choosing (default **6004**) and sends from it.

### 2. The operator subscribes with a keepalive; the sender streams to its source

The operator sends a small fixed-size **subscribe datagram** to robot port 6003 once a second. The
sender streams frames to the source address and port of the most recent subscribe, and stops when
none has arrived for **3 s**.

This is the same reply-to-sender model RobotHost now uses, for the same reasons: no configured
operator address, NAT-correct by construction, and the Quest or the PC can be the viewer without a
redeploy. The timeout matters more here than for poses: an unsubscribed sender would otherwise keep
pushing megabits per second at an operator who has gone, possibly through a Tailscale relay.

The subscribe datagram carries a requested maximum frame rate, so a viewer on a constrained link
can ask for less.

### 3. JPEG frames, split into chunks of at most 1200 bytes

Each frame is one JPEG, split into chunks small enough to never fragment at the IP layer. 1200
bytes leaves room for IPv4/UDP headers and for WireGuard's overhead when the path is Tailscale
(1280-byte inner MTU).

Every chunk carries a fixed little-endian binary header, then its slice of the JPEG:

| Field | Type | Meaning |
|---|---|---|
| `magic` / `version` | `u16` / `u8` | rejects anything that is not this protocol, and old versions |
| `frameId` | `u32` | increments per frame; wraps |
| `chunkIndex` / `chunkCount` | `u16` / `u16` | position of this slice within the frame |
| `captureTicks` | `i64` | **driver** buffer timestamp, robot domain (see §4) |
| `sendTicks` | `i64` | when the frame's first chunk was handed to the socket, robot domain |
| `ticksPerSecond` | `i64` | robot clock rate, per ADR 0008 |
| `width` / `height` | `u16` / `u16` | decoded size, so the receiver can allocate once |
| `payloadBytes` | `u16` | bytes of JPEG in this chunk |

There is no retransmission. A frame missing any chunk when a newer frame completes is discarded and
counted. The receiver only ever moves forward: a completed frame older than the one already shown is
dropped rather than displayed. For a live view, a late frame is worse than no frame.

**The camera produces the JPEGs itself.** `just robot-camera-check` lists the DaBai's colour stream
on 2026-10-01 as offering `MJPG` at 640×480 through 1920×1080, every size at 5–30 fps (and raw
`YUYV` only at 640×480 for anything above 5 fps). The sender therefore forwards the camera's own
compressed frames without decoding or re-encoding them: there is no encode stage on the Nano to cost
CPU or add latency. The default is **640×480 at 30 fps**. The timestamp spike (resolved question 1) showed the
camera's own latency is about one frame period, so 30 fps halves it (32 ms against 68 ms at 15 fps)
for twice the bandwidth, which the lab LAN carries easily.
UVC cameras sometimes omit the Huffman tables (`DHT`) from MJPEG frames, which some decoders refuse.
An early acceptance check is that a raw frame from the device decodes in `Texture2D.LoadImage` on
the Quest; if it does not, the sender inserts the standard tables, which is a byte-level splice and
not a re-encode.

JPEG rather than H.264/WebRTC because every frame is independently decodable, so one lost chunk
costs one frame and not a group of pictures. Each frame also carries its own timestamps, and the
receiving side is `Texture2D.LoadImage` in Unity with no plugin or Android codec negotiation. The
price is bandwidth: this camera's frames measured about 42 KB at 640×480, so about 10 Mbit/s at
30 fps (5 Mbit/s at 15 fps). That is fine on the lab LAN and is the reason H.264 stays an option
for later (see "Not decided here").

### 4. The capture stamp is the driver's buffer timestamp, or it is unset

`captureTicks` is the V4L2 buffer timestamp, which the driver takes at capture on
`CLOCK_MONOTONIC`. It is **not** the time the sender process happened to read the buffer: that
would fold queueing inside the capture stack into a number labelled "capture".

A capture implementation that cannot obtain the driver timestamp must send `captureTicks` as unset
(the same `LatencyTrace.Unset` sentinel, `long.MinValue`) rather than substituting its own read time. A
frame with an unset capture stamp is still displayed. It simply contributes to no capture-based
metric. This is invariant 10 applied to data: a stand-in that looks like a measurement is worse
than an honest gap.

Before any capture-based number is cited, the sender's clock domain must be checked on the device:
its `CLOCK_MONOTONIC` and RobotHost's `Stopwatch` must agree. They should by construction; the check
is cheap and the failure would be silent.

### 5. Operator-side conversion reuses the pose path's `ClockSync`

Robot-domain stamps on a frame are converted to the operator's timebase with the **existing**
`ClockSync` estimate maintained by `OperatorEndpoint` on the pose path. The video stream gets no
synchronisation of its own.

Consequences, stated here so nobody discovers them in a plot: frame latency figures exist only while
the pose path is running and synced (`ClockSyncDiagnostics.IsSynced`), are only as accurate as that
estimate, and carry its uncertainty. Frames received before sync, or while it is lost, are shown but
produce no latency samples.

### 6. Pure parts in Core, I/O in the hosts

- **Core: a new `Camera/` folder** with the chunk codec (encode and decode one chunk header plus
  payload, allocation-free, caller-owned spans like `ICommandCodec`) and a **frame reassembler**:
  a fixed number of preallocated frame slots sized for the declared maximum frame (256 KB), newest
  wins, counting incomplete and out-of-order frames. Both are deterministic and headlessly testable,
  including against loss, duplication and reordering from the existing `EmulatedTransport`
  impairments.
- **No `Contracts/` interface and no registry entry yet.** There is one wire shape and one
  reassembly rule, not a family of competing implementations. The moment there is a second way to
  decide which frame to show (a jitter buffer for video, say), that becomes a `Contracts/`
  interface and a research axis like `Buffering/`, through its own ADR.
- **Robot side: `core/Teleop.CameraHost/`**, a sibling .NET project to `Teleop.RobotHost`. It
  captures the camera's MJPEG frames as they are, stamps, chunks, and serves subscriptions. See
  resolved question 1 for why it is .NET and what has to be proven first.
- **Unity: a new `Bridge/CameraFeedBridge.cs`.** It owns the socket, sends the keepalive, stamps
  `t_recv` at socket dequeue (`docs/metrics.md` §1 warns what happens otherwise), feeds the Core
  reassembler, decodes with `Texture2D.LoadImage`, and draws on a panel in the scene. It is the
  first `Bridge/` code that uploads textures every frame, so it **needs human review and an IL2CPP
  Quest build**; `just bridge-check` will compile it and catch nothing else.

### 7. The panel is world-locked, not head-locked

The feed is drawn on a quad fixed in the scene, near the arm proxy, never attached to the head.
Video that moves with the head while its content lags the world is a textbook sensory conflict, and
this project's human-factors survey (`docs/literature/human-factors.md`) is explicit about how
little is known about what operators tolerate. Placement is configurable. The default is beside
the arm proxy (resolved question 2).

### 8. Recording: metadata in the `.tlog`, pixels in a sidecar

- **A new `.tlog` tag, `CV`**, one line per frame with its id, chunk count, byte count, completeness,
  and every stamp the frame acquired (`t_capture`, `t_send`, first and last chunk `t_recv`,
  decode end, `t_render`), unset where absent. The tag is additive, so the format version does not
  change and existing readers skip it.
- **JPEG payloads go to a sidecar file next to the session** (`<session>.frames`: length-prefixed
  JPEGs in arrival order, keyed by `frameId`), listed in the run manifest with its checksum.
  `verify` keeps operating on the `.tlog` alone. A replay that needs pixels reads the sidecar.

### 9. Metrics, defined in `docs/metrics.md` by the PR that first emits them

- `camera_owd_ms`: last-chunk `t_recv` minus `t_send`, ClockSync-converted.
- `camera_capture_to_render_ms`: `t_render` minus `t_capture`. The software estimate of
  glass-to-glass latency, the video counterpart of M2P.
- `camera_frame_dropped`: one sample per frame discarded as incomplete, superseded or late.
- A stage breakdown: capture→send, transit, reassembly, decode, render. It must sum to
  `camera_capture_to_render_ms` within tolerance, as `docs/metrics.md` §2 requires of M2P's.

`camera_capture_to_render_ms` gets one physical validation before it is cited, as M2P does
(ADR 0003): the camera films a millisecond counter rendered in the headset or on the operator's
monitor, and the photographed difference is compared with the software figure.

## Resolved questions

Decided 2026-10-01 by the project owner.

1. **The robot-side sender is a new sibling .NET project, `core/Teleop.CameraHost/`**, deployed
   like `Teleop.RobotHost` with its own `just` recipe and systemd unit. That gives one toolchain, one
   deploy story and one clock implementation (`Stopwatch`) on the robot. It was chosen over a Python
   sender because `robot/` is documentation-only and the ROS workspace's repository target is
   unsettled (the existing `jetrover-teleop-ros` should not receive new pushes until a destination
   is chosen).

   The cost is that .NET has no V4L2 API, so reading driver buffer timestamps needs P/Invoke on the
   V4L2 ioctls (`VIDIOC_REQBUFS`, `VIDIOC_QBUF`, `VIDIOC_DQBUF`, `mmap`). **The first
   implementation step is a spike proving that `VIDIOC_DQBUF` timestamps can be read from .NET on
   the Jetson** and that they agree with `Stopwatch.GetTimestamp()` (§4). If the spike fails, §4
   still holds: the sender ships with `captureTicks` unset, and this decision is revisited rather
   than worked around with a read-time stamp.

   **Spike result, 2026-10-01: passed** (`just camera-timestamp-spike`, on the Jetson over the LAN):
   - `Stopwatch.Frequency` is 1 GHz, and a direct `clock_gettime(CLOCK_MONOTONIC)` fell between two
     `Stopwatch` reads in 1000 of 1000 samples: Stopwatch is `CLOCK_MONOTONIC` on this machine.
   - Every frame (`uvcvideo`, "Orbbec DaBai DCW RGB Camera") carried
     `V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC` with source **start of exposure**.
   - Age at dequeue (Stopwatch now minus driver stamp) is about **one frame period**: p50 68 ms at
     15 fps, p50 32 ms at 30 fps. Because the stamp marks the start of exposure, that age is the
     camera's own exposure, readout and USB transfer, before any software sees the frame. The
     camera, not the network, is the first and largest stage of the breakdown in §9, and it
     shrinks with frame rate.
   - Measured frame interval 68 ms at 15 fps and 32–36 ms at 30 fps; one dropped frame per run, at
     stream start.
   - Frames are about **42 KB** at 640×480 at either rate (about 5 Mbit/s at 15 fps, 10 Mbit/s at
     30 fps), and **every frame includes Huffman tables**, so §3's DHT-splice fallback is not needed
     for this camera.
2. **The panel sits beside the arm proxy**, world-locked, at roughly the proxy's height. The
   backdrop layout (delayed video behind the proxy, predicted arm on top, the classical predictive
   display) is deferred. It needs the camera's extrinsic calibration to line up with the proxy, and
   that calibration is its own piece of work, most likely together with depth.

## Not decided here

- **Depth.** The DaBai's depth stream needs Orbbec's SDK, not V4L2. It belongs to a later ADR, most
  likely together with camera-to-base calibration.
- **H.264 or WebRTC.** Revisit if JPEG bandwidth or Quest decode time turns out to be the limiting
  stage in the breakdown. The breakdown is what decides, not an argument made now.
- **Emulated impairment of the video flow** in live Unity sessions. The Core reassembler is tested
  against impairments headlessly from the start; wiring a camera flow through Unity's impairment
  controller can follow once the real stream exists.
- **Any consumer other than the display.** Frames reaching a world model, a perception stack, or a
  predictor is the proposal's later work and goes through its own ADR.

## Consequences

- The operator can see the robot's workspace, and every frame shown carries a capture time on the
  synced clock, so the first camera-latency figures are produced by the same instruments as every
  other latency figure here.
- Root `CLAUDE.md`'s statement that nothing observes the environment, and the corresponding lines in
  `README.md` and `core/Teleop.Core/Plant/CLAUDE.md`, become false once this lands and must be
  updated in that PR. The world-model direction paragraph stays as it is: a camera feed shown to a
  human is not a model of the world.
- The robot gains a second long-running process, `Teleop.CameraHost`, with its own systemd unit and
  deploy recipe, independent of `Teleop.RobotHost` so that a camera fault cannot stop arm control.
- The video stream's latency is only measurable while the pose path is synced (§5). A session that
  only watches the camera has no latency numbers by design.
- Bandwidth is about 10 Mbit/s at the defaults (640×480, 30 fps); a viewer can request less (§2). Fine on the lab LAN; poor through a Tailscale DERP
  relay. Camera latency figures must record which path they used, as pose figures already must.
- `Bridge/CameraFeedBridge.cs` is new code under human review, and only an IL2CPP Quest build
  verifies it.

## Amendment (2026-10-25): the default capture size is 640×360

**640×480 was cutting off the sides of the picture.** The robot's camera reports itself as the Orbbec
DaBai **DCW** RGB Camera, and its sensor is 16:9. Its 4:3 sizes are the middle of that sensor, not
the whole of it squeezed. On 2026-10-25 the same scene was saved at 640×480, 1280×720 and 640×360
(`just deploy-camerahost <size>`, then `just camera-probe 5 0 <file>`; the frames are in the
gitignored `recordings/camera-check/`). Landmarks visible in both 640×480 and 1280×720 sit 335 and
510 px apart, a scale of 1.52. So 640×480 spans 640 × 1.52 ≈ 973 of the 1280 px in width, about
**76%**, but the full height. 640×360 shows the same scene as 1280×720. If the DCW's colour camera
is as wide as the plain DaBai's published 71° (a third-party figure; none was found for the DCW),
640×480 showed about 56° of it.

**The default is now 640×360 at 30 fps:**
- `Teleop.CameraHost serve`'s own default;
- `just deploy-camerahost`, whose `size` parameter (`WIDTHxHEIGHT`) is new.

A 640×360 frame measured 42 KB against 48 KB at 640×480 (about 10 Mbit/s at 30 fps), so the whole
width costs nothing extra. The price is detail: 640 pixels across the full width instead of about
842, so about 24% fewer pixels per degree. 1280×720 has the full width and 1.5× the detail of
640×480, but measured 120 KB a frame (about 29 Mbit/s), and the headset decodes every frame on its
main thread. It was left as an option, for after the headset's `last decode` time has been checked
at that size.

The camera's MJPEG sizes, as `just robot-camera-check` lists them on 2026-10-25: 320×180, 320×240,
640×360, 640×480, 1280×720, 1280×960, 1440×1080 and 1920×1080. Both receivers already accept a
16:9 frame. `CameraFeedBridge` sizes its panel by the frame's aspect, so it becomes about 43 × 24 cm
instead of 32 × 24 cm, and both receivers take frames up to 256 KB with 4 MB socket buffers. Camera
latency figures recorded before this date were at 640×480.


## Amendment 2 (2026-11-02): a sender on another host, several feeds, rendered frames

The simulated FR3 Duo in Isaac Sim streams two rendered cameras to the lab's screens (ADR 0032): the
head camera, which is also the one recorded, and a third-person view.

1. **A feed is identified by host and port.**
   - **Where `CameraFeedBridge` gets its address:** either the JetRover's config with discovery, as
     before, or the FR3 operator's `fr3_connection.json` `RemoteHost`.
   - **Several feeds use several robot and local port pairs.** The FR3 has head 6003 to local 6004,
     and third-person 6007 to local 6014.
   - **§2's subscription is unchanged:** one subscriber per sender port, the newest keepalive wins.
2. **A sender other than `Teleop.CameraHost` may implement this wire.** Isaac's renderer does, in
   Python, pinned to the C# codec and sender by a golden file the C# tests write.
3. **The capture stamp of a rendered frame** is the sensed time of the robot state the frame shows,
   on the host's CLOCK_MONOTONIC. It is never the render or send time, as §4 requires of a camera's
   stamp.
4. **Two feeds double the headset's main-thread decode cost.** The log reports the decode time per
   feed. Lowering the requested frame rate is the first remedy.
5. **Recording frames for training** is a consumer other than the display, so it is ADR 0032's, as
   "Not decided here" requires. Emulated impairment of the video flow stays undecided.

## Amendment 3 (2026-11-12): CameraHost records into sessions

ADR 0036 turns the headset's takes into LeRobot datasets, the real JetRover's included, and a real take holds no camera
frames today. A second camera client cannot record them: §2 serves one subscriber, so it would take the feed from the
headset. CameraHost records them itself.

1. **`--record-control <file>`** (the robot's `~/recordings/.active`). CameraHost follows the control file as the
   driver's `session_log.py` does:
   - it is polled every 0.5 s;
   - while it names a session, CameraHost writes `camera.jlog` and `camera/front.rgb.frames` into it;
   - an existing log is never truncated: after a restart it writes `camera.2.jlog`, with `.2` sidecars.
2. **The format is the Isaac renderer's** (`trainer/contract/SESSION_FORMAT.md`, "The robot's camera"), so one reader
   serves both:
   - a `JSES` header (writer `camera`, CLOCK_MONOTONIC nanoseconds);
   - `CM` (name `front`, width and height; no intrinsics, since none are calibrated);
   - one `VF` per frame, whose `stateSensed` is the frame's `captureTicks` (§4: the start of exposure, on RobotHost's
     clock);
   - `FD` for a frame not recorded, `FS` per sidecar, and the `END` trailer.
3. **The frames are the camera's own MJPEG bytes,** recorded unchanged (§3: no encode on the Jetson). That is all of
   them, at the capture rate.
   - **Only into takes, by default:** sessions whose `session.json` has a `scenario` (ADR 0033). Another session, such as
     an automatic one opened whenever the headset drives the arm (ADR 0023 decision 4), gets a `camera.jlog` with no
     frames. Recording every session would fill the Jetson's disk with video nobody asked for, and then no take could
     start. RobotHost still finds the writer's trailer. `--record-frames all` records every session.
   - **A frame with no capture stamp** on CLOCK_MONOTONIC (§4) is not recorded. It gets an `FD` (`unstamped`), since
     nothing could join it to the joints.
4. **Recording never slows the stream.** Frames go through a bounded queue to a writer thread. A full queue drops the
   frame from the recording with an `FD`, never from the stream. The writer stops below a free-disk floor, with an `ER`.
5. **RobotHost waits for it** (`--auto-record-writer camera:30`, `deploy-robothost`). It checks the `FS` lines and lists
   `camera/` in `files.sha256`, so `sha256sum -c` covers the frames. The manual `just record-stop` hashes writer folders
   too.
6. **Cost:** about 42 KB a frame at 640×360, so about 4.5 GB an hour at 30 fps, on the Jetson until the take is copied
   off (ADR 0036 decision 7).

## Amendment 4 (2026-11-25): recording the three cameras for calibration, and their calibration

On 2026-11-24 the user said the cameras are placed as they want for data collection, with one exception: the DaBai
(`front`) sits in a third-person spot behind the robot for now, not on the arm. The two Femto Bolts are the robot's
`left` (USB 1.4.3, serial CL8K14101J3, port 6008) and `right` (USB 1.4.2, serial CL8K14101EY, port 6009). Their
CameraHost senders stream 1280x720 colour; the DaBai streams 640x360 on 6003. Only the DaBai records into sessions.

**Recording every frame.** `Teleop.CameraHost probe --save-dir <folder>` keeps every complete frame as a JPEG named by
its capture stamp (the sender's clock, which all three senders on the Jetson share), plus `frames.csv`.
`just camera-calib-record <label> <seconds> <max fps>` runs one such probe per feed at once into
`recordings/calibration/<UTC>-<label>/`. It moves nothing, and the headset loses the feeds while it runs.

**The first recording.** `20261124T235328Z-charuco` ran for 120 s at about 4 fps per feed (the PC reached the robot only
over relayed Tailscale). The user moved a box with a ChArUco board through the views: 7x9 squares, 28 mm squares,
21 mm markers, DICT_5X5, ids 0-30. The board is described in the recording's `board.json`. Copies are in the C:
checkout's `recordings/` (gitignored) and in the cluster archive under `teleop-data/real-cameras/calibration/`
(docs/explorer-cluster.md "Data from the GPU machine"). `camera-calib-record` and `femto-record` store there themselves.

**Calibration** (`scripts/gpu/charuco_calibrate.py`, written to the recording's `calibration.json`). It uses only still
views: the board's corners moved under 1.5 px since the same camera's previous frame.

| camera | frames with the board / still | intrinsics rms | fx, fy | field of view |
|---|---|---|---|---|
| front (DaBai) | 66 / 36 | 0.40 px | 335, 332 | 87 x 57 deg |
| left (Femto Bolt) | 193 / 153 | 0.37 px | 778, 768 | 79 x 50 deg |
| right (Femto Bolt) | 142 / 101 | 0.37 px | 775, 766 | 79 x 50 deg |

Orbbec gives the Femto Bolt's colour field of view as 80 x 51 deg, which agrees with the left and right rows.

The poses come from a joint solve over 73 board positions that two or more cameras saw within 120 ms. The intrinsics
are fixed, and the solve fits the camera poses and board poses together under a Huber loss.
- Reprojection rms 0.62 px for left, 0.53 px for right and 0.91 px for front.
- Before the joint solve, the pairwise poses' front->left->right loop missed the identity by 0.99 deg and 8.6 mm.
- Right is 46.7 cm from left and front is 17.8 cm from left, in left's frame.
- As a visual check, the board's corners were drawn from the left camera's pose and the calibration alone into the
  right and front images, and they land on the board.

**Not done:**
- **The cameras' poses in the robot's base frame.** This needs a link to the robot: the arm seen with its joint
  states, or the board at a known spot on the robot.
- **The DaBai's pose.** It is only valid while the camera stays in its current temporary spot.
- **Depth.** `just femto-record` (robot/femto) records the Femto Bolts' depth, IR and colour through Orbbec's SDK,
  installed in user space on the Jetson. It is written but has not run: whether the depth engine runs on the Jetson
  Nano is the first thing to find out.
- **Moving either Femto Bolt invalidates its pose.** Record a new calibration after any change.


## Amendment 5 (2026-12-02): femto-record's depth modes and the DaBai's depth

`just femto-record` has recorded both Femto Bolts' depth since 2026-12-01. It now also takes the Femto Bolts' depth mode
(`nfov_unbinned`, the default, `nfov_binned`, `wfov_binned`, `wfov_unbinned`) and, with `dabai=true`, the DaBai DCW's depth
and colour through Orbbec's SDK v1, as `front`.

- **The DaBai's sender** `teleop-camerahost` stops for such a capture, so the headset loses the `front` feed, and comes
  back on every exit path.
- **No take records the DaBai's frames meanwhile.** RobotHost then completes the take noting that `camera.jlog` is missing.
- **Disk.** The recorder keeps 3.5 GB free and says how much a recording will take before it starts.

The design, its checks and its costs are docs/adr/0040 amendment 1.

## Amendment 6 (2026-12-02): femto-record's settings for reconstruction

`just femto-record` takes opt-in settings through its environment:
- the SDK's soft filter;
- other device properties;
- a warm-up, with the device temperature logged;
- hardware sync roles and depth delays (secondaries first; a secondary with no trigger stops the run);
- the SDK's host depth filters, written beside the raw depth.

Unset, nothing changes. Whatever the recorder changes it sets back when it ends, and it records every value in
`calibration.json` and `summary.json`. The probe lists every property with its range. The design, the evidence (the near
work zone is 98–99% valid; the free-running Femto Bolts interfere in about 2–3% of frames) and the A/B runs are
docs/adr/0040 amendment 2. CameraHost, sessions and `camera.jlog` are unchanged.

## Amendment 7 (2026-12-16): an observer beside the primary viewer

A sender streams to one viewer, the newest keepalive's source (§2). The scene watcher (docs/adr/0040 amendment 3, the
staleness check; docs/recon-scan-watch.md) compares the Femto Bolts' live colour with the session's scan. It runs on the PC
while the headset watches the same feeds. Under §2 its keepalives would take the feeds from the headset, and the two would
trade them every second.

**Decision: a second role, the observer.** The keepalive gains version 2, one byte longer: `13 u8 role` (0 primary, 1
observer). A version-1 keepalive is a primary, as before.

- **One primary and at most one observer per sender.** Each is tracked on its own, with the same timeout. The newest
  observer keepalive wins among observers.
- **An observer never displaces the primary and never counts as one.** Its keepalives do not touch the primary's
  subscriber, pacer or counters. `CameraSubscribeCodec.TryDecode` (primaries only) returns false for it.
- **Rate cap.** An observer gets at most `ObserverMaxFramesPerSecond` (2). A request of 0 or above the cap gets the cap.
  It is paced on capture time by its own `FramePacer`, which has the same tenth-of-a-period slack as the primary's.
- **The same chunks.** A frame sent to both carries one frame id and one stamp. A frame that only one of them takes still
  consumes an id, so the other sees a gap. The reassembler does not count a gap as a loss: only a frame it saw part of
  counts (§3).
- **Nothing changes for a primary.** `OfferFrame`'s outcome and the counters in the stats line are still the primary's.
  The observer's counters are separate.
- **An old sender ignores a version-2 keepalive.** An observer of an old sender receives nothing rather than taking the
  stream. The watcher's live source then exits non-zero and says why.
- **A version-2 keepalive with an unknown role is refused,** so a later role is never mistaken for a primary.
- **The Isaac renderer's copy** (`robot/isaac/teleop_isaac/camwire.py` and `camfeed.py`, ADR 0032 decision 3) does the
  same. `golden/camera-wire-v1.json` gains `roleKeepalives` and a `streamer` scenario (a primary and an observer coming
  and going, and who gets each frame), written by `CameraWireGoldenTests`.

RobotHost's joint port has the same one-subscriber rule. Its observer is ADR 0018's to define.

## Amendment 8 (2026-12-17): the Femto Bolts' senders read the resident Femto service

ADR 0040 amendment 5 puts both Femto Bolts under one resident process, `femtod`, because the Orbbec SDK and V4L2
cannot hold a camera at once. The left and right senders therefore stop opening the cameras themselves.

**Decision.** `Teleop.CameraHost serve --device femtod:<label>` reads that camera's colour from the service's tap
(`docs/femtod-protocol.md`):
- the camera's own 1280x720 MJPEG bytes, not re-encoded;
- each with its capture stamp on CLOCK_MONOTONIC, the clock the V4L2 stamps used.

Everything after capture is unchanged: the wire to the headset, the observer role (amendment 7), pacing, recording.

**Fallback** (`docs/femtod-protocol.md` §1). The sender opens the camera through V4L2, by its USB port's stable
`/dev/v4l/by-path/` colour node (`--fallback-device`), only when femtod's control socket has not answered for longer
than `--fallback-timeout` (default 10 s). Tap frames count as hearing from the service, so the sender asks `status`
only while the tap is silent; a silent tap with the service answering (the camera not streaming, the tap socket
missing) is logged and waited out on the tap, never a reason to take the camera from femtod. On V4L2 it asks
`status` every 2 s and, at the first answer, closes V4L2 and returns to the tap. So the headset keeps its side views
while the service is down, and gives the camera back as soon as it is up. A tap that stalls past the capture stall
timeout is reconnected, as a stalled V4L2 device is reopened.

The decision is a pure class with an injected clock (`Femtod/FemtodFallbackPolicy.cs`), tested across its states.
The sender logs each transition (`[camera] falling back to V4L2 ...`, `[camera] femtod answers again ...`), and its
`[stats]` line names the source and counts tap frames, frames femtod dropped (gaps in the tap's `seq`), fallbacks,
returns and status answers. A frame whose tap header lacks the monotonic flag (or carries a zero stamp) is sent
with the stamp unset (§4), never a substitute. The DaBai's sender (`--device auto`) is unchanged.

**Deploy.** `just deploy-camerahost-femto` installs the two units (`robot/systemd/teleop-camerahost-left.service`,
`-right.service`; names `femto-record.sh` stops and starts) and their wrappers, after printing and backing up what
was there; `just deploy-camerahost-femto v4l2` is the way back to plain V4L2.

**Consequence.** A re-scan no longer stops the senders: the headset's side views and the scene watch's feed stay up
through it.

## Amendment 9 (2026-12-30): depth for the live scan has a socket of its own

The Femto Bolts' depth doesn't use this ADR's wire: `femtod` hands it to the live scan through sockets that are asked for each
picture (ADR 0040 amendment 21, `docs/femtod-protocol.md` section 9). The colour tap and the wire to the headset are unchanged.
