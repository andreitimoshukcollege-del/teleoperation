# femtod: the resident Femto Bolt service

`femtod` is `robot/femto/femto_record.cpp`'s `--serve` mode (docs/adr/0040 amendment 5). It runs on the robot's Jetson
under systemd (`teleop-femtod`) and owns both Femto Bolts. It serves three kinds of client:
- **recordings:** `still` and `record` for the scene scan and the re-scan;
- **the colour tap:** for CameraHost's left and right senders (docs/adr/0014 amendment 8);
- **status:** for people and scripts.

This file is the contract between them. Anything not written here is an implementation detail of one side.

## 1. Files and lifecycle

| What | Where |
|---|---|
| Binary | `/home/jetson/orbbec/femto_record_v1`, the same binary as `just femto-record`, started with `--serve` |
| Config | `/home/jetson/femto/femtod.conf` (section 6); `--config <file>` overrides |
| Run directory | `/run/teleop-femtod/` (systemd `RuntimeDirectory=`); `--run-dir <dir>` overrides (tests) |
| Control socket | `<run dir>/control.sock` |
| Colour taps | `<run dir>/tap-<label>.sock`, one per camera (`tap-left.sock`, `tap-right.sock`) |
| Depth taps | `<run dir>/depth-<label>.sock`, one per camera (section 9) |
| Recordings | `<recordings_dir>/<UTC>-<label>/`, default `/home/jetson/recordings/depth/`, femto-record's layout (section 4) |

Every socket is a Unix-domain `SOCK_STREAM` socket. Each is created with mode 0660, group `jetson`, so the `jetson`
user (CameraHost, `femto-record.sh`, the recon scripts over ssh) can connect while the service runs as root, as the
recorder does under `sudo` today. A stale socket file is unlinked before `bind`.

**Startup order.** The service binds the control socket **before** it opens any camera, so a client can always ask it
what it is doing. Then it opens the cameras, retrying each missing or busy one every second. Each camera has a state:

| state | meaning |
|---|---|
| `opening` | not yet streaming: the service is trying to open it |
| `busy` | the camera is present, but another process holds it (CameraHost's V4L2 fallback, a stray recorder) |
| `missing` | not on the USB bus, or without its 12 V supply (depth cannot start on hub power) |
| `streaming` | frames are arriving |

The service never exits because one camera is missing: it serves the other and keeps retrying. It exits non-zero only
on a bad config, or a run directory it cannot use.

**The V4L2 fallback handshake** (CameraHost's side, docs/adr/0014 amendment 8):
1. A sender reads its camera from the tap.
2. It falls back to V4L2 only when the **control socket has not answered** a `status` for longer than its fallback
   timeout (default 10 s). That means the service is down, not just restarting. A service that answers, in any state,
   is never a reason to open V4L2: if it says `missing`, V4L2 cannot open the camera either.
3. While on V4L2, the sender asks `status` every 2 s. As soon as the service answers, the sender closes V4L2 and
   connects to the tap. The service sees its camera go from `busy` to `streaming` within its 1 s retry.

`femto-record` (manual recordings and the DaBai) stops both the senders and `teleop-femtod` for its run, and always
starts them again, using its EXIT trap and systemd timer. So nothing competes for the cameras while it records.
It stops `teleop-femtod` only when it is active, and then starts it again; it never starts a femtod that was off.

**The unit** (`robot/systemd/teleop-femtod.service`, installed by `just deploy-femtod`): runs as root (the SDK opens
the cameras' USB devices directly, and its udev rules are not known to be installed), `WorkingDirectory=` the SDK's
`lib/` (`/home/jetson/orbbec/sdk-lib`, a link `femto-record.sh` keeps: the SDK reads its config xml and loads its
depth engine from there), `Restart=on-failure` after 1 s, ordered `Before=` the left and right senders (ordering only).
More than 5 starts in 600 s stops the restarts (`StartLimitIntervalSec`/`StartLimitBurst`: a camera that crashes the SDK
on open does not restart it forever). `ExecStartPre` makes `/dev/shm/femtod` owned by `jetson` (mode 0775), so the
client can delete a still the service wrote there; the service also gives every folder it creates to `user`.
On SIGTERM the service ends a running job and tells its client: a `record` ends as on `stop` (written up to the last
frame, `done` with `"stopped":true`); a `still` that is not finished fails with `stopped` (its folder is removed, as
for any failed still). The final line is delivered, for up to 2 s, before the service sets back what it changed on the
cameras (free-run, the soft filter) and unlinks its sockets. `TimeoutStopSec=45` bounds the stop and, separately,
`ExecStopPost` (its worst case is about 35 s). If the SDK's thread ends with an exception the service
cannot recover from in place, it marks the cameras `opening` with the reason, stops, and exits 1, so systemd restarts
it (an SDK error while a camera streams only reopens that camera). After a crash or a kill, the unit's `ExecStopPost` sets the cameras back to
standalone sync when `sync_roles` is set and re-enumerates a camera whose V4L2 nodes the SDK left detached, as
femto-record's EXIT trap does.

## 2. The control socket

One request per line: UTF-8 text ending in `\n`, at most 1024 bytes, words separated by single spaces, with options as
`key=value`. Each reply is one or more JSON objects, one per line.

- **Short commands** (`status`, `stop`) reply with exactly one line.
- **Jobs** (`still`, `record`) reply with an `accepted` line at once, then a final `done` or `failed` line. The final
  line comes on the same connection, which the client keeps open. The job's folder exists when `accepted` is sent, and
  the line names it (`dir`), so a client can read the frames as they are written (section 4). A folder that cannot be
  made is a `write_failed` error reply in place of `accepted`.
- A client that disconnects does not cancel its job. The job finishes, and its result is logged and kept in `status`'s
  `last_job`.
- One job runs at a time. A second job request gets `busy` at once.
- A client may half-close (shut down its write side) after its request: the service still sends every reply line, the
  final one included, and then closes.
- At most 64 control connections at once; the 65th gets `busy` (`too many control connections`) and is closed. A
  connection with nothing pending that sends nothing for 60 s is closed. A client that sends requests without reading
  the replies is throttled (its requests are read once its unread replies drop below 256 KiB), never dropped.
- Text and paths in replies are JSON-escaped in full: every control character as `\u00XX`.

Every reply has `"ok"` (true or false). A failure looks like this:

```json
{"ok":false,"error":"busy","message":"a record job is running (scan-sweep, 41 s left)"}
```

Error codes: `bad_request`, `busy`, `no_camera` (a camera the job needs is not `streaming`), `disk_full` (below
`min_free_gb`, or on tmpfs below the job's estimate plus `min_free_tmpfs_mb`: section 6), `timeout`, `stopped` (a
still the service's SIGTERM ended), `write_failed`, `internal`.

### `status`

```json
{"ok":true,"event":"status","version":"femtod 1","pid":1234,"uptime_s":3605.2,
 "config":{"depth_mode":"wfov_binned","depth_fps":5,"color_fps":30,"color":"1280x720","ring_s":15,"ring_s_auto":true,
           "ring_capacity":75,"soft_filter":"keep","png_level":1,"min_free_gb":3.5,...},
 "cameras":[{"label":"left","serial":"CL8K14101J3","state":"streaming","usb_port":"1.4.3",
             "reason":null,"color_fps_effective":30,"rate_note":null,
             "depth":{"fps_measured":5.0,"frames":18020,"index_gaps":0,"missed_frames":0,"pool_drops":0,"cost_us":61.2},
             "color":{"fps_measured":30.0,"frames":108100,"index_gaps":0,"missed_frames":0,"pool_drops":0,"cost_us":5.5},
             "ring_frames":75,"ring_capacity":75,"ring_mb":46.7,"pools_mb":118.0,"ring_span_s":14.8,
             "last_depth_age_ms":120,"last_color_age_ms":21,
             "motion":{"mean_mm":[1.4,1.5,1.4],"changed_frac":[0.011,0.012,0.010]},"temperature":{"cpu":40,"ir":35.4,"laser":33.3},
             "tap_clients":1,"tap_sent":108000,"tap_dropped":12,"tap_cost_us":31.8,"pool_free":{"depth":40,"color":60}}],
 "job":null,"last_job":{"kind":"still","label":"rescan-still","ok":true,"dir":"...","finished_s_ago":42.0},
 "disk_free_gb":5.9,"shm_free_mb":1890.2,"frame_path_allocs":0}
```

`motion` holds the most recent per-frame scores (section 5), newest last; `null` is a frame not scored. The other
per-camera fields:
- `reason`: why a camera is not `streaming`, in words (for example the SDK's error), else `null`;
- `color_fps_effective`, `rate_note`: the colour rate the camera runs at, and why it differs from `color_fps` when the
  SDK refused different depth and colour rates (section 6), else `null`;
- `pool_drops`: frames dropped because every buffer of their pool was in use (the ring, a tap or a job held them all);
  zero in a healthy service;
- `cost_us`: the mean time the service spends on one frame of that stream on its way in (copy, motion score, ring);
  `tap_cost_us` the mean time to hand one colour frame to the taps;
- `ir`: IR's counters, present while IR runs or once it has;
- `ring_capacity`, `ring_mb`, `pools_mb`: the depth frames the ring can hold, the bytes of the frames it holds now
  (depth with its colour and IR), and what the frame pools reserve (pages are touched only when used);
- `pool_free`: free buffers in the depth and colour pools.

`shm_free_mb` is the free space on `/dev/shm` (where re-scan stills go). `frame_path_allocs` counts heap allocations on the frame path since start (the per-frame code is meant to allocate
nothing; the tests assert 0). `config` is the effective config (section 6), every key.

### `still <label> frames=<N> [stride=<k>] [pre_max_s=<s>] [max_wait_s=<s>] [ir_every=<k>] [dir=<parent>]`

This writes N depth frames per camera, with each one's colour, as a recording.
- **`stride`** (default 1): take every k-th depth frame, so N frames span `N * k / depth_fps` s. Depth noise is partly
  correlated from one frame to the next, so frames spread over time may average better than the same number taken
  back to back. The measurement decides N and k (docs/adr/0040 amendment 5, item 2).
- **`pre_max_s`** (default 0): how far back the caller vouches that the arm was idle (docs/adr/0040 amendment 5,
  item 3). The service may use ring frames from up to that long before the request, but only an unbroken run that ends
  at the request and qualifies as still (section 5).
  - If that run already holds N frames, the still is taken entirely from before the request and nothing is waited for.
  - Otherwise the newest qualifying frames are kept and the rest arrive after the request.
  - The caller still checks the joints over the post-request part. A frame after the request is never rejected for
    motion: the service reports motion, and the caller decides.
- **`max_wait_s`** (default `N * stride / depth_fps + 5`): how long to wait for the post-request frames before failing with
  `timeout`.
- **`ir_every`** (default 0, no IR): IR is not in the ring. A still with IR switches the IR stream on and waits for the
  IR to arrive, so it costs about one second of start-up. IR is for calibration recordings, not for re-scans.
- **`dir`** (default `recordings_dir`): the parent of the recording folder. For example `/dev/shm/femtod` keeps a
  re-scan's still in RAM until it is pulled. It must be an absolute path without `..` or control characters, under
  `recordings_dir` or `/dev/shm` (the service runs as root), both as written and with its symlinks resolved (the
  deepest part that exists): a path that leads out through a link is `bad_request`, as is anything else. Created
  when missing; each folder the service creates is given to `user`.

The `accepted` reply:

```json
{"ok":true,"event":"accepted","job":"still","label":"rescan-still",
 "dir":"/dev/shm/femtod/20261218T101500Z-rescan-still","frames":30,"pre_frames":30,"wait_s":0.0,"max_wait_s":11.0}
```

`dir` is the recording folder, made before this line was sent (the same as the `done` line's). `pre_frames` is how
many frames come from before the request, and `wait_s` is how long the arm must still hold still:
`(N - pre_frames) * stride / depth_fps`. `max_wait_s` is the effective limit, after which the still fails with
`timeout` (the client bounds its own wait by it, section 8). With two cameras, `pre_frames` is one decision for both (section 5): each
camera contributes the same number, from the same moment on.

The `done` reply:

```json
{"ok":true,"event":"done","job":"still","dir":"/home/jetson/recordings/depth/20261218T101500Z-rescan-still",
 "cameras":{"left":{"frames":30,"pre_frames":30,"first_mono_ns":...,"last_mono_ns":...,"motion_max":{"mean_mm":1.6,"changed_frac":0.013,"unscored":false}},
            "right":{...}},
 "request_mono_ns":...,"capture_s":0.0,"write_s":0.41}
```

### `record <label> seconds=<S> out_fps=<F> [ir_every=<k>] [dir=<parent>]`

This writes every k-th depth frame and its colour for S seconds, starting at the request, where `k = depth_fps / F`.
The request fails with `bad_request` when F does not divide `depth_fps`. `seconds=0` records until `stop`. The full
scan's still and sweep use `out_fps=5`, so their recordings match today's at any service rate.

The replies are the same as `still`'s, with `"job":"record"` (`accepted` carries `dir`, `seconds` and `out_fps`), and
the `done` line adds `"stopped"`: true when `stop`
ended it. `motion_max.unscored` (both jobs) is true when a frame used had no score (no partner at the lag yet, or too
few valid pixels); `mean_mm` and `changed_frac` are the largest scores over the frames used, `null` when none was
scored.

### `stop`

This ends a running `record` now; it is written up to the last frame. The reply is the job's `done` line, sent to both
connections. With no job running, or with a `still` running (a still ends by itself, at `max_wait_s` at the latest),
the reply is `bad_request`.

## 3. The colour tap

A client connects to `tap-<label>.sock`, and from then on reads messages. It never writes. Each message is a 32-byte
header followed by the camera's own MJPEG bytes, as the SDK delivered them: never re-encoded, and never split across
messages.

Header (little-endian):

| offset | size | field | meaning |
|---|---|---|---|
| 0 | 4 | magic | ASCII `FTP1` |
| 4 | 2 | header_len | 32. A reader skips `header_len - 32` extra bytes, which leaves room for later fields |
| 6 | 2 | flags | bit 0: `capture_ns` is a CLOCK_MONOTONIC stamp. bit 1: it was mapped from the camera's device clock (otherwise it is the host's receipt time, below). Other bits 0 |
| 8 | 2 | width | pixels |
| 10 | 2 | height | pixels |
| 12 | 4 | seq | this camera's colour frame number since the service started (wraps) |
| 16 | 8 | capture_ns | CLOCK_MONOTONIC nanoseconds, the best estimate of when the frame left the camera; 0 when bit 0 is clear |
| 24 | 4 | payload_len | bytes of JPEG that follow, 1 .. 8 MiB |
| 28 | 4 | fourcc | ASCII `MJPG` |

When bit 0 is clear, the frame has no stamp, and CameraHost treats it as unset, never substituting one (ADR 0014 §4).

**Where `capture_ns` comes from** (config `tap_stamp`):
- `envelope` (the default): the camera's device stamp moved onto CLOCK_MONOTONIC by a lower envelope. Each frame gives
  an upper bound on (host receipt - device time): the fixed transport delay plus that frame's queueing. The minimum of
  those bounds over the last ten 1-second buckets removes the queueing jitter; `capture_ns = device_ts + minimum`.
  Reset when the device clock jumps back, or forward by more than 5 s. The first 5 frames after a start or a reset go
  out with the receipt time and bit 1 clear. Host receipt is the SDK's `system_ts` (CLOCK_REALTIME when the frame
  reached the SDK) moved to CLOCK_MONOTONIC by the realtime-monotonic offset at the callback.
- `global`: the SDK's global timestamp (its own device-to-host mapping), moved to CLOCK_MONOTONIC the same way.
- `host`: the callback's CLOCK_MONOTONIC time, bit 1 clear.

What the stamps are, measured on the 2026-12-15 recordings: the device clock is one clock for colour and depth, about
30 ppm off the host's; colour's device stamp for an exposure is 3-4 ms before depth's; at 5 fps colour reached the host
about 400 ms after its global stamp. The envelope removes the jitter but keeps the fixed part of that delay, so
`capture_ns` is when the frame was stamped plus the quickest transport seen, not the start of exposure: still to be
measured at 30 fps on the robot.

**Test vectors** (pinned by both sides' tests):

```
flags=3 1280x720 seq=7 capture_ns=123456789012 payload_len=4:
46 54 50 31 20 00 03 00 00 05 d0 02 07 00 00 00 14 1a 99 be 1c 00 00 00 04 00 00 00 4d 4a 50 47
flags=0 1280x720 seq=4294967295 capture_ns=0 payload_len=262144:
46 54 50 31 20 00 00 00 00 05 d0 02 ff ff ff ff 00 00 00 00 00 00 00 00 00 00 04 00 4d 4a 50 47
```

The same vectors are in `robot/femto/golden/femtod-tap-v1.json`, with a 40-byte header and five headers a reader must
refuse. CameraHost's `FemtodTapGoldenTests` writes that file and checks it against the two lines above, so the service's
tests can read the vectors from it rather than copy them (`just gen-femtod-tap-golden` rewrites it).

**Back-pressure.** The service never blocks on a client. Each client may have at most one frame in flight. A new frame
that arrives while the previous one is still being sent is dropped for that client and counted (`tap_dropped`). A
client that has accepted nothing for 5 s is disconnected. A reader therefore sees whole frames, with gaps in `seq`
whenever it was slow.

At most 8 clients per tap: a ninth is accepted and closed at once (and logged).

A camera that is not `streaming` sends nothing on its tap, and its socket stays open. A reader detects a stall by time,
as with V4L2.

## 4. Recordings

A `still` or `record` writes the same layout as femto-record's (`robot/femto/femto_record.cpp`'s header comment):
`<dir>/<UTC>-<label>/<camera label>/` with `calibration.json`, `depth/NNNNNN.png`, `color/NNNNNN.jpg`, `ir/` when
asked, `index_<stream>.csv`, and the run's `summary.json`. The pipeline and the build therefore read them unchanged.
- Frame numbers restart at 000000 in each recording.
- The index rows carry the SDK's frame index, device and system stamps, and the host stamps of the original frames.
- `summary.json` adds `"source":"femtod"`, `"depth_fps"` (the service's rate) and `"out_fps"`.
- `still.json` beside `summary.json` holds the request, `pre_max_s`, the per-camera pre-request and post-request
  counts, both motion scores of every frame used, and the timings.
- `calibration.json` is the one read when the camera was opened, copied into each recording. A job with IR copies
  it after IR has started, when it is read again with the IR profile's intrinsics.
- Not written by femtod: femto-record's `aligned/` samples, `temperature.csv` and `depth_filtered/` (the `status`
  shows the temperature).

Depth PNGs use zlib level `png_level` (default 1). Lossless, so it changes size and write time, never values.

**Files appear whole, as they are written.** A job writes each frame's files while the job runs, not at its end: a
still's pre-request frames at once (they are in the ring), every later frame as it arrives (one camera's frame is
queued as soon as its colour is paired, within a second), a record's frames likewise. Every file of a frame, and
`calibration.json`, `summary.json` and `still.json`, is written under a temporary name in its own folder, `.<name>.tmp`
(for example `depth/.000004.png.tmp`), then renamed to its name: a reader that skips names starting with `.` never
sees a partial file. As root, the service gives each file to `user` before the rename, so a file read during the job
has the owner it has after it. The order:

| File | Final |
|---|---|
| the folder `<dir>/<UTC>-<label>/` | before the `accepted` line |
| `<camera>/calibration.json`, and the `depth/`, `color/` (and `ir/`) folders | before the first frame file |
| `<camera>/depth/NNNNNN.png`, `color/NNNNNN.jpg`, `ir/NNNNNN.png` | each as it is renamed into place; all of them before `done` |
| `<camera>/index_<stream>.csv` | at `done` (they grow while the job runs; read them after it) |
| `summary.json`, then `still.json` | the last files, just before `done` |

A job that fails removes a still's folder (and keeps a record's, as before), so a reader that streamed a still must
treat everything it read as void when the final line is `failed`.

## 5. The motion check

Each depth frame gets two scores against the depth frame of the same camera `motion_lag_s` earlier (default 0.4 s),
rather than against the previous frame. The partner is found by capture time (the device stamp, else the host's): the
newest earlier frame stamped at least `motion_lag_s - 0.5 / depth_fps` before it, kept only when it is at most
`motion_lag_s + 0.5 / depth_fps` before it, so a dropped frame does not shorten the lag. With no such frame, the frame is not scored. `robot/femto/motion_check.py` is the reference
definition; the service reproduces its golden (`robot/femto/tests/data/motion_check_golden.json`) to 1e-9. At 30 fps, consecutive frames of a slowly moving arm differ by less than the
noise. Both scores are taken over a grid of every 4th pixel in each direction, counting only pixels valid (non-zero) in
both frames:
- `mean_mm`: the mean absolute difference, in mm, with each difference clipped at 200 mm, so a flying pixel cannot
  dominate it;
- `changed_frac`: the fraction of those pixels that changed by more than `motion_pixel_mm` (default 20 mm).

The grid starts at pixel (0, 0). A pair with fewer than 16 valid grid pixels, or under 1% of the grid, gets no score
and counts as moving (fails safe; the golden does not reach this case).

A frame "moves" when either score is over its threshold (`motion_mean_mm`, `motion_changed_frac`). A run of frames
qualifies as still only when two things hold:
- no frame in it moves;
- the scores between its first and last frame are also under the thresholds, which catches a drift slower than the lag.

**One decision per frameset.** A still's pre-request frames are decided for both cameras together: a moment counts as
moving when either camera moves. Each camera's run is cut to the latest start among them (within half a frame period),
every camera contributes the same number of pre-request frames, and the first-vs-last check is made again for each
camera after the cut.

The thresholds come from recordings: still scenes against ones with the arm moving in view. They are measured, not
guessed (docs/adr/0040 amendment 5, item 2). Measured at 5 fps: `motion_mean_mm = 3.0`, `motion_changed_frac = 0.005`
(`robot/femto/femtod.conf.example`); not yet confirmed at 15 or 30 fps. The callers keep `pre_max_s = 0` until they
are, so in practice no pre-request frames are used. `status` shows the latest scores, so they can be checked live.

## 6. Config file

The file holds `key = value` lines. `#` starts a comment, and an unknown key is an error.

| key | default | meaning |
|---|---|---|
| `labels` | `CL8K14101J3=left,CL8K14101EY=right` | serial = label |
| `depth_mode` | `wfov_binned` | the run sheet's choice (docs/recon-capture-runsheet.md, 2026-12-02), and the 12-15 recordings' mode |
| `depth_fps` | `5` | until Phase 1 measures more |
| `color_fps` | `30` | the side views' rate. Orbbec SDK 1.10's headers allow different depth and colour rates only in free-run sync mode, so the service sets free-run when no `sync_roles` are given (set back on close); when the camera still refuses, both run at `depth_fps`, the log says so, and `status` shows `color_fps_effective` and `rate_note`. With `sync_roles`, equal rates |
| `color` | `1280x720` | MJPEG |
| `ring_s` | `auto` | seconds of depth frames (with their colour) held in RAM, (0, 30]; `auto` holds 75 depth frames at `depth_fps` (15 s at 5 fps; about 47 MB per camera in `wfov_binned` with 1280x720 colour), enough for a 70-frame still from the ring. A shorter ring is logged at start. `motion_lag_s` must not exceed it |
| `soft_filter`, `soft_max_diff`, `soft_speckle`, `prop.<NAME>` | `keep` | amendment 2's settings, as femto-record's options |
| `sync_roles`, `depth_delay_us` | empty | hardware sync, as femto-record's |
| `png_level` | `1` | 0-9 |
| `motion_lag_s` | `0.4` | section 5 |
| `motion_pixel_mm` | `20` | section 5 |
| `motion_mean_mm`, `motion_changed_frac` | unset | section 5; unset, the service uses no pre-request frames. The example config sets the values measured at 5 fps, 3.0 and 0.005 |
| `min_free_gb` | `3.5` | below this, `still`/`record` fail with `disk_full`, at the request and while the job writes. Disk only: a `dir` on tmpfs is held to `min_free_tmpfs_mb` instead |
| `min_free_tmpfs_mb` | `256` | a job whose `dir` is on tmpfs (`/dev/shm`, the Jetson's RAM) is refused with `disk_full` unless the free space there covers the job's estimate plus this floor; while it writes, it fails when free space drops below the floor. The estimate per camera per frame is the depth frame's raw size (an upper bound for its PNG) plus 256 KiB of colour (plus IR's share with `ir_every`); a `record` counts `ceil(seconds * out_fps)` frames, and one with `seconds=0` only the floor. A 70-frame two-camera still at `wfov_binned` (512x512 depth) is estimated at 110 MB (about 3x what it writes) |
| `recordings_dir` | `/home/jetson/recordings/depth` | |
| `writer_threads` | `3` | PNG/JPEG writers for jobs, started for a job and ended with it |
| `user` | `jetson` | the owner of what a job writes (the service runs as root) |
| `tap_stamp` | `envelope` | where the tap's `capture_ns` comes from: `envelope`, `global` or `host` (section 3) |

The service logs the effective config at start, and `status` reports it.

## 7. Replay mode (tests, CI)

`femtod --serve --replay <femto-record folder> [--replay-fps R] [--run-dir D] [--config F]` serves a recorded folder
as if it were live: its depth frames in a loop at R fps (default `depth_fps`) and its colour at `color_fps`, with fresh
CLOCK_MONOTONIC stamps, through the same ring, motion score, jobs and taps. A build with `-DFEMTOD_NO_SDK` has the replay source alone, needs no Orbbec SDK, and
builds on any Linux with `g++` and `libpng`. The protocol's tests run against it (`robot/femto/tests/`), so the whole
contract above is checked without a robot.

`--replay-pace recorded [--replay-lead S]` plays the folder as it was recorded instead: once through, then silent. Each picture
is handed to the service when the recording's `host_mono_ns` says it came, both cameras from one start `S` seconds (default 2)
after both are loaded and the service answers, and with its own stamps. All times are moved by one amount, so the recording's first arrival is the
start; `status` gives it as `replay_shift_ns` (replay time = recorded time + shift), for a test that has to serve the same
moment's joints. The config's `depth_fps` and `color_fps` should be the recording's: the pairing of colour with depth goes by
them. In the other pace a picture's global stamp is its receipt time.

Two hidden options exist for the tests and print and exit: `--tap-header FLAGS W H SEQ CAPTURE_NS LEN` prints a tap
header as hex (section 3's vectors), and `--motion-golden FILE` scores a series of depth frames as section 5 does and
prints the partners, scores, moving flags and still-run start as JSON (checked against `motion_check.py`'s golden).

## 8. Client

`robot/femto/femtoctl.py` is the reference client: standard library only, Python 3.8 (the Jetson's).

```
femtoctl.py [--run-dir D] status
femtoctl.py [--run-dir D] still <label> --frames N [--stride K] [--pre-max-s S] [--max-wait-s S] [--dir P] [--tar [--keep]]
femtoctl.py [--run-dir D] record <label> --seconds S --out-fps F [--dir P]
femtoctl.py [--run-dir D] stop
femtoctl.py [--run-dir D] soak --minutes M [--still-every-s S] [--record-every-s S] [--csv FILE] ...
```

`soak` (`just femtod-soak`) runs stills and records on a schedule against a running service, samples its status, RSS
and CPU, and fails when it restarted, a job failed, a frame was dropped for want of a buffer, the frame path allocated,
or its RSS grew by more than 16 MB.

It prints the final JSON line, and exits 0 on `done`, 1 on `failed`, and 2 when the service does not answer.

Every wait is bounded except a `record` with `seconds=0`: 10 s for the first reply line; after `accepted`, a still's
`max_wait_s` (or twice its `wait_s` from an older femtod whose `accepted` lacks it) and a record's `seconds`, each plus
a margin, `FEMTOCTL_FINAL_MARGIN_S` (default 60 s, for writing up after the last frame); `stop`'s reply (the record's
`done`, after its writers drain) `FEMTOCTL_STOP_TIMEOUT_S` (default 120 s). A bound passed is "no reply" (exit 2, or 1
once a tar stream began). Deleting a still after it was delivered is best effort: a failure (for example a parent the
client cannot write) is a `WARNING` on stderr, the folder is left in place, and the exit code stays 0.

**`still --tar`** streams the still to stdout as a tar while it is captured, so a still goes from the robot to the GPU
machine in one pipe whose copy overlaps the capture: `ssh robot femtoctl.py still ... --tar | ssh gpu tar -x`.
- stdout is the tar and nothing else. Every JSON line (`accepted`, then `done` or `failed`, or an error reply) goes to
  stderr, one per line, as it arrives.
- Nothing is written to stdout before the `accepted` line. Then at once the recording folder's entry; then each frame
  file as it appears in the folder (section 4; polled every 20 ms, names starting with `.` skipped), in order of
  camera, stream and frame number per poll.
- After the `done` line: the frame files not yet sent, then everything else (`calibration.json`, the index CSVs,
  `summary.json`, `still.json`), then the end of the archive. Then the recording is deleted (only inside `/dev/shm` or
  the service's `recordings_dir`); `--keep` leaves it.
- The members and their headers are the finished folder's, as `tarfile.add` of it would write them, in another order
  (folders before the files in them). A folder's mtime is when it was sent.
- The `done` line therefore comes while the stream is still open; the stream ends shortly after it (in replay: 4 to
  10 ms after it on the GPU machine).
- Exit: 0 when the stream ended with the end of the archive; 2 when the service did not answer and nothing was written;
  1 otherwise. A refused still (`busy`, `bad_request`, ...) writes nothing to stdout. A still that fails, or a
  service that goes away, after the stream began ends the stream with no end-of-archive and one 512-byte block that
  is no tar header (`femtoctl: the still failed; ...`, a bad checksum), so GNU tar on the far side exits non-zero (with
  `-i` too). Python's `tarfile` stops quietly at that block, so a reader must take femtoctl's exit code (or the
  `failed` line), not its tar library, as the verdict.
- A service that accepts and then never sends the final line (alive but stuck) is a failure after the margin above:
  the stream is broken as for a failed still, the partial still is deleted, exit 1.
- A femtod whose `accepted` line has no `dir` (before this change) gets the old behaviour: the tar starts after `done`.

Measured in replay on the GPU machine (real Femto frames from 20261215T231055Z-scene-still, two cameras, depth 5 fps,
70 frames, all after the request, 32.1 MB), with a reader that takes 2.4 MB/s (the lab VPN): the streamed still was
read whole 14.0 s after the request, 0.01 s after `done` (first byte 0.14 s after the request, including the Python
start); the same still tarred at `done` was read whole at 27.4 s. femtoctl used 0.2 s of CPU over the 14 s
(`test_femtod_perf.py::test_streamed_still_over_a_slow_link`, `FEMTOD_LINK_MBPS=2.4`).

## 9. The depth tap

`depth-<label>.sock` in the run directory hands a camera's depth pictures, each with its colour picture, to a reader that asks
for them: the live scan (ADR 0040 amendment 21). It is a subscription and a flow of its own; the colour tap is unchanged.
A reader on another machine reaches the sockets through ssh (`ssh -L <local socket>:<run dir>/depth-left.sock`); nothing else
runs on the robot for it.

**Asking.** The client writes 8 bytes, a little-endian u64 `near_ns`, for each picture it wants. The service answers a request
with one message, taken from the depth ring:
- `near_ns` 0: the newest picture.
- Otherwise the picture whose `depth_ns` is nearest to `near_ns`, as soon as no nearer one can come: there is one at or after
  `near_ns`, or one at most half a depth period before it. So a reader gets both cameras' pictures of the same moment.
- Only pictures newer than the last one sent on this connection count. While there is none, the request waits.
- The newest request counts: it replaces one that waits. One that comes while a message is being sent is answered after it.

**The message** is a header, the packed depth and the colour's JPEG bytes. The header (little-endian):

| offset | size | field | meaning |
|---|---|---|---|
| 0 | 4 | magic | ASCII `FDP1` |
| 4 | 2 | header_len | 80. A reader skips `header_len - 80` extra bytes |
| 6 | 2 | flags | 0; a reader ignores them |
| 8 | 4 | seq | this camera's depth frame number since the service started (wraps) |
| 12 | 4 | unit_um | micrometres per depth count (1000) |
| 16, 18 | 2, 2 | depth_w, depth_h | pixels |
| 20, 22 | 2, 2 | color_w, color_h | pixels; 0 without a colour picture |
| 24 | 8 | depth_ns | when the depth picture was taken, on CLOCK_MONOTONIC (below); never 0 |
| 32 | 8 | color_ns | the same for the colour picture; 0 without one |
| 40 | 8 | received_ns | CLOCK_MONOTONIC when the depth picture reached the service |
| 48 | 8 | asked_ns | CLOCK_MONOTONIC when the service read the request |
| 56 | 8 | sent_ns | CLOCK_MONOTONIC when it began to send this message |
| 64 | 4 | depth_len | bytes of packed depth, a multiple of 4, up to 8 MiB |
| 68 | 4 | color_len | bytes of JPEG after it, up to 8 MiB; 0: no colour picture fits this depth picture |
| 72 | 4 | depth_format | ASCII `RVL1` |
| 76 | 4 | color_format | ASCII `MJPG`; four 0 bytes without a colour picture |

With its own clock's times of the request and of the header's arrival, a reader gets the robot's clock from `asked_ns` and
`sent_ns` (NTP's formula).

**The stamps** follow the recordings' rule (section 4's index files): `global_ts_us * 1000 - (host_realtime_ns - host_mono_ns)`,
without the calibration's time offset. They are when the camera took the picture, not `capture_ns` of the colour tap. A depth
picture without a global stamp is not handed on (`depth_tap_unstamped` counts it), and a colour picture without one is left out.

**The colour** is the picture the ring pairs with the depth picture (section 4), its bytes as the camera sent them. A depth
picture is handed on once that is decided: when a colour picture at or after it is there, at the latest a second after it came.

**`RVL1`** is Wilson's lossless packing ("Fast Lossless Depth Image Compression", 2017) of the unsigned 16-bit counts, row by
row. Until every pixel is written: the number of zeros, the number of non-zeros after them, then for each of those the difference
to the non-zero before it (0 before the first), as `2d` for `d >= 0` and `-2d - 1` otherwise. Every number is written in groups
of 3 bits, lowest first, one per nibble; bit 3 says that another group follows. Eight nibbles make a 32-bit word, the first one
highest; the last word is filled with zeros, and words are little-endian.

**Back-pressure.** The service never blocks on a client and allocates nothing per picture. At most one message is in flight per
client, so old pictures don't pile up in the sockets and links behind it. A client that accepts nothing for 5 s in the middle
of a message is disconnected; one that asks for nothing may stay. At most 4 clients per camera: a fifth is accepted and
closed at once (and logged). A camera that is not `streaming` answers nothing, and its socket stays open. femtod packs one
picture at a time and hands on new colour between two, so the operator's video waits for one packing at most.

**Between two machines** (30 December 2026: this service playing a recording on one, the live scan on another, through ssh over a
link with a round trip of about 90 ms; five minutes, not in `results/`, so not citable): a picture waited
144 ms to be asked for and was on its way for 49 ms (medians; 95 % within 297 and 137 ms), and both cameras together took 1.7 MB a
second, at 4.7 pictures a second each. The reader's clock estimate can be wrong by half the round trip, here 45 ms, and so can these
times.

**`status`** adds per camera `depth_tap_clients`, `depth_tap_sent`, `depth_tap_unstamped` and `depth_tap_cost_us` (packing and
handing over one picture, mean CPU time).

**Test vectors:** `robot/femto/golden/femtod-depth-v1.json`, read by the tests of both sides (femtod's hidden options
`--depth-header SEQ UNIT_UM DW DH CW CH DEPTH_NS COLOR_NS RECEIVED_NS ASKED_NS SENT_NS DEPTH_LEN COLOR_LEN` and `--rvl W H V V ...`
print the header and a packed picture as hex). It has two headers, two requests, three small pictures, a message with a longer
header, and the headers a reader must refuse. The first header:

```
seq=7 512x512, colour 1280x720, unit_um=1000, depth_len=109300, color_len=88158:
46 44 50 31 50 00 00 00 07 00 00 00 e8 03 00 00 00 02 00 02 00 05 d0 02 6c 3a 2c 09 f8 03 00 00 80 2b f6 08 f8 03 00 00
c3 9b f5 20 f8 03 00 00 01 94 f9 20 f8 03 00 00 40 76 fb 20 f8 03 00 00 f4 aa 01 00 5e 58 01 00 52 56 4c 31 4d 4a 50 47
```
