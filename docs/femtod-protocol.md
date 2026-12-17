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

## 2. The control socket

One request per line: UTF-8 text ending in `\n`, at most 1024 bytes, words separated by single spaces, with options as
`key=value`. Each reply is one or more JSON objects, one per line.

- **Short commands** (`status`, `stop`) reply with exactly one line.
- **Jobs** (`still`, `record`) reply with an `accepted` line at once, then a final `done` or `failed` line. The final
  line comes on the same connection, which the client keeps open.
- A client that disconnects does not cancel its job. The job finishes, and its result is logged and kept in `status`'s
  `last_job`.
- One job runs at a time. A second job request gets `busy` at once.

Every reply has `"ok"` (true or false). A failure looks like this:

```json
{"ok":false,"error":"busy","message":"a record job is running (scan-sweep, 41 s left)"}
```

Error codes: `bad_request`, `busy`, `no_camera` (a camera the job needs is not `streaming`), `disk_full` (below
`min_free_gb`), `timeout`, `write_failed`, `internal`.

### `status`

```json
{"ok":true,"event":"status","version":"femtod 1","pid":1234,"uptime_s":3605.2,
 "config":{"depth_mode":"wfov_binned","depth_fps":5,"color_fps":30,"color":"1280x720","ring_s":4.0,
           "soft_filter":"keep","png_level":1,"min_free_gb":3.5},
 "cameras":[{"label":"left","serial":"CL8K14101J3","state":"streaming","usb_port":"1.4.3",
             "depth":{"fps_measured":5.0,"frames":18020,"index_gaps":0,"missed_frames":0},
             "color":{"fps_measured":30.0,"frames":108100,"index_gaps":0,"missed_frames":0},
             "ring_frames":20,"ring_span_s":3.8,"last_depth_age_ms":120,"last_color_age_ms":21,
             "motion":{"mean_mm":[1.4,1.5,1.4],"changed_frac":[0.011,0.012,0.010]},"temperature":{"cpu":40,"ir":35.4,"laser":33.3},
             "tap_clients":1,"tap_sent":108000,"tap_dropped":12}],
 "job":null,"last_job":{"kind":"still","label":"rescan-still","ok":true,"dir":"...","finished_s_ago":42.0},
 "disk_free_gb":5.9}
```

`motion` holds the most recent per-frame scores (section 5), newest last.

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
  re-scan's still in RAM until it is pulled.

The `accepted` reply:

```json
{"ok":true,"event":"accepted","job":"still","label":"rescan-still","frames":30,"pre_frames":30,"wait_s":0.0}
```

`pre_frames` is how many frames come from before the request, and `wait_s` is how long the arm must still hold still:
`(N - pre_frames) / depth_fps`.

The `done` reply:

```json
{"ok":true,"event":"done","job":"still","dir":"/home/jetson/recordings/depth/20261218T101500Z-rescan-still",
 "cameras":{"left":{"frames":30,"pre_frames":30,"first_mono_ns":...,"last_mono_ns":...,"motion_max":{"mean_mm":1.6,"changed_frac":0.013}},
            "right":{...}},
 "request_mono_ns":...,"capture_s":0.0,"write_s":0.41}
```

### `record <label> seconds=<S> out_fps=<F> [ir_every=<k>] [dir=<parent>]`

This writes every k-th depth frame and its colour for S seconds, starting at the request, where `k = depth_fps / F`.
The request fails with `bad_request` when F does not divide `depth_fps`. `seconds=0` records until `stop`. The full
scan's still and sweep use `out_fps=5`, so their recordings match today's at any service rate.

The replies are the same as `still`'s, with `"job":"record"`.

### `stop [job]`

This ends a running `record` now; it is written up to the last frame. The reply is the job's `done` line, sent to both
connections.

## 3. The colour tap

A client connects to `tap-<label>.sock`, and from then on reads messages. It never writes. Each message is a 32-byte
header followed by the camera's own MJPEG bytes, as the SDK delivered them: never re-encoded, and never split across
messages.

Header (little-endian):

| offset | size | field | meaning |
|---|---|---|---|
| 0 | 4 | magic | ASCII `FTP1` |
| 4 | 2 | header_len | 32. A reader skips `header_len - 32` extra bytes, which leaves room for later fields |
| 6 | 2 | flags | bit 0: `capture_ns` is a CLOCK_MONOTONIC stamp. bit 1: it was mapped from the camera's device clock (otherwise it is the host's time at the SDK callback). Other bits 0 |
| 8 | 2 | width | pixels |
| 10 | 2 | height | pixels |
| 12 | 4 | seq | this camera's colour frame number since the service started (wraps) |
| 16 | 8 | capture_ns | CLOCK_MONOTONIC nanoseconds, the best estimate of when the frame left the camera; 0 when bit 0 is clear |
| 24 | 4 | payload_len | bytes of JPEG that follow, 1 .. 8 MiB |
| 28 | 4 | fourcc | ASCII `MJPG` |

When bit 0 is clear, the frame has no stamp, and CameraHost treats it as unset, never substituting one (ADR 0014 §4).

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
- `calibration.json` is the one read when the camera was opened, copied into each recording.

Depth PNGs use zlib level `png_level` (default 1). Lossless, so it changes size and write time, never values.

## 5. The motion check

Each depth frame gets two scores against the depth frame of the same camera `motion_lag_s` earlier (default 0.4 s),
rather than against the previous frame. At 30 fps, consecutive frames of a slowly moving arm differ by less than the
noise. Both scores are taken over a grid of every 4th pixel in each direction, counting only pixels valid (non-zero) in
both frames:
- `mean_mm`: the mean absolute difference, in mm, with each difference clipped at 200 mm, so a flying pixel cannot
  dominate it;
- `changed_frac`: the fraction of those pixels that changed by more than `motion_pixel_mm` (default 20 mm).

A frame "moves" when either score is over its threshold (`motion_mean_mm`, `motion_changed_frac`). A run of frames
qualifies as still only when two things hold:
- no frame in it moves;
- the scores between its first and last frame are also under the thresholds, which catches a drift slower than the lag.

The thresholds come from recordings: still scenes against ones with the arm moving in view. They are measured, not
guessed (docs/adr/0040 amendment 5, item 2). `status` shows the latest scores, so they can be checked live.

## 6. Config file

The file holds `key = value` lines. `#` starts a comment, and an unknown key is an error.

| key | default | meaning |
|---|---|---|
| `labels` | `CL8K14101J3=left,CL8K14101EY=right` | serial = label |
| `depth_mode` | `wfov_binned` | the run sheet's choice (docs/recon-capture-runsheet.md, 2026-12-02), and the 12-15 recordings' mode |
| `depth_fps` | `5` | until Phase 1 measures more |
| `color_fps` | `30` | the side views' rate. Needs the SDK to accept different depth and colour rates; when it does not, both run at `depth_fps` and the log says so |
| `color` | `1280x720` | MJPEG |
| `ring_s` | `4` | seconds of depth frames (with their colour) held in RAM |
| `soft_filter`, `soft_max_diff`, `soft_speckle`, `prop.<NAME>` | `keep` | amendment 2's settings, as femto-record's options |
| `sync_roles`, `depth_delay_us` | empty | hardware sync, as femto-record's |
| `png_level` | `1` | 0-9 |
| `motion_lag_s` | `0.4` | section 5 |
| `motion_pixel_mm` | `20` | section 5 |
| `motion_mean_mm`, `motion_changed_frac` | set from recordings | section 5; until measured, the service uses no pre-request frames |
| `min_free_gb` | `3.5` | below this, `still`/`record` fail with `disk_full` (a `dir` on tmpfs is checked on its own file system) |
| `recordings_dir` | `/home/jetson/recordings/depth` | |
| `writer_threads` | `3` | PNG/JPEG writers for jobs |

The service logs the effective config at start, and `status` reports it.

## 7. Replay mode (tests, CI)

`femtod --serve --replay <femto-record folder> [--replay-fps R] [--run-dir D] [--config F]` serves a recorded folder
as if it were live: its depth and colour frames in a loop at R fps, with fresh CLOCK_MONOTONIC stamps, through the same
ring, motion score, jobs and taps. A build with `-DFEMTOD_NO_SDK` has the replay source alone, needs no Orbbec SDK, and
builds on any Linux with `g++` and `libpng`. The protocol's tests run against it (`robot/femto/tests/`), so the whole
contract above is checked without a robot.

## 8. Client

`robot/femto/femtoctl.py` is the reference client: standard library only, Python 3.8 (the Jetson's).

```
femtoctl.py [--run-dir D] status
femtoctl.py [--run-dir D] still <label> --frames N [--stride K] [--pre-max-s S] [--max-wait-s S] [--dir P] [--tar]
femtoctl.py [--run-dir D] record <label> --seconds S --out-fps F [--dir P]
femtoctl.py [--run-dir D] stop
```

It prints the final JSON line, and exits 0 on `done`, 1 on `failed`, and 2 when the service does not answer.
`still --tar` writes the finished recording to stdout as a tar stream and deletes it afterwards, so a still can go from
the robot to the GPU machine in one pipe: `ssh robot femtoctl.py still ... --tar | ssh gpu tar -x`.
