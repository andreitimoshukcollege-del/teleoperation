# Recon in the app: delivery, re-scan, status, joint observer (protocol v1)

Written by the Delivery agent on branch `recon-scan-delivery`, and merged to main with the scan (ADR 0040 amendment 3,
item 11) on 2026-12-17. Status: **v1, revised in place on 2026-12-16 for the review decisions D1-D6 before anything
shipped**; each decision is explained where it is used. Changes after this point are additive (new tags, new flag bits).

All wire messages are little-endian. Each has a tag byte and a version byte, and every decoder checks
both exactly, so an older peer ignores what it does not know. Codecs live in
`core/Teleop.RobotArm/Wire/` and are pure, with xUnit and golden tests (`just gen-recon-wire-golden`).

## 0. The parts

```
PC recipes (just recon-scan / recon-rescan / recon-deliver / recon-serve)
   │  ssh jetson: atomic writes into ~/recon/   ▲ ssh tail -F ~/recon/requests.log
   ▼                                            │
RobotHost (Jetson) ── joint port UDP 6002: 0x8F status (out), 0x90 request (in) ──► headset
                                         0x98 last look (out, with --live-reports) ──► headset
                   ── scan port  UDP 6006: 0x91 fetch (in), 0x92 chunk / 0x93 gone (out) ──► headset
                   ── observer   UDP 6010: 0x95 observe (in), joint frames / 0x96 refuse (out) ──► PC watcher
headset: fetches, checks sha256, writes files/recon/current.tscan.tmp, renames it to current.tscan
         (S2's ReconSceneBridge loads it unchanged)
```

RobotHost turns the recon parts on with `--recon-dir <dir>` (default in deploy-robothost:
`/home/jetson/recon`) and `--recon-port 6006`. Without `--recon-dir` it sends no 0x8F and opens no
6006. The observer needs `--joint-observer-port 6010`. Only Program.cs's host has them (the JetRover and
its Isaac twin, on the twin's ports +100·twin); SerialChainHost (the FR3 Duo) does not, since development
targets the JetRover. `--recon-max-mbps` (default 16) caps the scan port, `--recon-busy-mbps`
(default 2) is its rate while teleop commands arrive (section 4).

## 1. The Jetson folder `~/recon/` (the PC-to-RobotHost contract)

Only the PC writes `current.tscan`, `pipeline.json` and `watch.json`. Only RobotHost writes
`requests.log` and `robothost.json`. Every PC write is a tmp file in the same folder followed by `mv -f`, so RobotHost never
reads a partial file. RobotHost polls the folder once a second.

| file | written by | content |
|---|---|---|
| `current.tscan` | PC: `just recon-deliver` (`.current.tscan.tmp`, its sha256 checked on the Jetson, then `mv -f`) | the scan offered to the headset (TSCN v1, docs/recon-scan-format.md), at most 32 MB |
| `pipeline.json` | PC pipeline recipes (`teleop_recon.robot_link status ...`) | the pipeline's state (schema below) |
| `watch.json` | the Watch agent's detector (`teleop_recon.robot_link watch ...`, or its own tmp+mv) | "scene changed" / "new place" (schema below) |
| `robothost.json` | RobotHost, tmp + rename, once a second | its heartbeat (schema below): whether a headset holds the joint port (D1), auto re-scan on/off (D2), the offer |
| `requests.log` | RobotHost, one appended line per accepted request | `<jetson_utc_ms> <seq> <op> <client endpoint>`; op is `rescan`, `auto-off` or `auto-on` |

When `current.tscan` changes, RobotHost reads it whole and checks the TSCN header: magic, version 1,
`total_bytes` equal to the file length, `scan_id`, `built_utc_ms` (offset 32) and `captured_utc_ms`
(offset 40). It computes the sha256 and swaps the new bytes in as an immutable offer. If the header is
bad, it keeps the old offer and reports `Failed`, reason `ScanInvalid`, for 10 minutes after the bad
file's mtime, unless the pipeline shows a run under way or a Failed of its own (section 2, rule 1). A
file over 32 MiB is refused the same way.

`pipeline.json` (v 1; unknown keys are ignored; missing keys take their defaults):

```json
{"v": 1, "state": "building", "reason_code": 0, "text": "build: 3/7 parts",
 "elapsed_s": 41, "eta_s": 180, "video_interrupted": false, "arm_moves": false,
 "auto": false, "warning": false, "listening": true, "calibration_ready": true}
```

- `state` is one of `idle`, `scan_needed`, `scanning`, `copying`, `calibrating`, `building`,
  `delivering`, `delivered` or `failed`.
- **No cross-clock arithmetic.** RobotHost ages `elapsed_s` and `eta_s` by the file's mtime, which is the
  Jetson's own clock: shown elapsed = elapsed_s + (now − mtime), shown ETA = max(0, eta_s − (now − mtime)).
- `listening: true` says a `just recon-serve` loop is tailing `requests.log`. It is believed only while
  the file's mtime is less than 45 s old, so recon-serve rewrites the file at least every 15 s.
- `calibration_ready: true` says a session calibration exists that a Femto-only re-scan may use (D5):
  made by `just recon-scan` within `RECON_CALIB_MAX_AGE_H` (default 12 h), and not cleared by a later
  recon-scan that started over. It sets the CalibrationReady flag. Without it, recon-serve and
  recon-rescan write `scan_needed` with reason NoSessionCalibration and never run a re-scan.
- `reason_code` is a `ReconReason` number (section 2); it goes out with any state, e.g. `scan_needed`
  with CloseHeadsetApp (D1).

`watch.json` (v 1):

```json
{"v": 1, "changed": true, "new_place": false, "scan_sha256": "<64 hex>", "score": 0.31,
 "text": "left table: box moved", "changed_parts": [2, 5], "auto_rescan_in_s": 5}
```

- **Watching (D3, D4).** Watch rewrites the file at least every 5 s, changed or not. RobotHost sets the
  Watching flag only while its mtime is under 10 s old **and** its `scan_sha256` equals the offered
  scan's sha256. So Watching without SceneChanged means "watched, no change, for the scan on offer". A
  fresh file about another scan, or with no `scan_sha256` yet, does not set it.
- **A stopped Watch.** The file's verdict (`changed`, `new_place`, `changed_parts`) decides the state
  only while its mtime is under 60 s old. Older, Watch has stopped, and a "scene changed" nobody can
  clear would otherwise stay up for good.
- `changed_parts` (D6): up to 4 part indices of the offered scan (TSCN part order), empty or absent
  when Watch cannot name parts. They go into the status; `text` names the same parts.
- `auto_rescan_in_s` (D2): present only while Watch counts down to an auto re-scan. RobotHost ages it
  by mtime like `eta_s`; while it is above 0 and `changed` holds, the status is SceneChanged with
  reason AutoRescanSoon and the ETA is the countdown. RobotHost stops showing it the moment auto
  re-scan is turned off (robothost.json `auto_rescan` false), and Watch cancels the countdown when it
  sees that, or any arm motion.

- `changed` counts only while `scan_sha256` equals the offered scan's sha256. Delivering a new scan
  therefore clears "scene changed" by itself.
- `new_place: true` gives `ScanNeeded`.

`robothost.json` (v 1), rewritten once a second by RobotHost:

```json
{"v": 1, "subscribed": true, "subscriber": "10.188.62.40:51234", "subscriber_kind": "headset",
 "keepalive_age_ms": 180, "auto_rescan": false, "observer": null, "offer_sha256": "<64 hex or empty>",
 "state": "idle", "pipeline_state": "delivered", "started_utc_ms": 1797412320000,
 "written_utc_ms": 1797412380000,
 "arm": {"idle_since_mono_s": 24811.402113, "last_sample_mono_s": 24830.118020, "threshold_rad": 0.0175,
         "motors": [{"motor": 1, "sensed": true, "last": -0.0293, "min": -0.0335, "max": -0.0251}, ...]}}
```

- `subscribed`: a joint-port keepalive within 3 s. `subscriber_kind` is from the operator heartbeat
  (ADR 0018 §9): `headset`, `tool` (joint-drive, probes) or `unknown`, and `none` while nobody
  holds the port (`subscriber` and `keepalive_age_ms` are then null). `observer` is the joint-state
  observer's endpoint (section 5) or null. `written_utc_ms` is the Jetson's clock at the write.
- **Freshness.** The PC reads it with `cat`, the file's mtime and the Jetson's `date` in one ssh
  command, so its age is on the Jetson's clock. Older than 5 s means RobotHost is not running.
- **D1.** `just recon-scan`, after the plan is approved and before femto-record and scan-take, waits
  while `subscribed` is true: it writes `scan_needed`, reason CloseHeadsetApp, text "close the headset
  app: the arm sweeps", polls once a second for up to 3 min, then proceeds, or writes `failed`
  Cancelled. If scan-take fails and robothost.json then shows a headset subscriber, the run fails
  with HeadsetConnected.
- **`arm`** (2026-12-17, RobotHost's ArmIdleTracker): since when the arm has been still, from the joints
  RobotHost already reads back, so nothing has to hold the joint observer's one slot (section 5) to know it.
  Both times are seconds on the Jetson's monotonic clock (CLOCK_MONOTONIC: femtod's `*_mono_ns` and Python's
  `time.monotonic()` read the same clock, so the robot compares them with no clock sync). The arm has been
  still from `idle_since_mono_s` to `last_sample_mono_s` (the newest feedback sample) and the block says
  nothing later. A window starts again when a sample takes any of motors 1 to 4 more than `threshold_rad`
  (1 degree) past its range in the window, or when the motor set changes: the PC's old rule over the
  observer's table. `motors` is joint-probe's table for the window (`last`, `min`, `max` in rad; `sensed`
  false: no servo feedback, the value is the last command). It is composed with the heartbeat (once a
  second) and written with the file (once a second, unsynchronised), so its newest sample is up to about 2 s
  old when read; null until RobotHost has read the joints once. The femtod re-scan's still (section 8)
  checks the arm with it on the robot: a block whose newest sample is over 2.5 s old counts as none, and
  after the still it waits up to 4 s for a block whose newest sample is past the still's end.
- `auto_rescan` is RobotHost's own setting: off at every start (D2), changed only by 0x90 requests.
  Watch reads it before every countdown and every trigger.
- `state` is the **shown** ReconState (section 2's precedence), as a lower-case name: `idle`,
  `scan_needed`, `scanning`, `copying`, `calibrating`, `building`, `delivering`, `delivered`, `failed` or
  `scene_changed`. `pipeline_state` is pipeline.json's own `state` as RobotHost last read it (`none`
  without a file, `invalid` for a file RobotHost cannot read as a v1 pipeline document, `stale` for a
Failed older than 10 min). Watch pauses on `pipeline_state` in
  `scanning`..`delivering` (Watch ask 4).

## 2. Status: 0x8F, RobotHost to headset, joint port, 192 bytes

RobotHost sends it once a second and on change, only while the joint stream is subscribed. Like
RecordCodec's status, it goes to the joint port's current subscriber. Old apps ignore it silently
(section 7).

| off | type | field |
|---|---|---|
| 0 | u8 | tag 0x8F |
| 1 | u8 | version 1 |
| 2 | u8 | state (`ReconState`) |
| 3 | u8 | reason code (`ReconReason`) |
| 4 | u8 | outcome of the last request (`ReconOutcome`) |
| 5 | u8 | reserved 0 |
| 6 | u16 | flags (`ReconFlags`) |
| 8 | u16 | stage elapsed, s (0xFFFF unknown) |
| 10 | u16 | ETA, s (0xFFFF unknown): the stage's, or the auto re-scan countdown with AutoRescanSoon |
| 12 | u32 | sequence of the last request (0 none) |
| 16 | i64 | robot send ticks |
| 24 | u16 | scan port (6006 + 100 × twin; 0 = RobotHost serves no chunks) |
| 26 | u16 | reserved 0 |
| 28 | u32 | offered scan size in bytes (0 = no scan offered; every scan field below is then zero) |
| 32 | u32 | chunk count = ceil(size / 1152) |
| 36 | 32 B | sha256 of the offered scan |
| 68 | i64 | captured_utc_ms (from the TSCN header) |
| 76 | i64 | built_utc_ms (from the TSCN header) |
| 84 | 4 × u8 | changed part indices (D6), 0xFF for none, filled from the front |
| 88 | u8 + 40 B | scan_id: length 0..40, ASCII, zero padded |
| 129 | u8 + 62 B | text: length 0..62, ASCII, zero padded (reason or stage detail, for the operator) |

`ReconState` values:

| value | name | meaning |
|---|---|---|
| 1 | Idle | |
| 2 | ScanNeeded | "new place: scan needed" |
| 3 | Scanning | Femto recording, and the sweep if any |
| 4 | Copying | |
| 5 | Calibrating | |
| 6 | Building | |
| 7 | Delivering | |
| 8 | Delivered | the offered scan is the new one |
| 9 | Failed | |
| 10 | SceneChanged | `changed` in watch.json for the offered scan |

Value 0 is never sent.

`ReconFlags` bits (u16):

| bit | name |
|---|---|
| 0 | VideoInterrupted (camera video is down while the Femtos record; only in Scanning..Delivering) |
| 1 | ArmMoves (a sweep moves the arm; the app sends no arm commands while a fresh status has it, D1; only in Scanning..Delivering) |
| 2 | AutoTriggered (this run was started by Watch or a request, not by the operator at the PC) |
| 3 | AutoRescan (auto re-scan is on: RobotHost's setting, off at start) |
| 4 | OfferFromEarlierRun (the scan was already in the folder when this RobotHost started) |
| 5 | PipelineListening (a re-scan request would be served now) |
| 6 | Warning (a calibration warning, e.g. Femto check failed and the run continued with `--allow-failed-calib`) |
| 7 | Watching (watch.json's mtime under 10 s old and its `scan_sha256` is the offer's, D3/D4) |
| 8 | CalibrationReady (a session calibration exists for a Femto-only re-scan, D5) |

`ReconReason` codes:

| code | name |
|---|---|
| 0 | None |
| 1 | CaptureFailed |
| 2 | CopyFailed |
| 3 | WristCalibFailed (calibrate exit 3) |
| 4 | BuildFailed |
| 5 | DeliverFailed |
| 6 | ScanInvalid |
| 7 | Timeout |
| 8 | Cancelled |
| 9 | CloseHeadsetApp (with ScanNeeded: a sweep waits for the headset app to close, D1) |
| 10 | AutoRescanSoon (with SceneChanged: the ETA is Watch's countdown, D2) |
| 11 | HeadsetConnected (with Failed: a headset took the joint port during the sweep, D1) |
| 12 | NoSessionCalibration (with ScanNeeded: a Femto-only re-scan needs `just recon-scan` first, D5) |
| 255 | Other |

`ReconOutcome` codes:

| code | name | meaning |
|---|---|---|
| 0 | None | |
| 1 | Accepted | the request was logged for the pipeline |
| 2 | Busy | the pipeline is already in Scanning..Delivering |
| 3 | Unavailable | (Rescan only) no pipeline is listening, or no session calibration |
| 4 | Refused | unknown op |

**State precedence, computed by RobotHost:**

1. A pipeline state of Scanning, Copying, Calibrating, Building, Delivering or Failed is shown as it
   is, with its reason.
2. Otherwise, a fresh (under 60 s) `watch.json` with `changed` on the offered sha256 gives SceneChanged: reason
   AutoRescanSoon with the countdown as ETA while one runs and auto re-scan is on, otherwise None.
3. Otherwise, a fresh `watch.json` with `new_place` gives ScanNeeded.
4. Otherwise the pipeline state is shown, with its reason: Idle, ScanNeeded or Delivered.
5. With no pipeline.json at all, the state is ScanNeeded if no scan is offered, and Idle otherwise.

A Failed pipeline state is shown for at most 10 minutes after its write (mtime), then rule 2 onward
applies again. Changed parts and the Watching flag are filled whatever the state.

## 3. Request: 0x90, headset to RobotHost, joint port, 16 bytes

| off | type | field |
|---|---|---|
| 0 | u8 | tag 0x90 |
| 1 | u8 | version 1 |
| 2 | u8 | op: 1 Rescan, 2 AutoRescanOff, 3 AutoRescanOn |
| 3 | u8 | reserved 0 |
| 4 | u32 | sequence (not 0) |
| 8 | i64 | operator send ticks |

- **Rescan** means the Femtos only: no arm motion and no calibration (amendment 3). A full sweep scan
  stays a PC step with the operator's go (`just recon-scan`).
- **Retries.** The headset re-sends the request every 0.25 s until the status echoes the sequence, and
  gives up after 2 s (RecordCodec's pattern).
- **Duplicates.** RobotHost answers a repeated sequence with the same outcome and logs no second line.

Headset side: `JointPortSideChannels` grows `Scan` (the last `ReconStatus`, its arrival, and whether it
is fresh, i.e. under 3 s old) and `RequestRescan()`, `RequestAutoRescan(bool)`. These are the same
calls on both robots.

- RobotHost answers Rescan with Unavailable unless PipelineListening and CalibrationReady are both
  set, and Busy in Scanning..Delivering (D5's enable rule on the headset is the same test).
- AutoRescanOff and AutoRescanOn are always Accepted, in any state: the setting is RobotHost's own,
  and Watch obeys it through robothost.json. Both are logged to requests.log.
- AutoRescanOff during a countdown cancels it at once on the headset's status; Watch sees
  `auto_rescan` false in robothost.json within a second and drops the countdown.

## 4. Scan transfer: UDP 6006, datagrams of at most 1200 bytes (ADR 0014's MTU reasoning)

The 8-byte **key** is the first 8 bytes of the offered sha256. Chunks are 1152 bytes, the last one
shorter.

| tag | direction | bytes | layout |
|---|---|---|---|
| 0x91 fetch | headset → RobotHost | 16 | u8 tag, u8 ver 1, u16 count (1..64), u32 first chunk, 8 B key |
| 0x92 chunk | RobotHost → headset | 20 + n | u8 tag, u8 ver 1, u16 n (payload length), u32 chunk index, 8 B key, u32 total size, then n bytes |
| 0x93 gone | RobotHost → headset | 12 | u8 tag, u8 ver 1, u16 reserved, 8 B key (the key asked for, which is no longer offered) |

**RobotHost.** The scan port runs on its own thread, so bursts never delay the 50 Hz joint stream. It
answers each fetch to the fetch's source address:

- it sends `count` chunks from `first`, clipped to the scan's end;
- a token bucket caps the rate (`--recon-max-mbps`, default 16 Mbit/s, so about 2.6 s for 5 MB);
- a fetch whose key is not the current offer gets a 0x93.

It keeps no per-client state.

- **Teleop first.** While joint commands have arrived on the joint port within the last 0.5 s, the
  bucket drops to `--recon-busy-mbps` (default 2 Mbit/s: 5 MB in about 20 s), so a transfer during
  operation cannot crowd out the 48 Hz commands. RobotHost sets the busy mark from its main loop;
  the scan thread reads it.
- **Known limit.** The cap is per RobotHost, not per link: on a weak Wi-Fi link even 2 Mbit/s competes
  with the colour video (ADR 0014), which RobotHost does not see. Both rates are flags; lower them in
  deploy-robothost's `extra_args` if a link is that weak.

**Headset client** (`ReconScanFetch`, a pure state machine in `core/Teleop.RobotArm/Operator/`, driven
with `ITransport` and time like everything in RobotArm):

- **Starting.** It starts when a fresh 0x8F offers a sha256 different from the one the app already
  has. Showing is the app's policy (D4): an OfferFromEarlierRun scan loads hidden, with a card. It is
  auto-shown only while Watching is set (Watch judges this very scan) with no SceneChanged, and only in
  Idle or Delivered; SCAN shows it.
- **Buffer.** It preallocates `size` bytes and a received-chunk bitmap.
- **Requests.** It keeps up to 4 fetches of up to 32 chunks in flight, and a chunk is in one fetch at a
  time. A fetch ends when its chunks have all come, or when 250 ms have passed since it was sent *and*
  since any chunk last arrived; its missing chunks are then asked again. So at the busy rate, when 4
  fetches take about 0.6 s to answer, nothing is asked twice while chunks keep coming (a test pins
  this). The fetch gives up after 10 s with no progress, and starts over if the offer changes or a
  0x93 arrives.
- **Checks on completion.** The size and sha256 must match the offer, and the bytes must start with
  `TSCN`. The check runs once, when the last chunk arrives, with the BCL `SHA256`; this is not on the per-frame path.
- **Writing.** The Bridge writes `files/recon/current.tscan.tmp` and renames it over `current.tscan`.
  The S2 loader then picks it up on its own 1 s poll. The Bridge also remembers the sha256 in
  `files/recon/current.sha256`, which is how a USB push (`just push-galaxy-scene`) of the same file is
  recognised and not fetched again. A file without the sidecar is hashed once at start.

## 5. Joint-state observer: UDP 6010 (amends ADR 0018, amendment in docs/adr/0018)

**Why a separate port.** The joint port's socket replies to the sender of its newest datagram, so any
datagram from a second client on 6002 takes the stream away from the headset. The observer therefore
has its own socket on its own port, and so it never displaces the headset, never counts as the
subscriber, and never starts or splits an automatic session.

| tag | direction | bytes | layout |
|---|---|---|---|
| 0x95 observe | observer → RobotHost | 20 | u8 tag, u8 ver 1, u8 rate Hz (1..10, clamped), u8 reserved, i64 observer send ticks, i64 observer ticks per second |
| frame | RobotHost → observer | as 6002 | JointStateCodec v1 frames, byte for byte, echoing the observer's ticks (so the observer can run ClockSync) and carrying `sensedTicks` in robot ticks |
| 0x96 refuse | RobotHost → observer | 4 | u8 tag, u8 the version RobotHost speaks, u8 reason (1 unknown version, 2 displaced by another observer), u8 reserved |

- **Keepalive.** The observer sends 0x95 about once a second. It lapses after 3 s without one.
- **One slot.** There is at most one observer; the newest keepalive's sender holds it, and the one it
  displaced gets one 0x96 with reason 2.
- **Rate.** Frames go out at the requested rate, at most 10 Hz, whether or not a headset is subscribed.
  They read the same plant state as the headset's stream.
- **Old hosts.** A host without the port sends nothing, and the observer reports "no observer support
  on this RobotHost" after 3 s. A host with another version answers 0x96 with reason 1.
- **Who holds the slot.** Watch holds it for as long as it runs (2 fps). A re-scan that also took it
  would displace Watch for the still. The re-scan through femtod (section 8) therefore does not use the
  observer: it reads robothost.json's `arm` block (section 1) on the robot. Only the paths without femtod
  still take the slot for the still's length: femto-record, the full scan's still, and a RobotHost with
  no `arm` block.

## 6. Ports on the Isaac twins

Every twin's ports are 100 above twin 0's (ADR 0037 amendment 7): scan 6006 + 100 × twin, observer
6010 + 100 × twin (twin 1: 6106, 6110). `just isaac-jetrover` passes them, with the recon folder
`~/data/recon/jetrover-isaac[-twinN]`. The status carries the scan port, so the headset never
computes it.

## 7. Old apps and tools on the joint port

The installed headset app predates all this and RobotHost will be deployed first. Every joint-port
consumer in the repo checks the first byte exactly (JointStateCodec frames need byte 0 = 1;
ArmPower, Record, World, TrainingTask and Replay check their tags), and the links drop a datagram
nobody claims without logging: JetRover's `JetRoverJointStateLink`, `SerialChainJointLink`, and the
Eval tools (joint-drive, joint-probe, stop-latency, chain-drive). xUnit tests feed 0x8F between joint
frames through SerialChainJointLink and the side channels and count every frame, and check every
existing decoder refuses 0x8F, 0x90 and the observer and chunk tags. So 0x8F needs no hello gate.

**0x98, the last look at the real table** (docs/adr/0041 section 12), is sent on the joint port in the same way, and an app from before it
drops it in the same way (`LastLookGoldenTests` feeds it to the older decoders). RobotHost sends it only with `--live-reports`: five
times a second, and at once when anything in it but the age changes. The live scan has so far read recordings only; it has
never run at the robot with the robot's own cameras. Little-endian, 14 + 2n bytes (`LastLookCodec`, golden file
`robot/recon/golden/last-look-v1.json`, `just gen-last-look-golden`):

| bytes | field |
|---|---|
| u8, u8 | tag 0x98, version 1 |
| u8 | the live scan: 0 no report yet, 1 looking, 2 stopped |
| u8 | bit 0: a person is over the real table |
| u32 | sequence number |
| u32 | age of the newest pictures when this was sent, ms |
| u16 | n, at most 64 things |
| n × (u8, u8) | the thing's id; bit 0 its real place is known now, bit 1 it was moved in practice |

**0x98 version 2, where the real one is.** A thing that is touched or moving in the simulation is not put right. Once it is more than 20 mm from
its real one for 2 seconds, RobotHost says where the real one is, in a second datagram straight after each of those above. It is always
the whole list, so a thing that is no longer in it is no longer marked, and it is sent with an empty list too. Little-endian, 7 + 29n bytes
(`LastLookMarksCodec`, the same golden file):

| bytes | field |
|---|---|
| u8, u8 | tag 0x98, version 2 |
| u32 | sequence number, that of the version 1 message just before |
| u8 | n, at most 8 things |
| n × (u8, 3 f32, 4 f32) | the thing's id; the real one's position x, y, z in metres, in the frame of the world state's poses; its rotation w, x, y, z |

More than 8 marked things: the first 8 are told. A thing
whose real one isn't seen now is left out until it is seen again. A mark ends when the thing was put right or taken away, at RESET, and when it
has been within 20 mm of its real one for a while. `LastLookNotice.Marks` gives the app the id, the pose and since when, and nothing after
2 seconds without a message.

The version 1 message is byte for byte what it was, with marks or without. An app from before refuses version 2 by its version byte and
drops the datagram like any other it doesn't know. Tests hold both.

## 8. PC side

`robot/recon/teleop_recon/robot_link.py` is stdlib only and uses ssh through the recipes' resolved
host. Its subcommands:

- `status --state building --eta 180 ...` writes pipeline.json;
- `watch --changed --sha ...` writes watch.json;
- `deliver FILE` copies, checks the sha256 and renames;
- `tail-requests` prints one line per request;
- `robothost` prints robothost.json with its age on the Jetson's clock (D1's check);
- `serve --rescan-cmd CMD` is recon-serve's loop: it tails requests.log, runs CMD for each `rescan`, and
  rewrites pipeline.json every 15 s so `listening` stays believed;
- `observe --seconds 20 --out joints.txt` reads the joint observer (section 5) and writes joint-probe's
  table (motor, sensed, last, min, max), the still recording's `joints.txt` (exit 4: no frames; exit 1:
  motors 1 to 4 missing);
- `fetch [--sha S] --out F` fetches the offered scan over the scan port, as the headset does (section 4):
  the end-to-end check of RobotHost's scan server.

`RECON_ROBOT_HOST` is `user@host` (ssh) or `local:DIR` (a local folder standing in for `~/recon/`, for
tests). `RECON_ROBOT_DIR` overrides the folder on the far side.

The recipes:

- **`just recon-scan`** runs scan-preview (approval), then parks the arm at its rest pose (ROBOT ON, then
  ROBOT OFF: out of the Femtos' view, torque off; `park=false` leaves it where it is), then the Femto still
  and scan-take with the Femtos recording (through femtod's `femtoctl record`, else femto-record
  `dabai=false`; the sweep differs with `arm_depth=true`, below), then the recordings to the GPU machine, then calibrate (exit 2, a Femto failed
  or the two are apart: continue with `--allow-failed-calib`, Warning; exit 3: Failed WristCalibFailed; exit 4:
  continue with a note), then build, then recon-deliver. It writes the status before every stage.
- **`just recon-rescan`** is the Femtos only: a still, then a build with the session's calibration,
  then delivery. It never moves the arm.
- Both fail CaptureFailed when a Femto Bolt recorded no depth in the still (its `summary.json`), before
  anything else runs: on 2026-12-20 both recorded colour only while reporting their DC plugged.
- **`just recon-deliver file`** delivers to the Jetson, and also runs `push-galaxy-scene` when a
  headset is on USB.
- **`just recon-second`** runs the optional second pass over the last scan ("The second pass", below).
- **`just recon-serve`** tails `requests.log`, runs `recon-rescan` for each `rescan` (and Watch's
  auto policy for `auto-on`), and keeps pipeline.json `listening`. With `true` as its first argument (the
  default; `warm=true` would read as another word) it also keeps the build's warm server running for as
  long as it runs (`just recon-warm`, below).
- **`just recon-warm [idle_exit_s]`** runs the build's warm server on the GPU machine for a session.

All of them live in `robot/recon/recon-run.sh` and `robot/recon/recon-warm.sh` (their headers list every
argument). Arguments are `key=value`:

- **`from=<still>[,<sweep>[,<take>]]`** builds from recordings already made, with no preview, no D1 wait
  and no capture. Each path is a local femto-record folder (copied to the GPU machine with tar over ssh,
  at most `RECON_COPY_MAX_GB`, 4 GB) or `gpu:<path>` (already there, used in place). recon-scan takes
  still, sweep and the take holding robothost.jlog; recon-rescan takes the still alone.
- **`calib=<file>`** (rescan): use this calibration instead of `$RECON_SESSION_DIR/calib.json`.
- **`deliver=false`**: build only; the scan stays in the run folder.
- **`frames=70 stride=1 pre_max_s=0 depth_fps=5`** (rescan through femtod): the still's frames, every
  stride-th, and how many seconds of them may come from before the request (below). Session defaults from
  `RECON_RESCAN_FRAMES`, `RECON_RESCAN_STRIDE`, `RECON_RESCAN_PRE_MAX_S`, `RECON_DEPTH_FPS` (femtod's
  configured rate; used for the ETA). 70 frames is the fewest that pass the build's accuracy gate at 5 fps
  (the re-scan study, 2026-12-17); stride buys nothing because the depth noise is white.
- **`park=false`** (scan): the arm stays where it is for the still. By default it parks at the rest pose,
  where it hides about 6 % of the table around it from the Femtos against 15 % at home (drawn into both
  views from the URDF, 2026-12-20). With the arm held (torque on) the servos hunt by up to 1.7°, so give
  `RECON_STILL_MOVE_DEG=3` too. The park itself starts from an arm resting on its support since RobotHost
  091990d (2026-12-20); an older RobotHost refuses that park.
- **`arm_depth=true`** (scan; off by default, `RECON_ARM_DEPTH=true` for a session): the arm camera's depth map
  is recorded too while the arm sweeps, as `front/` in the sweep's folder. The sweep then goes through
  femto-record (`dabai=depth`) even when femtod answers, so the two side pictures on the headset stand still
  during it, and there is about 1.4 MB/s more to copy (an estimate). A sweep with little or no such depth gives a
  note, not a failed scan. recon-rescan refuses it. **Not run at the robot yet.**
- **`keep_state=true`** (scan, rescan; off by default, `RECON_KEEP_STATE=true` for a session): the build also keeps
  what a second pass needs, as `out/scan.state` in the run's folder on the GPU machine.
- **`run=<name or path>`, `net=<folder or command>`** (recon-second): below.
- `environment=`, `speed=`, `seconds=`, `object_height_cm=`, `camera_mount=`, `still_s=`, `sweep_s=`,
  `depth_mode=` (default `wfov_binned`, femtod's mode), `auto=watch`, `why=`.

**Where things go.**

- Each run has a local folder `$RECON_SESSION_DIR/runs/<UTC>-<kind>/` with `run.log`, `timings.txt` (seconds
  per stage), the fetched `calib.json` and `scan.tscan`. The last 20 are kept.
- On the GPU machine a run is `~/analysis/recon-runs/<UTC>-<kind>/` (`code/`, `rec/`, `takes/`, `out/`). That
  is outside `~/data`, so cluster-archive skips it, and only the last 6 are kept (`RECON_GPU_KEEP`).
- The run sends its own code there (teleop_recon, the URDF, the robot profile). The Python comes from
  `RECON_GPU_ENV`, a file to source (default `~/envs/teleop-recon/bin/activate`, which `just recon-setup gpu`
  makes).
- The run waits up to `RECON_GPU_WAIT_S` (300 s) for `RECON_GPU_MIN_FREE_MIB` (10000) of GPU memory, because
  the machine is shared. It asks `nvidia-smi`, and CUDA when that gives no number (after an update of the driver it
  fails until the machine restarts, and CUDA still works). When neither answers, the run stops at once and says so.

**The second pass (optional).** `just recon-second` goes over a finished scan once more: a pretrained shape network
(docs/adr/0042) builds the things the scan itself doubts, and a body of its takes a thing's place only where it explains the
pictures clearly better and a second body has the same size. Nothing calls it by itself.

- **When.** After a scan in which a thing looks wrong. Nothing moves and nothing is recorded. The first scan stays on offer
  and can be used until the new one is delivered, but no other recon run can start meanwhile (one lock).
- **What it needs.** The network on the GPU machine (`robot/recon/shape_net/README.md`), named by `net=` or for a session
  `RECON_SHAPE_NET`: its folder, or a whole command; `~` is the home there. 22 GB of free GPU memory. The run's
  `scan.state`. A run without one is built once more from its recordings first; `keep_state=true` at the scan saves that.
  A re-scan that took things over from the scan before it can't have a second pass: make a full scan.
- **When it declines.** When fewer than 4 of the arm camera's pictures share points with a fixed camera's, or the scan had no
  sweep, it leaves the scan as it is, says why, also in the headset's status line, and ends with 0.
- **Which scan.** The last finished run on the GPU machine, or `run=<name>`.
- **How long.** Some minutes: 3.6 for two doubted things (measured once, 2026-12-31). The network loads in 13 s and takes
  about 6 s a body, at most 20, with two to four bodies for each doubted thing; the fit comes after it. It waits up to
  `RECON_GPU_WAIT_S` for the GPU.
- **What comes out.** The doubted things, and the gain for each replaced one (also `second.json` in the run's local folder).
  The new scan is delivered only if something was replaced (`deliver=false`: not at all). A scan has one second pass.
- **A pass that was stopped** keeps its finished bodies in the run's `second/work/` on the GPU machine; the next call goes on there.
- **How to go back.** The first scan stays beside the new one as `scan.first.tscan`, in the run's `out/` on the GPU machine
  and in the second pass's local run folder: `just recon-deliver <that folder>/scan.first.tscan`. `scan.tscan` there is the new one.
- **Exit codes.** 0: done, also when nothing was replaced or it declined. 1: failed. 2: wrong use, no network, or this run
  can't have a second pass. 75: another run holds the lock, or the GPU stayed busy. After anything but 0 the scan on offer
  is the one from before, unless the message says that the delivery failed: then the new scan is in the local run folder.

**The Femtos through femtod (2026-12-17).** The robot's resident service femtod (docs/femtod-protocol.md)
keeps both Femtos streaming into a ring, so a capture no longer stops the camera senders or starts the
cameras. recon-run.sh asks `femtoctl status` on the robot first (`RECON_FEMTOD=false` never asks); when it
does not answer, every capture runs through femto-record as before.

- **The re-scan's still.** `robot/recon/rescan_still.py` is sent over ssh to the robot's python3 (nothing
  is deployed) and runs `femtoctl still rescan-still --frames N --stride K --pre-max-s P --tar`. Its tar
  goes robot → PC → GPU machine in one pipe: the PC keeps the whole recording under `recordings/depth/`
  as before, and the GPU machine's copy leaves out the folders the build never reads (`RECON_GPU_SKIP`,
  default `ir aligned sdk-log`, 20 % of a still's bytes). The wrapper checks the arm against
  robothost.json's `arm` block (section 1) over the still's whole span and appends `joints.txt` from it.
  Its exits: 2, femtod did not answer (nothing streamed: femto-record runs instead, and the headset is told
  the video is interrupted); 3, the arm moved (Failed CaptureFailed); 4, no fresh `arm` block (an older
  RobotHost: the PC takes the observer slot and asks again with `--no-arm-check`); 5, no joint sample past
  the still's end.
- **Streamed during the capture** (femtoctl from the femtod role's 2026-12-17 change): the tar's first byte
  leaves 0.1-0.2 s after the request, so the wrapper reports `streaming` at the first byte (`still.stream`
  starts), `captured` when femtoctl's `done` line arrives (`still.femtod` ends, the headset reads
  "sending the still"), and `done` when the stream ends (`robot.stream_s` is the whole stream, capture
  included; `robot.tail_s` the part after the capture). The arm check's span ends at the frames' last stamp
  from the done line, else at the stream's end. A still that breaks after its stream began leaves part of a
  tar ending in a broken block: the wrapper exits 1 naming it (`still=` on its error line, from the
  accepted line's `dir` or the first tar member), and recon-run.sh deletes the partial copies on the PC
  (`recordings/depth/<name>`) and the GPU machine (`rec/<name>`). The verdict is always the wrapper's exit,
  never a tar reader's (Python's tarfile reads the broken block as a quiet end). An older femtoctl that
  tars after `done` reports `captured` before `streaming` and works the same.
- **Frames from before the request.** femtod's ring holds about 15 s. With `pre_max_s` above 0 the still
  may take up to that many seconds of frames recorded before the request, but only as many as the arm has
  been idle (the `arm` block, less 0.3 s). The joints are the gate: the depth motion check catches only
  25-50 mm/s of tip motion or more. Off (0) until the robot's rate study has run (`just femto-rate-study`).
- **The full scan** records the still and the sweep with `femtoctl record <label> --seconds S --out-fps 5`
  and pulls each folder the same way (robot → PC and GPU machine in one pipe, the robot's copy deleted
  once the PC holds every file). Its still still takes the observer slot for the joints.
- **The robot's femtoctl** is `~/femto/femtoctl.py`, where `just deploy-femtod` installs it (`RECON_FEMTOCTL`), its still folder `/dev/shm/femtod`
  (`RECON_FEMTOD_DIR`). `RECON_FEMTOD_RUN_DIR` passes femtoctl a `--run-dir` other than its default
  `/run/teleop-femtod` (a test host running femtod by hand).

**Fixed costs.**

- **One ssh connection per host.** Each run opens a master connection to the robot and one to the GPU
  machine (ControlPath in a per-run temp folder, closed at exit); every later ssh and robot_link call
  reuses it (`RECON_SSH_OPTS`).
- **The GPU machine is prepared during the capture.** The run folder, the code and the calibration go
  there in the background from the run's start.
- **Status is asynchronous.** Each stage leaves its pipeline.json write to a background writer, which
  sends the newest; the pipeline never waits for the robot's ssh.
- **The build's warm server** (`python -m teleop_recon warm`, the build's `teleop_recon/warm.py`) keeps
  the models loaded between builds. `just recon-warm` (and `just recon-serve`, or `just recon-serve true`) run one for the
  session on `$RECON_GPU_RUNS/warm/warm.sock`, from this checkout's code; a run whose code matches it
  (the server's fingerprint) builds there. Otherwise the run starts its own server for its build (ready
  in about 7 s, while the cameras record; 28 s the first time on a machine), and with no server it builds
  cold. `RECON_WARM=off` always builds cold. The session server waits for `RECON_GPU_MIN_FREE_MIB` itself
  before each build (counting what it holds as free), warm-ups included.
- **The session server warms up.** A server makes its code for the graphics card and loads its networks
  before it answers (since 2026-12-28; until then its first build, and its first after a change of camera
  setup, took 10 to 20 s longer). Its first build still takes 1 to 3 s longer than the later ones. So once
  the session server answers, recon-warm.sh sends it one throwaway re-scan-shaped build (to
  `$RECON_GPU_RUNS/warm/warmup/`): the still and calibration of the newest run's `rescan.args` (each run
  writes one on the GPU machine), else the fixture saved from the last warm-up
  (`$RECON_GPU_RUNS/warm/fixture/`, one still and its calibration, about 30 MB). It sends another after each
  full scan's build. The warm-up is an ordinary client build, not `warm serve -- <args>`: the server
  accepts no request while a `--` warm-up runs, so a re-scan arriving then would wait out the 10 s hello and
  build cold. A real build that arrives during a client warm-up waits for it instead. `RECON_WARMUP=off`
  turns it off.
- **Fit workers.** The server's leave-one-out fit workers (`workers=` on `just recon-warm` and
  `just recon-serve`, default 1). Measured 2026-12-17 on the 5090, one server per count, the 12-15 n070
  still (re-scan) and the 12-03 full scan with wrist cameras:

  | workers | re-scan, warm | full scan 12-03 | first build | re-scan after the full scan | GPU memory idle / after building |
  |---|---|---|---|---|---|
  | 0 | 21.6-21.7 s | 67.1 s | 30.2 s | 28.6 s | 0.6 / 2.2 GB |
  | 1 | 19.4-19.8 s | 76.5 s | 29.2 s | 26.8 s | 1.2 / 3.3 GB |
  | 2 | 19.2-19.6 s | 75.6 s | 38.4 s | 26.3 s | 1.8 / 4.4 GB |

  One worker gives the whole re-scan gain (2.1 s per re-scan, which is what a session repeats) and the
  full scan pays 9 s once per session. A second worker buys nothing measurable and holds 1.1 GB more of
  the GPU the labmate shares. Every one of the 15 warm scans was identical to the cold build of the same
  still (scan_id and build times aside), so the old backdrop/floor difference is gone.
- **Since amendment 10 of ADR 0040** (true sizes and forms) a warm re-scan takes a little longer. Measured 2026-12-26
  on the 5090, nobody else on the GPU, one fit worker, medians of three builds, the code before and after in turns:
  18.7 → 20.0 s for the 12-15 still, 21.2 → 21.5 s for the still of 12-20 with its two objects that are no single box.
  A full scan the robot's way (a new server, two fit workers): 47.4 → 41.3 s for 12-20, 34.7 → 40.0 s for 12-15. With
  one worker 46.4 → 49.1 and 37.5 → 41.1 s: only one of the two such objects of 12-20 is then searched beside the fits.
- **Since amendment 11 of ADR 0040** (cables as round tubes) the cables are looked for in processes of their own beside the
  fits, and the build does not wait for them on these scenes. Measured 2026-12-26 on the 5090, medians, without the step
  (`--no-wires`) and with it in turns: a full scan the robot's way 41.1 → 41.8 s for 12-20 and 39.9 → 40.3 s for 12-15; a warm
  re-scan 21.3 → 21.5 s for the still of 12-20 and 19.8 → 19.9 s for 12-15's. (Cables that lie on the
  table had no tube in a re-scan then. Since amendment 16 they have.)
- **Since amendment 12 of ADR 0040** (books, things on books, things beside the workspace) you notice this:
  - Books that lie parallel on each other can come out as one part each. Where the pictures don't show the joints clearly
    they stay one block. In rare cases a box with a lid comes out as two parts.
  - What stands on the table just outside the workspace box can be an `object` part too, marked `outside_workspace` in the
    metadata. Its back is assumed. The manifest says under `surroundings.outside` why another thing there became none.
  - A re-scan paints an object's label as sharply as a full scan does.
  - A small thing on a book that the scan can't make a part of leaves no trace: the cover is filled in there, marked as
    assumed. **So an empty cover is no proof that nothing stands on it.** An object that a full scan had right also goes
    when a re-scan can't see it well enough; the next full scan brings it back. In the re-scan of 12-15 that is the ball
    and the T: the robot hides the ball from the left camera, though the right one sees all of it.
  - The scene watch judges objects again; since 2026-12-17 it had judged none. It still misses moves: a roll moved by 12 cm
    was missed in 4 of 6 checks. Do not rely on it yet.
  - A warm re-scan, measured 2026-12-26 on the build machine alone, medians of three, before and after: 21.2 → 22.5 s for
    the still of 12-20, 19.9 → 19.8 s for 12-15's. A full scan the robot's way, two runs each:
    41.2 → 43.5 s for 12-20, 40.1 → 37.0 s for 12-15.
- **Since amendment 14 of ADR 0040** (wires that hang in the air):
  - A hanging wire that the Femtos' depth shows comes as a round tube, in a re-scan too, there in shorter pieces. Not every
    such wire comes. (Black ones do since amendment 16.)
  - Where `assumed` in the manifest's `scores.wires.length_m` is not 0, that much of the tubes' course was not measured. Do
    not rely on the exact place of a wire there.
  - Time, `--no-wires` against with wires: a full scan 42.7 → 43.5 s for 12-20 and 36.5 → 36.7 s for 12-15. A re-scan takes
    the same time.
- **Since amendment 15 of ADR 0040** (other rooms, other things) you notice this:
  - Far fewer things are missing or joined to a neighbour. Boxes, books, bottles and cans are more often the right size.
  - Still wrong: mugs have no handle; mallets, brackets and screwdrivers are rough lumps. Until amendment 17 (below) also: a plate or
    a bowl near its outer size but not its shape, rolls of tape too large, torches rough lumps.
  - **What to expect on a table it has never seen**, on made-up tables, with the arm's depth: the last six had 16 of 41 things
    right in every side to about 3 mm, 27 with every side within 20 mm and 2 missing; the six before them 3 of 40, 23 and 7,
    with the code of that time. Expect between the two, near the better only where both Femtos see marks in common.
  - A mug, bowl, open box or roll of tape can be open at the top, a ball, bottle or vase a round body. Plates, thin books and
    phones are parts from about 4 mm height on.
  - The cap of the table's cable hole can come as an `object` of its own. On 12-03 so does the roll of tape beside the robot,
    roughly drawn; the scan of before left it out. A re-scan of 12-20 draws the teal box worse than before: 2 mm too narrow.
  - What only one Femto sees whole gets its size from the arm camera's pictures too, in a full scan. Where those match neither
    Femto's pictures it stays the raw surface. The log says so per object: `size by the outlines`, `place by the outlines`.
  - `arm_depth=true` (above) adds the arm camera's depth map. The build judges it frame by frame and leaves out what disagrees with
    the Femtos; `--no-arm-depth` builds as if there were none.
    With it the bare table can show light, torn patches (12-03), which it doesn't have without.
  - Time on the build machine alone, before and with amendments 15 and 16: a full scan 43.1 → 42.4 s (12-20) and 36.6 → 39.5 s (12-15),
    with the arm's depth 47.2 → 49.4 s (12-03). A warm re-scan 22.5 → 23.9 s (12-20) and 19.7 → 20.8 s (12-15). More things
    take longer: 75 s for a made-up table with 18 things tight together, timed before the last repairs (before:
    43 s, with 1 of them found; now 11).
- **Since amendment 16 of ADR 0040** (nearly every wire) you notice this:
  - Wires that lie or hang, blue, black and white, come as round tubes, in a full scan and in a re-scan.
  - **What to expect on a table it has never seen:** on 12-15, read before 2026-12-28, when nobody had worked on it yet, two
    thirds (left Femto) and four fifths (right) of the wires a person sees got a tube. On two made-up tables with cables, opened
    only at the end, 0.83 and 0.90 did, the measured part about 4 mm off and the estimated one 4 to 7 (median; at worst
    centimetres). Very thin cables (3 mm) are missing. Two opened earlier came much worse, because their two Femtos stood 4
    degrees apart; that is repaired since. Expect something between the two.
  - **About half of the tubes' course is estimated** (29 % in the re-scan of 12-20, 54 to 62 % on 12-03). The manifest counts
    it as `completed` and `assumed` in `scores.wires.length_m`. It looks right from the cameras but can be centimetres off in
    depth: do not rely on a wire's exact place there.
  - Since 2026-12-28 no guessed piece runs inside a built object or obstacle: it goes before or round it, or the cable ends
    there. Fewer guessed pieces stand free in the air, but some still do. On 12-15 two black ones float beside the table: they
    lie on something there that the scan doesn't build.
  - Some wires are still missing or end in the air, and strands that touch come as one. Among cables a wrong tube of about 10 cm
    is common: four of six made-up tables have one, or a wrong end.
  - A table without a cable gets no tube. The price: a table whose only cable is short (under 10 cm), hard to see or seen by
    the arm camera alone gets none either.
  - When the build log says `pair ...: refused, poses kept` and later no `corrected after all`, the two Femtos' pictures did
    not tell how they stand to each other. If one was bumped, wires come a centimetre off or worse, and things too: then
    calibrate and scan again.
  - When the graphics card is full, the build tries the wires again for up to a minute. If that fails, the scan has no cables or
    too few, and a warning says "the graphics card was full" or "cables may be missing in this scan": then scan again. The
    terminal, the run's log and the manifest (`scores.warnings`) have the warning, the headset doesn't show it.
  - A re-scan sees only the wires that the robot leaves free. Since 2026-12-29 it also takes over the last full scan's cables
    where it has none of its own and its pictures show them unchanged, each as a whole, with the parts that the robot hides: on
    12-20 it has 26 tubes instead of 21 (4.9 m instead of 3.9), on 12-15 30 instead of 18 (5.6 m instead of 3.7), among them
    both blue loops (the best case: the full scan had used the same still).
  - What hangs loose in the full scan hangs loose in the re-scan too, on 12-15 for example two black sticks beside the table.
  - It also has a few loose ends that the full scan doesn't have: 4 on 12-20 (8 before), 2 on 12-15 (2 before).
  - If somebody moves a cable between the two scans, the re-scan drops that whole cable and shows only what it sees of it now.
    A shadow or a new thing beside a cable can have the same effect.
  - **A cable that was moved only behind the robot stands where it was,** until the next full scan. No Femto sees that part, so
    nothing can be compared there.
  - It can't see one more case: a cable moved by a centimetre or two exactly towards or away from the only Femto that sees it
    (about 1 direction in 100). It may then stand where it was.
  - A mistake of the full scan can come along into the re-scans. A new full scan clears all of this.
  - Time: measured together with amendment 15, above.
- **Since amendment 17 of ADR 0040** (round, hollow and open things) you notice this:
  - Plates, rolls of tape, bowls and torches can have their real shape: a plate its dip, a roll its hole. With the arm's depth, on
    the 28 made-up tables it was built on, right are 6 of 8 plates, 5 of 9 rolls, 3 of 8 bowls, 3 of 7 torches and 7 of 14 cups.
  - **Without the arm's depth, which is how a scan is recorded unless you ask for it,** right are: plates 1, rolls 0, bowls 0,
    torches 2, cups 1. Over all 209 things 74 → 101 are right with it and 64 → 68 without (2 that were right before are not any
    more). It was never tried at the robot: look at the first scan.
  - Still wrong: mugs have no handle and are too short, brackets are missing or lumps, screwdrivers and most mallets too. Books
    and boxes are as before: 42 of 71 right with the arm's depth and 38 without, the others mostly some mm too large.
  - **What to expect on a table it has never seen:** on six new made-up tables 13 of 45 things were right with the arm's depth and
    10 without, 30 and 29 had every side within 20 mm, 4 and 6 were missing. That is less than we aimed for (20 and 14 right). On
    two of the six nothing was right: the two Femtos saw too few points in common. If the log says `pair left and right: refused`,
    expect that.
  - Time: a full scan takes at most 0.5 s longer than before this amendment, a re-scan 0.6 s (three and two recordings timed).
  - The log says per object what was done: `a dish`, `a ring`, `turned body`, `hollow`, or `no dish:` with the reason.
- **Since amendment 18 of ADR 0040** (the arm camera puts the two Femtos right; a last try for things no shape fits) you
  notice this:
  - When the two Femtos' pictures have too little in common, the arm's pictures say where they stand. The log then has `refused`
    and after it `corrected after all, half each (the arm camera's pictures ask for ...)`. Then the warning of amendment 17 (expect
    nothing right) no longer holds: on two such made-up tables 8 of 16 things are right with the arm's depth, 5 without,
    0 before.
  - When the log says `the arm camera's pictures change nothing` and no `corrected after all`, the warning still holds. If a Femto
    was bumped, calibrate and scan again.
  - A corrected scan can take longer (one made-up table 67 -> 85 s). No real recording has shown yet that this step helps, and it
    was never tried at the robot.
  - A thing that no shape fits, shown as a raw surface until now, gets a simple shape when that foretells the cameras better. A
    crowded table can take up to about 9 s longer for it; the lab's own recordings take no longer.
  - A build that hits a full graphics card starts once more by itself and says so in its first line (`the graphics card failed
    (...): the build is repeated once in a new process`). The next re-scan may then start cold and take longer.
  - **On a table it has never seen** (six new made-up ones): 17 of 44 things right with the arm's depth and 11 without; every side
    within 10 mm 31 and 28. We aimed for 18 and 13 right. Cups, bowls and vases come out 1 to 6 mm too low.
- **Since amendment 19 of ADR 0040** (flat letters; things that lie nearly flush on each other) you notice this:
  - A flat letter on the table can be a part of its own. The log says `object N is low: ...`. Do not count on it: of 24 made-up
    cases 5 are right, 7 are 5 to 19 mm wrong and 12 are still missing.
  - Boxes, books or tins that lie nearly flush on each other can come apart instead of being one block. One Femto that
    shows the seam is enough. A lower thing that stands out by more than about 12 mm and shows no top stays joined. The log says
    `object N: one thing on another at [...] mm`, then `object N is a stack of ...`.
  - `levels against SAM's outlines: ...` says how well the levels fit the pictures before and after. If it ends in `left`, or is
    missing, their sizes are less sure. The lowest level can be 5 to 13 mm too small, and round tins in a stack become boxes.
  - The lab's own six recordings show no gain from this: their books came apart before. It was never tried at the robot.
  - **On a table it has never seen** (six new made-up ones): 15 of 39 things right with the arm's depth and 9 without, 12 and 8
    before; every side within 10 mm 23 and 21. We aimed for 16 and 9, and with the arm's depth for twice as many as before. Of
    seven seams between things that lie nearly flush on each other it found three.
    On one of the six nothing was right: the right Femto shared no point with any other picture, so its wrong place stayed.
  - A full scan of the lab's table takes 1 to 1.5 s longer (42.4 -> 43.5 and 49.0 -> 50.5 s), a re-scan 0.4 s (23.1 -> 23.5 s).
    A crowded table with stacks can take 10 s longer (59 -> 69 s).

**Timings.** Every run writes `timings.txt` in its local folder: one row per stage with its start, end
and length in seconds on the PC's monotonic clock from the run's start (dotted names are parts of a
stage: `still.femtod` is the capture, `still.stream` the transfer, `build.gpu` the remote build), then
the durations measured on the robot or the GPU machine (`robot.capture_s`, `robot.stream_s`,
`robot.bytes`, `build.python_s`, `build.recon_scan_build_s`). The same table ends the run's log.

**The session calibration.**

- A full scan starts over. The old `calib.json` becomes `calib.prev.json` (calibrate's `--last` warm start),
  so `calibration_ready` is false until the new one is written.
- The new one goes to `$RECON_SESSION_DIR/calib.json` (tmp + rename) after calibrate returns 0, 2 or 4.
- recon-rescan refuses without it (D5, `scan_needed` NoSessionCalibration). A calibration whose `pass` is
  not true builds with `--allow-failed-calib` and the Warning flag.

**Joints for the still.**

- Through femtod, recon-rescan reads robothost.json's `arm` block on the robot (above), and does not take
  the observer slot.
- Without femtod (or with a RobotHost that has no `arm` block) it reads the observer for the still's length
  (no take, no arm motion). If motors 1 to 4 moved more than 1 degree, it fails CaptureFailed "the arm
  moved during the still".
- If the observer gives nothing, it falls back to `just joint-probe`, but only when no headset is
  subscribed (D1). The probe would take the joint port from the headset, so with a headset subscribed the
  run fails CaptureFailed "no joint observer on RobotHost (redeploy it)" instead.

**recon-scan, live.**

- The approval is a typed `yes` after the scan-preview SVG is written (copied into the run folder).
- The take is found by listing `~/recordings/scenarios/$RECON_SCENARIO/` on the Jetson before and after
  scan-take, and is fetched to the run folder.

**Measured headless (2026-12-16, the 12-15 recordings on the 5090, delivered to a scratch folder):**

- `just recon-scan from=<still>,<sweep>,<take>` took 287 s: copy 1, calibrate 218 (exit 2, so a
  Warning), build 67, deliver 1. The scan was 3.2 MB.
- `just recon-rescan from=<still> auto=watch why=...`, on that session's calibration, took 34 s: copy 2,
  build 31, deliver 1. The scan was 2.3 MB.
- A live scan adds the still (20 s), the sweep (about 110 s), the Femto starts and the take fetch.

**Measured headless (2026-12-17, the 12-15 still on the 5090, this PC on the lab VPN):**

| stage | before | now | how |
|---|---|---|---|
| GPU machine prepared (run folder, code, calibration) | about 1 s, serial | 0.8-1.1 s, during the capture | measured |
| still capture | femto-record 14-20 s plus about 5 s of camera start, senders stopped | 14 s at 5 fps for 70 frames, senders streaming; 0 once pre-request frames are on and the arm was idle 14 s | capture estimated from femtod's rate (no femtod here) |
| still to the GPU machine | a copy after the capture: 22-27 s for the 12-15 still's 54 MB at this PC's 2.4 MB/s to the GPU machine | streamed as it leaves the robot, without IR/aligned/sdk-log: 15.4 s for its 43 MB; a 70-frame still is about 30 MB, about 12 s on this link and under 1 s on a LAN | measured with a fake femtoctl and the 12-15 still |
| build, re-scan (`recon_scan_build_s`) | 34.9-41.2 s cold | cold 35.2-39.4 s; the run's own warm server 34.8 s; the session's warm server 21.6-21.9 s (its first build 30.6 s) | measured |
| delivery | about 1 s | 1.3 s (1.8 MB over ssh, sha check, rename) plus RobotHost's pick-up (at most 1 s) | measured to a stand-in host over ssh |

Every scan above has the same 12 parts and identical geometry and object textures. On that day's build code
the session server's second and later builds differed in the backdrop's and the floor's texture bytes; the
build role fixed that (LaMa reloaded per build, b69b3912), and the integrated run below is byte-identical.

**Measured headless, integrated (2026-12-18 UTC, rescan-fast 373180ae + rescan-femtod b784aa36 + this branch):**
a fake robot host on the 5090 ran the real NO_SDK femtod (`--serve --replay` on the 12-15 still) and a
heartbeat writing robothost.json's arm block; `RECON_ROBOT_HOST` pointed at it, with the real streaming
`femtoctl.py` and `rescan_still.py` there. `recon-run.sh rescan frames=70` ran from this PC over the lab
VPN, through the session's warm server (`recon-warm.sh`, 1 fit worker). R1 ran with no warm-up inputs (the
first build of a server); R2 to R4 ran after the session-start warm-up (29.4 s, the compile, from R1's
inputs).

| stage (s from the request) | R1, no warm-up | R2 / R3 / R4, after the warm-up | how |
|---|---|---|---|
| GPU machine prepared | 0.83, during the capture | the same | measured |
| still capture (femtod's `done`) | 14.03 | 14.00 / 13.90 / 13.99 | measured; the NO_SDK femtod paces the replay at 5 fps, as the Femtos would |
| still on the GPU machine (stream end) | 16.28 | 15.85 / 16.15 / 16.33 | measured: streamed during the capture, 1.3-2.3 s after `done` on this link (about 2 MB/s, VPN); first byte 0.1-0.2 s after the request |
| build (`recon_scan_build_s`) | 29.6 (compiles) | 19.7 / 19.8 / 19.1 | measured |
| delivery (copy, sha check, rename) | 0.4 | 1.0 / 0.3 / 0.4 | measured; plus a 5 s wait for an offer the fake host never makes (no RobotHost) |
| RobotHost's pick-up | | | estimated, at most 1 s (not run) |
| total as run | 52.3 | 41.6 / 41.8 / 41.2 | measured, the 5 s wait included |
| total without the wait, with the pick-up | about 48 | about 37 | estimated |

- **Byte identity.** Each of R1 to R4's scans equals a cold build (no warm server, `RECON_WARM=off`) of the
  same frames and calibration byte for byte, apart from `scan_id` and build times (`scancmp`: 4 of 4
  IDENTICAL). Those cold builds took 29.3-30.0 s (`recon_scan_build_s`), so the warm server saves about
  10 s per re-scan once it has warmed up, and nothing when it has not (R1). The one known exception: a fit
  worker killed or hung during a build (fitpool) makes the build run that object's fits itself and exit 0,
  with `[object_N] fit worker error: BrokenProcessPool ...` (or `TimeoutError ...`) in the manifest's
  `scores.warnings`, so that scan differs from the cold build by that line (its geometry is the serial
  fit's).
- **The fixture.** With the newest run's still gone, the session server warmed up from its saved fixture
  (29.0 s, the compile) and the next re-scan (R6) built in 19.1 s, byte-identical to its cold build
  (29.6 s): the fixture has the robot's camera setup, so it warms the server as well as the last run does.
- **After a full scan.** A stand-in full scan run made the server warm up again at once (19.2 s; the
  stand-in kept the re-scan's camera setup, so it did not recompile; a real full scan's wrist views would,
  26-32 s, in the background).
- **A still that breaks.** femtod killed during the capture: femtoctl exited 1 after 7.4 MB, rescan-still
  named the still, recon-run.sh deleted its partial copies on the PC and on the GPU machine (PC still
  folders 8 before and after; the run's `rec/` empty) and the run failed with CaptureFailed. femtod's own
  partial recording stayed on the robot (`RECON_FEMTOD_DIR`): nobody deletes it.
- On a LAN the stream would end under 1 s after `done` (estimated from 32 MB at LAN speed), so a re-scan is
  about 14 + 0.5 + 19.5 + 1.5, about 35-36 s (estimated); with pre-request frames and an arm idle for the
  ring, the 14 s capture goes to the stream time alone.

**Agreed with Watch (its asks 1 to 4, folded in by Delivery 2026-12-16):**

- **`auto=watch why="<text>"`.** `just recon-rescan auto=watch why="scene changed: box 3 moved"` writes
  pipeline.json `"auto": true` (AutoTriggered) on every stage of that run, and `why` as the first stage's
  `text` (clipped to 62 printable ASCII characters).
- **One run at a time.** recon-scan and recon-rescan hold `flock -n` on `$RECON_SESSION_DIR/.run.lock` for
  the whole run. A second one exits **75** (EX_TEMPFAIL) at once and writes nothing (no pipeline.json,
  no files). recon-serve and Watch both read 75 as busy.
- **`$RECON_SESSION_DIR`** (default `~/recon-session` on the PC). recon-scan writes the session calibration
  to `$RECON_SESSION_DIR/calib.json` (the same file `calibration_ready` and recon-rescan use).
  recon-deliver copies every scan it delivers to `$RECON_SESSION_DIR/current.tscan` (tmp + rename, after the
  Jetson's sha check passed), so it equals robothost.json's `offer_sha256` once RobotHost has read it. On a
  mismatch Watch falls back to `ssh cat ~/recon/current.tscan` and checks the sha.
- **robothost.json `state` and `pipeline_state`** (section 1).

## Watch needs

(Reserved for the Watch agent. List here anything beyond joint positions with robot-tick stamps.)

Agreed with Watch by this document (Delivery proposed, 2026-12-16): watch.json's `changed_parts` and
`auto_rescan_in_s`, the at-least-every-5-s rewrite (Watching), and robothost.json's `auto_rescan` as
the switch Watch obeys. Watch: amend here if you need something else.

Watch's amendments (Watch, 2026-12-16): the fields above fit and Watch codes against them as written.
Watch also needs the following. Nothing here changes a wire byte.

1. **AutoTriggered.** Watch starts an auto re-scan with `just recon-rescan auto=watch why="<text>"`. That run
   writes pipeline.json `"auto": true` (the AutoTriggered flag) and uses `why` as the first stage's `text`
   (for example "scene changed: box 3 moved"), so the app's toast can name the cause.
2. **One run at a time.** `recon-rescan` takes a PC-side lock (flock) and exits 75 (EX_TEMPFAIL), changing
   no files, while another recon-scan or recon-rescan holds it. That covers Watch and recon-serve both
   starting a run. Watch reads exit 75 as "busy" and does not retry until the pipeline is back to
   idle or delivered.
3. **The session's calibration and scan on the PC.** Watch has to render the offered scan from the session
   calibration's Femto poses. The ask: recon-scan writes its calibration to `$RECON_SESSION_DIR/calib.json`
   (default `~/recon-session` on the PC), and recon-deliver copies what it delivers to
   `$RECON_SESSION_DIR/current.tscan`. Watch loads the scan whose sha256 equals robothost.json's
   `offer_sha256`. If the local copy doesn't match, Watch fetches `~/recon/current.tscan` from the Jetson
   with `ssh cat`, and checks the sha before using it. `--calib`/`--scan` override both.
4. **robothost.json `state`.** It needs to be the shown ReconState, or at least the pipeline's state.
   Watch pauses (no countdown, no trigger, no change evidence) during scanning..delivering, because
   femto-record stops the camera senders. Watch also pauses for 5 s after a run ends, before comparing
   against the new offer.
5. **The joint observer is enough as specified.** Watch needs positions and `sensedTicks` (robot ticks)
   at 10 Hz. Watch takes the arm as idle once every joint has stayed within 0.5 deg of its value from
   5 s earlier. It needs no stamps beyond these, and no ClockSync: it matches frames to joints by
   arrival time, within a 0.15 s tolerance, and grows the arm mask to cover that gap.
6. **The extra watch.json keys Watch writes** (unknown keys are ignored per v1): `"cams"` (per-camera
   diagnostics: `{"left": {"ok": true, "changed_frac": 0.02, "fps": 1.9}}`), `"watch_auto": <the
   auto_rescan Watch last read>`, `"camera_moved": "<id or empty>"`. A moved Femto is reported as
   `new_place: true` with text "<id> Femto moved: recalibrate", because a re-scan alone can't fix it
   (ADR 0040 amendment 3).
7. **D4 needs nothing new.** Watch compares any offer it hasn't checked (one from before a restart
   included) within its first 3 s of frames, then writes `changed` false or true with that `scan_sha256`.
   Until then it writes no `scan_sha256`, so the app can't take silence for "unchanged".

Delivery's answer (2026-12-16): asks 1 to 4 are folded in as asked, in section 8 ("Agreed with Watch")
and section 1 (robothost.json `state` is the shown state; `pipeline_state` added for the pause). Names:
lock file `$RECON_SESSION_DIR/.run.lock`, exit 75; asks 5 to 7 need nothing from Delivery.
