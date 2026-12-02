# Work for later

Things found and deliberately parked. Each entry says what is known, where the work so far lives, and the next
step, so it can be picked up without re-deriving it. Remove an entry when it is done or dropped.

## Two twins below 30 fps (parked 2026-12-01)

**Symptom.** On the RTX 5090 (32 threads), each twin alone holds 30 fps. Two twins drop to 26.6 fps each with no view
cameras, and to 22.2 fps with one view camera each. That fills 1.45–1.72% of frames, against world-models' target of
under 1%. For now, safety batches run on **one twin with one camera**.

**Measured** (quiet machine, 2026-11-25):

| Setup | fps | render / read / frame ms | GPU busy |
|---|---|---|---|
| 1 twin | 30.0 | 17.9 / 5.2 / 25.3 | 36% |
| 1 twin + 1 view | 29.6 | 21.9 / 6.7 / 30.8 | 44% |
| 2 twins | 26.6 each | 30.1 / 5.9 / 38.4 | 68% |
| 2 twins + 1 view each | 22.2 each | 37.1 / 7.6 / 46.4 | 68% |

**Most likely cause: the two renderers use the GPU at the same moments.**
- A frame is about C ≈ 13 ms of render-thread CPU work plus G ≈ 12–15 ms of GPU work.
- Two twins that stay in step give frame ≈ C + 2G. That predicts 37 ms and 65% GPU busy, against 38.4 ms and 68%
  measured; with views, 43 ms and 69%, against 46.4 ms and 68%. It also explains why `render` doubles while the GPU
  is only about two-thirds busy.
- If the twins took turns, a frame would be max(C + G, 2G) ≈ 25–30 ms, within the 33.3 ms budget.

**Secondary causes:**
- **CPU contention.** Each Kit process starts 16 carb.tasking and 16 TBB workers, sized from `os.cpu_count()`. Both
  renderers are pinned to the same CPUs, 8–23, and eight of those share physical cores with the always-busy bridges.
- **An unused default viewport** that renders every frame. Its GPU cost is unknown, somewhere between 0 and about
  4 ms a frame.
- **Stalls of 80–100 ms** in most 5 s reports, even with one twin. They probably cause the remaining ~1.5% filled
  frames. Their cause is unknown.
- **Ruled out:** MPS (RTX renders through Vulkan, and it needs root) and NUMA (the machine has one node).

**Work so far:** the levers below are merged to main from branch `twin-fps` (2026-12-02); every one is opt-in, so the
twins run as before until someone turns one on. Isaac and LeRobot tests pass. The levers:
- `--phase` / `ISAAC_STAGGER=true`: twin N runs half a frame behind twin N−1.
- `--gpu-lock FILE`: the renderers render one at a time.
- `--no-viewport-updates`.
- `--kit-threads N`, on the renderer and the bridge.
- `ISAAC_CPUS=ccd`: each twin on its own CCD.
- `--fps N`.
- `--idle-every N`.
- `--rtx-setting`, `--kit-arg`.
- `--timing-log`.
- `scripts/gpu/twin_fps.py`: a read-only probe that reports CPU and run-queue wait, each process's GPU share, and the
  overlap between the two renderers.
- On by default: faster frame conversions (colour, depth and masks), about 5.6 ms less on the render thread per
  recorded frame, with byte-identical output.
- The model, measurements and ranked hypotheses are at the end of ADR 0037 ("Two twins' frame rate") on that branch.

**Next step:** run the twin experiment matrix, about 2 h with the twins free:
1. **One twin:** S0 (baseline), S1 (`--no-viewport-updates`).
2. **Two twins, no views:** D0 (as is), D1 (stagger), D2 (GPU lock), D3 (CPU levers only), D4 (viewport off).
3. **Two twins, one `safety` view each:** V0 (as is), V1 (best of D1/D2 plus viewport off), V2 (plus the CPU levers),
   V3 (`--fps 15` fallback), V4 (`--idle-every 3`).

The cause is confirmed if D0 shows high overlap at phase ≈ 0 and D1 or D2 brings `render` to about 22 ms or less and
fps to 29.5 or more. Then validate with 4-take batches on each twin, write the figures into ADR 0037, and decide which
options become defaults. The full matrix and what to read for each step are in `docs/gpu-machine.md` ("Frame-rate
options") on main.

## Other parked items

- **Femto Bolt firmware.** Depth works since the DC adapters went in (2026-12-01), on SDK v1.10.37 because the cameras
  run firmware 1.0.9. Updating to firmware 1.1.3 would allow SDK v2, but it changes the devices permanently and needs
  the user's go.
- **Femto Bolt hardware sync.** The two cameras run free (sync mode standalone) and drift up to 100 ms apart. A 3.5 mm
  sync cable, with one camera as primary and a depth delay, fixes it without firmware changes (ADR 0040 open question 3).
- **ADR 0040's open questions** (mesh or splats, live compute, the bars, non-commercial weights, ...): the ADR stays
  Proposed until the user answers them.
- **The real cameras' poses relative to the robot base.** They are calibrated to each other (ADR 0014 amendment 4) but
  not to the base. Once they are, put the real layout in a fixed-view spec (ADR 0038 V) so a test set has exactly the
  real cameras.
- **`verify_session.py` only understands FR3 takes.** It fails on any JetRover take ("not a serial-chain profile"). For
  the Femto depth model, `depth_stats.py --categories` is the JetRover take check (ADR 0039 amendment 1).
- **The justfile's `gpu_host` default is stale.** It is `andrei@10.188.58.133`; the machine is at `.168` since
  2026-11-30 (DHCP). Use `GPU_HOST=...` until a DHCP reservation or a lookup exists.
- **Nightly cluster archive not installed.** `just cluster-archive-schedule` installs it. Without it, sessions reach
  the cluster only through `just cluster-archive`.
- **Views sets 2 and 3.** The held-out scene with training views, and the training scene with held-out views, have not
  been recorded; set 1 (`jetrover_views_set1_20261202`) has.
- **Servo board silences.** The board stopped answering three times on 2026-12-01 and the robot's USB tree failed once
  with error -71. Battery 10.5-11.2 V, so low voltage does not explain it. Log each event (robot/README.md incident log).
