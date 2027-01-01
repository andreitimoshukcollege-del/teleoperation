# Metrics

Every metric this project reports is defined here. **If it isn't defined here, it isn't a
metric** — add the definition in the same PR that emits it. Undefined metrics are how a
research project ends up with numbers nobody can interpret six months later.

Conventions used throughout:

- Time in **milliseconds**, on the synced clock (`Time/ClockSync.cs`). Never a local clock.
  Cross-clock figures from real cross-machine sessions recorded before 2026-10-31 may be a few
  milliseconds off: the clock-offset estimate was stuck on a coarse grid (docs/adr/0008
  amendment). The run's `manifest.json` SHA dates it.
- Distances in **millimetres**, angles in **degrees**, both in ROS convention (right-handed,
  Z-up, X-forward).
- Every distribution reported as **p50 / p95 / p99**, never a mean alone. These distributions
  are heavy-tailed and the tail is what the operator perceives.
- Every reported figure carries the network profile, seed, and git SHA from the run manifest.

## 1. Timestamps

Every sample carries these stamps. All later metrics are differences between them.

| Stamp | Meaning |
|---|---|
| `t_capture` | sensor or input device sampled the value |
| `t_send` | serialized and handed to the transport |
| `t_recv` | arrived at the far end (stamped on the network thread, not the main thread) |
| `t_playout` | consumed by the playout policy for use |
| `t_render` | frame containing it was submitted to the compositor |
| `t_photon` | `t_render + DisplayOffset`; estimated light emission |

Stamping `t_recv` on the main thread instead of the network thread folds frame time into
measured network delay. This has been a real source of wrong numbers — check it if one-way
delay looks suspiciously frame-quantized.

## 2. Latency

**One-way delay (OWD)** — `t_recv − t_send`, per direction, reported separately. Uplink and
downlink are frequently asymmetric and averaging them hides that.

Metric names emitted via `IMetricSink.Record`: `owd_uplink_ms` (`t_recv − t_send` for the
operator→robot command) and `owd_downlink_ms` (`t_recv − t_send` for the robot→operator state
reply), both in milliseconds, both already converted into the operator's canonical clock domain
via `ClockSync` before the subtraction (`docs/adr/0002-latency-trace.md`). First emitted by
`Pipeline/OperatorEndpoint.cs`.

**Latency-trace eviction** — the denominator correction for everything above. `OperatorEndpoint`
holds an open `LatencyTrace` per submitted command in a fixed-capacity ring; if the ring is too
small for the round trip in flight, a trace is displaced before its reply arrives and that round
trip contributes to no `owd_*` sample at all. Because the displaced ones are the slowest, the
censoring is **delay-correlated** — it removes the tail of the distribution being reported.

Metric name: `latency_trace_evicted`, one sample of value 1 per displaced trace, stamped at the
displacing submission. Emitted by `Pipeline/OperatorEndpoint.cs`. **A run with any of these has
understated `owd_*` percentiles and the shortfall is not random**; the fix is a larger ring or a
longer `inFlightMaxAgeTicks`, not a caveat in the writeup. Expiry of a trace whose reply the link
lost is *not* counted here — that slot is reclaimed rather than displaced, and no completing round
trip is lost.

**Motion-to-photon (M2P)** — `t_photon(displayed) − t_capture(operator motion)`. The headline
number. Validate the software estimate against a physical rig at least once — LED plus
photodiode, or a high-speed camera on a spinning marker — then trust the software estimate and
re-validate whenever the render path changes.

Metric name emitted via `IMetricSink.Record`: `m2p_ms`, milliseconds, already in the operator's
canonical clock domain (both `t_photon` and `t_capture` are operator-domain natively per
`docs/adr/0002-latency-trace.md`, so no `ClockSync` correction applies here the way it does for
OWD). Host-only, for the same reason `t_render`/`t_photon` themselves are host-only
(`Types/LatencyTrace.cs`): Core has no compositor to produce either stamp. First emitted by
`Bridge/TeleopOperatorBridge.cs`. See `docs/adr/0003-display-offset-calibration.md` for where
`DisplayOffset` (folded into `t_photon` before this subtraction) comes from.

**Command-to-actuation (C2A)** — `t_actuation − t_capture` on the operator input that caused
it. The other headline number; separate from M2P because they can be improved independently.

**Stage breakdown** — capture, encode, transit, buffer, decode, render, display. Must sum to
M2P within tolerance; if it doesn't, a stage is unaccounted for. Report as a stacked
contribution, because the point of the breakdown is deciding where optimization is worth doing.

**Playout delay** — `t_playout − t_recv`: the `buffer` stage of that breakdown, and the price a
jitter buffer charges every sample whether or not that sample needed the wait. Separate from OWD
on purpose: `owd_downlink_ms` ends at `t_recv`, so before this metric existed a playout policy
could halve its late-arrival rate and the added latency appeared nowhere at all — a buffering win
read as free.

Metric name: `playout_delay_ms`, milliseconds, one sample per released sample, stamped at
`t_playout`. Zero for `immediate` by construction. First emitted by `Buffering/PlayoutMetrics.cs`.

**Playout budget** — the delay budget the policy is currently targeting between a sample's capture
and its playout: the x-axis of a latency/loss plot. Constant for `immediate` (always zero) and
`fixed`; for an adaptive policy this moving is the entire mechanism.

Metric name: `playout_budget_ms`, milliseconds, one sample per released sample. Report it
alongside `playout_delay_ms`, never instead of it — the budget is what the policy *intends*, the
delay is what it *charged*, and they differ whenever a sample arrives after its own due instant.

**Playout occupancy** — buffered samples as a fraction of the policy's capacity, in [0, 1].
Reported as a fraction rather than a count so it is comparable across policies configured with
different capacities. Metric name: `playout_occupancy`, dimensionless, one sample per released
sample. Occupancy pinned at 1.0 means the capacity, not the policy, is deciding the late rate.

## 3. Network

**Jitter** — report both, they answer different questions:
- RFC 3550 interarrival jitter (smoothed; comparable to the streaming literature)
- IQR of one-way delay (distribution-level; what the playout policy actually has to absorb)

Metric name for the first: `net_downlink_jitter_ms`, milliseconds, one sample per received
datagram after the first, stamped at that datagram's `t_recv`. RFC 3550 A.8 exactly —
`D(i−1,i) = (R_i − R_{i−1}) − (S_i − S_{i−1})`, `J += (|D| − J)/16` — computed from the sender's
**raw** stamp and the sender's own tick rate, never from a `ClockSync`-corrected stamp: `D` is a
difference of differences, so a constant clock offset cancels and feeding a corrected stamp would
report the movement of the offset estimate as network jitter. First emitted by
`Transport/NetworkObserver.cs`, fed from `Pipeline/OperatorEndpoint.cs`.

There is deliberately **no `net_uplink_jitter_ms`.** The only vantage holding an uplink datagram's
sender stamp is the robot, and `D`'s difference-of-differences cancels a clock *offset* but not a
clock *rate*; `CommandFrame` carries no operator `TicksPerSecond`, and
`docs/adr/0008-clocksync-cross-rate-normalization.md` records that omission as deliberate
("conversion is operator-side only, so the robot never needs the operator's rate"). Computing it
would mean assuming the two ends tick alike, which is the exact bug that ADR was written for.
Emitting it therefore needs a wire-format change, not an implementation.

The second is **derived at analysis time from `owd_uplink_ms` / `owd_downlink_ms`** and is not
separately emitted — it is a reduction of samples that already exist, and a second emitter for it
could only disagree with them.

**Live link health (the headset's status line; diagnostics, never results).** When the robot is far away the link's own
delay, jitter and loss are real, not emulated, so the headset shows them, from the joint-state frames over the last 5 s
(`Teleop.RobotArm.Operator.LiveLinkMeter`, docs/adr/0034 amendment 8):
- **ping** — the last round trip measured (ms), by `ClockSync.RoundTripTicks`, whether or not `ClockSync` accepted it for its
  offset: it rejects slow ones, so its own last one stays low for a while after the network gets worse;
- **lag** — the median `owd_downlink_ms` of the window: arrival minus the robot's send stamp put on the headset's clock by
  `ClockSync`; shown only once it has synced;
- **jitter** — `net_downlink_jitter_ms` exactly as above (RFC 3550 A.8, raw stamps and each side's own tick rate), smoothed
  over every frame since the stream (re)started;
- **loss** — the share of frames that never arrived, whatever order the others came in: `1 − received / (last sequence −
  first sequence + 1)`, where `received` is how many different numbers from first to last have arrived, in order or late.
  `first` is the window's oldest in-order frame, `last` the newest in-order frame that arrived at least 0.5 s ago
  (`SettlingSeconds`): a younger gap may still be under way and is not judged yet. Downlink only, and by the
  sender's sequence numbers rather than the transport-boundary counts below, which the headset cannot see for a remote
  robot. A duplicate or reordered frame is counted once; a sequence that jumps by over 1000 (a RobotHost restart) restarts
  the window. Lag and jitter leave out the frames that others overtook.
None of these is recorded; a session's citable network figures are still the recorded `owd_*` and the analysis below.

**Loss rate** — fraction of sent datagrams never received.

Metric names: `net_uplink_sent` / `net_downlink_sent`, one sample of value 1 per datagram the
sending transport accepted, and `net_uplink_dropped` / `net_downlink_dropped`, one sample of value
1 per datagram it refused, both stamped at the send. Counts rather than a rate, following
`playout_late` below: a direction that loses nothing emits nothing rather than a stream of zeroes.
The rate is `count(dropped) / (count(sent) + count(dropped))`, computed by the analyst.

Also `net_uplink_received` / `net_downlink_received`, one sample of value 1 per datagram the
receiving transport delivered, stamped at its `t_recv`. Measured at the transport boundary, so it
counts what the link delivered including a datagram a codec later fails to decode.
`count(sent) − count(received)` is loss inflicted *after* acceptance, which no impairment in
`Transport/Impairments/` models and which should therefore be zero — it is emitted so that "should
be zero" can be checked rather than assumed.

All four are observed at `ITransport.Send`/`TryReceive`, which is what keeps this quantity
structurally incapable of absorbing the buffer's discards: no buffer exists at that boundary. See
the sharp warning under **Late-arrival (induced) loss** below. First emitted by
`Transport/NetworkObserver.cs`, fed from `Transport/MeasuredTransport.cs`.

**Loss burst-length distribution** — histogram of consecutive-loss run lengths. Report this
alongside the rate always. A 2% loss rate in bursts of 20 and a 2% rate of isolated drops
break a jitter buffer in completely different ways, and the rate alone cannot distinguish them.

Metric names: `net_uplink_loss_burst` / `net_downlink_loss_burst`, one sample per completed run of
consecutive refused sends, value = the run's length in datagrams, stamped at the acceptance that
ended the run. The histogram §3 asks for is the distribution of these samples, so its percentiles
and its maximum are read the same way as every other metric here, and
`sum(loss_burst) == count(dropped)` is an identity worth asserting in analysis. A run still open
when the observer is reset is discarded rather than emitted — the reset carries no tick to stamp
it at — so the distribution is censored by at most one run per trial, on count and not on shape.
First emitted by `Transport/NetworkObserver.cs`.

**Reordering rate** — fraction arriving out of sequence, plus max displacement.

**Measured as a total plus a three-way attribution, because a single number here was actively
misleading.** The observed sequence is the operator's, echoed back by the robot, so an inversion
seen at the operator can have been caused by any of three things. Reported under one
downlink-sounding name, it invited exactly the wrong conclusion: a headline "70% reordering on
`300ms-60j-2loss-bursty`" was quoted as a property of the link, and it is not one. On `jitter-5ms`
at a 10 ms step, distinct downlink send instants are ≥10 ms apart against a ±5 ms jitter range, so
the downlink *provably cannot* invert anything — yet 13.0% was measured.

The total: `net_roundtrip_reorder_displacement`, dimensionless, one sample per out-of-order
arrival, value = `highestSequenceSeen − thisSequence` (wrap-safe), stamped at that datagram's
`t_recv`. One metric answers both halves of the definition: the rate is
`count(net_roundtrip_reorder_displacement) / count(net_downlink_received)` and the max displacement
is the maximum of the same samples, so the two can never disagree about what counted as a
reordering. A sequence *gap* is not a reordering and is not counted, or this would just re-report
the loss rate. This is the quantity previously called `net_downlink_reorder_displacement`; only
the name changed, to stop it claiming a leg it never measured.

The attribution, all emitted alongside it and all sharing its displacement value:

- `net_uplink_reorder_displacement` — the datagram reached the **robot** after a later-sent command
  did. Sequence order is submit order by construction, so a `RobotRecvTicks` running the other way
  is the uplink inverting them. This is the metric that "needs a vantage which has decoded a
  `CommandFrame`" — it turns out not to: the robot echoes its own receive stamp on every reply, so
  the operator can order two of the robot's stamps without any clock correction.
- `net_downlink_reorder_displacement` — the robot emitted it **strictly** before a frame that had
  already arrived, so the inversion happened after the robot let go of it. Strictly, because frames
  sharing a send stamp left together and the downlink cannot be blamed for their order.
- `net_robot_reply_batched` — value 1 per frame sharing a send stamp with the arrival before it.
  Not a transit effect at all: `RobotEndpoint` replies to every command drained in one `Step` with
  the same `nowTicks`, so a batch leaves with identical stamps and independent downlink jitter
  shuffles it. Undercounts when the downlink separates a batch's members, which is itself
  informative — it means the batch mostly survived in order.

The three need not sum to the total: a frame can be inverted on both legs, and one inverted purely
by batching is attributed by the third rather than the first two.

**A residual limit no instrumentation removes.** A sequence-based reorder rate is defined relative
to send spacing, so it is never a cadence-free constant: halving the step doubles a fixed jitter
window's exposure. Measured directly — same ±5 ms jitter, 19.7% / 13.0% / 0.0% at 5 / 10 / 20 ms
steps. Always state the step interval alongside a reordering figure, the way §8 rule 4 requires the
network profile.

First emitted by `Transport/NetworkObserver.cs`, fed from `Pipeline/OperatorEndpoint.cs`.

**Late-arrival (induced) loss** — samples the network delivered but the playout policy discarded
as too late to play in capture order. **This is not network loss and must never be added to it:**
network loss is what the link destroyed, this is what the buffer chose to drop, and the whole
latency/loss tradeoff is the second trading against `playout_delay_ms`. A policy reporting one
without the other is not evaluable (`Buffering/CLAUDE.md` requirement 1).

Metric name: `playout_late`, one sample of value 1 per discarded sample, stamped at its arrival.
A count rather than a rate, so a policy that discards nothing emits nothing rather than a stream
of zeroes; the rate is
`count(playout_late) / (count(playout_late) + count(playout_delay_ms))`, computed by the analyst.

**Playout underrun** — a drain that released nothing and had nothing to release: the pipeline asked
the policy for a sample and there was none to have. Distinct from late loss, which is a sample
arriving too late to use; an underrun is no sample at all. Both halves of that definition matter —
see `docs/adr/0012-playout-policy-wiring.md` §5 for the two simpler definitions that score one
baseline or the other at 100%.

Metric name: `playout_underrun`, one sample of value 1 per starved drain. Never silently zero on a
lossy trace: `IPlayoutPolicy` clause 3 requires this pushed to `IMetricSink`, because graceful
degradation is what the caller does with an underrun, not a reason to stop counting it.

**Goodput** — application-useful bytes/s, excluding redundancy and retransmission.

No metric name, and that is a statement about the system rather than an omission: nothing here
retransmits (`ITransport` callers are forbidden to retry on a refusal) and no shipped codec sends
redundancy, so there is nothing for the definition to exclude and goodput degenerates to
`count(net_<dir>_received) × <codec frame size> / <trial duration>`, derivable at analysis time
from metrics that already exist. It stops being degenerate the moment a redundant or
variable-length codec exists, and that change is where a real emitter belongs — measured as
delivered *useful* bytes, not as bytes on the wire, or the redundancy would count as goodput and
the metric would reward exactly what it is defined to exclude.

## 4. Prediction quality

Scored **counterfactually and offline**: at time *t* the predictor was asked to estimate state
at *t+Δ*; when ground truth for *t+Δ* appears in the recording, log the error. This is why any
predictor can be scored against a committed `.tlog` without a robot, a headset, or a network —
and why no scoring path may require live hardware.

**Position error** — Euclidean, mm, at horizons Δ ∈ {50, 100, 200, 400} ms.

**Orientation error** — geodesic angle between quaternions, degrees, same horizons.

**Velocity error** — mm/s. Included because a predictor can be positionally accurate while
badly wrong about direction of travel, which the reconciler then has to absorb.

**Failure rate** — fraction of predictions exceeding a stated gross-error threshold. Tail
behavior matters more than average accuracy; a predictor with a lower p50 and a worse p99 is
usually the worse choice.

**`prediction_position_error_mm`** / **`prediction_orientation_error_deg`** — metric names
emitted via `IMetricSink.Record`, mm and degrees respectively, first emitted by
`Teleop.Eval/Sweep/SweepCommand.cs`. `PoseMath.PositionErrorMeters`/`OrientationErrorRadians`
between the predictor's live estimate and the plant's simultaneous ground truth, stamped at that
instant. **This is a simplified online proxy, not the counterfactual, horizon-binned
methodology above** — it compares "now" to "now," not "a stale prediction for *t+Δ*" to "truth
that arrived at *t+Δ*," and reports no horizon breakdown. It exists because that fuller
mechanism needs an offline `.tlog` replay scorer that does not exist yet; this metric is what
makes Gate 5's "prediction error and correction cost reported together" requirement literally
true in the meantime, honestly labeled as a stand-in rather than silently presented as the real
thing. Replace it with the counterfactual scorer's output, don't add around it, once that scorer
exists.

**`joint_prediction_error_deg`** (docs/adr/0018): joint-space prediction error, in degrees,
for an `ICommandAwarePredictor`.
- **Definition:** the absolute difference between the predicted value of an arm joint for time
  *t* and that joint's value at *t*, pooled over the arm joints. Grippers are excluded, because
  they are fractions and open-loop.
- **Reporting:** percentiles (p50/p95/p99/max), never a mean.
- **In the benchmark:** `Teleop.Eval joint-predict-bench` computes it against a simulated servo
  arm's ground truth, at every 90 Hz display frame after a 1 s warm-up. That makes it a
  benchmark of the predictor under a stated simulation, not a measurement of the robot.
- **On real sessions:** the truth at *t* is the measured joint whose sensed time is *t*,
  interpolated between frames. It is computed offline from the `jetrover-joints-*.csv`
  recordings, never on the headset.

**`joint_correction_deg`** (docs/adr/0018): the joint-space correction cost of an
`ICommandAwarePredictor`, in degrees: how far the predicted arm jumps when a measurement arrives.
Report it alongside `joint_prediction_error_deg`, always (§8 rule 2).
- **Definition:** at each `ObserveState` that brings a new measurement, at the instant *t* it is
  observed, the absolute difference per arm joint between `TryPredict(t)` immediately before
  and immediately after the observation, pooled over the arm joints. Grippers are excluded, as
  above. "Brings a new measurement" means the frame's sensed stamp is later than that of every
  frame observed before it. Frames that repeat an earlier stamp are excluded, and so are
  out-of-order frames, which the predictor rejects. Both would only add zeros. A reading that
  repeats the previous values under a new stamp still counts, because the predictor re-anchors
  on it.
- **Reporting:** percentiles (p50/p95/p99/max), never a mean. It is a per-event magnitude, not a
  rate: the measured arm's update rate sets how often it happens.
- **Not the same as `correction_magnitude_*`** (§5): there is no reconciler in the joint-space
  path, so this is the jump the operator would see, undamped. It is the joint-space counterpart
  of predicted-at-capture minus authoritative, taken at the arrival instant rather than at the
  capture time.
- **In the benchmark:** `Teleop.Eval joint-predict-bench` reports it next to the error, after the
  same 1 s warm-up, under the same stated simulation.
- **On real sessions:** not yet computed. It needs both predictions at each arrival, so either a
  replay of the recorded commands and frames through the predictor, offline, or a headset log
  of both values.

**Amendment (2026-10-21, docs/adr/0021):** on recorded sessions (session v1, `trainer/contract/`) the
truth for `joint_prediction_error_deg` is each successful driver read, at the midpoint of its bus
transaction, and errors are scored only at those read instants; `joint_correction_deg` is computed by
replaying the session's view (the headset's calls) through the predictor, offline. The trainer's
evaluation (`trainer/armpred/evaluate.py`) computes every metric below this way. The trainer's numbers
are not results (ADR 0021 decision 8); they decide whether the C# consumer is built.

**Live variants on the headset (docs/adr/0023, 2026-10-26).** `Core/Metrics/LiveJointScorer` computes
`joint_prediction_error_deg`, `joint_correction_deg` and `joint_display_jitter_deg` on the headset, for
every enabled predictor at once, over a rolling 30 s window, and the console shows their p50/p95. The
definitions are the ones in this section; the read instant is a fresh frame's sensed stamp converted
by the link's `ClockSync`, so the truth is the frame itself rather than a driver read, and percentiles
are nearest-rank. They are diagnostics, **never results**: they are not recorded with a manifest, and
their clock-sync error is in them.

**`joint_display_jitter_deg`** (docs/adr/0021): how much the predicted arm shakes, frame to frame.
- **Definition:** per arm joint and 90 Hz display tick k, |p_k − 2 p_(k−1) + p_(k−2)| in degrees (the
  second difference of the prediction), pooled over the arm joints, over a stretch of display ticks.
- **Reporting:** percentiles. Compared against a baseline, never alone: a predictor that tracks a
  moving arm has some by construction.

**`joint_event_error_deg`** (docs/adr/0021): `joint_prediction_error_deg` aligned on an event.
- **Events:** a downlink switch (`network`), a slider change, a hand on or off, a payload, an uplink
  change (`uplink`), a mark. An `uplink-change` is an `uplink` event across which the uplink's one-way
  p50 delay moved by at least 50 ms (0.5 s after against 0.5 s before, from the view's true
  conditions).
- **t_info:** the first moment the headset's data could show the event. A downlink switch shows at
  once. For anything the robot side does, t_info is when the first frame sensed after it reaches the
  predictor.
- **Windows:** [t_e − 2 s, t_e) before the event; the information-limited stretch [t_e, t_info); then
  0–100, 100–250, 250–500, 500–1000 and 1000–2000 ms after t_info.
- **Forecast gate window (ADR 0021 decision 14):** [t_e, t_info + 1 s) after each `uplink-change`, pooled.
- **Reporting:** percentiles per window. Only predictions whose target time falls in the window count.

**`joint_recovery_time_ms`** (docs/adr/0021): from t_info until the 100 ms trailing median of the
error stays below 1.5° for 250 ms. Capped at 3000 ms, and a never-recovered event is reported at the
cap. Reporting: percentiles over events of one kind.

**`joint_prediction_lead_ms`** (docs/adr/0021 decision 14): how far ahead of the arm the prediction
runs. It measures directly the symptom that prompted that decision, a predicted arm that "goes
straight to the target".
- **Definition:** take the 90 Hz display ticks of a view, and the truth between driver reads,
  linear between them. A *motion segment* is a run of ticks where one arm joint's true speed exceeds
  0.3 rad/s for at least 0.5 s. For each segment, the lead is the shift τ in [−300, +300] ms, in
  5 ms steps, that minimises the median over the segment of |prediction(t) − truth(t + τ)|. Shifts
  that leave the truth's range for more than 20% of the segment are not considered.
- **Sign:** positive means the prediction shows where the arm will be (it runs ahead); negative means
  where it was (it lags).
- **Reporting:** p5, p50 and p95 over segments, and the share of segments at the ±300 ms edge (the
  search hit its bound, so the true lead may be larger).

**`joint_predictor_fallback`** (docs/adr/0021): for a learned joint predictor, the share of calls in
which it fell back to its prior: no fresh reading yet, the newest reading more than 1 s old, an output
that is not finite, or the backend failing. Reported as a count and a rate.

**`joint_inference_us`** (docs/adr/0021): a learned joint predictor's inference time per call, in
microseconds, with the device, the runtime and the thread count stated. Percentiles; the gate uses p99.

**`uplink_change_window_deg`** (docs/adr/0021 decision 14): `joint_event_error_deg`'s forecast gate
window, reported under its own name.
- **Definition:** every arm-joint error of `joint_prediction_error_deg` (|prediction − driver read|,
  degrees, at the read instant) whose target time falls in [t_e, t_info + 1000 ms) after an
  `uplink-change` event, pooled over every such event of every view.
- **Reporting:** percentiles (p50/p95/p99/max). Forecast gates F1 (an oracle forecast against none)
  and F3 (a good forecast against the best baseline) compare its p95.
- **Where:** `trainer/armpred/evaluate.py` (`window_errors`, `summarize`); `report.py` reads it.

**`gripper_prediction_error_deg`** (docs/adr/0021, layout v3): `joint_prediction_error_deg` for the
gripper (motor 10) on its own.
- **Definition:** at a successful driver read of the gripper, |predicted gripper − the read| in
  *servo degrees*: the wire's 0..1 fraction divided by `GRIPPER_FRACTION_PER_RAD` (0.4513, layout
  v3's servo radians), times 180/π. The reads are drawn at random after the same warm-up as the arm's,
  at one arm joint's share of the arm's read rate (`reads_per_s` / 5). A predictor with no gripper
  value (NaN) is not scored.
- **Reporting:** percentiles (p50/p95/p99/max). Never in the gate, and never pooled with the arm
  joints. The report also gives its p95 as a fraction (× 0.4513 × π/180). The gripper's open and
  closed pulses are uncalibrated, so a fraction is approximate.
- **Where:** `trainer/armpred/evaluate.py` (`evaluate_view`, `summarize`).

**`gripper_correction_deg`** (docs/adr/0021, layout v3): `joint_correction_deg` for the gripper on
its own.
- **Definition:** at each state call that brings a new measurement (as `joint_correction_deg`
  defines it), |`predict(t)` after − before| for the gripper, in servo degrees as above, when finite.
- **Reporting:** percentiles (p50/p95/p99/max), next to `gripper_prediction_error_deg`. Never in the
  gate.
- **Where:** `trainer/armpred/evaluate.py` (`evaluate_view`, `summarize`).

## 5. Correction cost

The counterweight to prediction accuracy, and the reason accuracy alone is never a result.

**Correction magnitude** — positional and angular distance between the predicted state and the
reconciled state at the moment truth arrives.

**Correction rate** — corrections per second exceeding a stated perceptual threshold.

**Peak jerk** — third derivative of displayed position, mm/s³. The nausea proxy. A system with
excellent prediction error and constant micro-snapping is worse for the operator than a
smoother, less accurate one.

**Time-to-convergence** — ms from correction onset until displayed state is within tolerance of
authoritative state. Bounded convergence is a requirement of `IReconciler`, not a nice-to-have.

Metric names emitted via `IMetricSink.Record`, first emitted by
`Reconciliation/SnapReconciler.cs`:

| Name | Unit | Emitted | Definition |
|---|---|---|---|
| `correction_magnitude_mm` | mm | on each authoritative sample that disagrees beyond tolerance, stamped at that sample's `t_capture` | `PoseMath.PositionErrorMeters(predictedAtCapture, authoritative)` × 1000 |
| `correction_magnitude_deg` | degrees | as above | `PoseMath.OrientationErrorRadians(predictedAtCapture, authoritative)` in degrees |
| `time_to_convergence_ms` | ms | on the frame a correction completes, stamped at that frame | onset frame to the frame the displayed state is within tolerance; `snap` always reports 0 |
| `jerk_mm_s3` | mm/s³ | on **every** frame that advances the displayed state, stamped at that frame | magnitude of the third derivative of displayed position, from a cascade of central differences over the four most recent displayed positions; not emitted until four exist. Every frame, not every correction: jerk is a property of the displayed trajectory, and emitting it per correction event gave a one-frame reconciler (`snap`) one sample where a smoothed one gave ~100, so pooled percentiles compared different populations instead of different reconcilers. All reconcilers share one estimator (`Reconciliation/DisplayedJerkEstimator.cs`) |

**Correction rate** is derived at analysis time by counting `correction_magnitude_mm` samples
above the stated perceptual threshold per second — it is not a separately emitted metric, so
that "corrections per second" and "correction magnitude" can never disagree about what counted
as a correction.

## 6. Task performance

Measured on the frozen benchmark tasks (Fitts reciprocal tapping, peg-in-hole, pick-and-place,
moving-target tracking).

**Completion time** — s, per trial.

**Path efficiency** — actual path length ÷ straight-line distance.

**Error events** — collisions, drops, missed targets; counted, not scored into a composite.
Composites hide which failure mode changed.

**Fitts throughput** — bits/s, `ID / MT` where `ID = log₂(2A/W)`. One scalar, comparable across
conditions and directly comparable to the human-factors literature.

## 7. Subjective

Required for any human-facing claim; a latency improvement that nobody perceives is not a
usability result.

- **NASA-TLX** — workload, six subscales, administered per condition.
- **Simulator Sickness Questionnaire (SSQ)** — administered before and after each condition per
  the standard protocol. Nausea, oculomotor, and disorientation subscales reported separately.
- **Presence** — a single validated instrument, chosen once and kept.

Condition order must be counterbalanced, and SSQ requires a washout between conditions.
Deviating from the standard protocol makes the scores unpublishable, so decide the protocol
before collecting anything.

## 8. Reporting rules

1. Always report the baseline (`none` predictor, `snap` reconciler) in every comparison, even
   when it obviously loses. It is what makes the other numbers interpretable.
2. Always report prediction error and correction cost **together**.
3. Never declare a winner from a single seed, and always state the observed seed spread. A
   difference inside run-to-run variance is not a result.
4. State the network profile in every figure caption. A result without its profile is
   meaningless.
5. Report negative and inconclusive results. They are what stop an idea from being retried
   indefinitely — record them in the relevant folder's `CLAUDE.md` "Tried and rejected"
   section with a link to the results directory.

## 9. Camera

The robot's camera frames (docs/adr/0014-camera-frame-downlink.md). Emitted by
`Camera/CameraLatencyRecorder.cs`, once per frame that reaches the screen, every sample stamped at
that frame's `t_render` (operator domain). The host supplies the stamps and the pose path's
`ClockSync`; the recorder never updates the estimate, because a one-way video stream has no round
trips of its own (ADR 0014 §5).

Per-frame stamps, in order:

| Stamp | Clock | Meaning |
|---|---|---|
| `t_capture` | robot | the camera driver's buffer timestamp, CLOCK_MONOTONIC, taken at **start of exposure** on the JetRover's camera (ADR 0014 §4). Unset when the driver gave none, never substituted |
| `t_send` | robot | the frame's first chunk handed to the socket; every chunk carries the same value |
| `t_recv_first`, `t_recv` | operator | first and last chunk dequeued from the socket, on the network thread (§1) |
| `t_decode_start`, `t_decode_end` | operator | the host's JPEG decode |
| `t_render` | operator | host-defined, as for M2P: in Unity, `Application.onBeforeRender` of the first frame drawn after the decoded texture was uploaded |

| Metric | Unit | Definition | Needs `ClockSync` |
|---|---|---|---|
| `camera_capture_to_send_ms` | ms | `t_send − t_capture`, both robot domain. The camera's exposure, readout and USB transfer, plus the sender's own handling. Not emitted when `t_capture` is unset | no |
| `camera_owd_ms` | ms | `t_recv − t_send`, `t_send` converted to the operator's clock. The whole frame's transfer, first chunk sent to last chunk received | yes |
| `camera_reassembly_ms` | ms | `t_recv − t_recv_first`. **Part of `camera_owd_ms`, not added to it**: the spread of one frame's chunks on arrival | no |
| `camera_handoff_ms` | ms | `t_decode_start − t_recv`: waiting for the display thread | no |
| `camera_decode_ms` | ms | `t_decode_end − t_decode_start`. In Unity this is `Texture2D.LoadImage` on the main thread, and it competes with the 11.1 ms frame budget | no |
| `camera_decode_to_render_ms` | ms | `t_render − t_decode_end` | no |
| `camera_capture_to_render_ms` | ms | `t_render − t_capture`, `t_capture` converted to the operator's clock. **The headline camera figure**, the video counterpart of M2P without `DisplayOffset` | yes, and `t_capture` set |
| `camera_frame_dropped` | count | one sample of value 1 per frame that completed nowhere on screen: given up as incomplete, superseded before it was taken, or replaced before the display thread decoded it. As with `latency_trace_evicted`, the denominator correction for everything above | no |

Rules specific to these:

- **The stages sum exactly.** `capture_to_send + owd + handoff + decode + decode_to_render =
  capture_to_render`, to within one operator tick of conversion rounding, because each stage is the
  difference of adjacent stamps. This is the §2 stage-breakdown requirement met by construction;
  a frame whose stamps are out of order records nothing at all rather than a negative stage.
- **Cross-clock metrics exist only while `ClockSyncDiagnostics.IsSynced`.** A session that only
  watches the camera, with no pose traffic, has `camera_owd_ms` and `camera_capture_to_render_ms`
  missing by design, not by fault. Their accuracy is the sync estimate's: report its uncertainty
  alongside them.
- **`camera_capture_to_render_ms` gets one physical validation before it is cited** (ADR 0014 §9):
  the camera films a millisecond counter drawn by the operator's display, and the photographed
  difference is compared with the software figure, as M2P is validated against a photodiode
  (ADR 0003).
- **The capture stamp is start of exposure.** On the JetRover's camera `camera_capture_to_send_ms`
  is about one frame period (32 ms at 30 fps, 68 ms at 15 fps, measured by
  `just camera-timestamp-spike` on 2026-10-01) before the network is involved at all.

## 10. Simulator against robot

How far a simulated JetRover arm is from the real one (docs/adr/0034 decision 6), measured at the relay seam the simulator
replaces. A recorded real session's relay targets (`RO` records in `robothost.jlog`: pulse and pulses per second per
motor) are replayed into the simulator at their recorded times, from the session's first valid reading. The simulator's
feedback is compared with the relay feedback the session recorded (`RI` records), matched at the recorded readings' times:
the simulated value at an instant is the newest simulated reading at or before it.

| Metric | Unit | Definition |
|---|---|---|
| `sim_tracking_error_deg` | deg | per motor 1–5, `|simulated − recorded|` at each recorded valid reading, in joint degrees (pulse converted as `GenericArmPlant` converts). Reported as p50 and p95 per motor and pooled over motors 1–4, per session and over the replayed set |
| `sim_settle_error_deg` | deg | the same, only at readings taken at least 0.5 s after the last command that changed that motor's target: how far the simulated arm comes to rest from where the real one did (droop, end stops, contact) |

Rules specific to these:

- **The gripper (motor 10) is not scored.** The real one never reports a position.
- **Readings the robot marked invalid are skipped,** not interpolated over. A reading's time is when RobotHost took it
  (`RI`'s `t`), which trails the servo read by up to the relay's period; the simulator's feedback is timed the same way, so
  the lag cancels to within that period.
- **A session replayed with fitted parameters is scored on sessions not used to fit them.** The split names its sessions,
  and the fit and the score are reported together.
- **Diagnostics of the simulator, not results about latency.** No paper figure is drawn from them except to say how far
  sim is from real.

### Simulated cameras against real ones

How far the made-up recordings of the table scan (docs/adr/0039 amendment 2) are from recordings of our own cameras.
`robot/isaac/scan_ruler.py` measures a recording, real or made up, into a table of figures: one script for both, so a mistake
of the ruler stands on both sides. Two tables are then compared figure by figure. Distances are along the surface's normal
unless a row says otherwise, and + means read too far from the camera.

| Group | Unit | Definition |
|---|---|---|
| depth: noise | mm | how much a pixel's reading changes over time while nothing moves, by the infrared brightness of the surface, and how far neighbouring pixels change together |
| depth: unevenness | mm | what is left of a plane against planes fitted to small patches of it, after the median over time: the part more frames don't remove |
| depth: missing | share | pixels without a reading: at steps, by the step's height, and on dark things, by brightness |
| depth: known surfaces | mm | distance of the median picture from a surface whose place is known (a table, a measured thing, the truth); heights are measured minus true |
| depth: outline | px | how far beyond its true outline a near thing is read, outside positive; growing (alike on all sides) and moving (opposite sides oppositely) are told apart |
| depth: corner | mm | the table's reading beside the foot of a thing, against the table further away |
| arm depth: shadow and rim | px, share | readings lost beside a near thing, on the side of the projector's shadow and on the other |
| arm depth: mirror | share | readings missing where a smooth surface mirrors the projector into an infrared camera, by angle |
| arm depth: plane | mm | how the table bends against its own plane towards the picture's rim; on a printed board, the distance from the plane of its corners in the colour picture |
| colour: curve | ratio | how many times brighter a level gets at another exposure, over what the middle levels get; 1 everywhere for an sRGB curve |
| colour: edge width | px | 10 to 90 % width of straight edges between two even surfaces: the sharpest quarter, the sharpest half, and in motion |
| colour: noise | levels of 255 | change of a pixel over time, by brightness; how far it hangs together between neighbours |
| colour: JPEG | levels of 255, share | what the compression leaves: steps at the borders of its blocks, and blocks that stay the same from picture to picture |
| colour: white balance | ratio | red over green and blue over green on the plain table |
| colour: settling | s | the time of the first picture after which the brightness stays within 3 % of the second half's |

A figure's **limit** is the largest of a fixed amount, a share of the real value, and a multiple of the **yardstick** (the most two
real recordings differ in it), plus the uncertainty of the known shapes where one is stated. `limits*.json` beside the script
hold them. A figure with too little data on either side is not judged.

| Metric | Unit | Definition |
|---|---|---|
| `kept_share` | share | of the figures that have a limit and could be judged in both tables, those that keep it; counted for each of four random draws of the made-up camera, then the median of the four |
| `over_twice` | count | figures that differ by more than twice their limit, each figure taken as its median over the four draws |
| `inside_share` | share | of a real recording's figures that have a limit, those that lie between the least and the greatest value of the drawn evenings (made-up recordings of one table, each with camera numbers of its own), widened by half the limit at both ends. It has to reach the share that the other real days hold of that recording in the same way, at most 90 %; 75 % for the arm camera's colour, where too few real days exist to say |
| `drawn_too_widely` | count | figures for which the drawn evenings span more than 1.5 times what the real recordings span (or than the limit, where that is larger) |
| `tied_share` | share | of the arm camera's pictures in a sweep, those in which the scan's own matcher finds at least 8 points of a fixed camera's picture again; for the left camera, the right one, and either. The build's log says it |
| `edge_error_mm` | mm | copies of a real table only: a thing's length, width or height in the scan minus the reference photographs', signed, along the thing's own axes |
| `copy_minus_real_mm` | mm | `edge_error_mm` on the copy minus that on the real day, each the median over the random starts of the scan |

Rules specific to these:

- **Judged on recordings that were not used for the fit.** A row that was used, even only for the last tuning, says so.
- **The limits are written down before the fit,** and stay as they are after it.
- **Two real recordings go through the same limits.** What they keep, on one evening and on different days, is what a made-up
  camera is asked for: at least the share of different days, with `over_twice` at 0.
- **Figures that hang on what stands in the scene** (a picture's mean brightness, its spread, its fine detail) are left out where
  the two scenes differ.
- **Diagnostics of the simulator, not results of the scan.** The scan's own figures are in section 12.

How well the simulated copy of a scanned table takes a correction (docs/adr/0041 sections 10 and 11).
`robot/isaac/scan_correct_check.py` asks the real bridge for batches of corrections, at rest and with the arm swinging, and writes:

| Metric | Unit | Definition |
|---|---|---|
| `settles_mm`, `settles_deg` | mm, deg | the largest distance and turn between a corrected thing's pose in the bridge's answer and its pose in any WORLD of the next 1.1 s. Limits: 1 mm and 1 degree on the table, 3 mm and 3 degrees for a thing set on another thing; `limits` names which one held for which thing |
| `others_moved_mm` | mm | the largest distance that a thing outside the batch goes in the same time from its place in the last WORLD before the batch was asked for. What stood on a thing taken from under it is left out, and so is a thing that the batch overlaps (`gave_way_mm`). Limit: 0.1 mm |
| `gave_way_mm` | mm | the same distance for each thing that a corrected one was set into by the accepted overlap: physics parts the two. Limit: 1 mm |
| `in_others_mm` | mm | how deep, at most, a batch's things are in things outside it at the places the bridge gives them, worked out from the scan's own pieces before the run; negative: that far apart, at least. Up to 2 mm is accepted, and physics then parts the two |
| `seated_by_mm` | mm | the distance between the pose asked for and the pose in the answer: at most 3 mm, along the table's normal |
| `correction_check_ms`, `correction_apply_ms` | ms | how long the bridge's 1 kHz loop waits while a batch is checked, and while it is carried out: the largest of the run, on the bridge's own monotonic clock |
| `pause_ms` | ms | the same for a thing added while the simulation runs (`robot/isaac/scan_add_check.py`): the longest that one turn of the bridge's loop stands still for it, the largest of the run. The file is read and the body built a little in each of the turns before; checking the place and putting the body in are one turn. Limit: 20 ms |
| `speed_before`, `speed_after` | m/s | the speed along the table's normal of a thing that falls while another is added, from the two WORLDs before and the two after it, gravity taken out. Limit: they differ by at most 5 % |
| `load_1min_of_cores` | processes, cores | the machine's one-minute load and its number of cores at the end of a run, beside `clock_given_up_ms`: time given up on a loaded machine is no finding about the bridge |

These are diagnostics of the simulator. They say nothing about whether the correction itself was right.

## 11. Scene watch

Whether the scene watch (docs/recon-scan-watch.md, `python -m teleop_recon watch eval`) notices a changed scene,
and how often it reports a change that did not happen. Measured headlessly by replaying recordings through the
detector and, beside it, the re-scan policy; nothing on the robot or the headset is involved. Time is the
replayed frames' own (CLOCK_MONOTONIC on the robot or the twin), and every figure starts at the **reference time**:
the first frame after which the watch has a live reference (its verdict is no longer `starting`).

A **change event** is a maximal run of consecutive frames whose verdict is `changed` or `new_place`; it starts at
its first such frame. A **knock** (twin takes only) is an object that moved more than 3 cm or turned more than 30°
from its pose at the reference time, by the take's `robothost.jlog` `WO` records (parked objects, x > 10 m, left
out); its time is the first `WO` record past either threshold.

| Metric | Unit | Definition |
|---|---|---|
| `watch_detection_delay_s` | s | per judged knock, the first change event starting at or after the knock, minus the knock's time. Reported as median and p90 over the judged knocks |
| `watch_miss` | count | a judged knock with no change event starting after it before the take ends. Reported with the number of judged knocks beside it |
| `watch_false_positives_per_hour` | 1/h | change events per hour of **clean time**, the time from the reference until the first object moved more than 1 cm or turned more than 10° (twin), or until the end (real recordings in which nothing changed). Moves between those and a knock count neither way |
| `watch_offer_answer_delay_s` | s | for an offered scan (the startup check, PROTOCOL D4), the first frame whose scan check has answered, minus the first frame. Reported with whether the answer was right (`changed`/`new_place` for a scan of another scene, unchanged for its own) |
| `watch_max_write_gap_s` | s | the longest time between two `watch.json` writes while input came: each gap less the longest hole in the replayed input inside it, less the 1 s tick period. PROTOCOL D3 requires at most 5 s |

Rules specific to these:

- **A knock is judged only when the watch could see it.** It needs at least 10 s of take after it, and the gripper
  at least 15 cm from where it was at the knock for at least 6 s of that time, because the detector by design starts
  no change within 8 cm of the arm (its cable and shadow). Knocks that fail either are counted, as `unjudged_short`
  and `arm_stayed_near`, and never as detections or misses.
- **False positives are counted on recordings with an independent account of the scene.** On the twin, the `WO`
  records; on real recordings, only recordings in which nothing in the workspace was moved (by the operator's
  record), and the box moved between the 12-01 scene still and arm take counts as the one expected detection.
- **Report the detector and the policy separately.** A change event is the detector's; an auto re-scan needs the
  event to persist the policy's T (10 s) with the arm idle I (5 s) and a 5 s countdown, so the countdowns started
  and triggers fired are reported beside `watch_false_positives_per_hour`, never folded into it.
- **Twin and real figures are never pooled.** The twin's takes are short (about 17 s), its arm moves all the
  time, and its objects are knocked on purpose; its false-positive rate is not an estimate of the real one.

## 12. Scene scan

How well a scan (docs/adr/0040 amendments 3, 9, 10 and 12) matches the pictures it was built from. `python -m teleop_recon evaluate`
writes them to `metrics.json`; `recon_scan_build_s` and the two pose figures come from the build, in the scan's manifest.

A **view** is one Femto Bolt picture: each recording's own robot-free median picture, and one raw frame per recording that
no median used. The robot's pixels are ignored. A view counts for an object when at least half of its outline (the
reference's with `--outlines`, else the part's own), and at least 40 px of it, are free of the robot.

| Metric | Unit | Definition |
|---|---|---|
| `min_iou` | 0 to 1 | per object, the lowest intersection over union, over the views that count, of the part's visible silhouette in the drawn scan and the reference outline. The gate: 0.85 for every object |
| `median_iou` | 0 to 1 | the same, the median over those views |
| `outline_px` | px | with `--outlines` only: the mean distance between the two outlines' borders, the two directions averaged; the median over the views. Edges made by the robot are left out. Not a gate |
| `outline_p95_px` | px | the same with the 95th percentile, of the larger direction |
| `arm_outline_px` | px | per Femto, the median distance from the drawn arm's outline (proximal and distal links) to the real green arm's; CALIBRATION.md's measure |
| `registration.pair.rotation_deg`, `shift_mm` | deg, mm | how far the build found the two Femtos apart, the shift at the middle of the matches. Not an error against a truth: that is `just femto-board-check` |
| `scores.arm_camera.raw_mm`, `held_out_mm`, `residual_mm` | mm | how far the arm camera's pictures lie from the Femtos': per frame the median over its matches, from the Femto that agrees least; then the median over frames. As read; corrected by a fit that did not see the frame; corrected by the final fit |
| `recon_scan_build_s` | s | the build's time by stage on the named machine, from frames on disk to the written file |

Rules specific to these:

- **Name the reference** (`reference` in `metrics.json`). With `--outlines` it is a file of the real objects' outlines, drawn
  on the pictures alone; each real object is matched to at most one part, and one without a part scores 0. Without it, the
  outline is a SAM mask prompted by the scan itself: it moves with the scan, and a missing object costs nothing. The two
  are never compared or pooled.
- **Report the parts no real object matches** (`surplus_parts`) beside the scores: a false object lowers none of them.
- **It is a fit to the pictures the scan was built from,** under the calibration given. It says nothing about surfaces no
  Femto sees.
- **Scores on a scene used to develop the build are said to be that.**
- **An outline score hardly sees thickness, and it has a ceiling below 1.** The true shape at its true place scores 0.86 to
  0.95 in its worst view on the scene of 2026-12-20. A score above the true shape's says nothing more; sizes are judged in
  millimetres, below.

### Shapes in millimetres

An outline can fit a box of the wrong length. `python -m teleop_recon.meshcheck` (docs/adr/0040 amendment 10) compares a
scan's object parts with reference models: unions of simple solids, made from the pictures and never from a build. Each
real object is paired with at most one part, the nearest in place and size. The build never reads the references.

| Metric | Unit | Definition |
|---|---|---|
| `size.axes.*.error` | mm | the part's extent along each axis of the reference, after the best move, minus the reference's |
| `size.calipers.*.error` | mm | objects that are one box only: the same for the edges of the tightest box round the part, both sorted by length |
| `scan_to_reference`, `reference_to_scan` | mm | the distance from points spread evenly by area over one surface to the nearest point of the other: median and 95th percentile. Faces between two solids of a reference are not surface |
| `as_it_stands`, `after_move` | | those distances after the common move only, and after the object's own best move. What is left after the best move is wrong form; what it took away was wrong place |
| `move` | mm, deg | the best move itself: the rigid move that brings the two surfaces nearest, both ways, by least squares. Told as the shift of the object's middle, along and across the table's normal, and as yaw about that normal and tilt against it |
| `common_move` | mm, deg | one rigid move of the whole scan that fits all objects' best moves, taken out before anything above. Fitted from three objects on; with fewer it is none, and the output says so |
| `between` | mm, deg | per pair of objects, the distance between their middles and the yaw between them, scan minus reference. The common move does not touch these |
| `without_part`, `surplus_parts` | | real objects with no part, and parts with no reference |

Every distance is given for three classes of points, never pooled. **Foot**: within 3 mm of the object's lowest point, or
facing down (normal below -0.7 against the table's). **Seen**: the rest, where at least one fixed camera of the scene has a free
line to the point in the reference scene, at more than 6 degrees from grazing. **Unseen**: the rest. A point of the scan has
the class of the nearest reference point on the same side.

- **Name the calibration** when it is not the build's own: `--calib` gives another one, whose places the references then take.
- **A reference has its own error** (`surface_pm_mm`, `pm_mm`): a difference smaller than that says nothing.
- **The robot, and real things without a reference, hide nothing here:** some points called seen were hidden.
- **Distances between objects (`between`) judge places.** The size of an object says nothing about them, and the common move
  hides nothing in them. The middle is that of the object's box. An error in one camera's pose shows here first.

### Against the exact truth of a simulated scene

A scan of a simulated scene can be held against the very meshes the scene was made of. `python -m teleop_recon.truthcheck`
does that object by object and counts the objects that are right. The build never reads the truth.

**An object is right when all of this holds** (the limits stand together at the top of `truthcheck.py`):

| It is | when | else the fault is |
|---|---|---|
| there | one part has at least half of its seen surface | `missing` |
| on its own | that part does not have half of another object's seen surface as well | `joined`, for each object in the part that has no good part of its own |
| in one | no other part has 15 % or more of its seen surface that the first one lacks | `pieces` |
| the right size | each edge of its tightest box is within 3 mm, or within 2 % of that edge if that is more | `size` |
| the right form | 95 % of its seen surface lies within 5 mm of the part, and 95 % of the part's surface within 5 mm of the true one, 10 mm on sides that no camera saw | `surface` |
| in its place | its middle is within 10 mm, after the common move | `place` |
| turned right | its yaw is within 5 degrees, where its shape has a direction | `yaw` |

The first three exclude each other and everything below them. An object may have several of the last four, and then counts
once in each of those columns.

| Metric | Unit | Definition |
|---|---|---|
| `right`, `fair` | count | the objects that are right, and all that a scan can be asked for. Clear, mirror, tiny and nearly hidden objects are marked not `fair` in the truth and stand in a group of their own (`not_fair`): they may be missing, but must not turn into something wrong |
| `wrong.*` | count | the fair objects with each fault |
| within 10 mm, within 20 mm | count | the fair objects that are not `missing`, `joined` or `pieces` and whose three `edges.*.error_mm` are all at most 10 (20) mm. Form, place and yaw are not asked for: it says how many objects have about the right size, where `right` asks for all. Counted from `truth.json`, not written there |
| `false_objects` | count | object parts with most of their surface further than 20 mm from every true object and not on a true static thing |
| `static_as_object` | count | the same for parts that lie on a true static thing: a wall or a stand that became an object |
| `doubles` | count | object parts that lie on a true object which already has its part |
| `false_static_cm2` | cm2 | static surface of the scan inside the reach (x -0.10 to 0.70 m, y -0.50 to 0.50 m, up to 0.5 m over the table) further than 50 mm from every true surface. Camera, rig, floor and backdrop are left out; what the scan itself marks as invented is told apart (`invented_apart_cm2`) |
| `common_move` | mm, deg | how far the whole scan lies off in the robot's frame: the move from each Femto's depth pose as the scan used it to its true pose, the mean of the two, at the table's middle. It is taken out before anything else. No object has a say in it; `move_by_objects`, what the objects would still add, is for information |
| `own_move` | mm, deg | per object, the move in x, y, z and yaw, never tilt, that brings part and object nearest, both ways, by least squares. `size` and `surface` are judged after it, `place` and `yaw` before it, so that no error counts twice |
| `edges.*.error_mm` | mm | the part's tightest box minus the object's, edge by edge (length, width, height); `ends_never_seen` says how many ends of that edge no camera saw |
| `truth_to_scan`, `scan_to_truth` | mm | the distances between the two surfaces: median, 95th percentile and the shares within 3, 5, 8, 10 and 15 mm, for each class of points |
| `unseen_has` | 0 to 1 | the share of an object's unseen surface that the part has within 10 mm. For information |
| `table.height_mm`, `tilt_deg`, `has` | mm, deg, 0 to 1 | the scan's table top against the true one, and the share of the true top inside the reach that some static surface has within 20 mm |
| `table.outline.sides.*` | mm, 0 to 1 | per side of the true table, how far the scan's table ends from it; see below |
| `table.outline.past_cm2`, `farthest_mm`, `lacks_cm2` | cm2, mm | the scan's table past the true outline, everywhere, and its farthest point past it; the true table inside x -0.10 to 0.70 m, y -0.55 to 0.55 m that the scan lacks |
| `table.outline.pieces`, `holes` | count | separate pieces of the scan's table (gaps under 2 mm do not separate), and holes of more than 1 cm2 in it |
| `table.outline.simulation` | mm, cm2 | the same three figures for the table that the scan gives to a simulation: the top faces of its convex pieces. Null when the scan has none |
| `static.*.has` | 0 to 1 | per true static thing within reach, the share of its seen surface there that some static surface has within 20 mm |

The classes of points are **Femto** (seen by a fixed camera), **only the arm's camera**, **unseen**, and **foot** (within
3 mm of the lowest point, never asked for). The simulator says which camera saw a point (`surface.npz`). Without that file
rays decide, at more than 10 degrees from grazing, and then the robot hides nothing; the output says so.

**The table's outline.** The scan's table is every face of its parts `support` and `support_extension` that lies within 15 mm of the
true plane, seen from above, after the common move.

- **Places** stand every 5 mm along each true side, inside x -0.10 to 0.70 m, y -0.55 to 0.55 m, and more than 10 mm from every corner.
- **The error of a place** is taken along the side's outward normal, from 60 mm inside to 150 mm outside. *Past* is how far the
  outermost piece of the scan's table reaches over the true edge. *Short* is the way from the first gap wider than 1 mm, coming
  from inside, to the edge, so a hole near the edge counts too. The larger one is the error: + past, - short.
- **A place is seen** (`seen`) when it lies in a fixed camera's **colour** picture, 3 px inside its border, and no true thing but the
  table stands before the point 3 mm inside the edge and 1 mm over the table. `seen_in_depth` is the same for the depth picture,
  for information. The robot is not in the truth: a place that it hides is still called seen.
- **A side counts** when at least 300 mm of it are seen. It is **right** when every seen place is within 3 mm; `near` is the share
  that is. Both, the percentiles and the extremes are over the seen places only.
- `said`: how many of the seen places lie nearest to a piece of the border that the scan itself calls `found`, `measured` or
  `not_seen` (`outline` in the part's description), however far that piece is; `nothing` when the scan describes no border. It changes
  no other figure: whoever counts sides decides what a side is worth that the scan calls not seen.
- Near a corner a wrong neighbouring side shows as well: a table turned by 2 degrees is 32 mm short 12 mm from its corner.
- A place's error is exact to 0.1 mm. Areas are counted in squares of 0.5 mm.

- **The yaw is judged by the shape.** A can has none, a square box repeats every 90 degrees, a plain box every 180. The true
  mesh itself is turned to find that out, so a printed front does not count.
- **A part is asked for what its own object does not explain.** On thin things that lie on each other, a point counts as
  another object's only when it is less than half as far from the part as from the part's own object.
- **A small tilt or a wide shallow dent can pass.** Four degrees move the ends of a 45 mm cube by under 2 mm. A dent over
  most of a side looks like a shift where nobody saw the other side, and is halved by the object's own move.
- **It is a score in the simulator.** Never pool it with figures from real scans. Name the set of scenes, and say so when
  the build was developed on it.
- **A changed limit makes a new figure.** The JSON holds the distances and the limits used, so that older results can be
  looked at with other limits.

### The live scan

The live scan (`teleop_recon/live/`, docs/adr/0040 amendment 20; its report: docs/recon-live-format.md) says of each thing of a scan whether it still stands where
the scan has it. It is measured on recordings of simulated tables. A table is scanned, then some things are moved, turned,
taken away or added, and the fixed cameras run again. The simulator's list of these changes is the truth, and the live scan
never reads it. Each thing in each recording is one case. Where nothing else is said, its **last report** of the recording
counts. The scripts that count are not in the repo.

| Metric | Unit | Definition |
|---|---|---|
| place `right` | count | moved things whose `pose` puts their middle within 10 mm and their turn within 5 degrees of the truth. Of a round thing only the tilt of its axis is asked for |
| place right with `other_poses` | count | the same, when `pose` or one of `other_poses` is right. It holds for a reader who knows roughly where the thing is and takes the nearest. Always beside `right`, never instead of it |
| place `wrong` | count | moved things with a given pose that is not right, by either count. It is the worst case: a refusal costs nothing, a wrong place moves a thing to where it isn't |
| `other end` | count | of the wrong ones by `pose` alone, those whose middle is right and whose shape stands as the true one does (90 % of its surface within 6 mm), so that only front and back are exchanged |
| `refused`, `not noticed` | count | moved things that end as `gone`, `hidden` or `unsure`, so without a pose, and those that still end as `there` |
| `turned in place` | count | things that a hand turned by more than 45 degrees and that fill the same space as before: 95 % of the true surface, both ways, lies within 6 mm of where the surface was. A can turned about its axis or a box turned by half are such things. They have a line of their own, and the figures above are given for the rest first. One that stays `there` is neither right nor wrong. One told `moved` is judged like any other: with the wrong end it is wrong |
| more off than it claims | count | given places more than 10 mm off that claim an `error_mm` of less than half of that. Of `pose` and `other_poses` the best one is judged |
| within two claimed errors | 0 to 1 | the share of given places whose error is at most twice `error_mm`, and the same for `error_deg`. Both are one sigma, so 0.95 is honest and less is too sure |
| false `moved`, false `gone` | count | how often a thing that nobody touched changes to `moved` or `gone`, in **any** report. Counted in the recordings where nothing was changed and among the untouched things of the others, and told apart. Parts of the scan without a true thing of their own count too, see below |
| missed `gone` | count | things taken away that do not end as `gone`: those that end `there`, `unsure` or `hidden` are not told, and those that end `moved` have a wrong place. Neither is a false `gone` |
| `new`: true, false | count | the ids that show up in `new` in any report: true ones lie on an added thing, false ones on none. False ones that lack `could_be` in some report stand beside them, because a reader can wait with a thing that could be a known one |
| finished part | count, s | the added things that get a part of their own, how many of these are right as an object is right above, and the seconds from the recording's first report to the first one with the part |
| reports a second, longest gap | 1/s, s | with the pictures coming at the pace they were taken and the searches running beside: reports by the time they took, and the longest time between two that follow each other |

- **Parts without a counterpart are counted.** A true thing's counterpart is the part whose middle is nearest to its own,
  within 50 mm. A part that is nobody's counterpart is judged by where its surface lies: in or within 5 mm of a true thing, or of a fixed one of the room. It belongs to the thing that holds
  most of it. If that thing was moved or taken away, and at least half of the part's filled surface is empty afterwards, `moved` or
  `gone` is true. If the thing stood still, or less than a quarter of the part lies in anything real, it is false. A piece never counts
  as a moved thing of its own. True ones and pieces that were never told are listed beside the figure.
- **A start is told with the figure.** The finder can be given a pose to begin with, as a simulation would. Its figures with
  no start, a right, a poor and a wrong one stand side by side, because a wrong start must not make a wrong place look right.
- **A re-scan after a change** is judged as a scan is above, against the scene as it is after the change. Things that stayed,
  moved, came or were taken away are counted apart. Beside it stands how many parts are kept at a place their thing has left.

### Made-up books and the label's picture

Checks of single steps of the build (docs/adr/0040 amendment 12), made with scripts that are not in the repo.

**Made-up books** are piles of books of exactly known size, drawn into the real pictures and depth of two recordings, in four
kinds: books turned against each other, books lying parallel, one book alone, and things that are no pile (a parcel, a box with
a lid, a paperback, a striped box). *Far* means that the two cameras are also set as badly apart as on 2026-12-15. Only the
step that splits and measures a pile is run on them, not the whole build.

| Metric | Unit | Definition |
|---|---|---|
| wrong split | count | a book alone, or a thing that is no pile, that comes out as two levels or more. The limit is 0 |
| right number, not split | count | piles that come out with as many levels as they have books; piles that stay one block |
| book found | count | a true and a given level paired one to one: middles within 30 mm, and heights that overlap by half the thinner one |
| edge error | mm | per book found, the given length, width and thickness minus the true ones: the median with its sign, and the median size of the error |

- **Report the books found beside the edge errors:** a book that was not found has no error.
- **A pile left whole is a miss, a wrong split is a fault:** the two are never added up.

**The label's picture** says whether print on an object is where it belongs and sharp. The scan is drawn from a fixed camera and
compared in grey with that camera's robot-free picture, 3 px inside the object's drawn outline, round the label (and round the
sticker).

| Metric | Unit | Definition |
|---|---|---|
| label score | -1 to 1 | the correlation of the two grey pictures there, as it stands. 1 is the same picture but for brightness and contrast |
| label shift | mm | how far the drawn picture has to be moved for the best correlation, at the object's distance; steps of half a pixel |

- **It is a comparison with a picture the paint was made from.** It finds smeared, displaced and missing print, nothing else.

### Wires

What the tubes of a scan (docs/adr/0040 amendments 11, 14 and 16) are worth. **A share of everything a person sees comes
first:** the second table, since amendment 16. The first table's figures judge mostly what the step could measure. Its first
two are the build's own, in the scan's manifest (`scores.wires`). For the rest the wires are traced once by eye, in the colour
pictures alone and before any build of the step under test, also in arm-camera pictures that the build does not use. The build
never reads the traces.

| Metric | Unit | Definition |
|---|---|---|
| `wires.number` | count | the tubes in the scan |
| `wires.length_m` | m | the length of their centre lines by class: `measured` (pictures from two directions, 12 degrees or more apart, show it, or for a hanging wire a fixed camera's picture and that camera's own depth; in a stretch that joins two hanging pieces, the part where the second fixed picture tells the distance), `completed` (a gap of up to 4 cm between two ends that look at each other), `assumed` (seen from one direction only, or its place on the table unsure by more than 3 mm; it is laid on the table; or the rest of a stretch that joins two hanging pieces, where the distance is only taken to change evenly). Since amendment 16: `completed` is a gap of up to 8 cm between two measured pieces, `assumed` everything whose distance no second witness bears out |
| wire place | px, mm | a tube's centre line drawn into a picture: per drawn point, 1 mm apart, the distance to the nearest traced line, for the points within 15 mm of one. Median and 95th percentile, per fixed camera, as it stands |
| independent wire place | px | the same for a re-scan's tubes in a fixed camera's picture of the full scan which the re-scan did not read, with the share of the points whose nearest traced line is their own wire's. Valid only if nothing moved between the two |
| wire form | mm | the same in arm-camera pictures the build does not use, after the one shift of the whole picture that fits best. The shift takes out that picture's own pose error, and with it a common error of place. For hanging wires that picture's place is found separately, from other things than the tubes, and the last shift is held small (expected size 5 mm and 0.5 degrees) |
| wire covered | 0 to 1 | the share of the traced length over the scan's table with a tube within 15 mm: of all of it, and of what two directions see. For hanging wires: a tube within 4 px in the picture and within 15 mm of the measured distance where there is one; of all of it, and of what a fixed camera's depth shows |
| tube without a wire | mm | the length of tube with no traced line within 15 mm, in runs over 20 mm. Not judged: what the tracer marked unsure, the robot, objects, and what lies behind the scan's own surface |
| wire looked through | mm | the length of tube, in runs over 20 mm, where a fixed camera has at least 4 depth readings more than 30 mm behind the tube and none within 15 mm of it |
| wire guessed in the air | mm | the length of tube, in runs of at least 12 mm, that is assumed (not measured, nor bridged between two near measured ends), that at most one picture bears out, and that is more than 15 mm from every surface of the scan and from every measured stretch of another tube. A fixed picture bears a place out where a found line passes within 3 px and runs the same way (cosine 0.9). The arm's pictures together count as one, where a line passes within 4 px in at least 3 of them and in a third of those that can show the place. Given apart: between two measured stretches of its own tube, and beyond the last one |
| wire inside a thing | mm | the length of a tube's middle line that lies more than 3 mm deep inside a built object or obstacle, and the greatest depth. No cable runs there |
| moved cable kept | 0 to 1 | the share of the length of a full scan's kept cables that a re-scan takes over although the cable now lies more than 6 mm elsewhere. Measured by moving the stored record in the computer against the real pictures, so no cable was really moved |
| tubes that jump | count | the tubes that follow one traced hanging cable over more than 20 mm and then another over more than 20 mm. One cable traced in each picture under a name of its own counts as well, so look at each |
| cable distance on the same points | mm, 0 to 1 | for the hanging cables traced on 2026-12-20: per measured point of a cable, the distance in space to the nearest tube. The share of the points with a tube within 15 mm, and the median over the points where the scan compared with has one, so that a scan with more of a cable is not made to look worse by it |
| tubes without a cable | count | the tubes in the scan of a made-up table on which no cable lies. Each is false. Give the number of such tables, and whether their scans had the arm's depth |
| wire thickness error | mm | the tube's diameter minus the traced width at the same place, the median per wire |
| wire underside | mm | the height of the tube's underside over the table's plane, where the trace says that the wire lies |
| wire repeatability | mm | the distance between the curves of two runs that share no arm-camera picture, both ways, where both have one |

For the second table **all wire pixels** are marked by eye in both fixed pictures (and in some of the arm's), blue, black and
white, before any build of the code under test. Every tube is drawn into the picture as thick as it is; what other parts of the
scan hide is not drawn (that camera's own tripod is left out). "Not judged" are the pixels that could not be decided by eye.

| Metric | Unit | Definition |
|---|---|---|
| wire stands | 0 to 1 | the share of the marked wire pixels that lie on a drawn tube or within 2 px of one: of all, and of blue, black and white by themselves |
| on a wire | 0 to 1 | the share of the drawn tubes' length whose middle lies within 4 px of a wire pixel. Pixels not judged, the robot and the picture's edge count neither way |
| longest run beside | mm | the longest run of a tube beside every wire, by the same rule. Only runs over 30 mm count: 0 means none that long, not that every tube lies on a wire |
| tube on a decoy | mm | the length of tube along a seam, a shadow or a mirror image listed while marking |
| tube area on a wire | 0 to 1 | the share of the drawn tubes' pixels within 2 px of a wire pixel. A tube too thick or beside its wire lowers it |
| tube place | px, mm | a tube's middle to the middle line of the nearest wire, in the picture and at the tube's distance, median and 95th percentile, measured and estimated stretches apart. Only where the wire is a single one 0.5 to 1.7 times as wide as the tube, and within 40 mm; the share with none there is given as `far` |
| strands | count / count | the tubes that cross a marked cut / the wires counted there by eye |
| still flat | 0 to 1 | the share of the wire pixels where the scan without its tubes still looks like that wire. Blue: by the colour rule of the marking. Black and white: at least 15 darker / 10 lighter than the surroundings within 12 px, on a brightness scale of 100 |
| wire paint | cm² | the part of the table's top, seen straight from above with nothing on it at 1 mm a pixel, that looks like a wire: bluer than the marking's rule, or at least 12 darker than the surroundings within 12 mm. The table's seam counts too, so compare it only with another scan of the same scene |
| loose ends | count | the tube ends that are "in the air". The others join another tube (surfaces at most 5 mm apart), lie at a part of the scan (within 5 mm), leave the pictures (edge, robot, not judged), or are hidden in all of them. "Goes on" lists the pictures in which wire pixels without a tube go on where a tube ends. A re-scan's loose end is "new" if the full scan before it has no tube end within 2 cm of it |
| estimated part | 0 to 1 | the length that is `completed` or `assumed`, as a share of all |
| same wires in two scans | 0 to 1 | the share of each scan's tube length that has a tube of the other within 8 mm, both ways |
| unseen length | mm | the length of tube that no judged picture shows: hidden behind or inside something, or outside all of them |

- **"Stands" and "on a wire" belong together:** either can be bought with the other, by more tubes or by fewer.
- **Both are judged in the picture alone.** A tube at a wrong distance along the line of sight can have full marks. Only wires
  of known place, on made-up tables, show that error: there each point's distance to the nearest true wire is taken without
  a cut, and a wire is covered with a tube within 15 mm where two pictures show it, within 30 mm where one does.
- **Covered length and tube without a wire belong together:** either one alone can be bought with the other.
- **A place in one picture says nothing about the height** along that camera's line of sight. Form, the underside and the
  repeatability do.
- **Traces have an error of their own:** the same cable traced twice differed by 1.0 px at the median in a fixed camera's
  picture, and by 0.2 to 0.4 px in an arm-camera picture.

**Pushable things** (docs/adr/0041; `scan_chain_check.sh` with `EVERY_THING=1`, `things.json`): what share of a scanned, simulated table's
movable things an operator can push. A hand target moves up, over, down beside the thing and against it, at one speed for all tables. It
goes through the headset app's own clutch and collision-aware IK, with the app's settings and rate, and RobotHost judges every command.

| Metric | Unit | Definition |
|---|---|---|
| pushable things | count / count | the things moved 30 mm or more and not fallen in at least one try, over all movable things of the scan. Only a push really made in Isaac through RobotHost counts, never a plan. At most two tries for each thing, from different sides, each on the table as scanned (RESET between) |

Every other thing has one reason. For a thing without a plan it is what stopped the tries that got furthest (the arm beside the thing
at all, then clear of everything there, then on the whole way), and most of those:

- **out of reach**: no pose of the arm puts the closed fingers beside the thing and 30 mm on, or only one outside a joint's range.
- **own chassis in the way**: the arm would touch the robot's own body there or on the way.
- **too near the floor**: the thing is so low or flat that the arm beside it comes under the floor of the robot's own collision model, which the app and RobotHost keep it off, or its wrist under the lowest height the app lets a hand ask for (`ClutchMinHeightMeters`).
- **neighbour in the way**: something else on the table is in the way of the arm, or right behind the thing.
- **slides under 30 mm** and **falls instead**: tried in Isaac. The first also when the arm was stopped on its way (the probe's line says so). Fallen is tilted over 30 degrees while the middle rose or sank over 5 mm,
  or the middle sunk over 20 mm. A ball that rolls has not fallen.

It says what a searched set of straight pushes can do, so it is a lower bound of what a person can: other finger angles, curved ways and
clearing a neighbour away first are not tried.

## 13. Correcting the simulated copy by the live scan

Written by `Teleop.Eval scene-correct` (docs/adr/0041 sections 9 to 11): recorded reports of the live scan, whose truth is
known, are played to one corrector at a time. The copy starts as the scan, time runs in steps of 20 ms, a report is heard
at its `report_time` (never before the line above it), a decision is carried out at once with the outcome `Applied` (no
simulation: nothing is refused and nothing falls), and the run ends 10 s after the last report. `metrics.csv` has one row
per table, corrector and thing. Things the truth marks `unmatched` are left out.

**Right:** the thing's middle within 10 mm and its turn within 10 degrees of the truth of the same moment; present where the
truth has it, absent where the truth has it taken away. A thing for which a report has given a free axis is judged by the
direction of that axis alone. Where a report listed poses that nobody can tell apart (`other_poses`), any two of them, p and
q, give a symmetry of the thing, S = q⁻¹ p, and the copy's pose c is worth as much as c S. The error is the smallest of all
c S (and c) against the **true** pose. Each listed pose is fitted by itself, so only pairs count whose q is the listed pose
that c came from: the one nearest to c, within 10 mm and 10 degrees. If none is that near (the copy still stands at its old
place), all pairs count. The error is never the distance to the pose that was reported. "Right" follows from that error.
The live scan's own scorer counts alike but allows 5 degrees of turn. A new thing has no
turn: it is right when the copy has a thing whose middle is within 10 mm of the true one's middle, in all three axes; the
middle is that of the bounds, for a rough shape of the ones it was given. Until 30 December 2026 the lowest point stood for
the height. A recorded simulation gives the middle of a body, so there every new thing was judged half its height off: earlier
figures for new things are not comparable with these.

- **`truth`, `outcome`:** what the hand did (`still`, `moved`, `taken_away`, `new`, or `extra` for a thing only the
  corrector made) and how the copy ends: `right` or `wrong`; `old` for a moved thing still where the scan has it; `gone` or
  `there` for one taken away; `missing` for a new one the copy lacks.
- **`thing_position_error_mm`, `thing_rotation_error_deg`:** of each thing **at the end**, present in both. (Nothing is
  commanded here, so ADR 0041's "at the same command" is the same moment.)
- **`thing_height_error_mm`, `thing_tilt_error_deg`:** of a moved thing that ends `right` or `wrong`: copy minus truth
  along up, signed; and the angle between the up directions of the two poses. Of the same c S as the two figures above. The simulation can bridge only 3 mm of height when it sets a thing down.
- **`false_correction_count`:** corrections (place, take away, bring back) of a thing that stood right in the copy just before.
  Must be 0. A corrector that follows every report's jitter counts each step. (ADR 0041's wording, "made the error larger by
  more than 3 mm", is not what is counted.)
- **`corrections`:** all such corrections and additions of the thing; a mark or a let-go is none.
- **`change_notice_s`:** from the first picture that shows the hand's change to the correction after which the thing is right
  and stays right to the end. Empty for a thing that did not change, is not right at the end, or needed no correction.
- **`scene_agreement_share`:** per table, share of the time from the first changed picture to the end in which every thing is
  right and no thing is missing or extra. It includes the 10 s after the last report. With `--still`, of the whole run.
- **`reports_not_later`** (printed, not in the file): reports whose number or older picture is not later than the last
  report's. `at-rest` ignores these.
- **`--sessions <folder>`** (`mode` = `simulation`): nothing is played to a corrector; the sessions recorded by
  `robot/isaac/scan_live_check.py` say where the things stood in the simulation (`WO|` in `robothost.jlog`) and what was
  corrected and refused (`corrections.jsonl`). The figures are the same, so the last pose is the simulation's. The run fails when
  a thing nobody corrected or touched moved by more than 1 mm, when a thing was set less than 0.3 s after a touch, or when
  reports are missing from the session.
- **`--still`:** only the reports from before the change, repeated until ten minutes are full. Any correction is a fault.

**The live scan beside the simulation** (`robot/isaac/scan_beside_check.py`: the live scan runs on the machine that simulates the table
and reports into RobotHost while both work; the recorded pictures are shown at their own pace, first the untouched table, then the
changed one). In `table.txt`, per table, next to the figures above:

- **`reports_per_second`:** reports RobotHost took, less one, over the time between the first and the last one's pictures.
- **`report_work_ms`:** the live scan's own time for one report, from having the pictures to having the line. Median and worst.
- **`report_age_ms`:** from the picture's moment to RobotHost's reading of the report, on the one monotonic clock both share.
  Median and worst. The network from the cameras is not in it.
- **`starts_read`:** picture pairs before which the live scan had poses of the simulation to start from; and how much older than the
  picture those poses were, in ms (median).
- **`untouched_travel_mm`:** the farthest any thing stood from its first place, of the things nobody corrected and nothing touched.
  More than 0.1 mm is a fault (stricter than `--sessions`' 1 mm).

## 14. The simulated copy beside the real table

Written by `Teleop.Eval beside-score` from the runs of `robot/isaac/beside_measure.py`: one scripted hand (`beside-drive`) sends the same
commands to two simulated worlds. The **copy** is the scan's simulation, what the headset shows. The **second table** plays the robot and
the real table: another simulation of the same things, standing where they truly stood, with other masses and friction, whose pictures the
live scan looks at. All times are ticks of the one machine's monotonic clock. A thing is matched by its name in the scan; a part the scan
made up has nothing on the second table, is named in the summary, and has no gap.

**Gap** (mm and degrees): the copy's pose of a thing against the second table's, both as the thing's middle and its turn since the scan, with
a free axis left out. **Right** is section 13's: 10 mm and 10 degrees, for the pose or for one that the live scan's reports can't tell from it.
When such another pose makes it right, the gap is that pose's; when none does, the gap is the plain one, because those poses come from the live
scan's own doubt and would put a turn into the number that nobody made. `right_only_by_symmetry` marks a thing that was right 15 s after only through such a pose. A thing that stands in one
world only has no finite gap; the files say `one-world`. Between two records at most 0.2 s apart a pose lies on the line between them.

Two kinds of event are counted apart and never put together (`kind`). **`pushed by the arm`**: the same commands go to both worlds, so the gap
is what physics, network and the scan's error made different. **`moved by somebody at the real table`**: a script moves one thing on the second
table only, and the copy is not told, so the gap is the whole move until the live scan puts it right. No hand is in the live scan's
pictures, and the commands pause for about 2 s, because RobotHost takes no such move while motion is on. Runs with the live scan off are the comparison for both kinds.

`metrics.csv` has one row per event and thing: the thing it was aimed at, and every other that moved or was corrected before the next event.
**Moved** is more than 3 mm or 3 degrees from where it stood when the event began, by anything but a correction. **At rest** is from when a thing stays within
1 mm and 1 degree of where it ends (in the copy: of where it stood just before the first correction). A thing that did not move on the second table has the copy's
rest for its own.

- **`before_gap`:** when the event began. It holds the scan's own error, and what earlier events left.
- **`moving_gap_median`, `moving_gap_p95`:** over the commands from the event's start to the rest: the copy when it got a command, the second table when it got the same one.
- **`rest_gap`:** when both are at rest, before any correction. Was one corrected before both were at rest, it is the gap just before that, and `corrected_before_rest` is 1.
- **`after_gap`:** 15 s after the second table's thing came to rest, or at the next event if that is sooner.
- **`right_after_s`:** from the second table's thing's rest until the copy's is right and stays so to the end of the watching (the next event, or the run's end).
  0 is a thing that was right all along. `never` is counted, never left out.
- **`wrong_s`, `missing_s`:** of the watching (`watched_s`, from the same rest), the seconds in which it was not right, and of those the ones in which it stood in one world only.
- **`picture_s`, `moved_s`, `decided_s`, `applied_s`:** from the same rest until RobotHost had the first report whose picture is later, the first such
  report that calls the thing moved, the first correction of it, and the answer to the first one that was carried out. Empty: it did not come.
- **`sure_mm`, `sure_deg`:** the smallest gap the corrector acts on: three times the error that the reports state for the thing (median after the
  rest), with the error of its last correction added in squares, and at least 3 mm and 2 degrees. Only for a gap of more than 3 mm or 3 degrees.
- **`left_alone`:** for such a gap at `after_gap`, what the reports show: smaller than `sure`, corrected and still off (with the
  gap at the end of the watching), corrected only after that time, refused, never
  placed after the rest, or larger than `sure` and left.

`corrections.csv` has one row per correction that places, takes away, brings back or adds a thing:

- **`worse`:** the gap is more than 3 mm or 3 degrees larger than just before. It is read when the copy first writes its things down 0.2 s or more after the
  answer, or just before the thing's next correction. Only things that are on the second table can be judged. The summary says how many of them were taken
  away, how many came nearer but were turned more, and how many are farther off or only turned.
- **`nobody_moved_it`:** the thing had not moved in either world since the run began.
- **`touched`:** a contact with the copy's arm or gripper less than 0.3 s before. Must be 0. `touched_after`: one that began less than 0.3 s after.
- **`arm_off_before_deg`, `arm_off_after_deg`:** the farthest of the copy's arm joints from its last command, in the half second before the correction and
  in the one after the answer. The gripper is not in it.

`runs.csv` has one row per run, and one per start that failed (it is tried once more; the summary says how many of how many starts failed): **`together_share`**, the share of the time since the first command in which the copy counted as together with the
robot; **`trail_median_ms`, `trail_p95_ms`**, the delay that the copy hides: how long the robot's reported arm trails the copy's arm, both as the operator's end received them. The
hand's record has the newest joints of both about nine times a second. In each window of 2 s in which a joint of the copy turns 5 degrees or more, the trail is the shift in time, between -0.5 and 1.5 s in steps of 5 ms,
at which the robot's joints lie nearest the copy's (least squares over all joints, on the line between two records). It holds the network both ways and what the two arms' servos do differently. A window whose best shift lies at an end of that range tells nothing and is counted (`trail_untold`). Then every falling out with the text the headset shows; the commands of each world by how its RobotHost took them. The **pace** of each world is simulated seconds per real second between two lines of its log about 5 s apart, while both worlds ran: median, 5th
percentile, and the slowest 10 s; with it the machine's load. A run whose
simulation kept less than 0.99 of real time in either world is `slow`: it is kept and repeated once, and the summary has the figures
with and without such runs. Both worlds run on one machine here, which nobody does at the robot. Percentiles are by nearest rank. A run that did not come to its end is listed as such.

**What the operator sees against where it is** (`beside-score --seen`: `seen.md`, `seen-events.csv`, `seen-curves.csv`, `seen-pairs.csv`): the distance in mm between where the operator sees a thing's middle and where it
stands on the second table at that same moment, every 0.05 s. The turn is not in it. This is the first measure, `now`; the second, `on-arrival`, is below. Time zero is the first movement of more than 1 mm or 1 degree in the world where the thing moves first; a curve ends after 20 s, when something moves the thing again, or
with the run. A thing that moved in the copy only during an event by hand has no curve. Pushes and moves by hand are never put together. Four things that he could look at:

- **`delayed-look`:** the place in the newest report of the live scan that has arrived, held as long as none has a place (`unsure`, `gone`); before the first, the scan's place. No simulation.
- **`perfect-late-look`:** the true place, only late: what no way of measuring can beat without a prediction.
- **`copy-uncorrected`:** the copy, from the runs with the live scan off. **`copy-corrected`:** the copy, from the runs with it on.

The delay `d` is one way and the same each way, as `baseDelay` is in the network profiles. Every `d` above 0 is **re-timed** from the runs under `lan`, not run: a push happens on the second table `d` later than recorded, a move
by hand when it was recorded, and what is measured there reaches the operator another `d` later. So at the operator's moment `t` a push stands where it was recorded at `t - d`, a perfect look shows `t - 2d`, and reports and corrections come `2d`
later (by hand: `t`, `t - d` and `d`). While a correction is on its way the copy is held where it stood just before it. Jitter and loss are not in it, nor is what the operator would have done otherwise with more delay.

- **`mean_mm`, `most_mm`:** over the time in which the thing stood in both. **`over_10mm_s`:** the seconds above 10 mm, with those in which it stood in one of the two only, which are also told by themselves (`missing_s`).
- **`first_mean_mm`, `first_missing_s`:** the same mean over the first 3 s of the curve only, and the seconds of those in which the thing stood in one of the two only. Over 20 s most of what is averaged is a thing at rest.

**The second measure, `on-arrival`** (the column `against` in the files, else `now`). A command given at `t` reaches the table at `t + d`. The same four views are therefore compared with the table at `t + d` too; the views themselves are not changed.

- **`now`** answers: is what he sees true at this moment? It is for somebody who watches. **`on-arrival`** answers: is what he sees what his next command will meet? It is for somebody who steers. With `d` = 0 they are the same.
- At the operator's moment `t` a push is judged where it was recorded at `t`, a move by hand where it was recorded at `t + d`. So a copy that is never corrected has the same error after a push at every delay, and a perfect look is late by `2d` in both kinds.
- **The copy can't know of a hand at the table before the live scan has seen it.** It is judged against `t + d` there all the same, and so is every other view.
- Time zero is the first movement in either of the two that are compared: for a move by hand that is `d` before the hand moves the thing. A curve ends where the judged moment reaches the next event or the end of the run.
- For a run that really had a delay, `d` is its profile's `baseDelay`, without the jitter.

**With and without corrections** (`seen-pairs.csv`). `copy-uncorrected` and `copy-corrected` come from different runs, so their medians hold different events. The same case is compared: the same table, seed, kind, event number and thing, under `lan`.
Repeats of a run are one case, by their median (nearest rank). `with_mean_mm` and `without_mean_mm` are over 20 s, `with_first_mean_mm` and `without_first_mean_mm` over the first 3 s. Better or worse means by more than 3 mm. In these pairs and in the short table of `seen.md`
a thing that never stood in both worlds counts as farther than any (`one-world`). The outcome in `seen.md` also counts, event by event in the same runs, how often `copy-corrected` is nearer or farther than each of the two looks,
because a median can jump where the events fall into two groups.

- The check: the same calculation with `d` = 150 ms on the `lan` runs against the runs that really had `150ms-20j-0.5loss`, as recorded, as groups and thing by thing for the same event of the same plan.
