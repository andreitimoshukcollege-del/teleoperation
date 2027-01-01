using System;
using Teleop.Core.Contracts;
using Teleop.Core.Forecast;
using Teleop.Core.Metrics;
using Teleop.Core.Prediction;
using Teleop.Core.Registry;
using Teleop.Core.Time;
using Teleop.Core.Types;
using Teleop.RobotArm.Operator;
using Teleop.RobotArm.Power;
using Teleop.RobotArm.Types;
using Teleop.RobotArm.Wire;
using Teleop.RobotArm.World;

// C# 9: block-scoped namespace only, like the rest of unity/.
namespace Teleop.Bridge
{
    /// <summary>
    /// One arm's joints as the scene shows them: the angles in radians (Core convention), and the
    /// gripper as a 0..1 fraction. A plain Unity-free view of a Core joint state, so display code
    /// outside Bridge never touches Core types (unity/CLAUDE.md).
    /// </summary>
    public readonly struct JetRoverJointPose
    {
        public readonly float BaseYaw, Proximal, Distal, WristPitch, WristRoll, Gripper;

        /// <summary>True when every arm joint in it came from servo feedback, not a commanded belief.</summary>
        public readonly bool ArmSensed;

        /// <summary>Whether the wrist roll and the gripper were measured. Without servo feedback they are only the last command.</summary>
        public readonly bool RollSensed, GripperSensed;

        public JetRoverJointPose(float baseYaw, float proximal, float distal, float wristPitch, float wristRoll, float gripper,
            bool armSensed, bool rollSensed = false, bool gripperSensed = false)
        {
            BaseYaw = baseYaw; Proximal = proximal; Distal = distal; WristPitch = wristPitch;
            WristRoll = wristRoll; Gripper = gripper; ArmSensed = armSensed; RollSensed = rollSensed; GripperSensed = gripperSensed;
        }
    }

    /// <summary>
    /// The operator's motion mode (docs/adr/0023 decision 5), Unity-free so the XR buttons can set it:
    /// <see cref="On"/> sends joint commands while the robot holds (a hold first when it is relaxed);
    /// <see cref="Paused"/> sends none and leaves the torque as it is; <see cref="Off"/> sends none and
    /// asks the robot to park and switch its torque off.
    /// </summary>
    public enum JetRoverMotionMode
    {
        Off,
        Paused,
        On,
    }

    /// <summary>The robot's arm-power state by its latest status (docs/adr/0023 decision 5); Unknown before one, or from an older RobotHost.</summary>
    public enum JetRoverArmPower
    {
        Unknown,
        Holding,
        Parking,
        Relaxed,
    }

    /// <summary>
    /// One predictor's live numbers (docs/adr/0023 decision 2), as plain floats so display code
    /// outside Bridge never touches Core types: degrees over the arm joints, the gripper in servo
    /// degrees of its travel, NaN where there is nothing yet. Diagnostics, never results.
    /// </summary>
    public readonly struct JetRoverPredictorStats
    {
        public readonly bool HasData;
        public readonly int Readings;
        public readonly float ErrorP50Deg, ErrorP95Deg, CorrectionP95Deg, JitterP95Deg, GripperErrorP95ServoDeg;

        public JetRoverPredictorStats(bool hasData, int readings, float errorP50Deg, float errorP95Deg, float correctionP95Deg,
            float jitterP95Deg, float gripperErrorP95ServoDeg)
        {
            HasData = hasData; Readings = readings; ErrorP50Deg = errorP50Deg; ErrorP95Deg = errorP95Deg;
            CorrectionP95Deg = correctionP95Deg; JitterP95Deg = jitterP95Deg; GripperErrorP95ServoDeg = gripperErrorP95ServoDeg;
        }
    }

    /// <summary>
    /// The operator end of the joint-state downlink (docs/adr/0018), riding on
    /// <see cref="JetRoverOperatorBridge"/>'s joint socket. The stream goes to whoever last sent on
    /// that port, so it must be the same socket the joint commands use.
    /// <list type="bullet">
    /// <item>Sends the keepalive every half second, so the robot streams even with motion off.</item>
    /// <item>Runs its own <see cref="ClockSync"/> from the frames' keepalive echo.</item>
    /// <item>Feeds a <see cref="JointPredictorBank"/> (docs/adr/0023 decision 1) with every measurement
    /// (once synced) and every joint command sent, the latter shifted by the estimated uplink delay
    /// (half the smoothed round trip). The bank's active preset draws the twin; the others run
    /// beside it, and the console switches and toggles them.</item>
    /// <item>Scores every enabled preset live (<see cref="LiveJointScorer"/>, a rolling 30 s window).</item>
    /// <item>Carries the operator message (docs/adr/0018 §9, docs/adr/0023 decisions 4 and 5): a
    /// headset heartbeat once a second with the motion mode, and the relax and hold requests that
    /// <see cref="OperatorArmPower"/> decides; and takes in RobotHost's arm-power status.</item>
    /// </list>
    /// Plain C#, allocation-free after construction. Every decision about the robot's motion is
    /// the predictor's (Core).
    /// </summary>
    /// <summary>Finds a learned model by name for a <c>learned</c> preset (Bridge's <see cref="LearnedModels.TryLoad"/>).</summary>
    public delegate bool LearnedModelLoader(string name, out IInferenceBackend model, out string error);

    public sealed class JetRoverJointStateLink : IOperatorJointLink
    {
        private const double KeepaliveSeconds = 0.5;
        private const double ScoreWindowSeconds = 30.0;
        private const int MaxJoints = JointStateCodec.MaxJointsPerMessage;

        private readonly ITransport _transport;
        private readonly ITimeAuthority _clock;
        private readonly RobotArmProfile _profile;
        private readonly ClockSync _clockSync;
        private readonly JointPredictorBank _bank;
        private readonly string[] _descriptions;
        private readonly LiveJointScorer _scorer;
        private readonly long _keepaliveIntervalTicks;
        private readonly byte[] _buffer = new byte[JointDatagram.MaxBytes];
        private readonly byte[] _powerBuffer = new byte[ArmPowerCodec.RequestSize];
        private readonly byte[] _trainingBuffer = new byte[TrainingTaskCodec.Size];
        private readonly byte[] _headsetBuffer = new byte[HeadsetConditionsCodec.Size];
        private HeadsetConditions _headset;
        private bool _headsetChanged = true;
        private long _lastHeadsetSentTicks;
        private uint _headsetSequence;
        private TrainingState _training;
        private bool _hasTraining;
        private bool _trainingChanged;
        private long _lastTrainingSentTicks;
        private uint _trainingSequence;
        private readonly OperatorArmPower _power;
        private readonly JointSample[] _received = new JointSample[MaxJoints];
        private readonly JointSample[] _measured = new JointSample[MaxJoints];
        private readonly JointSample[] _command = new JointSample[MaxJoints];
        private readonly JointSample[] _predicted = new JointSample[MaxJoints];
        private int _measuredCount;
        private long _lastKeepaliveTicks = long.MinValue;
        private long _lastEchoOperatorTicks = long.MinValue;

        // The network forecast (docs/adr/0035 N3): every decision is Core's forecaster's; this feeds it and passes it on.
        private const double ForecastIntervalSeconds = 0.1; // forecast.py's ISSUE_INTERVAL_S
        private readonly INetworkForecaster _forecaster; // null: "absent"
        private readonly NetworkForecast _forecast = new NetworkForecast();
        private readonly ForecastEffectiveTimes _forecastEffective;
        private readonly long _forecastIntervalTicks;
        private long _lastForecastTicks = long.MinValue;
        private bool _hasForecast;
        private bool _hasSequence;
        private uint _lastSequence;
        private long _sequenceUnwrapped;

        /// <summary>The network forecast's level, as the trainer names it ("absent" when none is made).</summary>
        public string NetworkForecastLevel => _forecaster != null ? _forecaster.Level : "absent";

        /// <summary>The newest forecast issued (null before the first, or with none made).</summary>
        public NetworkForecast LatestForecast => _hasForecast ? _forecast : null;
        private long _lastFrameArrivalTicks;
        private long _lastFreshArrivalTicks = long.MinValue;
        private long _firstFrameArrivalTicks = long.MinValue;
        private long _lastSensedRobotTicks = long.MinValue;

        /// <summary>The label of the preset drawing the twin.</summary>
        public string PredictorName => _bank.ActiveLabel;
        public bool HasState => _measuredCount > 0;
        public bool IsSynced => _clockSync.Diagnostics.IsSynced;
        public long FramesReceived { get; private set; }

        // The real network, live (docs/metrics.md §3, "Live link health"): lag, jitter and loss over the last 5 s of frames.
        private LiveLinkMeter _meter;

        /// <summary>Where the link's raw stamps are recorded (docs/adr/0035 N1); null records nothing.</summary>
        public LinkTraceRecorder Trace { get; set; }

        /// <summary>The median one-way delay from the robot to the headset over the last 5 s (ms); negative before the clocks sync.</summary>
        public float LagMilliseconds { get { double v = _meter.LagMs; return double.IsNaN(v) ? -1f : (float)v; } }

        /// <summary>RFC 3550 interarrival jitter of the frames (ms).</summary>
        public float JitterMilliseconds => (float)_meter.JitterMs;

        /// <summary>The share of the last 5 s of frames, by sequence number, that never arrived (%).</summary>
        public float LossPercent => (float)(_meter.LossFraction * 100.0);

        /// <summary>
        /// The last round trip measured (ms), 0 before the first. Not ClockSync's own last one: that is the last it accepted, and
        /// it rejects slow ones, so it stays low for a while after the network gets worse.
        /// </summary>
        public float RoundTripMilliseconds => _lastRoundTripTicks * 1000f / _clock.TicksPerSecond;
        private long _lastRoundTripTicks;

        /// <summary>
        /// Seconds since a frame last brought a <i>fresh</i> servo reading (a sensed stamp later than
        /// every earlier one); infinity before the first. Frames keep coming from RobotHost when the
        /// servo board stops answering, but their readings stop advancing: this is how the headset
        /// sees the board go silent (robot/README.md's incident log).
        /// </summary>
        public float SecondsSinceFreshReading =>
            _lastFreshArrivalTicks == long.MinValue ? float.PositiveInfinity : (_clock.NowTicks - _lastFreshArrivalTicks) / (float)_clock.TicksPerSecond;

        /// <summary>
        /// Frames are arriving but no fresh servo reading has for <see cref="BoardSilentSeconds"/>: the
        /// servo board has stopped answering (only a power cycle has ever brought it back). Counted from
        /// the first frame when no reading has ever arrived, so a board that was already silent when the
        /// app started is reported too (2026-10-27: it was not, and the arm sat still with no warning).
        /// </summary>
        public bool BoardSilent =>
            SecondsSinceLastFrame < 1f && _firstFrameArrivalTicks != long.MinValue &&
            (_clock.NowTicks - (_lastFreshArrivalTicks != long.MinValue ? _lastFreshArrivalTicks : _firstFrameArrivalTicks)) / (double)_clock.TicksPerSecond > BoardSilentSeconds;

        public const float BoardSilentSeconds = 3f;

        /// <summary>Seconds since the last frame arrived; infinity before the first.</summary>
        public float SecondsSinceLastFrame =>
            FramesReceived == 0 ? float.PositiveInfinity : (_clock.NowTicks - _lastFrameArrivalTicks) / (float)_clock.TicksPerSecond;

        /// <summary>
        /// The link, with one bank member per entry of <paramref name="presets"/> and
        /// <paramref name="activeLabel"/> drawing (the first enabled preset when no label matches).
        /// <paramref name="readingAgeMotorIds"/> are the motors each preset's <c>ReadingAgeMs</c> are for.
        /// Throws <see cref="ArgumentException"/> for an unknown predictor key or mismatched reading ages.
        /// </summary>
        public JetRoverJointStateLink(ITransport transport, ITimeAuthority clock, in RobotArmProfile profile,
            ClockSyncConfig clockSyncConfig, JointPredictorPresetData[] presets, string activeLabel, double maxHorizonMs,
            float gripperFractionPerRadian, byte[] readingAgeMotorIds, LearnedModelLoader loadModel = null, WorldState world = null,
            string networkForecast = "persistence")
        {
            _transport = transport ?? throw new ArgumentNullException(nameof(transport));
            _clock = clock ?? throw new ArgumentNullException(nameof(clock));
            _side = new JointPortSideChannels(transport, clock, world);
            _meter = new LiveLinkMeter(clock.TicksPerSecond);
            if (presets == null || presets.Length == 0) throw new ArgumentException("no joint predictor presets");
            _profile = profile;
            _clockSync = new ClockSync(clockSyncConfig);
            _keepaliveIntervalTicks = (long)(KeepaliveSeconds * clock.TicksPerSecond);
            _power = new OperatorArmPower(clock.TicksPerSecond);
            if (!string.IsNullOrEmpty(networkForecast) && networkForecast != "absent")
            {
                if (!Registries.NetworkForecasters.TryGetValue(networkForecast, out Func<long, INetworkForecaster> make))
                {
                    throw new ArgumentException(
                        $"no network forecast '{networkForecast}' (absent, {string.Join(", ", Registries.NetworkForecasters.Keys)})");
                }

                _forecaster = make(clock.TicksPerSecond);
            }

            _forecastEffective = new ForecastEffectiveTimes(clock.TicksPerSecond);
            _forecastIntervalTicks = (long)(ForecastIntervalSeconds * clock.TicksPerSecond);

            byte[] gripperIds = GripperIds(profile);
            var corePresets = new JointPredictorPreset[presets.Length];
            var unavailable = new string[presets.Length];
            int active = -1, firstEnabled = -1;
            for (int i = 0; i < presets.Length; i++)
            {
                JointPredictorPresetData p = presets[i] ?? throw new ArgumentException($"preset {i} is null");
                var config = new JointPredictorConfig(
                    maxJoints: MaxJoints, commandHistoryCapacity: 64, maxJointSpeedRadPerSec: p.ModelSpeedRadPerSec,
                    instantMotorIds: new byte[0], maxHorizonTicks: (long)(maxHorizonMs / 1000.0 * clock.TicksPerSecond),
                    ticksPerSecond: clock.TicksPerSecond,
                    // The gripper moves like the other joints, at the servo's speed, in its own units
                    // (a 0..1 fraction): fraction per radian of servo travel.
                    scaledMotorIds: gripperIds, speedScales: Repeat(gripperFractionPerRadian, gripperIds.Length),
                    // How much older than the frame's stamp each motor's reading is (relay-replay*).
                    sensedAgeMotorIds: ReadingAgeIds(p, readingAgeMotorIds), sensedAgeSeconds: ReadingAgeSeconds(p, readingAgeMotorIds),
                    // relay-replay-servo's servo (docs/adr/0021 decision 15); the others ignore it.
                    servoMaxSpeedRadPerSec: p.ServoMaxSpeedRadPerSec, servoLagSeconds: p.ServoLagMs / 1000f,
                    servoPipelineDelaySeconds: p.ServoPipelineDelayMs / 1000f, servoFirstMoveFromMeasured: p.ServoFirstMoveFromMeasured);
                string key = p.Predictor;
                if (key == "learned")
                {
                    // The model is loaded once, here (docs/adr/0025). One that does not load leaves its
                    // preset on the console, off, saying why; it never takes the other predictors down.
                    IInferenceBackend model = null;
                    string error = "no model loader";
                    if (loadModel != null && loadModel(p.Model, out model, out error))
                    {
                        config = config.WithModel(model);
                    }
                    else
                    {
                        unavailable[i] = error;
                        UnityEngine.Debug.LogError($"[twin] preset '{p.Label}': {unavailable[i]}; it is off");
                        key = "hold-last";
                    }
                }

                corePresets[i] = new JointPredictorPreset(p.Label, key, config);
                bool usable = p.Enabled && unavailable[i] == null;
                if (p.Label == activeLabel && unavailable[i] == null) active = i;
                if (usable && firstEnabled < 0) firstEnabled = i;
            }

            if (active < 0) active = firstEnabled >= 0 ? firstEnabled : 0;
            _bank = JointPredictorBank.Create(corePresets, active);
            _descriptions = new string[presets.Length];
            for (int i = 0; i < presets.Length; i++)
            {
                _descriptions[i] = unavailable[i] != null ? "NOT AVAILABLE: " + unavailable[i] : presets[i].Description ?? "";
            }

            for (int i = 0; i < presets.Length; i++)
            {
                if ((!presets[i].Enabled || unavailable[i] != null) && i != active) _bank.TrySetEnabled(i, false);
            }

            _scorer = new LiveJointScorer(_bank, (long)(ScoreWindowSeconds * clock.TicksPerSecond), MaxJoints, gripperIds,
                gripperFractionPerRadian);
        }

        // ---- Park, then relax (docs/adr/0023 decision 5). Every decision is OperatorArmPower's. ----

        private JetRoverMotionMode _mode = JetRoverMotionMode.Off;

        /// <summary>The motion mode the operator message reports; JetRoverOperatorBridge.MotionMode sets it.</summary>
        public JetRoverMotionMode MotionMode => _mode;

        /// <summary>
        /// Sets the mode: <see cref="JetRoverMotionMode.Off"/> asks for a relax (even when it already was
        /// Off), <see cref="JetRoverMotionMode.On"/> a hold first when the robot is relaxed or parking.
        /// </summary>
        public void SetMotionMode(JetRoverMotionMode mode, long now)
        {
            _mode = mode;
            _power.SetMode(ToWire(mode), now);
        }

        /// <summary>False: heartbeats only, never a relax or hold request (the config does not allow commanding the robot).</summary>
        public bool PowerRequestsAllowed
        {
            get => _power.RequestsAllowed;
            set => _power.RequestsAllowed = value;
        }

        /// <summary>Whether joint commands may go now: the mode is On and the robot holds (or does not say).</summary>
        public bool MayCommand(long now) => _power.MayCommand(now);

        /// <summary>True once each time the robot holds again after parking or relaxing.</summary>
        public bool TakeResumedFromRelaxed() => _power.TakeResumed();

        /// <summary>The robot's arm-power state by its latest status.</summary>
        public JetRoverArmPower ArmPower
        {
            get
            {
                switch (_power.RobotState(_clock.NowTicks))
                {
                    case OperatorArmState.Holding: return JetRoverArmPower.Holding;
                    case OperatorArmState.Parking: return JetRoverArmPower.Parking;
                    case OperatorArmState.Relaxed: return JetRoverArmPower.Relaxed;
                    default: return JetRoverArmPower.Unknown;
                }
            }
        }

        /// <summary>What <see cref="BesideRobot"/> asks of a host (docs/adr/0041 section 8).</summary>
        public BesideHost ForBeside(long now)
        {
            var host = new BesideHost
            {
                Synced = IsSynced, SecondsSinceLastFrame = SecondsSinceLastFrame, MayCommand = MayCommand(now), BoardSilent = BoardSilent,
                ArmPower = _power.RobotState(now), ArmPowerReasonText = ArmPowerReasonText, RoundTripSeconds = RoundTripMilliseconds / 1000f,
            };
            if (TryGetMeasured(out JetRoverJointPose p))
            {
                host.ArmMeasured = p.ArmSensed && p.RollSensed;
                (host.BaseYaw, host.Proximal, host.Distal, host.WristPitch, host.WristRoll) = (p.BaseYaw, p.Proximal, p.Distal, p.WristPitch, p.WristRoll);
            }

            return host;
        }

        /// <summary>
        /// Why the last relax was refused or ended back in holding ("the path to the rest pose is not
        /// collision-free", "the park timed out ...", ...); "" when there is nothing to say.
        /// </summary>
        public string ArmPowerReasonText => ArmPowerCodec.Describe(_power.Reason);

        /// <summary>What to say about the arm's power now.</summary>
        public ArmPowerSaying ArmSaying => ArmPowerWords.Of(_power, _clock.NowTicks);

        /// <summary>The largest arm joint's distance from the rest pose, degrees, by the latest status; NaN when unknown.</summary>
        public float ArmPowerRemainingDeg => _power.RemainingDeg;

        /// <summary>A relax or hold request is out and not answered yet.</summary>
        public bool ArmPowerRequestPending => _power.RequestPending;

        /// <summary>Seconds since RobotHost's last arm-power status; infinity before the first (an older RobotHost never sends one).</summary>
        public float SecondsSinceArmPowerStatus => _power.SecondsSinceStatus(_clock.NowTicks);

        internal static OperatorMotionMode ToWire(JetRoverMotionMode mode) =>
            mode == JetRoverMotionMode.On ? OperatorMotionMode.On : mode == JetRoverMotionMode.Paused ? OperatorMotionMode.Paused : OperatorMotionMode.Off;

        // ---- The console's view of the bank (docs/adr/0023): indexes are the presets' order. ----

        public int PredictorCount => _bank.Count;

        public int ActivePredictorIndex => _bank.ActiveIndex;

        public string PredictorLabel(int index) => _bank.LabelAt(index);

        /// <summary>The preset's one-line description from the config ("" when it has none).</summary>
        public string PredictorDescription(int index) => _descriptions[index];

        public bool IsPredictorEnabled(int index) => _bank.IsEnabled(index);

        /// <summary>Enabled, but has not seen a reading since it was turned on.</summary>
        public bool IsPredictorWarmingUp(int index) => _bank.IsEnabled(index) && !_bank.HasState(index);

        /// <summary>Draws the twin with preset <paramref name="index"/>; false when it is off.</summary>
        public bool TrySelectPredictor(int index) => _bank.TrySetActive(index);

        /// <summary>Turns a preset on (it starts from nothing) or off; false for the drawing one being turned off.</summary>
        public bool TrySetPredictorEnabled(int index, bool enabled) => _bank.TrySetEnabled(index, enabled);

        public bool TryGetPredictorStats(int index, out JetRoverPredictorStats stats)
        {
            stats = default;
            if (!_scorer.TryGetStats(index, out LiveJointStats s)) return false;
            stats = new JetRoverPredictorStats(s.HasData, s.Readings, s.ErrorP50Deg, s.ErrorP95Deg, s.CorrectionP95Deg,
                s.JitterP95Deg, s.GripperErrorP95ServoDeg);
            return true;
        }

        private static byte[] ReadingAgeIds(JointPredictorPresetData p, byte[] ids) =>
            p.ReadingAgeMs == null || p.ReadingAgeMs.Length == 0 ? new byte[0] : CheckedIds(p, ids);

        private static byte[] CheckedIds(JointPredictorPresetData p, byte[] ids)
        {
            if (ids == null || ids.Length != p.ReadingAgeMs.Length)
            {
                throw new ArgumentException($"preset '{p.Label}': {p.ReadingAgeMs.Length} reading ages for {(ids == null ? 0 : ids.Length)} motor ids");
            }

            return ids;
        }

        private static float[] ReadingAgeSeconds(JointPredictorPresetData p, byte[] ids)
        {
            if (p.ReadingAgeMs == null || p.ReadingAgeMs.Length == 0) return new float[0];
            CheckedIds(p, ids);
            var seconds = new float[p.ReadingAgeMs.Length];
            for (int i = 0; i < seconds.Length; i++) seconds[i] = p.ReadingAgeMs[i] / 1000f;
            return seconds;
        }

        /// <summary>
        /// The training course's state, for the robot's recording (docs/adr/0024 decision 7): sent at the
        /// next <see cref="Tick"/> when its label changed, and once a second. Nothing is sent before the
        /// first call, so a headset that never runs the course sends nothing new.
        /// </summary>
        internal void SetHeadsetConditions(in HeadsetConditions conditions)
        {
            if (!_headset.Equals(conditions))
            {
                _headsetChanged = true;
                // The trace marks where the headset's own disturbance was on: those frames are not the real network.
                if (_headset.LagMs != conditions.LagMs || _headset.JitterMs != conditions.JitterMs || _headset.LossPercent != conditions.LossPercent ||
                    _headset.AddedDelayMs != conditions.AddedDelayMs)
                {
                    Trace?.Conditions(conditions.LagMs, conditions.JitterMs, conditions.LossPercent, conditions.AddedDelayMs, _clock.NowTicks);
                }
            }

            _headset = conditions;
        }

        internal void SetTraining(in TrainingState state)
        {
            if (!_hasTraining || !_training.SameLabel(state)) _trainingChanged = true;
            _training = state;
            _hasTraining = true;
        }

        /// <summary>
        /// Sends the operator message now, <paramref name="copies"/> times, instead of waiting for the next
        /// <see cref="Tick"/>: for a mode change that must leave before the app is suspended (the headset
        /// taken off), when nothing will be there to repeat it. Nothing is sent if no message is due.
        /// </summary>
        internal void FlushOperatorMessage(long now, int copies)
        {
            if (_power.TryTakeMessage(now, out ArmPowerRequest request, out uint sequence) &&
                ArmPowerCodec.TryEncodeRequest(OperatorClientKind.Headset, ToWire(_mode), request, sequence, now, _powerBuffer, out int powerBytes))
            {
                for (int i = 0; i < copies; i++) _transport.Send(_powerBuffer.AsSpan(0, powerBytes), now);
            }
        }

        // The world and scenario recording, as the FR3's link has them (docs/adr/0034 decision 7): Core's shared side channels.
        private readonly JointPortSideChannels _side;

        /// <summary>The world and RECORD's datagrams on this link (Core's <see cref="JointPortSideChannels"/>).</summary>
        public JointPortSideChannels Side => _side;

        /// <summary>Sends a keepalive when one is due, and takes in every frame that has arrived.</summary>
        public void Tick(long now)
        {
            _meter.Trim(now);
            if (_lastKeepaliveTicks == long.MinValue || now - _lastKeepaliveTicks >= _keepaliveIntervalTicks)
            {
                if (JointStateCodec.TryEncodeSubscribe(now, _clock.TicksPerSecond, _buffer, out int written))
                {
                    _transport.Send(_buffer.AsSpan(0, written), now);
                }

                _lastKeepaliveTicks = now;
            }

            // The operator message: a heartbeat once a second, or a relax or hold request while one is
            // unanswered (docs/adr/0018 §9).
            if (_power.TryTakeMessage(now, out ArmPowerRequest request, out uint sequence) &&
                ArmPowerCodec.TryEncodeRequest(OperatorClientKind.Headset, ToWire(_mode), request, sequence, now, _powerBuffer, out int powerBytes))
            {
                _transport.Send(_powerBuffer.AsSpan(0, powerBytes), now);
            }

            // The headset's disturbance and added delay (docs/adr/0023 amendment): at every change and
            // once a second, off included, so the robot's recording says which sessions are clean.
            if ((_headsetChanged || now - _lastHeadsetSentTicks >= _clock.TicksPerSecond) &&
                HeadsetConditionsCodec.TryEncode(_headset, ++_headsetSequence, now, _headsetBuffer, out int headsetBytes))
            {
                _transport.Send(_headsetBuffer.AsSpan(0, headsetBytes), now);
                _headsetChanged = false;
                _lastHeadsetSentTicks = now;
            }

            // The training course (docs/adr/0024): state, at every change of its label and once a second.
            if (_hasTraining && (_trainingChanged || now - _lastTrainingSentTicks >= _clock.TicksPerSecond) &&
                TrainingTaskCodec.TryEncode(_training, ++_trainingSequence, now, _trainingBuffer, out int trainingBytes))
            {
                _transport.Send(_trainingBuffer.AsSpan(0, trainingBytes), now);
                _trainingChanged = false;
                _lastTrainingSentTicks = now;
            }

            _side.SendDue(now);

            while (_transport.TryReceive(now, _buffer, out int count, out long arrival))
            {
                if (_side.TryHandle(_buffer.AsSpan(0, count), arrival, _addedDelayMs)) continue;

                if (ArmPowerCodec.TryDecodeStatus(_buffer.AsSpan(0, count), out ArmPowerState powerState, out ArmPowerReason powerReason,
                        out uint echoSequence, out _, out _, out float remainingDeg))
                {
                    _power.OnStatus(powerState, powerReason, echoSequence, remainingDeg, arrival);
                    continue;
                }

                if (!JointStateCodec.TryDecode(_buffer.AsSpan(0, count), out uint frameSequence, out long robotSend, out long sensed,
                        out long echoOperator, out long echoRobotRecv, out long robotTps, _received, out int jointCount))
                {
                    continue;
                }

                FramesReceived++;
                long sendOnOperator = IsSynced ? _clockSync.ToOperatorTicks(robotSend, robotTps, _clock.TicksPerSecond) : long.MinValue;
                _meter.OnFrame(frameSequence, robotSend, robotTps, arrival, sendOnOperator);
                Trace?.Frame(frameSequence, robotSend, robotTps, arrival, sendOnOperator, sensed);
                _lastFrameArrivalTicks = arrival;
                if (_firstFrameArrivalTicks == long.MinValue) _firstFrameArrivalTicks = arrival;

                // ClockSync sees the real arrival: an added delay must not bias the clock offset.
                if (echoOperator != _lastEchoOperatorTicks)
                {
                    _lastEchoOperatorTicks = echoOperator;
                    _clockSync.AddRoundTrip(echoOperator, _clock.TicksPerSecond, echoRobotRecv, robotSend, robotTps, arrival);
                    long rtt = ClockSync.RoundTripTicks(echoOperator, _clock.TicksPerSecond, echoRobotRecv, robotSend, robotTps, arrival);
                    if (rtt >= 0) _lastRoundTripTicks = rtt;
                    Trace?.RoundTrip(echoOperator, echoRobotRecv, robotSend, robotTps, arrival);
                    if (_forecaster != null)
                    {
                        // Every round trip offered, accepted or not, with this frame's delay by the clock after it (views.py).
                        ClockSyncDiagnostics sync = _clockSync.Diagnostics;
                        long down = sync.IsSynced ? arrival - _clockSync.ToOperatorTicks(robotSend, robotTps, _clock.TicksPerSecond) : -1;
                        _forecaster.ObserveRoundTrip(arrival, rtt, down, sync.OffsetUncertaintyTicks, sync.MinRttTicks, sync.IsSynced);
                    }
                }

                if (_forecaster != null)
                {
                    long sendEstimate = IsSynced ? _clockSync.ToOperatorTicks(robotSend, robotTps, _clock.TicksPerSecond) : -1;
                    _forecaster.ObserveFrame(arrival, sendEstimate, Unwrap(frameSequence));
                }

                // A reading newer than any before: the servo board is answering. A stamp more than 10 s
                // older is a restarted robot clock, not a stale reading.
                if (sensed != 0 && (sensed > _lastSensedRobotTicks || sensed < _lastSensedRobotTicks - 10 * robotTps))
                {
                    _lastSensedRobotTicks = sensed;
                    _lastFreshArrivalTicks = arrival;
                }

                // No feedback yet means the values are beliefs from the moment of sending.
                long robotTime = sensed != 0 ? sensed : robotSend;
                long sensedOperator = IsSynced ? _clockSync.ToOperatorTicks(robotTime, robotTps, _clock.TicksPerSecond) : long.MinValue;
                Enqueue(arrival + AddedDelayTicks, sensedOperator, jointCount);
            }

            // The network forecast, every 100 ms, from what arrived so far; the learned preset takes it.
            if (_forecaster != null && (_lastForecastTicks == long.MinValue || now - _lastForecastTicks >= _forecastIntervalTicks))
            {
                _forecaster.Issue(now, _forecast);
                _bank.ObserveForecast(_forecast);
                _hasForecast = true;
                _lastForecastTicks = now;
            }

            // Frames become the measurement, and reach the predictor, once their added delay is over.
            while (_queueSize > 0 && _queueRelease[_queueHead] <= now)
            {
                int slot = _queueHead;
                int count = _queueCounts[slot];
                Array.Copy(_queueJoints, slot * MaxJoints, _measured, 0, count);
                _measuredCount = count;
                if (_queueSensed[slot] != long.MinValue)
                {
                    // Scored first (each preset's prediction for this reading's time), then observed.
                    _scorer.ObserveState(_queueSensed[slot], now, _measured.AsSpan(0, _measuredCount));
                }

                _queueHead = (_queueHead + 1) % QueueCapacity;
                _queueSize--;
            }

            // World frames too, on the same release clock.
            _side.Release(now);

            // Once per frame: the jitter of each preset's prediction for now.
            _scorer.OnDisplayTick(now, now);
        }

        private const int QueueCapacity = 128;
        private readonly long[] _queueRelease = new long[QueueCapacity];
        private readonly long[] _queueSensed = new long[QueueCapacity];
        private readonly int[] _queueCounts = new int[QueueCapacity];
        private readonly JointSample[] _queueJoints = new JointSample[QueueCapacity * MaxJoints];
        private int _queueHead, _queueSize;

        private void Enqueue(long releaseTicks, long sensedOperatorTicks, int jointCount)
        {
            if (_queueSize == QueueCapacity)
            {
                // Full (an added delay longer than 2.5 s at 50 Hz): drop the oldest.
                _queueHead = (_queueHead + 1) % QueueCapacity;
                _queueSize--;
            }

            int slot = (_queueHead + _queueSize) % QueueCapacity;
            _queueRelease[slot] = releaseTicks;
            _queueSensed[slot] = sensedOperatorTicks;
            _queueCounts[slot] = jointCount;
            Array.Copy(_received, 0, _queueJoints, slot * MaxJoints, jointCount);
            _queueSize++;
        }

        private double _addedDelayMs;

        /// <summary>
        /// An artificial delay on the robot's state reports (ms), for seeing the prediction work on a
        /// fast LAN: frames are held back this long before they become the measured arm and reach the
        /// predictor, as if the downlink were that slow. Commands are not delayed, and clock sync
        /// sees the real arrival. 0 (the default) adds nothing. Anything recorded with a delay set is
        /// not a real-network measurement.
        /// </summary>
        public double AddedDelayMs
        {
            get => _addedDelayMs;
            set => _addedDelayMs = double.IsNaN(value) ? 0 : Math.Max(0, Math.Min(2000, value));
        }

        private long AddedDelayTicks => (long)(_addedDelayMs / 1000.0 * _clock.TicksPerSecond);

        /// <summary>A joint command was just sent; the predictor replays it from when it reaches the robot.</summary>
        public void OnJointCommandSent(long sendTicks, ReadOnlySpan<JointTarget> targets)
        {
            int n = Math.Min(targets.Length, MaxJoints);
            float speed = 0f;
            for (int i = 0; i < n; i++)
            {
                _command[i] = new JointSample(targets[i].MotorId, targets[i].Angle, sensed: false);
                if (targets[i].Speed > speed) speed = targets[i].Speed;
            }

            long uplink = IsSynced ? _clockSync.Diagnostics.OffsetUncertaintyTicks : 0;
            if (_forecaster == null)
            {
                _bank.ObserveCommand(sendTicks + uplink, _command.AsSpan(0, n), speed);
                return;
            }

            // A preset that takes the forecast gets the command when the forecast says it arrives (docs/adr/0035 N3).
            long forecastEffective = _forecastEffective.Next(sendTicks, sendTicks + uplink, _hasForecast ? _forecast : null);
            _bank.ObserveCommand(sendTicks + uplink, forecastEffective, _command.AsSpan(0, n), speed);
        }

        /// <summary>The frame sequence, unwrapped across its 32 bits (forecast.py's frame index).</summary>
        private long Unwrap(uint sequence)
        {
            if (_hasSequence) _sequenceUnwrapped += unchecked((int)(sequence - _lastSequence));
            else _sequenceUnwrapped = sequence;
            _hasSequence = true;
            _lastSequence = sequence;
            return _sequenceUnwrapped;
        }

        /// <summary>The newest measured joints, as received.</summary>
        public bool TryGetMeasured(out JetRoverJointPose pose)
        {
            pose = default;
            if (_measuredCount == 0) return false;
            pose = ToPose(_measured, _measuredCount);
            return true;
        }

        /// <summary>The drawing preset's estimate for <paramref name="targetTicks"/> (operator clock).</summary>
        public bool TryGetPredicted(long targetTicks, out JetRoverJointPose pose)
        {
            pose = default;
            if (!_bank.TryPredict(targetTicks, _predicted, out int count) || count == 0) return false;
            pose = ToPose(_predicted, count);
            return true;
        }

        private JetRoverJointPose ToPose(JointSample[] joints, int count)
        {
            float yaw = 0f, proximal = 0f, distal = 0f, pitch = 0f, roll = 0f, gripper = 0f;
            bool sensed = true, rollSensed = false, gripperSensed = false;
            for (int i = 0; i < count; i++)
            {
                int index = IndexOf(joints[i].MotorId);
                if (index < 0) continue;
                JointHardwareSpec spec = _profile.Joints[index];
                float v = joints[i].Value;
                switch (spec.Role)
                {
                    case JointRole.BaseYaw: yaw = v; sensed &= joints[i].Sensed; break;
                    case JointRole.Proximal: proximal = v; sensed &= joints[i].Sensed; break;
                    case JointRole.Distal: distal = v; sensed &= joints[i].Sensed; break;
                    case JointRole.Wrist: if (spec.WristIndex == 0) { pitch = v; sensed &= joints[i].Sensed; } break;
                    case JointRole.GripperRotate: roll = v; rollSensed = joints[i].Sensed; break;
                    case JointRole.GripperMain: gripper = v; gripperSensed = joints[i].Sensed; break;
                }
            }

            return new JetRoverJointPose(yaw, proximal, distal, pitch, roll, gripper, sensed, rollSensed, gripperSensed);
        }

        private int IndexOf(byte motorId)
        {
            for (int i = 0; i < _profile.Joints.Length; i++)
            {
                if (_profile.Joints[i].MotorId == motorId) return i;
            }

            return -1;
        }

        private static float[] Repeat(float value, int count)
        {
            var values = new float[count];
            for (int i = 0; i < count; i++) values[i] = value;
            return values;
        }

        private static byte[] GripperIds(in RobotArmProfile profile)
        {
            int n = 0;
            foreach (JointHardwareSpec j in profile.Joints) if (j.Role == JointRole.GripperMain) n++;
            var ids = new byte[n];
            n = 0;
            foreach (JointHardwareSpec j in profile.Joints) if (j.Role == JointRole.GripperMain) ids[n++] = j.MotorId;
            return ids;
        }
    }
}
