using System;
using System.IO;
using System.Net;
using System.Runtime.InteropServices;
using System.Threading;
using Teleop.Core.Pipeline;
using Teleop.Core.Transport;
using Teleop.RobotArm.Types;
using Teleop.Core.Types;
using Teleop.RobotArm.Wire;
using Teleop.RobotHost.Gate;
using Teleop.RobotHost.Net;
using Teleop.RobotHost.Plant;
using Teleop.RobotHost.Recon;
using Teleop.RobotHost.Power;
using Teleop.RobotHost.Recording;
using Teleop.RobotHost.Relay;
using Teleop.RobotHost.Time;
using Teleop.RobotHost.ArmServer;
using Teleop.RobotHost.Live;
using Teleop.RobotHost.World;
using Teleop.RobotArm.World;

namespace Teleop.RobotHost
{
    /// <summary>
    /// The robot-side host process (docs/adr/0007-jetrover-plant-and-robot-host.md): the actual
    /// <see cref="RobotEndpoint"/> (Core, unmodified) end of a real <see cref="UdpTransport"/>
    /// link, driving a real <see cref="GenericArmPlant"/> through a local relay to the robot's
    /// ROS 2 node. Runs forever, unattended -- unlike <c>Teleop.Eval</c>, which is a CLI that
    /// runs once and exits (root CLAUDE.md invariant 10's exit-code contract), this is a
    /// long-running server, which is why it is its own project rather than a new
    /// <c>Teleop.Eval</c> verb.
    /// </summary>
    internal static class Program
    {
        private const int MaxDatagramBytes = 128;

        /// <summary>
        /// Separate size budget for the joint-angle listener, distinct from the Cartesian path's
        /// own <see cref="MaxDatagramBytes"/> -- each <see cref="UdpTransport"/> owns its own
        /// fixed receive buffer (docs/adr/0011-generic-robot-arm-profiles.md). The joint port's one
        /// constant, 256 bytes since the FR3 Duo (docs/adr/0026 decision 6).
        /// </summary>
        private const int MaxJointDatagramBytes = JointDatagram.MaxBytes;

        private static int Main(string[] args)
        {
            if (args.Length == 1 && args[0] == "--clock-echo")
            {
                return ClockEcho();
            }

            // Offline: recorded takes' joint commands through the plant (docs/adr/0020 amendment 2026-11-24). Moves nothing.
            if (args.Length >= 1 && args[0] == "--replay-commands")
            {
                return CommandReplayCli.Run(args);
            }

            // A serial-chain profile (the FR3 Duo, docs/adr/0026) runs its own host loop (docs/adr/0027 decision 5);
            // everything below is the JetRover's.
            int profileFlag = Array.IndexOf(args, "--profile-path");
            if (profileFlag >= 0 && profileFlag + 1 < args.Length && File.Exists(args[profileFlag + 1]) &&
                SerialChainProfileJson.IsSerialChain(args[profileFlag + 1]))
            {
                return SerialChainHost.Run(args);
            }

            RobotHostArgs? parsed = RobotHostArgs.TryParse(args, out string? error);
            if (parsed is null)
            {
                Console.Error.WriteLine(error);
                Console.Error.WriteLine(RobotHostArgs.Usage);
                return 1;
            }

            RobotHostArgs a = parsed.Value;

            try
            {
                return Run(a);
            }
            catch (ScanWorldException e)
            {
                Console.Error.WriteLine($"[world] {e.Message}");
                return 1;
            }
        }

        private static int Run(RobotHostArgs a)
        {
            var clock = new MonotonicClock();
            IPEndPoint? remoteEndPoint = a.RemoteHost != null
                ? new IPEndPoint(a.RemoteHost, a.RemotePort!.Value)
                : null;
            var transport = new UdpTransport(
                a.LocalPort, remoteEndPoint, MaxDatagramBytes, clock, replyToSender: a.ReplyToSender);

            using var relay = new UdsRelayClient(a.LocalRelaySocketPath, a.RelaySocketPath);

            // Recording (docs/adr/0021): robothost.jlog into the session directory the control file
            // names, while it exists. Off without --record-control; costs nothing while no session is open.
            // With --auto-record, RobotHost also opens sessions itself while it is commanded (docs/adr/0023).
            using var recorder = a.RecordControlPath != null
                ? new SessionRecorder(a.RecordControlPath, clock.TicksPerSecond, auto: a.AutoRecord)
                : null;
            // What this session's file already says about the subscriber, the sender and the uplink.
            var sessionState = recorder != null ? new SessionStateLines(recorder.Record) : null;
            IRelayClient plantRelay = recorder != null ? new RecordingRelayClient(relay, recorder, clock) : relay;

            // a.ProfilePath omitted falls back to RobotArmProfile.JetRoverMeasuredDefault, the
            // exact configuration this codebase has always run -- see RobotHostArgs.ProfilePath's
            // own doc comment.
            RobotArmProfile profile = a.ProfilePath != null
                ? RobotArmProfileJson.Load(a.ProfilePath)
                : RobotArmProfile.JetRoverMeasuredDefault;

            // A scanned table as the world (docs/adr/0041): refused before the arm is driven when it cannot be one.
            ScanWorldFile? scanWorld = a.ScanPath != null ? ScanWorldFile.Load(a.ScanPath, profile.Name) : null;
            scanWorld?.RequireOffered(a.ReconDir!);

            var defaults = GenericArmPlantConfig.Default;
            var plantConfig = new GenericArmPlantConfig(
                profile: profile,
                pulsePerRadian: defaults.PulsePerRadian,
                pulsesPerSecond: a.PulsesPerSecond ?? defaults.PulsesPerSecond,
                stepSizePulses: defaults.StepSizePulses,
                maxDirectionMagnitude: a.MaxDirectionMagnitude ?? defaults.MaxDirectionMagnitude,
                zeroPulse: defaults.ZeroPulse,
                minPulse: defaults.MinPulse,
                maxPulse: defaults.MaxPulse,
                gripperOpenPulse: defaults.GripperOpenPulse,
                gripperClosedPulse: defaults.GripperClosedPulse);
            // The headset sends its IK's joint angles and, for timing, the Cartesian target; only the
            // joint angles move the arm while they arrive (docs/adr/0020).
            var plant = new GenericArmPlant(plantConfig, plantRelay) { JointPrecedenceTicks = clock.TicksPerSecond / 2, OnHostCheckFail = a.HostCheckOnFail };
            // What a joint command that fails the collision check gets (docs/adr/0020 amendment 2026-11-24), said once at start.
            Console.WriteLine(profile.Collision == null
                ? "[plant] no collision model: joint commands are not collision-checked"
                : a.HostCheckOnFail == HostCheckOnFail.Clamp
                    ? "[plant] collision check: from the measured pose; a command that fails is clamped to the farthest point toward it " +
                      "that passes (--host-check-onfail clamp, the default), held only when none does"
                    : "[plant] collision check: from the measured pose; a command that fails is refused and the arm holds (--host-check-onfail refuse)");

            // The optional command gate (docs/adr/0038 N): off without --command-gate, and then the plant asks nothing.
            CommandGate? commandGate = null;
            if (a.CommandGate != null)
            {
                if (!CommandGate.TryCreateCheck(a.CommandGate, profile, a.CommandGateDeadlineMs, clock, out ICommandCheck? check, out string? gateError))
                {
                    Console.Error.WriteLine($"[gate] {gateError}");
                    return 2;
                }

                commandGate = new CommandGate(check!, a.CommandGate, a.CommandGateDeadlineMs, a.CommandGateFailClosed, clock,
                    line => { if (recorder != null && recorder.IsActive) recorder.Record(line); });
                plant.CommandGate = commandGate.ShouldHold;
                Console.WriteLine($"[gate] ON: every joint command is put to '{a.CommandGate}' first, {a.CommandGateDeadlineMs} ms deadline, " +
                    $"fail-{(a.CommandGateFailClosed ? "closed (no answer holds)" : "open (no answer lets it through)")}" +
                    (a.CommandGateOnRealRobot ? "; ON THE REAL ROBOT (--command-gate-on-real-robot)" : ""));
            }

            var endpoint = new RobotEndpoint(
                plant,
                new RawPoseCodec(),
                new RobotStateFrameCodec(),
                uplinkTransport: transport,
                downlinkTransport: transport,
                robotClock: clock);

            // Optional second listener for pre-computed joint-angle commands
            // (docs/adr/0009-jetrover-operator-side-inverse-kinematics.md) -- not a RobotEndpoint,
            // since that class is hardwired to one ICommandCodec/CommandFrame shape. Uplink-only:
            // it never replies, since a caller sending these already gets robot state feedback
            // through its own separate Cartesian connection above. Shares the same plant instance,
            // so GenericArmPlant.CommandJointAngles's calls interleave with Command's on the one
            // belief/staleness tracker -- see the ADR's documented limitation about running both
            // paths against the same robot process at the same time.
            using var jointTransport = a.JointLocalPort.HasValue
                // Uplink-only, so it never sends; reply-to-sender mode just lets it run without a
                // configured peer.
                ? new UdpTransport(a.JointLocalPort.Value, remoteEndPoint, MaxJointDatagramBytes, clock, replyToSender: true)
                : null;
            byte[]? jointRecvBuffer = jointTransport != null ? new byte[MaxJointDatagramBytes] : null;
            // A physically impaired uplink for recorded sessions (docs/adr/0021): off unless the uplink
            // control file names a profile. Receive side only, so frames to the headset are untouched.
            var uplink = jointTransport != null ? new UplinkImpairedReceiver(jointTransport, clock.TicksPerSecond, MaxJointDatagramBytes, a.UplinkTracesRoot) : null;
            string? uplinkRequest = null;
            long nextUplinkPollTicks = long.MinValue;
            // A schedule in the control file (docs/adr/0021 decision 13): switched here, on time,
            // rather than by whoever edits the file.
            UplinkSchedule? uplinkSchedule = null;
            long uplinkScheduleStart = 0;
            int uplinkScheduleIndex = -1;
            ulong uplinkSeedNow = 0;
            JointTarget[]? jointTargetsBuffer = jointTransport != null
                ? new JointTarget[JointCommandCodec.MaxJointsPerMessage]
                : null;
            // "Park, then relax" (docs/adr/0023 decision 5): the headset's arm-power requests on the joint
            // port. While the arm parks or is relaxed, no operator command (joint or Cartesian) reaches it.
            ArmPowerController? power = null;
            if (jointTransport != null)
            {
                try
                {
                    power = new ArmPowerController(profile, a.ArmPower, clock.TicksPerSecond,
                        new PlantArmPowerPort(plant, profile, plantRelay, jointTransport, recorder, Console.WriteLine));
                }
                catch (ArgumentException e)
                {
                    Console.Error.WriteLine($"[power] {e.Message}");
                    return 1;
                }

                ArmPowerController gate = power;
                plant.CartesianGate = () => gate.AcceptOperatorCommand(clock.NowTicks);
            }

            int loggedIgnored = 0;
            long lastIgnoredLogTicks = LogThrottle.Never;
            // The latest operator message's sender, client kind and mode (docs/adr/0018 §9).
            string? operatorText = null, operatorKind = null, operatorMode = null;
            long lastOperatorTicks = long.MinValue;
            TrainingState? lastTraining = null;
            HeadsetConditions? lastHeadset = null;
            long lastHeadsetTicks = long.MinValue;
            long lastTrainingTicks = long.MinValue;
            // A scripted take's events (docs/adr/0036 amendment 5): the tool sends each a few times; one record per sequence.
            uint? lastScriptEvent = null;
            // A mixed take's planned moves and replay group (docs/adr/0038 decisions 1 and 2): likewise, one record per sequence.
            uint? lastScriptMove = null, lastReplay = null;

            // The joint-state downlink (docs/adr/0018): streams to whoever last sent a keepalive on
            // this same port, at 50 Hz, whether or not commands are arriving.
            var jointStreamer = new JointStateStreamer(clock.TicksPerSecond);
            byte[] jointStateBuffer = new byte[MaxJointDatagramBytes];
            Func<JointSample[], int> readJoints = buffer => plant.ReadJointState(buffer);
            bool loggedSubscriber = false;
            JointSample[] recordedJoints = new JointSample[JointStateCodec.MaxJointsPerMessage];
            JointSample[] liveJoints = new JointSample[JointStateCodec.MaxJointsPerMessage];
            long liveArmTicks = 0;
            EndPoint? currentSubscriber = null;
            string? currentSubscriberText = null;
            bool subscriberLapsed = false;
            string? jointCommanderText = null;
            long lastJointCommandTicks = long.MinValue;

            // Recording whenever the robot is commanded (docs/adr/0023 decision 4).
            AutoSessionRecorder? auto = jointTransport == null ? null : HostRecording.StartAuto(a.AutoRecord, recorder, clock.TicksPerSecond,
                () => uplinkSchedule != null
                    ? new UplinkCondition(uplink!.Profile, uplinkSchedule.Seed, uplinkSchedule.Spec)
                    : new UplinkCondition(uplink!.Profile, uplinkSeedNow),
                Console.WriteLine);

            // A world beside the arm (docs/adr/0034 decision 7, J4): the scene file, which the Isaac bridge runs too, served on
            // its world socket over the arm-server wire's world messages. RobotHost decides where objects go (WorldHost).
            WorldHost? world = null;
            // The live scan's reports, by which a scanned table is corrected (docs/adr/0041 section 9): off without --live-reports.
            LiveSceneHost? live = null;
            ArmServerClient? worldServer = null;
            if ((a.ScenePath != null || scanWorld != null) && jointTransport != null)
            {
                string worldPath = scanWorld?.Path ?? a.ScenePath!;
                byte[] sceneSha = scanWorld?.Sha256 ?? Array.Empty<byte>();
                WorldScene scene = scanWorld?.Scene ?? HostRecording.LoadScene(worldPath, profile.Name, out sceneSha);
                ulong sceneSeed = scanWorld != null ? 0 : a.SceneSeed ?? unchecked((ulong)DateTime.UtcNow.Ticks);
                HostRecording.NoteScene(a.AutoRecord, worldPath, scene, sceneSeed);

                worldServer = new ArmServerClient(new UdsArmServerLink(a.WorldSocketPath!, a.LocalWorldSocketPath!), ReadOnlySpan<byte>.Empty, clock.TicksPerSecond);
                if (!worldServer.Connect(() => clock.NowTicks, profile.Name, a.WorldTimeoutSeconds, ms => Thread.Sleep(ms), out string why, requireState: false))
                {
                    if (scanWorld != null) throw new ScanWorldException($"{a.WorldSocketPath}: {why}: start the Isaac bridge first, with --scan {worldPath}");
                    throw new InvalidOperationException($"[world] {a.WorldSocketPath}: {why}");
                }

                if (scanWorld != null)
                {
                    // WORLD_INFO follows the welcome in its own datagram.
                    for (int waited = 0; waited < 2000 && !worldServer.HasWorld; waited += 5)
                    {
                        Thread.Sleep(5);
                        worldServer.Poll(clock.NowTicks);
                    }

                    scanWorld.RequireSimulated(worldServer.HasWorld, worldServer.SceneSha256);
                }

                world = new WorldHost(scene, sceneSha, worldServer, clock.TicksPerSecond, sceneSeed,
                    line => { if (recorder != null && recorder.IsActive) recorder.Record(line); }, Console.WriteLine);
                // The arm's contacts with the objects, when the world server reports them (the Isaac JetRover bridge, docs/adr/0036
                // amendment 1): recorded as WC, as the serial-chain host does, the safety label's source.
                worldServer.ContactsSink = (sensed, contacts) =>
                {
                    if (recorder != null && recorder.IsActive) recorder.Record(SessionLines.WorldContacts(clock.NowTicks, sensed, contacts.Span));
                    live?.OnContacts(sensed, contacts.Span);
                };
                Console.WriteLine(scanWorld != null
                    ? $"[world] scan '{scene.Name}' ({worldPath}, sha256 {ScanWorldFile.Short(sceneSha)}): {scene.Objects.Length} movable things, simulated in {worldServer.Description}"
                    : $"[world] scene '{scene.Name}' ({worldPath}): {scene.Objects.Length} objects, layouts from seed {sceneSeed}, placed in {worldServer.Description}");
                if (a.LiveReports != null && scanWorld != null)
                {
                    live = LiveSceneHost.Start(a, world, scanWorld, worldServer, () => clock.NowTicks, clock.TicksPerSecond,
                        (file, line) => { if (recorder != null && recorder.IsActive) recorder.RecordBeside(file, line); }, Console.WriteLine,
                        () => recorder != null && recorder.IsActive ? recorder.Directory : null);
                }
            }

            // The simulated arm goes where the robot's is while no headset commands it.
            RobotFollower? follower = null;
            if (live != null && a.FollowRobot)
            {
                follower = PlantFollowPort.Follow(profile, new PlantFollowPort(plant, power, recorder, Console.WriteLine), clock.TicksPerSecond);
                live.Follower = follower;
                RobotFollower heard = follower;
                Func<bool>? before = plant.CartesianGate;
                plant.CartesianGate = () =>
                {
                    heard.HeardHeadset(clock.NowTicks);
                    return before == null || before();
                };
                Console.WriteLine("[follow] on: while no headset commands the simulated arm, it goes where the robot's arm is");
            }

            // Takes of named scenarios from the headset's RECORD button (docs/adr/0033).
            ScenarioRecorder? scenarios = HostRecording.StartScenarios(a.ScenariosRoot, a.ScenarioStartFreeGigabytes, a.ScenarioStopFreeGigabytes, recorder, auto, clock.TicksPerSecond,
                () => new UplinkCondition(uplink!.Profile, uplinkSeedNow), Console.WriteLine);

            // Scene scans to the headset, its re-scan requests, and the pipeline's status (docs/recon-scan-delivery.md): off without --recon-dir.
            using ReconHost? recon = a.ReconDir != null && jointTransport != null ? StartRecon(a, clock) : null;
            if (live != null && (recon == null || !recon.ServeFurther(live.FileOf)))
            {
                Console.WriteLine("[live] no scan server (--recon-dir): the headset cannot get the shapes of new things and draws none");
            }

            // The read-only joint-state observer (docs/adr/0018 amendment 2026-12-16): its own port, never the joint port's stream.
            using JointObserverPort? observer = a.JointObserverPort.HasValue && jointTransport != null
                ? new JointObserverPort(a.JointObserverPort.Value, clock.TicksPerSecond, Console.WriteLine)
                : null;
            if (observer != null) Console.WriteLine($"[observer] joint state at up to {JointObserverCodec.MaxRateHz} Hz to one observer on UDP :{observer.Port}");

            long sideSendTicks = 0;
            // Since when the arm has been still (robothost.json's arm block): only with a recon folder.
            ArmIdleTracker? armIdle = recon != null ? new ArmIdleTracker(clock.TicksPerSecond) : null;
            JointSample[] armIdleJoints = new JointSample[JointStateCodec.MaxJointsPerMessage];
            long[] armIdleTicks = new long[JointStateCodec.MaxJointsPerMessage];
            Action<byte[], int> sendSide = (buffer, bytes) => jointTransport!.Send(buffer.AsSpan(0, bytes), sideSendTicks);

            // The start of every session's file: the state it would otherwise only learn on a change.
            void StartSessionState(long now)
            {
                sessionState!.Reset();
                // The collision check's policy (docs/adr/0020 amendment 2026-11-24), in every session: one without it refused.
                recorder!.Record(SessionLines.HostCheck(now, plant.OnHostCheckFail));
                if (commandGate != null) recorder!.Record(commandGate.ConfigLine(now));
                if (follower != null) recorder!.Record(SessionLines.ArmDriver(now, follower.Driver, default));
                if (currentSubscriberText != null && jointStreamer.IsSubscribed(now)) sessionState.Subscriber(now, currentSubscriberText);
                if (jointCommanderText != null && lastJointCommandTicks != long.MinValue && now - lastJointCommandTicks <= 3 * clock.TicksPerSecond)
                {
                    sessionState.Sender(now, jointCommanderText);
                }

                sessionState.Uplink(now, uplink?.Profile ?? "none", uplinkSeedNow);
                if (operatorText != null && now - lastOperatorTicks <= 3 * clock.TicksPerSecond)
                {
                    sessionState.Operator(now, operatorKind!, operatorMode!, operatorText);
                }

                if (lastTraining.HasValue && now - lastTrainingTicks <= 3 * clock.TicksPerSecond)
                {
                    sessionState.Training(now, lastTraining.Value);
                }

                if (lastHeadset.HasValue && now - lastHeadsetTicks <= 3 * clock.TicksPerSecond)
                {
                    sessionState.Headset(now, lastHeadset.Value);
                }

                // The world in force (WL, WZ, WO), so every session and take stands alone, as the serial-chain host's do: the
                // JetRover's sessions had none, so a take could not say which objects were on the table or at what size.
                world?.WritePreamble(now);
            }

            // Discovery (docs/adr/0022): the headset asks here where the robot is, so a new DHCP lease
            // needs no config push. Its own port: a query on the joint port would take the joint stream.
            using var discovery = a.DiscoveryPort.HasValue ? new DiscoveryResponder(a.DiscoveryPort.Value) : null;

            string replyDescription = a.ReplyToSender
                ? $"the sender of each command (before the first one: {remoteEndPoint?.ToString() ?? "nobody"})"
                : remoteEndPoint!.ToString();
            Console.WriteLine(
                $"Teleop.RobotHost listening on UDP :{a.LocalPort}, replying to " +
                $"{replyDescription}, relay socket {a.RelaySocketPath}. Ctrl+C to stop.");
            Console.WriteLine(
                $"[clock] TicksPerSecond={clock.TicksPerSecond}, stamped on every RobotStateFrame reply so " +
                "the operator can normalize for a mismatched rate automatically " +
                "(docs/adr/0008-clocksync-cross-rate-normalization.md).");
            Console.WriteLine(
                $"[plant] profile={profile.Name} JointCount={profile.JointCount} " +
                $"MaxDirectionMagnitude={plantConfig.MaxDirectionMagnitude:0.##} PulsesPerSecond={plantConfig.PulsesPerSecond:0.##}");
            if (jointTransport != null)
            {
                Console.WriteLine(
                    $"[joint] listening on UDP :{a.JointLocalPort} for pre-computed joint-angle " +
                    "commands (docs/adr/0009-jetrover-operator-side-inverse-kinematics.md), and streaming " +
                    "joint state at 50 Hz to whoever sends it a keepalive (docs/adr/0018).");
            }

            if (power != null)
            {
                Console.WriteLine($"[power] relax requests park, then switch torque off (docs/adr/0023 decision 5): {a.ArmPower}" +
                    (power.HasRestPose ? $"; motors {string.Join(", ", power.ArmMotorIds.ToArray())}" : "; every relax is refused (no --rest-pose-deg)"));
                if (power.RestPoseNote != null) Console.WriteLine($"[power] note: {power.RestPoseNote}");
            }

            if (discovery != null)
            {
                Console.WriteLine(
                    $"[discovery] answering on UDP :{discovery.Port} with this machine's LAN addresses " +
                    $"(now {string.Join(", ", DiscoveryResponder.LanAddresses())}) (docs/adr/0022)");
            }

            using var stop = new ManualResetEventSlim(initialState: false);
            Console.CancelKeyPress += (_, cancelArgs) =>
            {
                cancelArgs.Cancel = true;
                stop.Set();
            };
            // systemctl stop/restart: leave the loop as Ctrl+C does, so an open session gets its trailer.
            PosixSignalRegistration? sigterm = null;
            try
            {
                sigterm = PosixSignalRegistration.Create(PosixSignal.SIGTERM, context =>
                {
                    context.Cancel = true;
                    stop.Set();
                });
            }
            catch (PlatformNotSupportedException)
            {
            }

            EndPoint? loggedReplyTarget = transport.CurrentRemoteEndPoint;
            EndPoint? jointCommander = null;
            int loggedRefusals = 0;
            int loggedClamps = 0, loggedGridClamps = 0, loggedViolations = 0;
            long lastClampLogTicks = LogThrottle.Never;
            int loggedHolds = 0, loggedMisses = 0;
            long lastHoldLogTicks = LogThrottle.Never;
            bool loggedPrecedence = false;
            long lastRefusalLogTicks = LogThrottle.Never;
            while (!stop.IsSet)
            {
                auto?.Tick(clock.NowTicks);
                if (recorder != null && recorder.TakePreambleOwed()) StartSessionState(clock.NowTicks);

                if (jointTransport != null)
                {
                    if (a.UplinkControlPath != null && clock.NowTicks >= nextUplinkPollTicks)
                    {
                        nextUplinkPollTicks = clock.NowTicks + clock.TicksPerSecond / 2;
                        string? request = File.Exists(a.UplinkControlPath) ? File.ReadAllText(a.UplinkControlPath).Trim() : null;
                        if (request?.Length == 0) request = null;
                        if (request != uplinkRequest && UplinkSchedule.IsSchedule(request))
                        {
                            uplinkRequest = request;
                            if (UplinkSchedule.TryParse(request!, clock.TicksPerSecond, a.UplinkTracesRoot, out UplinkSchedule? schedule, out string? why))
                            {
                                uplinkSchedule = schedule;
                                uplinkScheduleStart = clock.NowTicks;
                                uplinkScheduleIndex = -1;
                                Console.WriteLine($"[uplink] schedule '{schedule!.Spec}' (seed {schedule.Seed}) from now");
                            }
                            else
                            {
                                Console.Error.WriteLine($"[uplink] ignoring '{request}': {why}; still '{uplink!.Profile}'");
                            }
                        }
                        else if (request != uplinkRequest)
                        {
                            uplinkRequest = request;
                            uplinkSchedule = null;
                            string[] parts = (request ?? "none 0").Split(' ', StringSplitOptions.RemoveEmptyEntries);
                            ulong uplinkSeed = parts.Length > 1 && ulong.TryParse(parts[1], out ulong parsedSeed) ? parsedSeed : 1UL;
                            try
                            {
                                uplink!.SetProfile(parts[0], uplinkSeed);
                                uplinkSeedNow = uplinkSeed;
                                Console.WriteLine($"[uplink] joint commands now through '{uplink.Profile}' (seed {uplinkSeed})");
                                if (recorder != null && recorder.IsActive) sessionState!.Uplink(clock.NowTicks, uplink.Profile, uplinkSeed);
                            }
                            catch (ArgumentException e)
                            {
                                Console.Error.WriteLine($"[uplink] ignoring '{request}': {e.Message}; still '{uplink!.Profile}'");
                            }
                        }
                    }

                    if (uplinkSchedule != null)
                    {
                        int index = uplinkSchedule.IndexAt((clock.NowTicks - uplinkScheduleStart) / (double)clock.TicksPerSecond);
                        if (index != uplinkScheduleIndex)
                        {
                            uplinkScheduleIndex = index;
                            ulong segmentSeed = uplinkSchedule.Seed + (ulong)index;
                            uplink!.SetProfile(uplinkSchedule.ProfileOf(index), segmentSeed, drainPrevious: true);
                            uplinkSeedNow = segmentSeed;
                            Console.WriteLine($"[uplink] schedule segment {index}: joint commands now through '{uplink.Profile}' (seed {segmentSeed})");
                            if (recorder != null && recorder.IsActive) sessionState!.Uplink(clock.NowTicks, uplink.Profile, segmentSeed);
                        }
                    }

                    while (uplink!.TryReceive(clock.NowTicks, jointRecvBuffer!, out int byteCount, out long socketTicks, out long arrivalTicks))
                    {
                        if (jointStreamer.TryHandleSubscribe(jointRecvBuffer.AsSpan(0, byteCount), arrivalTicks))
                        {
                            EndPoint? subscriber = jointTransport.CurrentRemoteEndPoint;
                            if (!Equals(subscriber, currentSubscriber) || subscriberLapsed)
                            {
                                // A new subscriber splits an automatic session (docs/adr/0023): one per session.
                                currentSubscriber = subscriber;
                                currentSubscriberText = subscriber?.ToString() ?? "?";
                                subscriberLapsed = false;
                                auto?.OnSubscriber(arrivalTicks, currentSubscriberText);
                            }

                            if (recorder != null && recorder.IsActive &&
                                JointStateCodec.TryDecodeSubscribe(jointRecvBuffer.AsSpan(0, byteCount), out long operatorTicks, out long operatorTps))
                            {
                                sessionState!.Subscriber(arrivalTicks, currentSubscriberText);
                                recorder.Record(SessionLines.Keepalive(arrivalTicks, operatorTicks, operatorTps));
                            }

                            if (!loggedSubscriber)
                            {
                                Console.WriteLine($"[joint] streaming joint state to {jointTransport.CurrentRemoteEndPoint}");
                                loggedSubscriber = true;
                            }

                            continue;
                        }

                        // The operator message (docs/adr/0018 §9): a heartbeat once a second, which says who
                        // sends (only a headset is recorded automatically, docs/adr/0023 decision 4) and in
                        // which mode, or the same message carrying a relax or hold request (decision 5).
                        if (power != null && ArmPowerCodec.TryDecodeRequest(jointRecvBuffer.AsSpan(0, byteCount),
                                out OperatorClientKind clientKind, out OperatorMotionMode clientMode,
                                out ArmPowerRequest powerRequest, out uint powerSequence, out long powerOperatorTicks))
                        {
                            string clientText = jointTransport.CurrentRemoteEndPoint?.ToString() ?? "?";
                            string kindName = SessionLines.KindName(clientKind), modeName = SessionLines.ModeName(clientMode);
                            if (clientKind == OperatorClientKind.Headset) auto?.OnHeadset(arrivalTicks, clientText);
                            scenarios?.OnHeard(clientText, arrivalTicks);
                            if (clientText != operatorText || kindName != operatorKind || modeName != operatorMode)
                            {
                                Console.WriteLine($"[operator] {kindName} at {clientText}, motion {modeName}");
                            }

                            operatorText = clientText;
                            operatorKind = kindName;
                            operatorMode = modeName;
                            lastOperatorTicks = arrivalTicks;
                            if (recorder != null && recorder.IsActive) sessionState!.Operator(arrivalTicks, kindName, modeName, clientText);

                            if (powerRequest != ArmPowerRequest.None)
                            {
                                if (recorder != null && recorder.IsActive)
                                {
                                    recorder.Record(SessionLines.PowerRequest(arrivalTicks, powerSequence, powerRequest, powerOperatorTicks));
                                }

                                Console.WriteLine($"[power] {SessionLines.RequestName(powerRequest)} request {powerSequence} from " +
                                    $"{clientText} (now {SessionLines.StateName(power.State)})");
                            }

                            power.OnRequest(powerRequest, powerSequence, powerOperatorTicks, arrivalTicks, clientText);
                            continue;
                        }

                        // What the headset does to its own link and view (docs/adr/0023 amendment): state, once
                        // a second and at every change. A recording made with any of it on is not a
                        // real-network measurement.
                        if (HeadsetConditionsCodec.TryDecode(jointRecvBuffer.AsSpan(0, byteCount), out HeadsetConditions headset, out _, out _))
                        {
                            if (!lastHeadset.HasValue || !lastHeadset.Value.Equals(headset))
                            {
                                Console.WriteLine(headset.Disturbed
                                    ? FormattableString.Invariant($"[headset] disturbed: lag {headset.LagMs} ms, jitter {headset.JitterMs} ms, loss {headset.LossPercent}%, added delay {headset.AddedDelayMs} ms (seed {headset.Seed}); recordings are marked")
                                    : "[headset] no disturbance, no added delay");
                            }

                            lastHeadset = headset;
                            lastHeadsetTicks = arrivalTicks;
                            if (recorder != null && recorder.IsActive) sessionState!.Headset(arrivalTicks, headset);
                            continue;
                        }

                        // The headset's training course (docs/adr/0024): state, once a second and at every
                        // change. A label for the recording only; it moves nothing.
                        if (TrainingTaskCodec.TryDecode(jointRecvBuffer.AsSpan(0, byteCount), out TrainingState training, out _, out _))
                        {
                            if (!lastTraining.HasValue || !lastTraining.Value.SameLabel(training))
                            {
                                Console.WriteLine($"[course] {TrainingTaskCodec.Name(training.Task)} round {training.Round} " +
                                    $"{TrainingTaskCodec.Name(training.Phase)} ({TrainingTaskCodec.Name(training.Purpose)}, course {training.CourseId})");
                            }

                            lastTraining = training;
                            lastTrainingTicks = arrivalTicks;
                            if (recorder != null && recorder.IsActive) sessionState!.Training(arrivalTicks, training);
                            continue;
                        }

                        // A scripted take's event (docs/adr/0036 amendment 5): where joint-drive's plan meets an object. A label
                        // for the recording only; it moves nothing.
                        if (ScriptEventCodec.TryDecode(jointRecvBuffer.AsSpan(0, byteCount), out ScriptEvent scripted, out uint scriptedSequence, out _))
                        {
                            if (lastScriptEvent != scriptedSequence)
                            {
                                lastScriptEvent = scriptedSequence;
                                Console.WriteLine($"[script] event {scripted.Index} of {scripted.Drawn}: {ScriptEventCodec.Name(scripted.Kind)} object {scripted.ObjectId}");
                                if (recorder != null && recorder.IsActive) recorder.Record(SessionLines.ScriptEvent(arrivalTicks, scripted));
                            }

                            continue;
                        }

                        // A mixed take's planned move (docs/adr/0038 decision 1): metadata for the recording only; it moves nothing.
                        if (ScriptMoveCodec.TryDecode(jointRecvBuffer.AsSpan(0, byteCount), out ScriptMove scriptMove, out uint scriptMoveSequence, out _))
                        {
                            if (lastScriptMove != scriptMoveSequence)
                            {
                                lastScriptMove = scriptMoveSequence;
                                if (recorder != null && recorder.IsActive) recorder.Record(SessionLines.ScriptMove(arrivalTicks, scriptMove));
                            }

                            continue;
                        }

                        // A mixed take's replay group (docs/adr/0038 decision 2): which source take it belongs to, and the replay's edit.
                        if (ReplayCodec.TryDecode(jointRecvBuffer.AsSpan(0, byteCount), out ReplayRecord replay, out uint replaySequence, out _))
                        {
                            if (lastReplay != replaySequence)
                            {
                                lastReplay = replaySequence;
                                Console.WriteLine($"[script] {ReplayCodec.Name(replay.Role)} of group {replay.Group}: {ReplayCodec.Describe(replay)}");
                                if (recorder != null && recorder.IsActive) recorder.Record(SessionLines.Replay(arrivalTicks, replay));
                            }

                            continue;
                        }

                        if (WorldCodec.TryDecodeEdit(jointRecvBuffer.AsSpan(0, byteCount), out WorldEditOp editOp, out uint editSequence, out _, out ObjectPose editPose))
                        {
                            world?.HandleEdit(editOp, editSequence, editPose, operatorMode != "on", arrivalTicks);
                            continue;
                        }

                        if (recon != null && recon.TryHandleRequest(jointRecvBuffer.AsSpan(0, byteCount), jointTransport.CurrentRemoteEndPoint?.ToString() ?? "?", arrivalTicks))
                        {
                            continue;
                        }

                        if (RecordCodec.TryDecodeRequest(jointRecvBuffer.AsSpan(0, byteCount), out RecordOp recordOp, out byte recordScenario, out ushort recordRevision, out uint recordSequence, out _))
                        {
                            scenarios?.HandleRequest(recordOp, recordScenario, recordRevision, recordSequence, jointTransport.CurrentRemoteEndPoint?.ToString() ?? "?", arrivalTicks);
                            continue;
                        }

                        if (JointCommandCodec.TryDecode(
                            jointRecvBuffer.AsSpan(0, byteCount), out uint commandSequence, out long captureTicks,
                            jointTargetsBuffer!, out int targetCount))
                        {
                            // A new sender's capture stamps are another clock's: start the
                            // staleness check over, or a rebooted headset is ignored for good.
                            EndPoint? sender = jointTransport.CurrentRemoteEndPoint;
                            if (!Equals(sender, jointCommander) || jointCommanderText == null)
                            {
                                plant.RestartJointCommandOrdering();
                                Console.WriteLine($"[joint] commands from {sender} (was {jointCommander?.ToString() ?? "nobody"}); staleness check restarted");
                                jointCommander = sender;
                                jointCommanderText = sender?.ToString() ?? "?";
                            }

                            // Before the plant takes it: the command may open the session it belongs in
                            // (docs/adr/0023), and its relay output (RO) is recorded inside the plant.
                            lastJointCommandTicks = arrivalTicks;
                            recon?.OnJointCommand(arrivalTicks);
                            auto?.OnJointCommand(arrivalTicks, jointCommanderText);
                            scenarios?.OnHeard(jointCommanderText, arrivalTicks);
                            if (recorder != null)
                            {
                                if (recorder.TakePreambleOwed()) StartSessionState(arrivalTicks);
                                if (recorder.IsActive) sessionState!.Sender(arrivalTicks, jointCommanderText);
                            }

                            // Parking or relaxed: ignored (counted, and recorded as P). The first one after start-up
                            // switches the torque on before it is applied.
                            follower?.HeardHeadset(arrivalTicks);
                            if (commandGate != null) commandGate.Sequence = commandSequence;
                            JointCommandOutcome outcome = power == null || power.AcceptOperatorCommand(arrivalTicks)
                                ? plant.CommandJointAngles(jointTargetsBuffer!.AsSpan(0, targetCount), captureTicks)
                                : JointCommandOutcome.Parked;
                            if (recorder != null && recorder.IsActive)
                            {
                                // Read from the socket at socketTicks; reached the plant now (later only when the uplink is impaired).
                                // JC, and a clamped command's JK (docs/adr/0020 amendment 2026-11-24); its RO is already written.
                                JointCommandRecords.Write(recorder.Record, socketTicks, arrivalTicks, commandSequence, captureTicks, outcome,
                                    jointTargetsBuffer.AsSpan(0, targetCount), plant.LastClamp);
                            }
                        }
                    }
                }

                endpoint.Step(clock.NowTicks);
                discovery?.Poll();
                power?.Tick(clock.NowTicks);
                follower?.Tick(clock.NowTicks);

                if (power != null && power.IgnoredCommands != loggedIgnored && LogThrottle.Due(clock.NowTicks, lastIgnoredLogTicks, 2 * clock.TicksPerSecond))
                {
                    Console.WriteLine($"[power] ignored {power.IgnoredCommands - loggedIgnored} operator command(s): the arm is " +
                        $"{SessionLines.StateName(power.State)}; a hold request (ROBOT ON) lets them through");
                    loggedIgnored = power.IgnoredCommands;
                    lastIgnoredLogTicks = clock.NowTicks;
                }

                if (!loggedPrecedence && plant.IgnoredCartesianCommands > 0)
                {
                    Console.WriteLine("[plant] joint commands are arriving: they alone move the arm; Cartesian commands only get state replies");
                    loggedPrecedence = true;
                }

                // Refused joint commands (a pose that would collide, docs/adr/0020; with the clamp, nothing toward it passed either),
                // at most one line every 2 s while they keep coming.
                if (plant.RefusedJointCommands != loggedRefusals && LogThrottle.Due(clock.NowTicks, lastRefusalLogTicks, 2 * clock.TicksPerSecond))
                {
                    Console.WriteLine($"[plant] refused {plant.RefusedJointCommands - loggedRefusals} joint command(s): the pose, or the servo path to it " +
                        "from where the arm is measured, would collide " +
                        $"({plant.DescribeLastRefusal()})" +
                        (plant.OnHostCheckFail == HostCheckOnFail.Clamp ? ", and no point toward it passes" : "") + "; the arm holds");
                    loggedRefusals = plant.RefusedJointCommands;
                    lastRefusalLogTicks = clock.NowTicks;
                }

                // Clamped joint commands (docs/adr/0020 amendment 2026-11-24): the check, then the clamp, then the gate. At most
                // one line every 2 s. An invariant violation (never expected) is always worth the line.
                if ((plant.ClampedJointCommands != loggedClamps || plant.ClampInvariantViolations != loggedViolations) &&
                    LogThrottle.Due(clock.NowTicks, lastClampLogTicks, 2 * clock.TicksPerSecond))
                {
                    LineClampResult last = plant.LastClamp;
                    Console.WriteLine($"[plant] clamped {plant.ClampedJointCommands - loggedClamps} joint command(s) to the farthest point toward " +
                        $"them that passes the collision check ({plant.DescribeLastRefusal()} at the command" +
                        (last.Kind != LineClampKind.Nothing ? $"; the last at alpha {last.Alpha:0.###}, {last.Checks} checks" : "") +
                        (plant.GridClamps != loggedGridClamps ? $"; {plant.GridClamps - loggedGridClamps} on a non-monotone line, from the grid" : "") +
                        ")" + (commandGate != null ? "; the gate judged the clamped command" : "") +
                        (plant.ClampInvariantViolations != loggedViolations
                            ? $"; {plant.ClampInvariantViolations - loggedViolations} CLAMP RESULT(S) FAILED THE RE-CHECK and were refused (a bug)"
                            : ""));
                    loggedClamps = plant.ClampedJointCommands;
                    loggedGridClamps = plant.GridClamps;
                    loggedViolations = plant.ClampInvariantViolations;
                    lastClampLogTicks = clock.NowTicks;
                }

                // The command gate's holds and misses (docs/adr/0038 N), at most one line every 2 s.
                if (commandGate != null && (commandGate.Holds != loggedHolds || commandGate.Misses != loggedMisses) &&
                    LogThrottle.Due(clock.NowTicks, lastHoldLogTicks, 2 * clock.TicksPerSecond))
                {
                    Console.WriteLine($"[gate] held {commandGate.Holds - loggedHolds} joint command(s); the check missed its deadline " +
                        $"{commandGate.Misses - loggedMisses} time(s)");
                    loggedHolds = commandGate.Holds;
                    loggedMisses = commandGate.Misses;
                    lastHoldLogTicks = clock.NowTicks;
                }

                if (jointTransport != null)
                {
                    long now = clock.NowTicks;
                    if (jointStreamer.TryBuildFrame(now, readJoints, plant.LastFeedbackTicks, jointStateBuffer, out int stateBytes))
                    {
                        jointTransport.Send(jointStateBuffer.AsSpan(0, stateBytes), now);
                        // The frame as it went out, decoded from its own bytes.
                        if (recorder != null && recorder.IsActive &&
                            JointStateCodec.TryDecode(jointStateBuffer.AsSpan(0, stateBytes), out uint frameSequence, out long robotSend,
                                out long sensed, out long echoOperator, out long echoRobotRecv, out _, recordedJoints, out int frameJoints))
                        {
                            recorder.Record(SessionLines.Frame(now, frameSequence, robotSend, sensed, echoOperator, echoRobotRecv,
                                recordedJoints.AsSpan(0, frameJoints)));
                        }
                    }
                    else if (loggedSubscriber && !jointStreamer.IsSubscribed(now))
                    {
                        Console.WriteLine("[joint] keepalive stopped; joint-state stream paused");
                        loggedSubscriber = false;
                        subscriberLapsed = true;
                        auto?.OnSubscriber(now, null);
                    }
                }

                observer?.Poll(clock.NowTicks, readJoints, plant.LastFeedbackTicks);

                // The arm's idle window for robothost.json (docs/recon-scan-delivery.md section 5): each new feedback sample, by its own time.
                if (armIdle != null && plant.LastFeedbackTicks > armIdle.LastSampleTicks && plant.LastFeedbackTicks != 0)
                {
                    int armJoints = readJoints(armIdleJoints);
                    int armTicks = plant.ReadSensedTicks(armIdleTicks);
                    // Each joint's own sensed time: a motor whose reads stopped holds the block's last_sample back (review 2026-12-17 #8).
                    armIdle.Observe(plant.LastFeedbackTicks, armIdleJoints.AsSpan(0, armJoints), armIdleTicks.AsSpan(0, armTicks));
                }

                if (jointTransport != null && (world != null || scenarios != null || recon != null))
                {
                    long now = clock.NowTicks;
                    sideSendTicks = now;
                    bool subscribed = jointStreamer.IsSubscribed(now);
                    if (recon != null)
                    {
                        string? subscriberText = subscribed ? currentSubscriberText : null;
                        string subscriberKind = subscriberText == null ? "none"
                            : subscriberText == operatorText && operatorKind != null && now - lastOperatorTicks <= 3 * clock.TicksPerSecond ? operatorKind : "unknown";
                        long? keepaliveAge = jointStreamer.LastSubscribeTicks == long.MinValue
                            ? null
                            : (now - jointStreamer.LastSubscribeTicks) * 1000 / clock.TicksPerSecond;
                        recon.Tick(now, new ReconLinkState(subscribed, subscriberText, subscriberKind, keepaliveAge, observer?.Describe(now), armIdle), sendSide);
                    }

                    if (scenarios != null)
                    {
                        scenarios.Tick(now);
                        if (subscribed) scenarios.Send(now, sendSide);
                    }

                    if (world != null)
                    {
                        worldServer!.Poll(now);
                        if (live != null && plant.LastFeedbackTicks != liveArmTicks)
                        {
                            liveArmTicks = plant.LastFeedbackTicks;
                            live.OnArm(now, liveJoints.AsSpan(0, readJoints(liveJoints)));
                        }

                        live?.Tick(now);
                        world.Tick(now, subscribed, operatorMode != "on", sendSide);
                    }
                }

                // Logged once per change, not per datagram: a moved operator is worth a line in
                // the service journal, a steady one is not.
                EndPoint? replyTarget = transport.CurrentRemoteEndPoint;
                if (!Equals(replyTarget, loggedReplyTarget))
                {
                    // A new Cartesian sender: as on the joint path, its stamps are another clock's.
                    // Its first command was judged against the old sender's and may have been
                    // dropped; the next one is not.
                    plant.RestartCartesianCommandOrdering();
                    Console.WriteLine($"[net] replying to {replyTarget} (was {loggedReplyTarget?.ToString() ?? "nobody"}); staleness check restarted");
                    loggedReplyTarget = replyTarget;
                }

                Thread.Sleep(5);
            }

            scenarios?.Stop("RobotHost is stopping");
            live?.Stop(clock.NowTicks);
            live?.Dispose();
            worldServer?.Dispose();
            commandGate?.Dispose();
            sigterm?.Dispose();
            Console.WriteLine("Stopped.");
            return 0;
        }

        /// <summary>The recon parts (docs/recon-scan-delivery.md): the folder's thread, and the scan port's when --recon-port is given.</summary>
        private static ReconHost StartRecon(RobotHostArgs a, MonotonicClock clock)
        {
            var folder = new ReconFolder(a.ReconDir!, log: Console.WriteLine);
            ReconScanServer? server = null;
            if (a.ReconPort.HasValue)
            {
                ReconFolder f = folder;
                server = new ReconScanServer(a.ReconPort.Value, () => f.Snapshot.Offer, () => clock.NowTicks, clock.TicksPerSecond, a.ReconMaxMbps, a.ReconBusyMbps);
                server.Start();
            }

            folder.Start();
            Console.WriteLine($"[recon] folder {a.ReconDir}: status to the joint port's subscriber; " + (server != null
                ? FormattableString.Invariant($"scans served on UDP :{server.Port} at most {a.ReconMaxMbps} Mbit/s, {a.ReconBusyMbps} while joint commands arrive")
                : "no scan port (--recon-port)"));
            return new ReconHost(folder, server, clock.TicksPerSecond, log: Console.WriteLine);
        }

        /// <summary>
        /// <c>--clock-echo</c> (<c>just jetson-clock-check</c>, docs/adr/0021): for each line on stdin,
        /// print this process's clock (<c>Stopwatch</c> ticks and their rate) and flush. A caller that
        /// reads CLOCK_MONOTONIC just before writing and just after reading brackets the reply within
        /// a fraction of a millisecond, which proves (or disproves) that RobotHost and the driver
        /// stamp their logs on the same clock.
        /// </summary>
        private static int ClockEcho()
        {
            string? line;
            while ((line = Console.In.ReadLine()) != null)
            {
                long ticks = System.Diagnostics.Stopwatch.GetTimestamp();
                Console.Out.WriteLine($"{ticks} {System.Diagnostics.Stopwatch.Frequency}");
                Console.Out.Flush();
            }

            return 0;
        }
    }
}
