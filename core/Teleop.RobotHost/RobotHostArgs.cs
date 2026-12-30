using System;
using System.Globalization;
using System.Net;
using Teleop.RobotHost.Power;
using Teleop.RobotHost.Recording;

namespace Teleop.RobotHost
{
    /// <summary>Parsed command-line arguments for <see cref="Program"/>.</summary>
    internal readonly struct RobotHostArgs
    {
        public readonly int LocalPort;

        /// <summary>
        /// Where replies go before any command has arrived (and always, when
        /// <see cref="ReplyToSender"/> is false). Optional in sender mode: <c>RobotEndpoint</c>
        /// only replies to a received datagram, so in practice nothing is sent before the first
        /// command tells the transport where the operator is. Null when not given.
        /// </summary>
        public readonly IPAddress? RemoteHost;
        public readonly int? RemotePort;

        /// <summary>
        /// <c>--reply-to sender</c> (the default): reply to the source address and port of the most
        /// recent command, so the operator's address can change (DHCP, a different Wi-Fi, a Quest
        /// instead of a PC, a NAT rewriting the source port) without redeploying this host.
        /// <c>--reply-to fixed</c>: the original behaviour, always replying to
        /// <see cref="RemoteHost"/>:<see cref="RemotePort"/>, which are then required.
        /// </summary>
        public readonly bool ReplyToSender;
        public readonly string RelaySocketPath;
        public readonly string LocalRelaySocketPath;
        public readonly float? MaxDirectionMagnitude;

        /// <summary>
        /// Optional override of <c>GenericArmPlantConfig.Default.PulsesPerSecond</c>: how fast every
        /// servo is told to move (the relay turns a move into <c>pulseDelta / this</c> seconds). Lower
        /// is slower. Null keeps the default.
        /// </summary>
        public readonly float? PulsesPerSecond;

        /// <summary>
        /// Optional second listener for pre-computed joint-angle commands
        /// (docs/adr/0009-jetrover-operator-side-inverse-kinematics.md) -- null (the default)
        /// disables it entirely, so existing deployments/scripts that only know about
        /// <see cref="LocalPort"/> are completely unaffected unless someone explicitly opts in.
        /// Uplink-only: this channel never replies, since a caller sending joint targets already
        /// gets robot state feedback through its own separate, unmodified Cartesian
        /// <see cref="RemotePort"/> connection.
        /// </summary>
        public readonly int? JointLocalPort;

        /// <summary>
        /// A world beside the arm (docs/adr/0034 decision 7, J4): the scene file, its first layout's seed (null: from the clock),
        /// and the Unix datagram socket the Isaac bridge serves the world on (the arm-server wire's world messages).
        /// </summary>
        public string? ScenePath { get; init; }
        public ulong? SceneSeed { get; init; }

        /// <summary>
        /// <c>--scan</c>, in place of <c>--scene</c> (docs/adr/0041): a scanned table (<c>.tscan</c> with physics blocks) as the world, which the
        /// Isaac bridge runs from the same file. Needs <c>--world-socket</c>, and the recon folder and port that offer the headset the file.
        /// </summary>
        public string? ScanPath { get; init; }

        /// <summary>
        /// <c>--live-reports</c> (docs/adr/0041 section 9): the live scan's reports, by which the simulated table is corrected. A recorded file,
        /// replayed at its own pace, or <c>unix:</c> and the path of a socket this RobotHost listens on. Null: nothing is corrected.
        /// </summary>
        public string? LiveReports { get; init; }
        public double LiveStartAfterSeconds { get; init; }

        /// <summary><c>--corrector</c>: who decides, a name of Core's <c>Registries.SceneCorrectors</c>. Null without reports.</summary>
        public string? Corrector { get; init; }
        public double CommandDelayMs { get; init; }

        /// <summary>
        /// <c>--own-changes</c>: what a person changed in the simulated table stays until the real thing moves (practice, the default), or is set
        /// back to where the real one is seen (beside the real robot).
        /// </summary>
        public Teleop.Core.Types.OwnChanges OwnChanges { get; init; }

        /// <summary><c>--follow-robot on</c>: while no headset commands the simulated arm, it goes to the robot's joints in the live reports.</summary>
        public bool FollowRobot { get; init; }

        /// <summary><c>--live-scan-sha any</c>: a replay of another scan of the same things, matched by the parts' names.</summary>
        public bool LiveAnyScan { get; init; }

        /// <summary><c>--live-starts</c>: the file that says once a second where the simulation has the things, for the live scan.</summary>
        public string? LiveStartsPath { get; init; }
        public string? WorldSocketPath { get; init; }
        public string? LocalWorldSocketPath { get; init; }
        public double WorldTimeoutSeconds { get; init; }

        /// <summary>Takes of named scenarios from the headset's RECORD button (docs/adr/0033): the scenarios folder.</summary>
        public string? ScenariosRoot { get; init; }

        /// <summary>
        /// A take starts only with this much free disk, and stops below <see cref="ScenarioStopFreeGigabytes"/>
        /// (docs/adr/0033 amendment 1). Null keeps <c>ScenarioRecorder</c>'s defaults, 25 and 21 GB, sized for the GPU
        /// machine; the Jetson's disk is smaller.
        /// </summary>
        public double? ScenarioStartFreeGigabytes { get; init; }

        public double? ScenarioStopFreeGigabytes { get; init; }

        /// <summary>
        /// The optional command gate (docs/adr/0038 N): <c>socket:&lt;path&gt;</c> or the example <c>table:&lt;mm&gt;:&lt;z&gt;</c>. Null, the
        /// default, is off: RobotHost then asks nothing and writes no gate record. Only with <c>--auto-record-source isaac</c>
        /// (the twin) unless <see cref="CommandGateOnRealRobot"/>.
        /// </summary>
        public string? CommandGate { get; init; }

        /// <summary>How long the gate waits for its check, ms (default 5).</summary>
        public double CommandGateDeadlineMs { get; init; } = 5;

        /// <summary>A check that does not answer in time holds the command (default: it goes on).</summary>
        public bool CommandGateFailClosed { get; init; }

        /// <summary><c>--command-gate-on-real-robot</c>: the explicit flag a gate needs on anything but the twin.</summary>
        public bool CommandGateOnRealRobot { get; init; }

        /// <summary>
        /// <c>--host-check-onfail clamp|refuse</c> (docs/adr/0020 amendment 2026-11-24): what the plant does with a joint command
        /// that fails its collision check. Clamp, the default on the twin and the robot alike, sends the farthest point toward it
        /// that passes; refuse drops it and holds, as before.
        /// </summary>
        public Plant.HostCheckOnFail HostCheckOnFail { get; init; } = Plant.HostCheckOnFail.Clamp;

        /// <summary>
        /// <c>--recon-dir</c> (docs/recon-scan-delivery.md): the folder the PC delivers scans and pipeline state into. Null, the default,
        /// turns the recon parts off: no 0x8F status, no scan port. Needs <c>--joint-local-port</c>.
        /// </summary>
        public string? ReconDir { get; init; }

        /// <summary><c>--recon-port</c>: the scan port (6006, 100 more per twin). Null serves no chunks (the status says port 0).</summary>
        public int? ReconPort { get; init; }

        /// <summary><c>--recon-max-mbps</c> (16) and <c>--recon-busy-mbps</c> (2, while joint commands arrive): the scan port's caps.</summary>
        public double ReconMaxMbps { get; init; } = 16;
        public double ReconBusyMbps { get; init; } = 2;

        /// <summary><c>--joint-observer-port</c> (docs/adr/0018 amendment 2026-12-16): the read-only joint-state observer's port (6010). Null: none.</summary>
        public int? JointObserverPort { get; init; }

        /// <summary>
        /// Path to a <c>RobotArmProfile</c> JSON file (<c>core/RobotProfiles/*.json</c> convention,
        /// docs/adr/0011-generic-robot-arm-profiles.md) -- null (the default) falls back to
        /// <c>RobotArmProfile.JetRoverMeasuredDefault</c>, a compatibility convenience, not the
        /// recommended path going forward. Replaces the old <c>--lower-arm-min-pulse</c> flag: a
        /// per-joint safety floor is now part of the profile itself
        /// (<c>JointHardwareSpec.MinAngleRadians</c>) rather than a single CLI override hardcoded
        /// to one specific joint by name.
        /// </summary>
        public readonly string? ProfilePath;

        /// <summary>
        /// The recording control file (docs/adr/0021): while it exists, RobotHost writes
        /// <c>robothost.jlog</c> into the session directory it names. Null (the default) never records.
        /// <c>just deploy-robothost</c> passes <c>~/recordings/.active</c>; <c>just record-start</c> and
        /// <c>record-stop</c> write and remove it, so recording needs no restart.
        /// </summary>
        public readonly string? RecordControlPath;

        /// <summary>
        /// The uplink control file (docs/adr/0021): while it holds <c>profile seed</c>, joint commands and
        /// keepalives pass through that Core network profile on their way to the plant
        /// (<see cref="Net.UplinkImpairedReceiver"/>). Absent, or <c>none</c>, impairs nothing. Null (the
        /// default) never impairs. <c>just uplink-impair</c> writes it.
        /// </summary>
        public readonly string? UplinkControlPath;

        /// <summary>
        /// The network datasets' root (docs/adr/0035 N4): uplink profiles <c>trace:&lt;dataset&gt;/&lt;id&gt;</c> are read from
        /// <c>&lt;root&gt;/&lt;dataset&gt;/traces/&lt;id&gt;.trace</c> (<see cref="Net.UplinkProfiles"/>). Null: none can be named.
        /// </summary>
        public string? UplinkTracesRoot { get; init; }

        /// <summary>
        /// The discovery port (docs/adr/0022-robot-discovery.md): RobotHost answers the headset's
        /// "where are you?" there with its hostname and LAN addresses. Null (the default) never answers.
        /// <c>just deploy-robothost</c> passes 6005.
        /// </summary>
        public readonly int? DiscoveryPort;

        /// <summary>
        /// <c>--auto-record</c> (docs/adr/0023 decision 4): RobotHost opens a session itself on the first
        /// joint command after an idle spell, and closes it when the commands stop, the sender or
        /// subscriber changes, an hour has passed, or the disk runs low. Every threshold has its own
        /// <c>--auto-record-*</c> argument; <see cref="AutoRecordOptions"/> holds the defaults. Needs
        /// <c>--record-control</c> and <c>--joint-local-port</c>. Null (the default) never opens a session.
        /// </summary>
        public readonly AutoRecordOptions? AutoRecord;

        /// <summary>
        /// "Park, then relax" (docs/adr/0023 decision 5): <c>--rest-pose-deg</c> (comma-separated degrees,
        /// one per arm joint in the profile's order; absent or empty refuses every relax),
        /// <c>--park-speed-rad-per-sec</c> (0.5), <c>--park-tolerance-deg</c> (3) and
        /// <c>--park-timeout-seconds</c> (20). Never null; Program checks the pose's length against the profile.
        /// </summary>
        public readonly ArmPowerOptions ArmPower;

        public const string Usage =
            "Usage: Teleop.RobotHost --local-port <port> [--remote-host <ip> --remote-port <port>] " +
            "[--reply-to sender|fixed] --relay-socket <path> --local-relay-socket <path> " +
            "[--max-direction-magnitude <n>] [--pulses-per-second <n>] [--joint-local-port <port>] [--profile-path <path>] " +
            "[--record-control <path>] [--uplink-control <path>] [--uplink-traces <dir>] [--discovery-port <port>]\n" +
            "  [--auto-record [--auto-record-idle-seconds <s>] [--auto-record-max-minutes <min>] [--auto-record-stop-free-gb <gb>]\n" +
            "   [--auto-record-start-free-gb <gb>] [--auto-record-driver-wait-seconds <s>] [--auto-record-min-split-seconds <s>]\n" +
            "   [--auto-record-headset-seconds <s>]\n" +
            "   [--auto-record-root <dir>] [--auto-record-profile <path>] [--auto-record-source robot|isaac] [--auto-record-writer <name:seconds>]...\n" +
            "   [--build-info-robothost <path>] [--build-info-driver <path>]]\n" +
            "  [--scene <file> --world-socket <path> [--local-world-socket <path>] [--scene-seed <n>|auto] [--world-timeout <s>]]\n" +
            "  [--scan <scan.tscan> --world-socket <path> --recon-dir <dir> --recon-port <port> [--local-world-socket <path>] [--world-timeout <s>]]\n" +
            "  [--scenarios <dir> [--scenario-start-free-gb <gb>] [--scenario-stop-free-gb <gb>]]\n" +
            "  [--rest-pose-deg <d1,d2,...>] [--park-speed-rad-per-sec <r>] [--park-tolerance-deg <d>] [--park-timeout-seconds <s>]\n" +
            "  [--park-contact-deg <d>] [--host-check-onfail clamp|refuse]\n" +
            "  [--recon-dir <dir> [--recon-port <port>] [--recon-max-mbps <n>] [--recon-busy-mbps <n>]] [--joint-observer-port <port>]\n" +
            "  --reply-to sender (default) replies to wherever the latest command came from;\n" +
            "  --remote-host/--remote-port are then only the target before the first command.\n" +
            "  --reply-to fixed always replies to --remote-host:--remote-port, which it requires.\n" +
            "  --max-direction-magnitude overrides GenericArmPlantConfig.Default's clamp (5) on how far\n" +
            "  a single accepted command may move a joint's belief -- lower it (e.g. 1-2) for a\n" +
            "  visibly slower, gentler arm; omit it to keep the default.\n" +
            "  --pulses-per-second overrides how fast every servo is told to move (default 2200,\n" +
            "  about 9 rad/s commanded; 900 is about 3.8 rad/s). Lower is slower.\n" +
            "  --joint-local-port opens a second, optional listener for pre-computed joint-angle\n" +
            "  commands (GenericArmPlant.CommandJointAngles) instead of the default Cartesian-target\n" +
            "  path -- see docs/adr/0009-jetrover-operator-side-inverse-kinematics.md. Omit it to\n" +
            "  run exactly as before, with only the Cartesian path active.\n" +
            "  --profile-path loads a RobotArmProfile JSON file (core/RobotProfiles/*.json) describing\n" +
            "  the robot's topology and per-joint safety limits -- see\n" +
            "  docs/adr/0011-generic-robot-arm-profiles.md. Omit it to run against\n" +
            "  RobotArmProfile.JetRoverMeasuredDefault, the exact configuration this codebase has\n" +
            "  always used for the JetRover.\n" +
            "  --record-control names the recording control file (docs/adr/0021): while it exists,\n" +
            "  robothost.jlog is written into the session directory it names. Omit it to never record.\n" +
            "  --uplink-control names the uplink control file (docs/adr/0021): while it holds a Core\n" +
            "  network profile and a seed, joint commands reach the plant through that profile. Omit it\n" +
            "  to never impair the uplink.\n" +
            "  --uplink-traces names the network datasets' root (docs/adr/0035 N4), so an uplink profile or schedule\n" +
            "  segment may be trace:<dataset>/<id>, that trace replayed by time. Omit it to allow Core profiles only.\n" +
            "  --discovery-port answers the headset's discovery query there with this machine's name and\n" +
            "  LAN addresses (docs/adr/0022). Omit it to not answer.\n" +
            "  --auto-record opens a session whenever the headset commands the robot (docs/adr/0023): only joint\n" +
            "  commands whose sender sent a headset heartbeat within --auto-record-headset-seconds (5) count, so\n" +
            "  joint-drive, move-arm and other tools are never recorded automatically. It opens on the first such\n" +
            "  command after --auto-record-idle-seconds (30) without one, unless the control file names a manual\n" +
            "  session or under --auto-record-start-free-gb (2) is free; closed after the same idle time, when the\n" +
            "  sender or subscriber changes (not again within --auto-record-min-split-seconds, 5), after\n" +
            "  --auto-record-max-minutes (60), or under --auto-record-stop-free-gb (1). Completed (slider,\n" +
            "  stoppedUtc, files.sha256) after the driver's END trailer, waiting at most --auto-record-driver-wait-seconds\n" +
            "  (15). Sessions go into --auto-record-root (default: jetrover/ beside the control file), with a copy of\n" +
            "  --auto-record-profile (default: --profile-path) and the builds from --build-info-robothost (default:\n" +
            "  BUILD_INFO beside this program) and --build-info-driver. Needs --record-control and --joint-local-port.\n" +
            "  --rest-pose-deg is where the headset's relax request parks the arm before its torque goes off\n" +
            "  (docs/adr/0023 decision 5): degrees, one per arm joint (every joint but the gripper) in the profile's\n" +
            "  order, as just joint-probe prints them. Without it every relax is refused. The park moves the furthest\n" +
            "  joint at --park-speed-rad-per-sec (0.5), is there when every reading is within --park-tolerance-deg (3)\n" +
            "  and gives up, holding, after --park-timeout-seconds (20). The straight joint path there is checked\n" +
            "  against the collision model, every sample, the rest pose included; --park-contact-deg (0: off) lets\n" +
            "  the samples within that many degrees of the rest pose touch the fixed boxes the rest pose itself\n" +
            "  rests on, and nothing else.\n" +
            "  --host-check-onfail says what happens to a joint command that fails the collision check (docs/adr/0020):\n" +
            "  clamp (the default) sends the farthest point toward it, on the joint-space line from the measured pose,\n" +
            "  that passes the same check, and holds only when none does; refuse drops it and holds, as before 2026-11-24.\n" +
            "  --recon-dir turns on scene-scan delivery (docs/recon-scan-delivery.md): RobotHost offers the folder's current.tscan,\n" +
            "  shows the PC pipeline's pipeline.json and Watch's watch.json to the headset as a 0x8F status on the joint port, logs\n" +
            "  the headset's re-scan requests to requests.log and writes robothost.json once a second. --recon-port serves the\n" +
            "  scan's chunks there (6006), at most --recon-max-mbps (16) Mbit/s, --recon-busy-mbps (2) while joint commands\n" +
            "  arrive. --joint-observer-port streams joint state at up to 10 Hz to one read-only observer (6010, docs/adr/0018\n" +
            "  amendment 2026-12-16), which never takes the joint port's stream. Both need --joint-local-port.\n" +
            "  --live-reports (only with --scan, docs/adr/0041 section 9) corrects the simulated table by the live scan's reports: a recorded\n" +
            "  file, replayed at its own pace from --live-start-after (2) seconds after the world runs, or unix:<path>, a socket RobotHost\n" +
            "  listens on. --corrector says who decides (at-rest). --command-delay-ms (500) is how far the real arm is behind the\n" +
            "  simulated one. --own-changes: what a person moves in the simulation stays until the real thing moves\n" +
            "  (keep-until-real-moves, the default: practice) or goes back to where the real one is (set-back-to-real: beside the robot).\n" +
            "  --follow-robot on (off): while no headset commands the simulated arm, it goes where the robot's arm is by the reports. --live-scan-sha any replays a file of the same table's other scan, by the parts' names. --live-starts <file>\n" +
            "  gets a line a second saying where the simulation has the things.";

        private RobotHostArgs(
            int localPort, IPAddress? remoteHost, int? remotePort, bool replyToSender,
            string relaySocketPath, string localRelaySocketPath, float? maxDirectionMagnitude,
            int? jointLocalPort, string? profilePath, float? pulsesPerSecond = null, string? recordControlPath = null,
            string? uplinkControlPath = null, int? discoveryPort = null, AutoRecordOptions? autoRecord = null,
            ArmPowerOptions? armPower = null)
        {
            LocalPort = localPort;
            RemoteHost = remoteHost;
            RemotePort = remotePort;
            ReplyToSender = replyToSender;
            RelaySocketPath = relaySocketPath;
            LocalRelaySocketPath = localRelaySocketPath;
            MaxDirectionMagnitude = maxDirectionMagnitude;
            PulsesPerSecond = pulsesPerSecond;
            JointLocalPort = jointLocalPort;
            ProfilePath = profilePath;
            RecordControlPath = recordControlPath;
            UplinkControlPath = uplinkControlPath;
            DiscoveryPort = discoveryPort;
            AutoRecord = autoRecord;
            ArmPower = armPower ?? new ArmPowerOptions();
        }

        public static RobotHostArgs? TryParse(string[] args, out string? error)
        {
            int? localPort = null;
            IPAddress? remoteHost = null;
            int? remotePort = null;
            string? relaySocketPath = null;
            string? localRelaySocketPath = null;
            float? maxDirectionMagnitude = null;
            float? pulsesPerSecond = null;
            int? jointLocalPort = null;
            string? profilePath = null;
            string? recordControlPath = null;
            string? scenePath = null, scanPath = null, worldSocket = null, localWorldSocket = null, scenarios = null;
            double? scenarioStartFree = null, scenarioStopFree = null;
            string? commandGate = null;
            double? gateDeadlineMs = null;
            bool gateFailClosed = false, gateOnRealRobot = false;
            Plant.HostCheckOnFail onFail = Plant.HostCheckOnFail.Clamp;
            string? reconDir = null;
            int? reconPort = null, observerPort = null;
            double? reconMax = null, reconBusy = null;
            string? liveReports = null, corrector = null, liveScanSha = null, liveStarts = null, ownChanges = null, followRobot = null;
            double? liveStartAfter = null, commandDelay = null;
            ulong? sceneSeed = null;
            double worldTimeout = 60;
            string? uplinkControlPath = null;
            string? uplinkTracesRoot = null;
            int? discoveryPort = null;
            string replyTo = "sender";
            bool autoRecord = false;
            var auto = new AutoRecordOptions();
            var power = new ArmPowerOptions();
            string? autoError = null;

            double Number(string name, string text)
            {
                if (double.TryParse(text, NumberStyles.Float, CultureInfo.InvariantCulture, out double value) && !double.IsNaN(value) &&
                    !double.IsInfinity(value))
                {
                    return value;
                }

                autoError ??= $"{name} must be a number, not '{text}'.";
                return double.NaN;
            }

            for (int i = 0; i < args.Length; i++)
            {
                switch (args[i])
                {
                    case "--local-port" when i + 1 < args.Length:
                        localPort = ParseIntOrNull(args[++i]);
                        break;
                    case "--remote-host" when i + 1 < args.Length:
                        IPAddress.TryParse(args[++i], out remoteHost);
                        break;
                    case "--remote-port" when i + 1 < args.Length:
                        remotePort = ParseIntOrNull(args[++i]);
                        break;
                    case "--reply-to" when i + 1 < args.Length:
                        replyTo = args[++i];
                        break;
                    case "--relay-socket" when i + 1 < args.Length:
                        relaySocketPath = args[++i];
                        break;
                    case "--local-relay-socket" when i + 1 < args.Length:
                        localRelaySocketPath = args[++i];
                        break;
                    case "--max-direction-magnitude" when i + 1 < args.Length:
                        if (float.TryParse(args[++i], out float parsedMagnitude))
                        {
                            maxDirectionMagnitude = parsedMagnitude;
                        }
                        break;
                    case "--pulses-per-second" when i + 1 < args.Length:
                        if (float.TryParse(args[++i], System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out float parsedPps))
                        {
                            pulsesPerSecond = parsedPps;
                        }
                        else
                        {
                            pulsesPerSecond = -1f; // rejected below
                        }
                        break;
                    case "--joint-local-port" when i + 1 < args.Length:
                        jointLocalPort = ParseIntOrNull(args[++i]);
                        break;
                    case "--profile-path" when i + 1 < args.Length:
                        profilePath = args[++i];
                        break;
                    case "--record-control" when i + 1 < args.Length:
                        recordControlPath = args[++i];
                        break;
                    case "--uplink-control" when i + 1 < args.Length:
                        uplinkControlPath = args[++i];
                        break;
                    case "--uplink-traces" when i + 1 < args.Length:
                        uplinkTracesRoot = args[++i];
                        break;
                    case "--discovery-port" when i + 1 < args.Length:
                        discoveryPort = ParseIntOrNull(args[++i]) ?? -1;
                        break;
                    case "--auto-record":
                        autoRecord = true;
                        break;
                    case "--auto-record-idle-seconds" when i + 1 < args.Length:
                        auto.IdleSeconds = Number(args[i], args[++i]);
                        break;
                    case "--auto-record-max-minutes" when i + 1 < args.Length:
                        auto.MaxMinutes = Number(args[i], args[++i]);
                        break;
                    case "--auto-record-stop-free-gb" when i + 1 < args.Length:
                        auto.StopFreeGigabytes = Number(args[i], args[++i]);
                        break;
                    case "--auto-record-start-free-gb" when i + 1 < args.Length:
                        auto.StartFreeGigabytes = Number(args[i], args[++i]);
                        break;
                    case "--auto-record-driver-wait-seconds" when i + 1 < args.Length:
                        auto.DriverWaitSeconds = Number(args[i], args[++i]);
                        break;
                    case "--auto-record-min-split-seconds" when i + 1 < args.Length:
                        auto.MinSplitSeconds = Number(args[i], args[++i]);
                        break;
                    case "--auto-record-headset-seconds" when i + 1 < args.Length:
                        auto.HeadsetSeconds = Number(args[i], args[++i]);
                        break;
                    case "--auto-record-root" when i + 1 < args.Length:
                        auto.RecordingsRoot = args[++i];
                        break;
                    case "--auto-record-profile" when i + 1 < args.Length:
                        auto.ProfilePath = args[++i];
                        break;
                    case "--auto-record-writer" when i + 1 < args.Length:
                        // Another writer of the session to wait for before completing it (the Isaac renderer, docs/adr/0034 J5).
                        if (WriterWait.TryParse(args[++i], out WriterWait writer, out string writerError)) auto.Writers.Add(writer);
                        else autoError ??= writerError + ".";
                        break;
                    case "--auto-record-source" when i + 1 < args.Length:
                        // What the robot is: robot (the default), or isaac when the relay is Isaac's (docs/adr/0034 decision 6).
                        auto.Source = args[++i];
                        break;
                    case "--build-info-robothost" when i + 1 < args.Length:
                        auto.RobotHostBuildInfoPath = args[++i];
                        break;
                    case "--build-info-driver" when i + 1 < args.Length:
                        auto.DriverBuildInfoPath = args[++i];
                        break;
                    case "--rest-pose-deg" when i + 1 < args.Length:
                        if (ArmPowerOptions.TryParseRestPose(args[++i], out double[]? rest, out string? restError))
                        {
                            power.RestPoseDegrees = rest;
                        }
                        else
                        {
                            autoError ??= restError + ".";
                        }

                        break;
                    case "--park-speed-rad-per-sec" when i + 1 < args.Length:
                        power.ParkSpeedRadPerSec = Number(args[i], args[++i]);
                        break;
                    case "--park-tolerance-deg" when i + 1 < args.Length:
                        power.ToleranceDegrees = Number(args[i], args[++i]);
                        break;
                    case "--park-contact-deg" when i + 1 < args.Length:
                        power.RestContactDegrees = Number(args[i], args[++i]);
                        break;
                    case "--park-timeout-seconds" when i + 1 < args.Length:
                        power.ParkTimeoutSeconds = Number(args[i], args[++i]);
                        break;
                    case "--scene" when i + 1 < args.Length:
                        scenePath = args[++i];
                        break;
                    case "--scan" when i + 1 < args.Length:
                        scanPath = args[++i];
                        break;
                    case "--live-reports" when i + 1 < args.Length:
                        liveReports = args[++i];
                        break;
                    case "--live-start-after" when i + 1 < args.Length:
                        liveStartAfter = Number(args[i], args[++i]);
                        break;
                    case "--own-changes" when i + 1 < args.Length:
                        ownChanges = args[++i];
                        break;
                    case "--follow-robot" when i + 1 < args.Length:
                        followRobot = args[++i];
                        break;
                    case "--corrector" when i + 1 < args.Length:
                        corrector = args[++i];
                        break;
                    case "--command-delay-ms" when i + 1 < args.Length:
                        commandDelay = Number(args[i], args[++i]);
                        break;
                    case "--live-scan-sha" when i + 1 < args.Length:
                        liveScanSha = args[++i];
                        break;
                    case "--live-starts" when i + 1 < args.Length:
                        liveStarts = args[++i];
                        break;
                    case "--scene-seed" when i + 1 < args.Length:
                        string seedText = args[++i];
                        if (seedText != "auto")
                        {
                            if (ulong.TryParse(seedText, System.Globalization.NumberStyles.None, System.Globalization.CultureInfo.InvariantCulture, out ulong seed)) sceneSeed = seed;
                            else autoError ??= $"--scene-seed '{seedText}' is a whole number or auto.";
                        }

                        break;
                    case "--world-socket" when i + 1 < args.Length:
                        worldSocket = args[++i];
                        break;
                    case "--local-world-socket" when i + 1 < args.Length:
                        localWorldSocket = args[++i];
                        break;
                    case "--world-timeout" when i + 1 < args.Length:
                        worldTimeout = Number(args[i], args[++i]);
                        break;
                    case "--scenarios" when i + 1 < args.Length:
                        scenarios = args[++i];
                        break;
                    case "--scenario-start-free-gb" when i + 1 < args.Length:
                        scenarioStartFree = Number(args[i], args[++i]);
                        break;
                    case "--scenario-stop-free-gb" when i + 1 < args.Length:
                        scenarioStopFree = Number(args[i], args[++i]);
                        break;
                    case "--command-gate" when i + 1 < args.Length:
                        commandGate = args[++i];
                        break;
                    case "--command-gate-deadline-ms" when i + 1 < args.Length:
                        gateDeadlineMs = Number(args[i], args[++i]);
                        break;
                    case "--command-gate-fail-closed":
                        gateFailClosed = true;
                        break;
                    case "--command-gate-on-real-robot":
                        gateOnRealRobot = true;
                        break;
                    case "--recon-dir" when i + 1 < args.Length:
                        reconDir = args[++i];
                        break;
                    case "--recon-port" when i + 1 < args.Length:
                        reconPort = ParseIntOrNull(args[++i]) ?? -1;
                        break;
                    case "--recon-max-mbps" when i + 1 < args.Length:
                        reconMax = Number(args[i], args[++i]);
                        break;
                    case "--recon-busy-mbps" when i + 1 < args.Length:
                        reconBusy = Number(args[i], args[++i]);
                        break;
                    case "--joint-observer-port" when i + 1 < args.Length:
                        observerPort = ParseIntOrNull(args[++i]) ?? -1;
                        break;
                    case "--host-check-onfail" when i + 1 < args.Length:
                        string onFailText = args[++i];
                        if (onFailText == "clamp") onFail = Plant.HostCheckOnFail.Clamp;
                        else if (onFailText == "refuse") onFail = Plant.HostCheckOnFail.Refuse;
                        else autoError ??= $"--host-check-onfail is clamp or refuse, not '{onFailText}'.";
                        break;
                }
            }

            if (localPort is null || relaySocketPath is null || localRelaySocketPath is null ||
                maxDirectionMagnitude is <= 0f || jointLocalPort is <= 0 || pulsesPerSecond is <= 0f || discoveryPort is <= 0 or > 65535)
            {
                error = "Missing or invalid required argument (--max-direction-magnitude, " +
                    "--pulses-per-second, --joint-local-port and --discovery-port, if given, must be positive).";
                return null;
            }

            if (replyTo != "sender" && replyTo != "fixed")
            {
                error = $"--reply-to must be 'sender' or 'fixed', not '{replyTo}'.";
                return null;
            }

            // A host without a port (or the reverse) is a typo, not a choice -- reject it rather
            // than silently replying nowhere until the first command arrives.
            if ((remoteHost is null) != (remotePort is null))
            {
                error = "--remote-host and --remote-port must be given together (and the host must be an IP address).";
                return null;
            }

            bool replyToSender = replyTo == "sender";
            if (!replyToSender && remoteHost is null)
            {
                error = "--reply-to fixed needs --remote-host and --remote-port.";
                return null;
            }

            if (autoError != null)
            {
                error = autoError;
                return null;
            }

            if (autoRecord)
            {
                if (recordControlPath is null || jointLocalPort is null)
                {
                    error = "--auto-record needs --record-control and --joint-local-port.";
                    return null;
                }

                auto.ProfilePath ??= profilePath;
                string? invalid = auto.Validate();
                if (invalid != null)
                {
                    error = invalid + ".";
                    return null;
                }
            }

            if (scenePath != null && worldSocket == null)
            {
                error = "--scene needs --world-socket (the Isaac bridge's world, docs/adr/0034 decision 7).";
                return null;
            }

            if (scanPath != null)
            {
                if (scenePath != null || sceneSeed != null)
                {
                    error = "--scan is a world of its own, with nothing drawn: not together with --scene or --scene-seed.";
                    return null;
                }

                if (worldSocket == null || jointLocalPort == null)
                {
                    error = "--scan needs --world-socket (the Isaac bridge's world, started with the same --scan) and --joint-local-port (the headset's).";
                    return null;
                }

                if (reconDir == null || reconPort == null)
                {
                    error = "--scan needs --recon-dir and --recon-port: the headset fetches the scan it draws from there (the same file, as the folder's current.tscan).";
                    return null;
                }
            }

            if (liveReports == null)
            {
                if (corrector != null || ownChanges != null || followRobot != null || liveScanSha != null || liveStarts != null || liveStartAfter != null || commandDelay != null)
                {
                    error = "--corrector, --own-changes, --follow-robot, --command-delay-ms, --live-start-after, --live-scan-sha and --live-starts need --live-reports.";
                    return null;
                }
            }
            else
            {
                bool socket = liveReports.StartsWith(Live.LiveReportSocket.Prefix, StringComparison.Ordinal);
                corrector ??= "at-rest";
                error = scanPath == null ? "--live-reports needs --scan: only a scanned table can be corrected by the live scan."
                    : liveReports.Length == 0 || liveReports == Live.LiveReportSocket.Prefix ? "--live-reports is a file, or unix: and a socket's path."
                    : !Teleop.Core.Registry.Registries.SceneCorrectors.ContainsKey(corrector)
                        ? $"--corrector '{corrector}' does not exist: {string.Join(", ", Teleop.Core.Registry.Registries.SceneCorrectors.Keys)}."
                    : ownChanges != null && ownChanges != "keep-until-real-moves" && ownChanges != "set-back-to-real"
                        ? $"--own-changes is keep-until-real-moves or set-back-to-real, not '{ownChanges}'."
                    : followRobot != null && followRobot != "on" && followRobot != "off" ? $"--follow-robot is on or off, not '{followRobot}'."
                    : liveScanSha != null && liveScanSha != "any" ? $"--live-scan-sha is 'any' or left out, not '{liveScanSha}'."
                    : liveScanSha != null && socket ? "--live-scan-sha any is for a recorded file only: a running live scan must follow the scan that is served."
                    : liveStartAfter != null && socket ? "--live-start-after is for a recorded file only."
                    : liveStartAfter < 0 || commandDelay < 0 ? "--live-start-after and --command-delay-ms cannot be negative."
                    : null;
                if (error != null) return null;
            }

            if (scenarios != null && !autoRecord)
            {
                error = "--scenarios needs --auto-record (a take is completed as an automatic session is).";
                return null;
            }

            if ((scenarioStartFree != null || scenarioStopFree != null) && scenarios == null)
            {
                error = "--scenario-start-free-gb and --scenario-stop-free-gb need --scenarios.";
                return null;
            }

            // ScenarioRecorder's defaults stand in for an omitted one.
            double startFree = scenarioStartFree ?? 25, stopFree = scenarioStopFree ?? 21;
            if (!(stopFree >= 0) || !(startFree >= stopFree))
            {
                error = $"the scenario free-disk thresholds must be zero or more, start ({startFree} GB) at least stop ({stopFree} GB).";
                return null;
            }

            // The command gate (docs/adr/0038 N) holds the arm on another process's word, so it is off unless asked for, and on
            // anything but the twin it also needs its own explicit flag: a copied command line cannot switch it on at the robot.
            if (commandGate == null && (gateDeadlineMs != null || gateFailClosed || gateOnRealRobot))
            {
                error = "--command-gate-deadline-ms, --command-gate-fail-closed and --command-gate-on-real-robot need --command-gate.";
                return null;
            }

            if (commandGate != null)
            {
                if (!Gate.CommandGate.TryParseSpec(commandGate, out _, out _, out _, out _, out string? gateError))
                {
                    error = gateError + ".";
                    return null;
                }

                if (gateDeadlineMs is not null && !(gateDeadlineMs > 0 && gateDeadlineMs <= 100))
                {
                    error = "--command-gate-deadline-ms is more than 0 and at most 100.";
                    return null;
                }

                if (!(autoRecord && auto.Source == "isaac") && !gateOnRealRobot)
                {
                    error = "--command-gate is for the twin (--auto-record --auto-record-source isaac); on the real robot it also needs " +
                        "--command-gate-on-real-robot, after the review docs/adr/0038 N asks for.";
                    return null;
                }
            }

            if (reconDir == null && (reconPort != null || reconMax != null || reconBusy != null))
            {
                error = "--recon-port, --recon-max-mbps and --recon-busy-mbps need --recon-dir.";
                return null;
            }

            if ((reconDir != null || observerPort != null) && jointLocalPort == null)
            {
                error = "--recon-dir and --joint-observer-port need --joint-local-port (the status and the stream are the joint port's).";
                return null;
            }

            if (reconPort is <= 0 or > 65535 || observerPort is <= 0 or > 65535)
            {
                error = "--recon-port and --joint-observer-port are ports, 1..65535.";
                return null;
            }

            if (reconMax is not null && !(reconMax > 0) || reconBusy is not null && !(reconBusy > 0))
            {
                error = "--recon-max-mbps and --recon-busy-mbps are above 0.";
                return null;
            }

            string? powerInvalid = power.Validate();
            if (powerInvalid != null)
            {
                error = powerInvalid + ".";
                return null;
            }

            error = null;
            return new RobotHostArgs(
                localPort.Value, remoteHost, remotePort, replyToSender, relaySocketPath, localRelaySocketPath,
                maxDirectionMagnitude, jointLocalPort, profilePath, pulsesPerSecond, recordControlPath, uplinkControlPath, discoveryPort,
                autoRecord ? auto : null, power)
            {
                UplinkTracesRoot = uplinkTracesRoot,
                ScenePath = scenePath,
                SceneSeed = sceneSeed,
                ScanPath = scanPath,
                LiveReports = liveReports,
                LiveStartAfterSeconds = liveStartAfter ?? 2,
                Corrector = corrector,
                CommandDelayMs = commandDelay ?? 500,
                OwnChanges = ownChanges == "set-back-to-real" ? Teleop.Core.Types.OwnChanges.SetBackToReal : Teleop.Core.Types.OwnChanges.KeepUntilRealMoves,
                FollowRobot = followRobot == "on",
                LiveAnyScan = liveScanSha != null,
                LiveStartsPath = liveStarts,
                WorldSocketPath = worldSocket,
                LocalWorldSocketPath = localWorldSocket ?? (worldSocket != null ? worldSocket + ".robothost" : null),
                WorldTimeoutSeconds = worldTimeout,
                ScenariosRoot = scenarios,
                ScenarioStartFreeGigabytes = scenarioStartFree,
                ScenarioStopFreeGigabytes = scenarioStopFree,
                CommandGate = commandGate,
                CommandGateDeadlineMs = gateDeadlineMs ?? 5,
                CommandGateFailClosed = gateFailClosed,
                CommandGateOnRealRobot = gateOnRealRobot,
                HostCheckOnFail = onFail,
                ReconDir = reconDir,
                ReconPort = reconPort,
                ReconMaxMbps = reconMax ?? 16,
                ReconBusyMbps = reconBusy ?? 2,
                JointObserverPort = observerPort,
            };
        }

        private static int? ParseIntOrNull(string s) => int.TryParse(s, out int value) ? value : null;
    }
}
