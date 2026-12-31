using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Net;
using System.Security.Cryptography;
using System.Text.Json;
using System.Threading;
using Teleop.Core.Contracts;
using Teleop.Core.Transport;
using Teleop.Eval.BuildProfile;
using Teleop.Eval.JointProbe;
using Teleop.Eval.Net;
using Teleop.Eval.Time;
using Teleop.RobotArm.Collision;
using Teleop.RobotArm.Kinematics;
using Teleop.RobotArm.Operator;
using Teleop.RobotArm.Types;
using Teleop.RobotArm.Wire;
using Teleop.RobotArm.World;

namespace Teleop.Eval.Beside
{
    /// <summary>
    /// One scripted hand on two hosts, the robot's and its simulated copy's (docs/adr/0041 section 8), with the app's own classes: the
    /// hand of <c>scan-probe</c> (<see cref="OperatorHand"/>, the plan of <c>scan_chain_plan.py</c>), <see cref="CommandFan"/> and
    /// <see cref="BesideRobot"/>. Writes <c>drive.jsonl</c> (every command with the sha256 of its bytes, every change of stage or
    /// text, both arms ten times a second) and <c>summary.json</c>: counts and times, never a latency figure;
    /// and <c>received-robot.txt</c>, <c>received-copy.txt</c>: what each host sent the headset, for a film (<see cref="ReceivedLog"/>).
    /// All times are the machine's monotonic clock in seconds, and seconds since the first command.
    /// </summary>
    internal static class BesideDriveCommand
    {
        public const int Done = 0, Failed = 1, NeverTogether = 4, NotTogetherWhenItShouldBe = 5, BadUsage = 64;

        /// <summary>So long after the end of a mute the copy may take to be together with the robot again.</summary>
        public const double BackWithinSeconds = 5;

        private const double ArmsEverySeconds = 0.1, StopSeconds = 0.8, HandWaitSeconds = 5;
        private const int HandSteps = 10;
        private const byte HandApplied = 0; // docs/adr/0031 amendment 2: what a host answers to a move by hand

        private static string HandSaid(byte outcome) => outcome switch { HandApplied => "applied", 1 => "in the arm's way", 3 => "off the table", 6 => "the arm touches it", 7 => "busy", 9 => "no answer from the simulation", _ => "outcome " + outcome };
        private const string Usage = "usage: beside-drive --robot <host:port> --copy <host:port>|none --plan <plan.json> --out <dir> [--robot-network none|<profile>] "
            + "[--copy-network none|<profile>] [--seed N] [--copy-mute-at S [--copy-mute-for S]] [--settle S] [--quiet S] [--wait S] [--profile <jetrover.json>]";

        internal sealed class Options
        {
            public IPEndPoint? Robot, Copy;
            public string Plan = "", Out = "", Profile = "core/RobotProfiles/jetrover.json", RobotNetwork = "none", CopyNetwork = "none";
            public ulong Seed = 1;
            public double MuteAt = double.PositiveInfinity, MuteFor = double.PositiveInfinity, Settle = 1, Quiet, Wait = 30;

            /// <summary>Whether the copy has to be together with the robot this long after the first command.</summary>
            public bool ShouldBeTogether(double seconds) => Copy != null && (seconds < MuteAt || seconds > MuteAt + MuteFor + BackWithinSeconds);

            public static Options Parse(string[] args)
            {
                var o = new Options();
                bool copySaid = false;
                for (int i = 1; i < args.Length; i++)
                {
                    string name = args[i];
                    string Next() => i + 1 < args.Length ? args[++i] : throw new ArgumentException($"{name} needs a value");
                    double Seconds() => double.TryParse(Next(), NumberStyles.Float, CultureInfo.InvariantCulture, out double v) && v >= 0 ? v : throw new ArgumentException($"{name} takes seconds");
                    switch (name)
                    {
                        case "--robot": o.Robot = EndPoint(Next()); break;
                        case "--copy": copySaid = true; string to = Next(); o.Copy = to == "none" ? null : EndPoint(to); break;
                        case "--plan": o.Plan = Next(); break;
                        case "--out": o.Out = Next(); break;
                        case "--profile": o.Profile = Next(); break;
                        case "--robot-network": o.RobotNetwork = Next(); break;
                        case "--copy-network": o.CopyNetwork = Next(); break;
                        case "--seed": o.Seed = ulong.Parse(Next(), CultureInfo.InvariantCulture); break;
                        case "--copy-mute-at": o.MuteAt = Seconds(); break;
                        case "--copy-mute-for": o.MuteFor = Seconds(); break;
                        case "--settle": o.Settle = Seconds(); break;
                        case "--quiet": o.Quiet = Seconds(); break;
                        case "--wait": o.Wait = Seconds(); break;
                        default: throw new ArgumentException($"unknown argument {name}");
                    }
                }

                if (o.Robot == null || !copySaid || o.Plan == "" || o.Out == "") throw new ArgumentException("--robot, --copy, --plan and --out are needed");
                if (o.Copy == null && (o.CopyNetwork != "none" || !double.IsPositiveInfinity(o.MuteAt))) throw new ArgumentException("there is no copy to disturb");
                return o;
            }

            private static IPEndPoint EndPoint(string text)
            {
                int colon = text.LastIndexOf(':');
                if (colon <= 0 || !int.TryParse(text.AsSpan(colon + 1), NumberStyles.None, CultureInfo.InvariantCulture, out int port) || port is < 1 or > 65535)
                {
                    throw new ArgumentException($"'{text}' is not host:port");
                }

                string host = text.Substring(0, colon);
                IPAddress address = IPAddress.TryParse(host, out IPAddress? ip) ? ip
                    : Dns.GetHostAddresses(host).FirstOrDefault(a => a.AddressFamily == System.Net.Sockets.AddressFamily.InterNetwork) ?? throw new ArgumentException($"no address for '{host}'");
                return new IPEndPoint(address, port);
            }
        }

        /// <summary>
        /// Of the plan only its pushes (way, push and back, each knots of seconds, x, y, z, pitch, roll) and what somebody at the real
        /// table moves after them: a thing by its number there, <c>target</c> being the scan's number for it.
        /// </summary>
        internal sealed class DrivePlan
        {
            public List<Push> pushes { get; set; } = new List<Push>();
            public List<HandMove> by_hand { get; set; } = new List<HandMove>();

            public sealed class HandMove
            {
                public int target { get; set; }
                public int real_id { get; set; }
                public double x { get; set; }
                public double y { get; set; }
                public double turn_deg { get; set; }
                public double seconds { get; set; } = 1;
                public double quiet { get; set; } = 25;
            }

            public sealed class Push
            {
                public int target { get; set; }
                public double[][] way { get; set; } = Array.Empty<double[]>();
                public double[][] push { get; set; } = Array.Empty<double[]>();
                public double[][] back { get; set; } = Array.Empty<double[]>();
            }

            public static DrivePlan Load(string path)
            {
                DrivePlan plan = JsonSerializer.Deserialize<DrivePlan>(File.ReadAllText(path)) ?? new DrivePlan();
                if (plan.pushes.Count == 0) throw new ArgumentException($"{path} has no pushes");
                foreach (double[][] knots in plan.pushes.SelectMany(p => new[] { p.way, p.push, p.back }))
                {
                    if (knots.Length == 0 || knots.Any(k => k.Length != 6)) throw new ArgumentException($"{path}: way, push and back are knots of six numbers");
                }

                return plan;
            }
        }

        public static int Run(string[] args)
        {
            Options o;
            DrivePlan plan;
            INetworkImpairment[][] networks;
            try
            {
                o = Options.Parse(args);
                plan = DrivePlan.Load(o.Plan);
                networks = new[] { o.RobotNetwork, o.RobotNetwork, o.CopyNetwork, o.CopyNetwork }.Select(Impairments).ToArray();
            }
            catch (Exception e) when (e is ArgumentException or FormatException or OverflowException or IOException or JsonException or System.Net.Sockets.SocketException)
            {
                Console.Error.WriteLine($"error: {e.Message}\n{Usage}");
                return BadUsage;
            }

            Directory.CreateDirectory(o.Out);
            var clock = new MonotonicClock();
            using var robotSocket = new UdpTransport(0, o.Robot!, JointDatagram.MaxBytes, clock);
            using UdpTransport? copySocket = o.Copy == null ? null : new UdpTransport(0, o.Copy, JointDatagram.MaxBytes, clock);
            var mute = copySocket == null ? null : new MutedTransport(copySocket);
            using var drive = new StreamWriter(Path.Combine(o.Out, "drive.jsonl"));
            using ReceivedLog fromRobot = ReceivedLog.Create(Path.Combine(o.Out, "received-robot.txt"));
            using ReceivedLog? fromCopy = o.Copy == null ? null : ReceivedLog.Create(Path.Combine(o.Out, "received-copy.txt"));
            var run = new Drive(o, clock, RobotArmProfileJson.Load(o.Profile), Through(robotSocket, networks[0], networks[1], o.Seed),
                mute == null ? null : Through(mute, networks[2], networks[3], o.Seed + 2), mute, robotSocket, drive, fromRobot, fromCopy);
            int code;
            try
            {
                code = run.Go(plan);
            }
            catch (Exception e) when (e is not OutOfMemoryException)
            {
                Console.Error.WriteLine($"[beside-drive] error: {e.Message}");
                code = Failed;
            }

            string summary = run.Summary(code);
            File.WriteAllText(Path.Combine(o.Out, "summary.json"), summary + "\n");
            Console.WriteLine(summary);
            return code;
        }

        private static INetworkImpairment[] Impairments(string name)
        {
            if (name == "none") return Array.Empty<INetworkImpairment>();
            return NetworkProfileCatalog.TryResolveImpairments(name, Stopwatch.Frequency, out INetworkImpairment[] made, out string? error) ? made : throw new ArgumentException(error);
        }

        private static ITransport Through(ITransport link, INetworkImpairment[] up, INetworkImpairment[] down, ulong seed) =>
            up.Length == 0 ? link : new BesideNetwork(link, up, down, seed);

        private sealed class Drive
        {
            private readonly Options _o;
            private readonly MonotonicClock _clock;
            private readonly RobotArmProfile _profile;
            private readonly BesideLink _robot;
            private readonly BesideLink? _copy;
            private readonly MutedTransport? _mute;
            private readonly ITransport _table; // the robot's host without the emulated network: who stands at its table is there
            private readonly CommandFan _fan;
            private readonly BesideRobot _beside;
            private readonly StreamWriter _out;
            private readonly byte[] _command = new byte[JointDatagram.MaxBytes];
            private readonly List<object> _stages = new List<object>(), _pushes = new List<object>(), _byHand = new List<object>();
            private readonly double[] _secondsIn = new double[5];
            private OperatorHand? _hand;
            private double[] _at = Array.Empty<double>();
            private uint _sequence, _edit = (uint)(DateTime.UtcNow.Ticks / 10_000 % 1_000_000_000) | 1u;
            private bool _paused;
            private long _epoch, _frames, _lastTick, _armsAt = long.MinValue;
            private double _first = double.NaN, _last = double.NaN, _apart, _longestGap;
            private BesideStage _stage = (BesideStage)255;
            private string? _text;

            public Drive(Options o, MonotonicClock clock, RobotArmProfile profile, ITransport robot, ITransport? copy, MutedTransport? mute, ITransport table, StreamWriter drive, ReceivedLog fromRobot, ReceivedLog? fromCopy)
            {
                (_o, _clock, _profile, _mute, _table, _out) = (o, clock, profile, mute, table, drive);
                int[] motors = ScanProbeCommand.ArmMotors(profile);
                _robot = new BesideLink(robot, clock.TicksPerSecond, motors, fromRobot);
                _copy = copy == null ? null : new BesideLink(copy, clock.TicksPerSecond, motors, fromCopy);
                _fan = new CommandFan(robot, copy);
                _beside = new BesideRobot(copy != null, clock.TicksPerSecond);
            }

            private double Seconds(long ticks) => ticks / (double)_clock.TicksPerSecond;

            private void Write(object line) => _out.WriteLine(JsonSerializer.Serialize(line));

            public int Go(DrivePlan plan)
            {
                long began = _clock.NowTicks;
                _lastTick = began;
                _robot.SetMode(OperatorMotionMode.On, began);
                _copy?.SetMode(OperatorMotionMode.On, began);
                bool Ready()
                {
                    BesideHost r = _robot.Host(_clock.NowTicks);
                    return r.Synced && r.MayCommand && r.ArmMeasured && (_copy == null || _beside.Stage == BesideStage.Together);
                }

                while (!Ready())
                {
                    if (Seconds(_clock.NowTicks - began) > _o.Wait)
                    {
                        BesideHost r = _robot.Host(_clock.NowTicks);
                        bool robot = r.Synced && r.MayCommand && r.ArmMeasured;
                        Console.Error.WriteLine($"[beside-drive] after {_o.Wait:0.#} s: " + (robot ? _beside.Text : "the robot's host isn't ready for commands"));
                        return robot ? NeverTogether : Failed;
                    }

                    Frame();
                    Thread.Sleep(5);
                }

                ReadOnlySpan<float> q = _robot.Arm;
                var start = new ArmPose(q[0], q[1], q[2], q[3], q[4]);
                _hand = new OperatorHand(_profile, start);
                System.Numerics.Vector3 wrist = ArmKinematics.Forward(_profile, start.BaseYaw, start.Proximal, start.Distal);
                _at = new double[] { wrist.X, wrist.Y, wrist.Z, start.Proximal + start.Distal + start.Wrist, start.Roll };
                _epoch = _clock.NowTicks;
                Hold(_o.Settle);
                foreach (DrivePlan.Push p in plan.pushes)
                {
                    double from = Seconds(_clock.NowTicks);
                    Follow(p.way);
                    double at = Seconds(_clock.NowTicks);
                    Follow(p.push);
                    Hold(StopSeconds);
                    double back = Seconds(_clock.NowTicks);
                    Follow(p.back);
                    _pushes.Add(new { p.target, way = from, push = at, back, end = Seconds(_clock.NowTicks) });
                    if (_o.Quiet > 0) Hold(_o.Quiet); // the hand stays where it began, away from the table's things: time for the live scan
                }

                bool moved = true;
                foreach (DrivePlan.HandMove m in plan.by_hand) moved &= MoveByHand(m);
                Hold(_o.Settle);
                for (long end = _clock.NowTicks + _clock.TicksPerSecond / 2; _clock.NowTicks < end; Thread.Sleep(5)) Frame(); // what an emulated network still holds
                if (!moved || (_o.RobotNetwork == "none" && _fan.RobotRefused > 0)) return Failed;
                bool together = _apart == 0 && (!_o.ShouldBeTogether(_last - _first) || _beside.Stage == BesideStage.Together);
                return together ? Done : NotTogetherWhenItShouldBe;
            }

            /// <summary>
            /// Somebody at the robot's own table takes a thing elsewhere in small steps, and only that table's host is told. It takes such a
            /// move only while the operator's motion is off, so the operator pauses the robot for it: the hand and both arms stand still.
            /// </summary>
            private bool MoveByHand(DrivePlan.HandMove m)
            {
                _paused = true;
                double paused = Seconds(_clock.NowTicks);
                while (!_robot.World.EditsAllowed && Seconds(_clock.NowTicks) - paused < HandWaitSeconds)
                {
                    _robot.SetMode(OperatorMotionMode.Paused, _clock.NowTicks);
                    Hold(0.2);
                }

                Hold(0.3); // the newest places
                double from = Seconds(_clock.NowTicks);
                ObjectPose? stood = _robot.Where((byte)m.real_id);
                if (stood is ObjectPose s && _robot.World.EditsAllowed)
                {
                    var was = new System.Numerics.Quaternion(s.Qx, s.Qy, s.Qz, s.Qw);
                    for (int k = 1; k <= HandSteps; k++)
                    {
                        float part = k / (float)HandSteps;
                        System.Numerics.Quaternion q = System.Numerics.Quaternion.Normalize(
                            System.Numerics.Quaternion.CreateFromAxisAngle(System.Numerics.Vector3.UnitZ, (float)(m.turn_deg * Math.PI / 180) * part) * was);
                        // The height means nothing: the simulator sets the thing down.
                        var pose = new ObjectPose((byte)m.real_id, 0, s.X + ((float)m.x - s.X) * part, s.Y + ((float)m.y - s.Y) * part, 0.2f, q.W, q.X, q.Y, q.Z);
                        long now = _clock.NowTicks;
                        _edit += 2;
                        if (WorldCodec.TryEncodeEdit(WorldEditOp.Move, pose.Id, _edit, now, pose, _command, out int n)) _table.Send(_command.AsSpan(0, n), now);
                        Hold(m.seconds / HandSteps);
                    }
                }

                double end = Seconds(_clock.NowTicks);
                while ((_robot.World.EditSequence != _edit || !_robot.World.EditsAllowed) && Seconds(_clock.NowTicks) - end < 2) Hold(0.05);
                WorldStatus said = _robot.World;
                bool done = stood != null && said.EditSequence == _edit && said.EditOutcome == HandApplied;
                for (int k = 0; k < 3; k++) // said more than once: the network may lose it
                {
                    _robot.SetMode(OperatorMotionMode.On, _clock.NowTicks);
                    Hold(0.1);
                }

                _paused = false;
                object what = new { m.target, m.real_id, from, end, done, outcome = stood == null ? "it is nowhere" : said.EditSequence == _edit ? HandSaid(said.EditOutcome) : "no answer", paused, on = Seconds(_clock.NowTicks) };
                _byHand.Add(what);
                Write(new { k = "by_hand", what });
                Hold(m.quiet);
                return done;
            }

            private void Hold(double seconds) => Follow(new[] { _at.Prepend(0).ToArray() }, seconds);

            private void Follow(double[][] knots) => Follow(knots, knots[^1][0]);

            private void Follow(double[][] knots, double seconds)
            {
                for (int k = 0; k / OperatorHand.FramesPerSecond <= seconds; k++, _frames++)
                {
                    _at = OperatorHand.At(knots, k / OperatorHand.FramesPerSecond);
                    long now = Frame();
                    ArmSolution answer = _hand!.Frame(_at);
                    if (_hand.Sends(_frames / OperatorHand.FramesPerSecond) && !_paused) Command(_hand.Command(answer), now);
                    double wait = Seconds(_epoch - _clock.NowTicks) + (_frames + 1) / OperatorHand.FramesPerSecond;
                    if (wait > 0) Thread.Sleep(TimeSpan.FromSeconds(wait));
                    else if (wait < -0.1) _epoch -= (long)(wait * _clock.TicksPerSecond); // held up: the hand goes on at its own pace
                }
            }

            /// <summary>One display frame up to where a command may go: what the app does each frame.</summary>
            private long Frame()
            {
                long now = _clock.NowTicks;
                double since = double.IsNaN(_first) ? double.NaN : Seconds(now) - _first;
                if (_mute != null) _mute.Muted = since >= _o.MuteAt && since < _o.MuteAt + _o.MuteFor;
                _robot.Tick(now);
                _copy?.Tick(now);
                _beside.Update(now, _robot.Mode, _robot.Host(now), _copy == null ? default : _copy.Host(now), _copy == null ? default : _copy.Table(now));
                double took = Seconds(now - _lastTick);
                _lastTick = now;
                if (!double.IsNaN(since))
                {
                    _secondsIn[(int)_beside.Stage] += took;
                    if (_beside.Stage != BesideStage.Together && _o.ShouldBeTogether(since)) _apart += took;
                }

                if (_beside.Stage != _stage || !ReferenceEquals(_beside.Text, _text))
                {
                    (_stage, _text) = (_beside.Stage, _beside.Text);
                    var change = new { k = "stage", t = Seconds(now), stage = _stage.ToString(), text = _text };
                    _stages.Add(new { change.t, change.stage, change.text });
                    Write(change);
                }

                if (_armsAt == long.MinValue || Seconds(now - _armsAt) >= ArmsEverySeconds)
                {
                    _armsAt = now;
                    Write(new { k = "arms", t = Seconds(now), solid = _beside.DrawCopy ? "copy" : "robot", faint = _beside.DrawFaintRobot,
                        robot = _robot.HasArm ? _robot.Arm.ToArray() : null, copy = _copy is { HasArm: true } ? _copy.Arm.ToArray() : null });
                }

                return now;
            }

            private void Command(JointTarget[] targets, long now)
            {
                if (!JointCommandCodec.TryEncode(++_sequence, now, targets, _command, out int n)) throw new InvalidOperationException("the command does not fit a datagram");
                ReadOnlySpan<byte> bytes = _command.AsSpan(0, n);
                bool toCopy = _beside.CommandCopy;
                bool robot = _fan.Send(bytes, now, toCopy);
                double at = Seconds(now);
                if (double.IsNaN(_first)) _first = at;
                else _longestGap = Math.Max(_longestGap, at - _last);
                _last = at;
                // robot, copy: whether that link took it. An emulated network that loses it at once says no.
                Write(new { k = "command", t = at, seq = _sequence, capture = now, sha256 = Convert.ToHexString(SHA256.HashData(bytes)).ToLowerInvariant(), robot, copy_told = toCopy, copy = _fan.CopyTookLast });
            }

            public string Summary(int code)
            {
                object Number(double v) => double.IsFinite(v) ? v : "none";
                return JsonSerializer.Serialize(new
                {
                    exit = code,
                    commands = _fan.RobotSent, robot_refused = _fan.RobotRefused,
                    copy_sent = _fan.CopySent, copy_refused = _fan.CopyRefused, copy_threw = _fan.CopyThrew,
                    first_command = Number(_first), last_command = Number(_last), longest_between_commands_s = _longestGap,
                    not_together_when_it_should_be_s = _apart,
                    seconds_in = Enum.GetValues<BesideStage>().ToDictionary(s => s.ToString(), s => _secondsIn[(int)s]),
                    stages = _stages, pushes = _pushes, by_hand = _byHand,
                    robot_network = _o.RobotNetwork, copy = _o.Copy != null, copy_network = _o.CopyNetwork, seed = _o.Seed,
                    copy_mute_at = Number(_o.MuteAt), copy_mute_for = Number(_o.MuteFor), settle = _o.Settle, quiet = _o.Quiet,
                }, new JsonSerializerOptions { WriteIndented = true });
            }
        }
    }
}
