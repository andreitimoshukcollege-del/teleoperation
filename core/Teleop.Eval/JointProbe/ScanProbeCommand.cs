using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Net;
using System.Net.Sockets;
using System.Security.Cryptography;
using System.Text.Json;
using System.Threading;
using Teleop.Core.Types;
using Teleop.Eval.BuildProfile;
using Teleop.Eval.Net;
using Teleop.Eval.Time;
using Teleop.RobotArm.Collision;
using Teleop.RobotArm.Kinematics;
using Teleop.RobotArm.Operator;
using Teleop.RobotArm.Types;
using Teleop.RobotArm.Wire;
using Teleop.RobotArm.World;

namespace Teleop.Eval.JointProbe
{
    /// <summary>
    /// <c>scan-probe</c> (<c>robot/isaac/scan_chain_check.sh</c>, docs/adr/0041): stands in for the headset at a RobotHost that
    /// serves a scanned table simulated in Isaac. Over the headset's own wire it reads the world status, fetches the scan, watches
    /// the untouched table for 5 s, moves one thing by hand with the arm's motion off (onto a free place, then onto another thing;
    /// with motion on it must be refused), pushes one thing as an operator does (a hand path of <c>scan_chain_plan.py</c>, driven live through
    /// the app's own clutch and IK, <see cref="OperatorHand"/>), asks for a RESET with the finger there (must be refused, nothing moved)
    /// and for one on the way back, while the commands go on (all back within 0.2 s). A push that moves its thing less than 30 mm, or tips
    /// it over, is followed by a RESET and the plan's next. It sends no joint command before a status has named this very scan, so it can
    /// never move a real robot. With <c>--every-thing</c> it then pushes every other thing of the plan too and writes what each did.
    /// With <c>--watched</c> nobody moves a thing by hand or asks for RESET: the host is playing reports that say everything stands where it was
    /// scanned. What the arm pushed must stay where it is all the same (practice: a person's own change stands), and a RESET must then put
    /// everything back, for good. With <c>--set-back</c> too the host runs beside the robot (<c>--own-changes set-back-to-real</c>) and must
    /// set the pushed thing back by itself, but only once the arm has left it.
    /// Exits 0 only when every check passes, and 3 when all others do but the plan has nothing that can be pushed: no pass and no fail.
    /// </summary>
    public static partial class ScanProbeCommand
    {
        /// <summary>The exit when nothing on the table can be pushed and all else is right.</summary>
        internal const int NothingToPush = 3;
        internal const double PushedMm = 30, FallTiltDegrees = 30, FallHeightMm = 5, DropMm = 20;
        /// <summary>With <c>--watched</c>: tries before it gives up; the reports played meanwhile are 90 s long.</summary>
        private const int WatchedTries = 3;
        /// <summary>How long a changed thing is watched: the correcting host sets one back about 3 s after the arm has left it.</summary>
        private const int OwnChangeSeconds = 10;
        private const byte OverlapsArm = 1, ArmTouching = 6, Busy = 7, NoOutcome = 255;

        private sealed class Thing
        {
            public int id { get; set; }
            public string name { get; set; } = "";
            public double[] middle { get; set; } = Array.Empty<double>();
            public double limit_mm { get; set; }
        }

        private sealed class Moves
        {
            public int id { get; set; }
            public double[] free { get; set; } = Array.Empty<double>();
            public int on { get; set; }
            public double[]? stack { get; set; }
            public double rise_mm { get; set; }
        }

        /// <summary>One push: three hand paths, each of knots (seconds from its start, wrist x, y, z, pitch, roll).</summary>
        private sealed class Pushing
        {
            public int target { get; set; }
            public double reset_at { get; set; }
            public double[][] way { get; set; } = Array.Empty<double[]>();
            public double[][] push { get; set; } = Array.Empty<double[]>();
            public double[][] back { get; set; } = Array.Empty<double[]>();

            public bool IsWhole => way.Length > 0 && push.Length > 0 && back.Length > 0 && reset_at > 0 && reset_at < back[^1][0]
                && way.Concat(push).Concat(back).All(k => k.Length == 6);
        }

        private sealed class Plan
        {
            public double[] normal { get; set; } = Array.Empty<double>();
            public Moves moves { get; set; } = new Moves();
            public Thing[] things { get; set; } = Array.Empty<Thing>();

            /// <summary>In the order to try them.</summary>
            public Pushing[] pushes { get; set; } = Array.Empty<Pushing>();

            /// <summary>For each thing without a push, by id: why.</summary>
            public Dictionary<string, string> reasons { get; set; } = new Dictionary<string, string>();
        }

        /// <summary>What a push did to its thing. <c>why</c> is "pushed", "falls instead" or "slides under 30 mm".</summary>
        internal readonly struct Push
        {
            public readonly double Mm, Tilt, Height;
            public readonly string Why;

            public Push(double mm, double tilt, double height, string why) => (Mm, Tilt, Height, Why) = (mm, tilt, height, why);
            public bool Pushed => Why == "pushed";
        }

        /// <summary>
        /// docs/metrics.md, "pushable things": moved 30 mm or more at the end, and not fallen. Fallen: tilted over 30 degrees while its middle
        /// rose or sank over 5 mm (a ball that rolls keeps its height), or its middle sank over 20 mm (off what it stood on).
        /// </summary>
        internal static Push Judge(IReadOnlyList<ObjectPose> seen, double[] normal)
        {
            ObjectPose first = seen[0], last = seen[^1];
            double Up(ObjectPose p) => 1000 * (p.X * normal[0] + p.Y * normal[1] + p.Z * normal[2]);
            double Tilt(ObjectPose p)
            {
                ObjectPose r = Relative(p, first);
                // the table's normal, turned by r, against itself
                double x = normal[0], y = normal[1], z = normal[2];
                double tx = 2 * (r.Qy * z - r.Qz * y), ty = 2 * (r.Qz * x - r.Qx * z), tz = 2 * (r.Qx * y - r.Qy * x);
                double ux = x + r.Qw * tx + r.Qy * tz - r.Qz * ty, uy = y + r.Qw * ty + r.Qz * tx - r.Qx * tz, uz = z + r.Qw * tz + r.Qx * ty - r.Qy * tx;
                return Math.Acos(Math.Clamp(ux * x + uy * y + uz * z, -1, 1)) * 180 / Math.PI;
            }

            double mm = 1000 * Distance(last, new double[] { first.X, first.Y, first.Z }), tilt = seen.Max(Tilt);
            double height = seen.Select(p => Up(p) - Up(first)).OrderByDescending(Math.Abs).First();
            bool fell = (tilt > FallTiltDegrees && Math.Abs(height) > FallHeightMm) || seen.Min(p => Up(p) - Up(first)) < -DropMm;
            return new Push(mm, tilt, height, fell ? "falls instead" : mm >= PushedMm ? "pushed" : "slides under 30 mm");
        }

        /// <summary>The exit: 1 when a row fails, else 3 when a row could not be asked (null), else 0.</summary>
        internal static int Exit(IEnumerable<bool?> rows)
        {
            bool?[] all = rows.ToArray();
            return all.Length == 0 || all.Contains(false) ? 1 : all.Contains(null) ? NothingToPush : 0;
        }

        /// <summary>One world snapshot with every thing in it, and when its last part came.</summary>
        private sealed class Frame
        {
            public long Arrived, Sensed;
            public Dictionary<int, ObjectPose> Poses = new Dictionary<int, ObjectPose>();
        }

        private sealed class Session : IDisposable
        {
            private readonly Socket _socket = new Socket(AddressFamily.InterNetwork, SocketType.Dgram, ProtocolType.Udp);
            private readonly IPEndPoint _robot;
            private readonly byte[] _in = new byte[2048], _out = new byte[2048], _sha = new byte[WorldCodec.Sha256Bytes];
            private readonly ObjectPose[] _part = new ObjectPose[WorldCodec.MaxObjectsPerFrame];
            private readonly int _things;
            private long _nextKeepalive, _nextHeartbeat, _nextEdit = long.MaxValue;
            private OperatorMotionMode? _motion;
            private uint _heartbeat, _command, _snapshot;
            private Frame? _open;
            private int _partsLeft;
            private WorldEditOp _op;
            private ObjectPose _pose;

            public readonly List<Frame> Frames = new List<Frame>();
            public readonly ReconStatus Offer = new ReconStatus();
            public WorldStatus? Status;
            public byte[]? StatusSha;

            /// <summary>Keeps what comes for a film of the run, null without one.</summary>
            public ReceivedLog? Received;

            /// <summary>
            /// Whether the operator's motion is on. Said at once when it changes and every second from then on, as the headset does: RobotHost
            /// goes by the last word it has heard, so an end of the messages is no "off". Off here is the app's PAUSE (no commands, the
            /// torque stays). Before it is first switched on nothing is said.
            /// </summary>
            public bool MotionOn
            {
                get => _motion == OperatorMotionMode.On;
                set
                {
                    if (value == MotionOn) return;
                    _motion = value ? OperatorMotionMode.On : OperatorMotionMode.Paused;
                    Received?.Motion(value, Stopwatch.GetTimestamp());
                    _nextHeartbeat = 0;
                }
            }

            public uint EditSequence;
            public byte Outcome = NoOutcome;
            public long OutcomeAt;
            public int Broken;
            private readonly JointSample[] _joints = new JointSample[16];

            /// <summary>The arm's joints as last measured, by motor.</summary>
            public readonly Dictionary<int, double> Joints = new Dictionary<int, double>();

            /// <param name="things">How many a whole frame has; 0 when that changes, as it does while a live scan adds and takes away.</param>
            public Session(IPEndPoint robot, int things)
            {
                _robot = robot;
                _things = things;
                _socket.Bind(new IPEndPoint(IPAddress.Any, 0));
                _socket.ReceiveBufferSize = 1 << 21;
                _socket.Blocking = false;
                EditSequence = (uint)(DateTime.UtcNow.Ticks / 10_000 % 1_000_000_000) | 1u;
            }

            public void Dispose() => _socket.Dispose();

            /// <summary>Asks for everything back where it was scanned; sent again until the status answers, as the headset does.</summary>
            public long Reset() => Edit(WorldEditOp.ResetLayout, default);

            public long Edit(WorldEditOp op, in ObjectPose pose)
            {
                _op = op;
                _pose = pose;
                EditSequence += 2;
                Outcome = NoOutcome;
                _nextEdit = 0;
                long now = Stopwatch.GetTimestamp();
                Pump(now);
                return now;
            }

            public void Command(JointTarget[] targets)
            {
                long now = Stopwatch.GetTimestamp();
                if (JointCommandCodec.TryEncode(++_command, now, targets, _out, out int n)) Send(n);
                else Broken++;
            }

            public void Pump(long now)
            {
                if (now >= _nextKeepalive && JointStateCodec.TryEncodeSubscribe(now, Stopwatch.Frequency, _out, out int n))
                {
                    Send(n);
                    _nextKeepalive = now + Stopwatch.Frequency / 2;
                }

                if (_motion is { } motion && now >= _nextHeartbeat && ArmPowerCodec.TryEncodeRequest(OperatorClientKind.Headset, motion,
                        ArmPowerRequest.None, ++_heartbeat, now, _out, out n))
                {
                    Send(n);
                    _nextHeartbeat = now + Stopwatch.Frequency;
                }

                if (Outcome == NoOutcome && now >= _nextEdit)
                {
                    WorldCodec.TryEncodeEdit(_op, _pose.Id, EditSequence, now, _pose, _out, out n);
                    Send(n);
                    _nextEdit = now + Stopwatch.Frequency / 4;
                }

                while (_socket.Available > 0)
                {
                    int got;
                    try
                    {
                        got = _socket.Receive(_in);
                    }
                    catch (SocketException)
                    {
                        break;
                    }

                    long arrived = Stopwatch.GetTimestamp();
                    Received?.Datagram(_in.AsSpan(0, got), arrived);
                    Take(_in.AsSpan(0, got), arrived);
                }
            }

            private void Send(int n) => _socket.SendTo(_out, 0, n, SocketFlags.None, _robot);

            private void Take(ReadOnlySpan<byte> d, long now)
            {
                if (WorldCodec.TryDecodeStatus(d, out WorldStatus s, _sha, out _))
                {
                    Status = s;
                    StatusSha = (byte[])_sha.Clone();
                    if (s.EditSequence == EditSequence && Outcome == NoOutcome)
                    {
                        Outcome = s.EditOutcome;
                        OutcomeAt = now;
                    }
                }
                else if (WorldCodec.TryDecodeFrame(d, out uint snapshot, out long sensed, out _, out byte parts, _part, out int count))
                {
                    if (_open == null || snapshot != _snapshot)
                    {
                        if (_open != null) Broken++; // a snapshot that never became whole
                        _open = new Frame { Sensed = sensed };
                        _snapshot = snapshot;
                        _partsLeft = parts;
                    }

                    for (int i = 0; i < count; i++) _open.Poses[_part[i].Id] = WorldState.FromFrame(_part[i], 0); // as the headset takes it; a scan's table top is near 0
                    if (--_partsLeft > 0) return;
                    _open.Arrived = now;
                    if (_things == 0 || _open.Poses.Count == _things) Frames.Add(_open);
                    else Broken++;
                    _open = null;
                }
                else if (JointStateCodec.TryDecode(d, out _, out _, out _, out _, out _, out _, _joints, out int joints))
                {
                    for (int i = 0; i < joints; i++) if (_joints[i].Sensed) Joints[_joints[i].MotorId] = _joints[i].Value;
                }
                else
                {
                    ReconScanCodec.TryDecodeStatus(d, Offer, out _);
                }
            }
        }

        private static Plan ReadPlan(string path)
        {
            Plan plan = JsonSerializer.Deserialize<Plan>(File.ReadAllText(path)) ?? throw new InvalidDataException(path);
            bool whole = plan.things.Length > 0 && plan.normal.Length == 3 && plan.moves.free.Length == 7
                && plan.pushes.All(p => p.IsWhole && plan.things.Any(t => t.id == p.target));
            return whole ? plan : throw new InvalidDataException($"{path} is no plan");
        }

        /// <summary>The motors of base, shoulder, elbow, wrist and roll.</summary>
        internal static int[] ArmMotors(RobotArmProfile profile) => new[] { JointRole.BaseYaw, JointRole.Proximal, JointRole.Distal, JointRole.Wrist, JointRole.GripperRotate }
            .Select(r => (int)profile.Joints[profile.TryGetJointIndex(r)].MotorId).ToArray();

        /// <summary>The operator at the headset: the hand in every display frame, a command when the app's rate allows.</summary>
        private sealed class Driver
        {
            private readonly Session _link;
            private readonly Action<double> _wait;
            private readonly OperatorHand _hand;
            private long _epoch = Stopwatch.GetTimestamp();
            private long _frames;
            private double[] _at = Array.Empty<double>();

            /// <summary>The first answer of the app's IK that was not the hand's pose exactly, since it was last set to null.</summary>
            public string? Stopped;

            /// <summary>The furthest the arm was asked to stay from the hand, mm, since it was last set to 0.</summary>
            public double AsideMm;

            /// <summary>The pose the arm was asked for last.</summary>
            public ArmPose Last => _hand.Last;

            /// <summary>The operator pinches where the arm is measured to stand: all of <see cref="ArmMotors"/> must be in the link's joints.</summary>
            public Driver(Session link, RobotArmProfile profile, Action<double> wait)
            {
                (_link, _wait) = (link, wait);
                float[] q = ArmMotors(profile).Select(m => (float)link.Joints[m]).ToArray();
                _hand = new OperatorHand(profile, new ArmPose(q[0], q[1], q[2], q[3], q[4]));
            }

            public void Follow(double[][] knots, double seconds, Action<double>? each = null)
            {
                // After a pause the hand goes on at its own pace; it does not make up for the frames of the pause.
                _epoch = Math.Max(_epoch, Stopwatch.GetTimestamp() - (long)(_frames / OperatorHand.FramesPerSecond * Stopwatch.Frequency));
                for (int k = 0; k / OperatorHand.FramesPerSecond <= seconds; k++, _frames++)
                {
                    double s = k / OperatorHand.FramesPerSecond;
                    _at = OperatorHand.At(knots, s);
                    ArmSolution answer = _hand.Frame(_at);
                    if (answer.Status != ArmSolveStatus.Exact) Stopped ??= $"{answer.Status} at {s.ToString("0.0", CultureInfo.InvariantCulture)} s";
                    AsideMm = Math.Max(AsideMm, 1000 * _hand.Aside(_at));
                    if (_hand.Sends(_frames / OperatorHand.FramesPerSecond)) _link.Command(_hand.Command(answer));
                    each?.Invoke(s);
                    _wait(Math.Max(0, (_epoch - Stopwatch.GetTimestamp()) / (double)Stopwatch.Frequency + (_frames + 1) / OperatorHand.FramesPerSecond));
                }
            }

            public void Follow(double[][] knots) => Follow(knots, knots[^1][0]);

            public void Hold(double seconds) => Follow(new[] { _at.Prepend(0).ToArray() }, seconds);
        }

        public static int Run(string[] args)
        {
            const string usage = "usage: scan-probe --remote-host <ip> --joint-port <n> --scan-port <n> --scan <file.tscan> --plan <plan.json> --profile <jetrover.json> [--every-thing <out.json> | --watched [--set-back]]";
            string? host = null, scanPath = null, planPath = null, profilePath = null, everyThing = null;
            int jointPort = 0, scanPort = 0;
            bool watched = false, setBack = false;
            for (int i = 1; i < args.Length; i++)
            {
                string Next() => i + 1 < args.Length ? args[++i] : throw new ArgumentException($"{args[i]} needs a value");
                switch (args[i])
                {
                    case "--remote-host": host = Next(); break;
                    case "--joint-port": jointPort = int.Parse(Next(), CultureInfo.InvariantCulture); break;
                    case "--scan-port": scanPort = int.Parse(Next(), CultureInfo.InvariantCulture); break;
                    case "--scan": scanPath = Next(); break;
                    case "--plan": planPath = Next(); break;
                    case "--profile": profilePath = Next(); break;
                    case "--every-thing": everyThing = Next(); break;
                    case "--watched": watched = true; break;
                    case "--set-back": setBack = true; break;
                    default: Console.Error.WriteLine(usage); return 64;
                }
            }

            if (!IPAddress.TryParse(host, out IPAddress? address) || scanPath == null || planPath == null || profilePath == null || jointPort == 0 || scanPort == 0 || (watched && everyThing != null) || (setBack && !watched))
            {
                Console.Error.WriteLine(usage);
                return 64;
            }

            byte[] scan = File.ReadAllBytes(scanPath), sha = SHA256.HashData(scan);
            Plan plan = ReadPlan(planPath);
            var rows = new List<(string Check, string Found, string Wanted, bool? Ok)>();
            void Row(string check, string found, string wanted, bool? ok) => rows.Add((check, found, wanted, ok));
            string F(double v, string format = "0.0") => v.ToString(format, CultureInfo.InvariantCulture);

            using var link = new Session(new IPEndPoint(address, jointPort), plan.things.Length);
            Exercise(link, plan, RobotArmProfileJson.Load(profilePath), everyThing, watched, setBack, scan, sha, new IPEndPoint(address, scanPort), Row, F);

            int width = rows.Max(r => r.Check.Length), found = rows.Max(r => r.Found.Length), wanted = rows.Max(r => r.Wanted.Length);
            foreach (var r in rows) Console.WriteLine($"{r.Check.PadRight(width)} | {r.Found.PadRight(found)} | {r.Wanted.PadRight(wanted)} | {(r.Ok switch { true => "ok", false => "FAIL", _ => "not asked" })}");
            int exit = Exit(rows.Select(r => r.Ok));
            Console.WriteLine(exit switch
            {
                0 => "[scan-probe] PASS",
                NothingToPush => "[scan-probe] NOTHING TO PUSH: nothing here can be pushed; every other row is ok",
                _ => "[scan-probe] FAIL: " + string.Join("; ", rows.Where(r => r.Ok == false).Select(r => r.Check)),
            });
            return exit;
        }

        private static void Exercise(Session link, Plan plan, RobotArmProfile profile, string? everyThing, bool watched, bool setBack, byte[] scan, byte[] sha, IPEndPoint scanEnd,
            Action<string, string, string, bool?> row, Func<double, string, string> f)
        {
            long tps = Stopwatch.Frequency;
            var home = plan.things.ToDictionary(t => t.id);
            void Wait(double seconds, Func<bool>? until = null)
            {
                long end = Stopwatch.GetTimestamp() + (long)(seconds * tps);
                while (Stopwatch.GetTimestamp() < end && !(until != null && until()))
                {
                    link.Pump(Stopwatch.GetTimestamp());
                    Thread.Sleep(1);
                }
            }

            double Off(Frame frame, int id) => 1000 * Distance(frame.Poses[id], home[id].middle);
            bool Back(Frame frame) => frame.Poses.Keys.All(id => home.ContainsKey(id) && Off(frame, id) <= home[id].limit_mm);

            // As the correcting host leaves it: near enough, not to the half millimetre of a RESET.
            bool Right(Frame frame) => home.Keys.All(id => Off(frame, id) <= 5 && Turn(frame.Poses[id]) <= 3);

            // 1. The status names this very file. Without it nothing else is done, least of all a joint command.
            Wait(5, () => link.Status.HasValue && link.Status.Value.Running);
            bool same = link.StatusSha != null && link.StatusSha.AsSpan().SequenceEqual(sha);
            row("the world status names this scan", link.StatusSha == null ? "no status" : Convert.ToHexString(link.StatusSha, 0, 6).ToLowerInvariant(),
                Convert.ToHexString(sha, 0, 6).ToLowerInvariant(), same);
            if (!same) return;

            // 2. The scan itself, through the scan port.
            Wait(5, () => link.Offer.HasOffer);
            if (link.Offer.HasOffer)
            {
                var clock = new MonotonicClock();
                using var transport = new UdpTransport(0, scanEnd, ReconChunkCodec.MaxDatagramBytes, clock);
                var fetch = new ReconScanFetch(transport, clock);
                long began = Stopwatch.GetTimestamp();
                bool started = fetch.Start(link.Offer, began);
                Wait(60, () =>
                {
                    fetch.Step(Stopwatch.GetTimestamp());
                    return !started || fetch.State != ReconFetchState.Fetching;
                });
                bool whole = fetch.State == ReconFetchState.Complete && fetch.Bytes.SequenceEqual(scan);
                row("the scan port sends the same file", $"{(whole ? "same" : fetch.State.ToString())}, {fetch.ChunksReceived} chunks in {f((Stopwatch.GetTimestamp() - began) / (double)tps, "0.0")} s",
                    "same bytes", whole);
            }
            else
            {
                row("the scan port sends the same file", "nothing offered", "same bytes", false);
            }

            // 3. Untouched for 5 s.
            Wait(0.2);
            int from = link.Frames.Count;
            Wait(5);
            List<Frame> still = link.Frames.Skip(from).ToList();
            double rate = still.Count > 1 ? (still.Count - 1) / ((still[^1].Arrived - still[0].Arrived) / (double)tps) : 0;
            row("world frames each second", f(rate, "0.0"), "50 +- 5", rate >= 45 && rate <= 55);
            bool named = still.Count > 0 && still.All(x => x.Poses.Keys.All(home.ContainsKey));
            row("movable things in every frame", still.Count == 0 ? "no whole frame" : still[0].Poses.Count.ToString(CultureInfo.InvariantCulture),
                home.Count.ToString(CultureInfo.InvariantCulture), named);
            if (!named) return;
            double worst = still.Max(x => home.Keys.Max(id => Off(x, id))), turn = still.Max(x => x.Poses.Values.Max(Turn));
            int calm = home.Keys.Count(id => still.All(x => Off(x, id) <= 2 && Turn(x.Poses[id]) <= 1));
            row("untouched for 5 s", $"{calm} of {home.Count} still, worst {f(worst, "0.00")} mm {f(turn, "0.00")} deg", "2 mm, 1 deg", calm == home.Count);

            if (!watched) MoveByHand(link, plan, home, Wait, row, f);

            if (plan.pushes.Length == 0)
            {
                row("the arm pushes a thing", "nothing here can be pushed", "30 mm or more", null);
                Report(everyThing, plan, new List<(int, Push)>());
                row("frames that came incomplete", link.Broken.ToString(CultureInfo.InvariantCulture), "0", link.Broken == 0);
                return;
            }

            // 4. The push, as the headset would send it: motion on, the hand in every display frame, a command when the app's rate allows.
            link.MotionOn = true;
            int[] arm = ArmMotors(profile);
            Wait(2, () => arm.All(link.Joints.ContainsKey));
            if (!arm.All(link.Joints.ContainsKey))
            {
                row("the arm's joints are measured", string.Join(", ", link.Joints.Keys), "motors " + string.Join(", ", arm), false);
                return;
            }

            var driver = new Driver(link, profile, seconds => Wait(seconds));

            string Degrees(IEnumerable<double> q) => string.Join(" ", q.Select(v => f(v * 180 / Math.PI, "0.0")));

            var done = new List<(int Id, Push What)>();
            bool examined = false;
            foreach (Pushing p in plan.pushes)
            {
                if (done.Any(d => d.Id == p.target && d.What.Pushed)) continue;
                if (examined && everyThing == null) break;
                if (watched && done.Count == WatchedTries) break;
                int began = link.Frames.Count - 1;
                driver.Stopped = null;
                driver.Follow(p.way);
                driver.AsideMm = 0;
                driver.Follow(p.push);
                driver.Hold(0.8); // the arm comes to a stop there
                ArmPose last = driver.Last;
                double[] asks = { last.BaseYaw, last.Proximal, last.Distal, last.Wrist, last.Roll };
                Push what = Judge(link.Frames.Skip(began).Select(x => x.Poses[p.target]).ToList(), plan.normal);
                done.Add((p.target, what));
                Console.WriteLine($"[scan-probe] '{home[p.target].name}' (id {p.target}): {what.Why}, {f(what.Mm, "0.0")} mm, tilt {f(what.Tilt, "0")} deg, height {f(what.Height, "0")} mm"
                    + (driver.Stopped == null ? "" : $"; the IK: {driver.Stopped}")
                    + $"; while pushing the arm was asked at most {f(driver.AsideMm, "0")} mm beside the hand"
                    + $"; joints asked {Degrees(asks)}, measured {Degrees(arm.Select(m => link.Joints[m]))}");
                if (what.Pushed && !examined)
                {
                    examined = true;
                    Console.WriteLine($"[scan-probe] taken: '{home[p.target].name}' (id {p.target})");
                    row($"the arm pushes '{home[p.target].name}'", f(what.Mm, "0.0") + " mm", "30 mm or more", true);
                    Examine(p);
                }
                else if (setBack)
                {
                    driver.Follow(p.back);
                    Wait(15, () => Right(link.Frames[^1]));
                    if (Right(link.Frames[^1])) continue;
                    row("everything right again before the next push", "never", "15 s after its way back", false);
                    break;
                }
                else
                {
                    driver.Follow(p.back, p.back[^1][0], Once(p.reset_at, () => link.Reset()));
                    driver.Hold(0.5);
                    for (int again = 0; again < 3 && (link.Outcome != 0 || !Back(link.Frames[^1])); again++)
                    {
                        link.Reset();
                        driver.Hold(1);
                    }

                    if (link.Outcome == 0 && home.Keys.All(id => Off(link.Frames[^1], id) <= 2)) continue;
                    row("RESET between two pushes", link.Outcome == 0 ? "not all back" : "outcome " + link.Outcome, "all back within 2 mm", false);
                    break;
                }
            }

            if (!examined)
            {
                (int id, Push best) = done.OrderByDescending(d => d.What.Mm).First();
                row("the arm pushes a thing", $"best of {done.Count}: '{home[id].name}' {f(best.Mm, "0.0")} mm, {best.Why}", "30 mm or more, not fallen", false);
            }

            Report(everyThing, plan, done);
            if (!watched) row("frames that came incomplete", link.Broken.ToString(CultureInfo.InvariantCulture), "0", link.Broken == 0);
            link.MotionOn = false;

            Action<double> Once(double when, Action what)
            {
                bool asked = false;
                return s =>
                {
                    if (asked || s < when) return;
                    asked = true;
                    what();
                };
            }

            void Examine(Pushing p)
            {
                // What the push left on its way (a thing that slides off another) comes to rest first, the finger still there: else its own
                // fall would count as moved by the RESET. At rest: no thing moves 0.3 mm in half a second.
                (double Mm, int Id) Moved(Frame since, int fromFrame) => link.Frames.Skip(fromFrame)
                    .SelectMany(x => home.Keys.Select(id => (Mm: 1000 * Distance(x.Poses[id],
                        new double[] { since.Poses[id].X, since.Poses[id].Y, since.Poses[id].Z }), Id: id)))
                    .DefaultIfEmpty((double.PositiveInfinity, p.target)).Max();
                Frame stopThen = link.Frames[^1];
                int stoppedAt = link.Frames.Count;
                double rested = 0;
                bool atRest = false;
                while (!atRest && rested < 10)
                {
                    Frame half = link.Frames[^1];
                    int halfAt = link.Frames.Count;
                    driver.Hold(0.5);
                    rested += 0.5;
                    atRest = Moved(half, halfAt).Mm <= 0.3;
                }

                (double Mm, int Id) slid = Moved(stopThen, stoppedAt);
                row("at rest, the finger still there", $"{(atRest ? "after" : "not after")} {f(rested, "0.0")} s; '{home[slid.Id].name}' went {f(slid.Mm, "0.0")} mm", "10 s at most", atRest);

                if (watched)
                {
                    // Nobody asks for a RESET: the cameras' reports say that everything stands where it was scanned, so the host itself sets
                    // it back, but not while the finger is there.
                    Frame held = link.Frames[^1];
                    int heldAt = link.Frames.Count;
                    driver.Hold(4);
                    (double heldMm, int heldId) = Moved(held, heldAt);
                    row("the finger still there for 4 s", $"{f(heldMm, "0.00")} mm ({home[heldId].name})", "1 mm at most", heldMm <= 1);
                    long away = Stopwatch.GetTimestamp();
                    if (!setBack)
                    {
                        // What a person moved stays, whatever the reports say; RESET puts it back, and nothing moves it again after that.
                        driver.Follow(p.back);
                        Frame leftSo = link.Frames[^1];
                        int leftAt = link.Frames.Count;
                        Wait(OwnChangeSeconds);
                        (double went, int who) = Moved(leftSo, leftAt);
                        row($"what the arm moved stays for {OwnChangeSeconds} s", $"{f(went, "0.00")} mm ({home[who].name}), '{home[p.target].name}' is {f(Off(link.Frames[^1], p.target), "0.0")} mm from its home",
                            "1 mm at most, and not at its home", went <= 1 && Off(link.Frames[^1], p.target) >= PushedMm / 2);
                        int resetAt = link.Frames.Count;
                        link.Reset();
                        Wait(1);
                        row("RESET after that", link.Outcome == 0 ? "applied" : link.Outcome == NoOutcome ? "no answer" : "outcome " + link.Outcome, "applied", link.Outcome == 0);
                        List<Frame> since = link.Frames.Skip(resetAt).ToList();
                        int back = since.FindIndex(x => Off(x, p.target) <= 2);
                        double worst = back < 0 ? double.PositiveInfinity : home.Keys.Max(id => Off(since[back], id));
                        row("the worst of all things in the first frame after it", f(worst, "0.000") + " mm", "0.5 mm at most", worst <= 0.5);
                        int stays = link.Frames.Count;
                        Wait(OwnChangeSeconds);
                        double furthest = link.Frames.Skip(stays).Max(x => home.Keys.Max(id => Off(x, id)));
                        row($"the worst of the next {OwnChangeSeconds} s", f(furthest, "0.00") + " mm", "2 mm at most", furthest <= 2);
                        return;
                    }

                    driver.Follow(p.back);
                    Wait(15, () => Right(link.Frames[^1]));
                    double took = (Stopwatch.GetTimestamp() - away) / (double)tps;
                    bool right = Right(link.Frames[^1]);
                    row("everything right again by itself", right ? $"{f(took, "0.0")} s after the arm set off, its way back included" : "never", "15 s after its way back", right);
                    Wait(3);
                    double end = home.Keys.Max(id => Off(link.Frames[^1], id));
                    row("and still so 3 s later", f(end, "0.00") + " mm", "5 mm at most", end <= 5);
                    return;
                }

                // 5. RESET with the finger there: refused, and nothing moved.
                Frame then = link.Frames[^1];
                int thenAt = link.Frames.Count;
                link.Reset();
                driver.Hold(0.5);
                (double moved, int mover) = Moved(then, thenAt);
                string refusal = link.Outcome switch { NoOutcome => "no answer", 0 => "applied", OverlapsArm => "overlaps-arm", ArmTouching => "arm-touching", _ => "outcome " + link.Outcome };
                row("RESET with the finger at the thing", refusal, "overlaps-arm or arm-touching", link.Outcome is OverlapsArm or ArmTouching);
                row("what that moved", $"{f(moved, "0.00")} mm ({home[mover].name})", "1 mm at most", moved <= 1);

                // 6. RESET on the way back, while the commands go on: from the request to the first frame with everything back.
                long asked = 0;
                int askedAt = 0;
                driver.Follow(p.back, p.back[^1][0], Once(p.reset_at, () =>
                {
                    askedAt = link.Frames.Count;
                    asked = link.Reset();
                }));
                driver.Hold(0.5);
                row("RESET while the arm moves", link.Outcome == 0 ? "applied" : link.Outcome == NoOutcome ? "no answer" : "outcome " + link.Outcome, "applied", link.Outcome == 0);
                List<Frame> after = link.Frames.Skip(askedAt).ToList();
                int first = after.FindIndex(x => Back(x));
                double ms = first < 0 ? double.PositiveInfinity : 1000.0 * (after[first].Arrived - asked) / tps;
                row("until everything is back", first < 0 ? "never" : f(ms, "0") + " ms", "200 ms at most", ms <= 200);
                // The first frame that shows the pushed thing near its place must already have everything right in it.
                Frame? shown = after.Find(x => Off(x, p.target) <= 2);
                if (shown != null)
                {
                    int id = home.Keys.OrderByDescending(x => Off(shown, x) / home[x].limit_mm).First();
                    row("worst in the first frame after it", $"{f(Off(shown, id), "0.000")} mm ({home[id].name})", $"{f(home[id].limit_mm, "0.0")} mm at most", Back(shown));
                }

                if (first >= 0)
                {
                    double later = after.Skip(first).Max(x => home.Keys.Max(k => Off(x, k)));
                    row("worst from then on", f(later, "0.00") + " mm", "2 mm at most", later <= 2);
                }
            }
        }

        /// <summary>For <c>--every-thing</c>: each thing's best push, or why the plan has none for it.</summary>
        private static void Report(string? path, Plan plan, List<(int Id, Push What)> done)
        {
            if (path == null) return;
            var things = plan.things.Select(t =>
            {
                List<Push> of = done.Where(d => d.Id == t.id).Select(d => d.What).ToList();
                string why = of.Any(x => x.Pushed) ? "pushed" : of.Any(x => x.Why == "falls instead") ? "falls instead" : of.Count > 0 ? of[0].Why
                    : plan.reasons.TryGetValue(t.id.ToString(CultureInfo.InvariantCulture), out string? r) ? r : "NOT TRIED";
                return new { t.id, t.name, why, tries = of.Select(x => new { mm = Math.Round(x.Mm, 1), tilt = Math.Round(x.Tilt), height = Math.Round(x.Height), why = x.Why }) };
            }).ToList();
            File.WriteAllText(path, JsonSerializer.Serialize(new { things }));
            Console.WriteLine($"[every-thing] {things.Count(t => t.why == "pushed")} of {things.Count} pushed; "
                + string.Join(", ", things.Where(t => t.why != "pushed").GroupBy(t => t.why).Select(g => $"{g.Count()} {g.Key}")));
        }

        /// <summary>
        /// 3b. One thing moved by hand, as the headset asks for it: motion off, and a height that means nothing (the simulator decides
        /// it). Then RESET, so that the push starts from the scanned table.
        /// </summary>
        private static void MoveByHand(Session link, Plan plan, Dictionary<int, Thing> home, Action<double, Func<bool>?> wait,
            Action<string, string, string, bool?> row, Func<double, string, string> f)
        {
            Moves m = plan.moves;
            string name = home[m.id].name;
            string Said() => link.Outcome switch { NoOutcome => "no answer", 0 => "applied", Busy => "busy", _ => "outcome " + link.Outcome };
            void Ask(double[] p) => link.Edit(WorldEditOp.Move, new ObjectPose((byte)m.id, 0, (float)p[0], (float)p[1], 0.2f, (float)p[3], (float)p[4], (float)p[5], (float)p[6]));
            double Yaw(ObjectPose p) => 2 * Math.Atan2(p.Qz, p.Qw) * 180 / Math.PI;
            double Height(ObjectPose p) => 1000 * (p.X * plan.normal[0] + p.Y * plan.normal[1] + p.Z * plan.normal[2]);

            // Asks, waits until it has come to rest, and watches it for 2 s: how far off x, y and the turn, and what it moved meanwhile.
            (bool Applied, ObjectPose Pose, double Off, double Turned, double Moved, double Swung) Put(double[] p)
            {
                Ask(p);
                wait(2, () => link.Outcome != NoOutcome);
                wait(0.5, null);
                int from = link.Frames.Count;
                wait(2, null);
                List<ObjectPose> seen = link.Frames.Skip(from).Select(x => x.Poses[m.id]).ToList();
                if (link.Outcome != 0 || seen.Count < 50) return (false, default, 0, 0, 0, 0);
                ObjectPose now = seen[^1];
                double turned = Math.Abs(Math.IEEERemainder(Yaw(now) - 2 * Math.Atan2(p[6], p[3]) * 180 / Math.PI, 360));
                double Tilt(ObjectPose q) => Turn(Relative(q, now));
                return (true, now, 1000 * Math.Sqrt((now.X - p[0]) * (now.X - p[0]) + (now.Y - p[1]) * (now.Y - p[1])), turned,
                    seen.Max(q => 1000 * Distance(q, new double[] { now.X, now.Y, now.Z })), seen.Max(Tilt));
            }

            var free = Put(m.free);
            row($"'{name}' put on a free place", free.Applied ? $"{f(free.Off, "0.00")} mm {f(free.Turned, "0.00")} deg off" : Said(), "2 mm, 1 deg", free.Applied && free.Off <= 2 && free.Turned <= 1);
            row("and still there for 2 s", $"{f(free.Moved, "0.00")} mm {f(free.Swung, "0.00")} deg", "2 mm, 1 deg", free.Applied && free.Moved <= 2 && free.Swung <= 1);
            if (m.stack == null)
            {
                row("put on another thing", "no two things here carry each other", "only where two do", true);
            }
            else
            {
                var on = Put(m.stack);
                double rise = Height(on.Pose) - Height(free.Pose);
                bool both = free.Applied && on.Applied;
                row($"put on '{home[m.on].name}'", both ? f(rise, "0.0") + " mm higher" : Said(), f(m.rise_mm, "0.0") + " +- 5 mm", both && Math.Abs(rise - m.rise_mm) <= 5);
                row("and still there for 2 s", $"{f(on.Moved, "0.00")} mm {f(on.Swung, "0.00")} deg", "2 mm, 1 deg", on.Applied && on.Moved <= 2 && on.Swung <= 1);
            }

            link.MotionOn = true;
            wait(1.5, null); // until a heartbeat has said so
            Frame then = link.Frames[^1];
            int at = link.Frames.Count;
            Ask(m.free);
            wait(2, () => link.Outcome != NoOutcome);
            wait(0.5, null);
            double moved = link.Frames.Skip(at).Select(x => home.Keys.Max(id => 1000 * Distance(x.Poses[id],
                new double[] { then.Poses[id].X, then.Poses[id].Y, then.Poses[id].Z }))).DefaultIfEmpty(double.PositiveInfinity).Max();
            row("the same with motion on", $"{Said()}, {f(moved, "0.00")} mm moved", "busy, 1 mm at most", link.Outcome == Busy && moved <= 1);

            link.Reset();
            wait(2, () => link.Outcome != NoOutcome);
            wait(0.5, null);
            double left = home.Keys.Max(id => 1000 * Distance(link.Frames[^1].Poses[id], home[id].middle));
            row("RESET after that", $"{Said()}, worst {f(left, "0.00")} mm", "applied, 2 mm at most", link.Outcome == 0 && left <= 2);
        }

        /// <summary>The turn from <paramref name="b"/> to <paramref name="a"/>, as a pose without a place.</summary>
        private static ObjectPose Relative(in ObjectPose a, in ObjectPose b) => new ObjectPose(a.Id, 0, 0, 0, 0,
            a.Qw * b.Qw + a.Qx * b.Qx + a.Qy * b.Qy + a.Qz * b.Qz, a.Qx * b.Qw - a.Qw * b.Qx - a.Qy * b.Qz + a.Qz * b.Qy,
            a.Qy * b.Qw - a.Qw * b.Qy - a.Qz * b.Qx + a.Qx * b.Qz, a.Qz * b.Qw - a.Qw * b.Qz - a.Qx * b.Qy + a.Qy * b.Qx);

        private static double Distance(in ObjectPose p, double[] q) =>
            Math.Sqrt((p.X - q[0]) * (p.X - q[0]) + (p.Y - q[1]) * (p.Y - q[1]) + (p.Z - q[2]) * (p.Z - q[2]));

        /// <summary>Degrees from "as scanned"; from the vector part, since the arc cosine of a 32-bit w cannot tell 0.03 from none.</summary>
        private static double Turn(ObjectPose p) =>
            2 * Math.Atan2(Math.Sqrt(p.Qx * p.Qx + p.Qy * p.Qy + p.Qz * p.Qz), Math.Abs(p.Qw)) * 180 / Math.PI;
    }
}
