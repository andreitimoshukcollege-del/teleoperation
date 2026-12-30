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
using Teleop.Eval.BuildProfile;
using Teleop.Eval.Net;
using Teleop.Eval.Time;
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
    /// with motion on it must be refused), sends the joint commands of a plan (<c>scan_chain_plan.py</c>) that push one thing, asks for a
    /// RESET with the finger there (must be refused, nothing moved) and for one on the way back, while the commands go on (all
    /// back within 0.2 s). It sends no joint command before a status has named this very scan, so it can never move a real robot.
    /// Of the plan's pushes it takes the first that RobotHost's own collision check lets through whole (<see cref="OwnBodyCheck"/>).
    /// With --watched nobody moves a thing by hand or asks for RESET: the host is playing reports that say everything stands where it was
    /// scanned, and must set the pushed thing back once the arm has left it.
    /// Exits 0 only when every check passes; without a push it fails.
    /// </summary>
    public static partial class ScanProbeCommand
    {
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

        private class Pushing
        {
            public int target { get; set; }
            public int reset_at { get; set; }
            public double[][] way { get; set; } = Array.Empty<double[]>();
            public double[][] push { get; set; } = Array.Empty<double[]>();
            public double[][] back { get; set; } = Array.Empty<double[]>();
        }

        private sealed class Plan : Pushing
        {
            public double[] normal { get; set; } = Array.Empty<double>();
            public Moves moves { get; set; } = new Moves();
            public double tick_s { get; set; }
            public double speed_scale { get; set; }
            public Pushing[] others { get; set; } = Array.Empty<Pushing>();
            public Thing[] things { get; set; } = Array.Empty<Thing>();
            public int[] motors { get; set; } = Array.Empty<int>();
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
            private uint _heartbeat, _command, _snapshot;
            private Frame? _open;
            private int _partsLeft;
            private WorldEditOp _op;
            private ObjectPose _pose;

            public readonly List<Frame> Frames = new List<Frame>();
            public readonly ReconStatus Offer = new ReconStatus();
            public WorldStatus? Status;
            public byte[]? StatusSha;
            public bool MotionOn;
            public uint EditSequence;
            public byte Outcome = NoOutcome;
            public long OutcomeAt;
            public int Broken;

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

                if (MotionOn && now >= _nextHeartbeat && ArmPowerCodec.TryEncodeRequest(OperatorClientKind.Headset, OperatorMotionMode.On,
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

                    Take(_in.AsSpan(0, got), Stopwatch.GetTimestamp());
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

                    for (int i = 0; i < count; i++) _open.Poses[_part[i].Id] = _part[i];
                    if (--_partsLeft > 0) return;
                    _open.Arrived = now;
                    if (_open.Poses.Count == _things) Frames.Add(_open);
                    else Broken++;
                    _open = null;
                }
                else
                {
                    ReconScanCodec.TryDecodeStatus(d, Offer, out _);
                }
            }
        }

        public static int Run(string[] args)
        {
            const string usage = "usage: scan-probe --remote-host <ip> --joint-port <n> --scan-port <n> --scan <file.tscan> --plan <plan.json> --profile <jetrover.json> [--watched]";
            string? host = null, scanPath = null, planPath = null, profilePath = null;
            int jointPort = 0, scanPort = 0;
            bool watched = false;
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
                    case "--watched": watched = true; break;
                    default: Console.Error.WriteLine(usage); return 64;
                }
            }

            if (!IPAddress.TryParse(host, out IPAddress? address) || scanPath == null || planPath == null || profilePath == null || jointPort == 0 || scanPort == 0)
            {
                Console.Error.WriteLine(usage);
                return 64;
            }

            byte[] scan = File.ReadAllBytes(scanPath), sha = SHA256.HashData(scan);
            Plan plan = JsonSerializer.Deserialize<Plan>(File.ReadAllText(planPath)) ?? throw new InvalidDataException(planPath);
            if (plan.things.Length == 0 || plan.normal.Length != 3 || plan.moves.free.Length != 7 || plan.others.Prepend(plan).Any(p => p.way.Length == 0 || p.push.Length == 0 || p.reset_at <= 0 || p.reset_at >= p.back.Length) || plan.tick_s <= 0 || plan.speed_scale <= 0) throw new InvalidDataException($"{planPath} is no plan");
            var rows = new List<(string Check, string Found, string Wanted, bool Ok)>();
            void Row(string check, string found, string wanted, bool ok) => rows.Add((check, found, wanted, ok));
            string F(double v, string format = "0.0") => v.ToString(format, CultureInfo.InvariantCulture);

            // The first push that RobotHost's own check lets through takes the place of the plan's first.
            Pushing[] pushes = plan.others.Prepend(plan).ToArray();
            var refused = new List<string>();
            string NameOf(Pushing p) => $"'{plan.things.First(t => t.id == p.target).name}' (id {p.target})";
            int taken = OwnBodyCheck.First(RobotArmProfileJson.Load(profilePath), plan.motors, pushes.Select(p => p.way.Concat(p.push).Concat(p.back)), refused);
            for (int k = 0; k < refused.Count; k++) Console.WriteLine($"[scan-probe] push {k + 1}, {NameOf(pushes[k])}: the robot's own check refuses it: {refused[k]}");
            Console.WriteLine($"[scan-probe] the robot's own check refused {refused.Count} of {pushes.Length} pushes; " + (taken < 0 ? "none is left" : $"taken: push {taken + 1}, {NameOf(pushes[taken])}"));
            if (taken >= 0) (plan.target, plan.reset_at, plan.way, plan.push, plan.back) = (pushes[taken].target, pushes[taken].reset_at, pushes[taken].way, pushes[taken].push, pushes[taken].back);

            if (taken < 0) Row("the arm pushes a thing", "no push that the robot's own check allows", "30 mm or more", false);

            using var link = new Session(new IPEndPoint(address, jointPort), plan.things.Length);
            Exercise(link, plan, taken >= 0, watched, scan, sha, new IPEndPoint(address, scanPort), Row, F);

            int width = rows.Max(r => r.Check.Length), found = rows.Max(r => r.Found.Length), wanted = rows.Max(r => r.Wanted.Length);
            foreach (var r in rows) Console.WriteLine($"{r.Check.PadRight(width)} | {r.Found.PadRight(found)} | {r.Wanted.PadRight(wanted)} | {(r.Ok ? "ok" : "FAIL")}");
            bool pass = rows.All(r => r.Ok);
            Console.WriteLine(pass ? "[scan-probe] PASS" : "[scan-probe] FAIL: " + string.Join("; ", rows.Where(r => !r.Ok).Select(r => r.Check)));
            return pass ? 0 : 1;
        }

        private static void Exercise(Session link, Plan plan, bool canPush, bool watched, byte[] scan, byte[] sha, IPEndPoint scanEnd,
            Action<string, string, string, bool> row, Func<double, string, string> f)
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

            if (!canPush) return; // its row says FAIL already

            // 4. The push, as the headset would send it: motion on, 50 commands a second.
            link.MotionOn = true;
            double[] last = plan.way[0];
            JointTarget[] Targets(double[] angles)
            {
                var targets = new JointTarget[plan.motors.Length];
                for (int m = 0; m < targets.Length; m++)
                {
                    double speed = Math.Clamp(Math.Abs(angles[m] - last[m]) / plan.tick_s / plan.speed_scale, 0.1, 4.0);
                    targets[m] = new JointTarget((byte)plan.motors[m], (float)angles[m], (float)speed);
                }

                last = angles;
                return targets;
            }

            void Follow(IEnumerable<double[]> points, Action<int>? each = null)
            {
                long tick = Stopwatch.GetTimestamp();
                int k = 0;
                foreach (double[] p in points)
                {
                    link.Command(Targets(p));
                    each?.Invoke(k++);
                    tick += (long)(plan.tick_s * tps);
                    Wait(Math.Max(0, (tick - Stopwatch.GetTimestamp()) / (double)tps));
                }
            }

            ObjectPose before = link.Frames[^1].Poses[plan.target];
            Follow(plan.way);
            Follow(plan.push);
            Follow(Enumerable.Repeat(plan.push[^1], 40)); // the arm comes to a stop there
            double pushed = 1000 * Distance(link.Frames[^1].Poses[plan.target], new double[] { before.X, before.Y, before.Z });
            row($"the arm pushes '{home[plan.target].name}'", f(pushed, "0.0") + " mm", "30 mm or more", pushed >= 30);

            // What the push left on its way (a thing that slides off another) comes to rest first, the finger still there: else its own
            // fall would count as moved by the RESET. At rest: no thing moves 0.3 mm in half a second.
            (double Mm, int Id) Moved(Frame since, int fromFrame) => link.Frames.Skip(fromFrame)
                .SelectMany(x => home.Keys.Select(id => (Mm: 1000 * Distance(x.Poses[id],
                    new double[] { since.Poses[id].X, since.Poses[id].Y, since.Poses[id].Z }), Id: id)))
                .DefaultIfEmpty((double.PositiveInfinity, plan.target)).Max();
            Frame stopped = link.Frames[^1];
            int stoppedAt = link.Frames.Count;
            double rested = 0;
            bool atRest = false;
            while (!atRest && rested < 10)
            {
                Frame half = link.Frames[^1];
                int halfAt = link.Frames.Count;
                Follow(Enumerable.Repeat(plan.push[^1], (int)Math.Round(0.5 / plan.tick_s)));
                rested += 0.5;
                atRest = Moved(half, halfAt).Mm <= 0.3;
            }

            (double Mm, int Id) slid = Moved(stopped, stoppedAt);
            row("at rest, the finger still there", $"{(atRest ? "after" : "not after")} {f(rested, "0.0")} s; '{home[slid.Id].name}' went {f(slid.Mm, "0.0")} mm", "10 s at most", atRest);

            if (watched)
            {
                // Nobody asks for a RESET: the cameras' reports say that everything stands where it was scanned, so the host itself sets
                // it back, but not while the finger is there.
                Frame held = link.Frames[^1];
                int heldAt = link.Frames.Count;
                Follow(Enumerable.Repeat(plan.push[^1], (int)Math.Round(4 / plan.tick_s)));
                (double heldMm, int heldId) = Moved(held, heldAt);
                row("the finger still there for 4 s", $"{f(heldMm, "0.00")} mm ({home[heldId].name})", "1 mm at most", heldMm <= 1);
                long away = Stopwatch.GetTimestamp();
                Follow(plan.back);
                bool Right(Frame x) => home.Keys.All(id => Off(x, id) <= 5 && Turn(x.Poses[id]) <= 3);
                Wait(15, () => Right(link.Frames[^1]));
                double took = (Stopwatch.GetTimestamp() - away) / (double)tps;
                bool right = Right(link.Frames[^1]);
                row("everything right again by itself", right ? $"{f(took, "0.0")} s after the arm set off, its way back included" : "never", "15 s after its way back", right);
                Wait(3);
                double end = home.Keys.Max(id => Off(link.Frames[^1], id));
                row("and still so 3 s later", f(end, "0.00") + " mm", "5 mm at most", end <= 5);
                link.MotionOn = false;
                return;
            }

            // 5. RESET with the finger there: refused, and nothing moved.
            Frame then = link.Frames[^1];
            int at = link.Frames.Count;
            link.Reset();
            Follow(Enumerable.Repeat(plan.push[^1], 25));
            (double moved, int mover) = Moved(then, at);
            string refusal = link.Outcome switch { NoOutcome => "no answer", 0 => "applied", OverlapsArm => "overlaps-arm", ArmTouching => "arm-touching", _ => "outcome " + link.Outcome };
            row("RESET with the finger at the thing", refusal, "overlaps-arm or arm-touching", link.Outcome is OverlapsArm or ArmTouching);
            row("what that moved", $"{f(moved, "0.00")} mm ({home[mover].name})", "1 mm at most", moved <= 1);

            // 6. RESET on the way back, while the commands go on: from the request to the first frame with everything back.
            long asked = 0;
            int askedAt = 0;
            Follow(plan.back, k =>
            {
                if (k != plan.reset_at) return;
                askedAt = link.Frames.Count;
                asked = link.Reset();
            });
            Follow(Enumerable.Repeat(plan.back[^1], 25));
            row("RESET while the arm moves", link.Outcome == 0 ? "applied" : link.Outcome == NoOutcome ? "no answer" : "outcome " + link.Outcome, "applied", link.Outcome == 0);
            List<Frame> after = link.Frames.Skip(askedAt).ToList();
            int first = after.FindIndex(x => Back(x));
            double ms = first < 0 ? double.PositiveInfinity : 1000.0 * (after[first].Arrived - asked) / tps;
            row("until everything is back", first < 0 ? "never" : f(ms, "0") + " ms", "200 ms at most", ms <= 200);
            // The first frame that shows the pushed thing near its place must already have everything right in it.
            Frame? shown = after.Find(x => Off(x, plan.target) <= 2);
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

            row("frames that came incomplete", link.Broken.ToString(CultureInfo.InvariantCulture), "0", link.Broken == 0);
            link.MotionOn = false;
        }

        /// <summary>
        /// 3b. One thing moved by hand, as the headset asks for it: motion off, and a height that means nothing (the simulator decides
        /// it). Then RESET, so that the push starts from the scanned table.
        /// </summary>
        private static void MoveByHand(Session link, Plan plan, Dictionary<int, Thing> home, Action<double, Func<bool>?> wait,
            Action<string, string, string, bool> row, Func<double, string, string> f)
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
