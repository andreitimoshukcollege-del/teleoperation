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
using Teleop.Eval.BuildProfile;
using Teleop.RobotArm.Types;
using Teleop.RobotArm.Wire;
using Teleop.RobotArm.World;

namespace Teleop.Eval.JointProbe
{
    /// <summary>
    /// <c>scan-film</c> (<c>robot/isaac/scan_film.py</c>, docs/adr/0041): stands in for the headset while the live scan runs beside the
    /// simulated table, for one session to look at. It waits until a thing that was moved on the real table has been set right, pushes
    /// another with the arm, waits until the host has set it back, moves one by hand, waits for the same, and asks for a RESET.
    /// Each event is a line of JSON with this machine's monotonic clock. Like scan-probe it sends no joint command before a status has named
    /// this very scan. Exits 0 only when all of it happened.
    /// </summary>
    public static partial class ScanProbeCommand
    {
        public static int Film(string[] args)
        {
            const string usage = "usage: scan-film --remote-host <ip> --joint-port <n> --scan <file.tscan> --plan <plan.json> --profile <jetrover.json> --moved <id,id>";
            var given = new Dictionary<string, string>();
            for (int i = 1; i + 1 < args.Length; i += 2) given[args[i]] = args[i + 1];
            string Get(string name) => given.TryGetValue(name, out string? v) ? v : "";
            if (args.Length != 13 || !IPAddress.TryParse(Get("--remote-host"), out IPAddress? address) || !int.TryParse(Get("--joint-port"), out int port)
                || !File.Exists(Get("--scan")) || !File.Exists(Get("--plan")) || !File.Exists(Get("--profile")) || Get("--moved").Length == 0)
            {
                Console.Error.WriteLine(usage);
                return 64;
            }

            byte[] sha = SHA256.HashData(File.ReadAllBytes(Get("--scan")));
            Plan plan = JsonSerializer.Deserialize<Plan>(File.ReadAllText(Get("--plan"))) ?? throw new InvalidDataException(Get("--plan"));
            int[] moved = Get("--moved").Split(',').Select(x => int.Parse(x, CultureInfo.InvariantCulture)).ToArray();
            Pushing[] pushes = plan.others.Prepend(plan).ToArray();
            int taken = OwnBodyCheck.First(RobotArmProfileJson.Load(Get("--profile")), plan.motors, pushes.Select(p => p.way.Concat(p.push).Concat(p.back)), new List<string>());
            if (taken < 0)
            {
                Console.Error.WriteLine("scan-film: the robot's own check allows none of the pushes");
                return 1;
            }

            Pushing push = pushes[taken];
            long tps = Stopwatch.Frequency;
            var home = plan.things.ToDictionary(t => t.id);
            using var link = new Session(new IPEndPoint(address, port), plan.things.Length);
            bool all = true;
            void Say(string what, int id = 0) => Console.WriteLine(JsonSerializer.Serialize(new
            {
                @event = what, id, thing = id == 0 ? null : home[id].name, monotonic_ns = (long)(Stopwatch.GetTimestamp() * (1e9 / tps)),
            }));
            bool Wait(double seconds, Func<bool>? until = null)
            {
                long end = Stopwatch.GetTimestamp() + (long)(seconds * tps);
                while (Stopwatch.GetTimestamp() < end)
                {
                    if (until != null && until()) return true;
                    link.Pump(Stopwatch.GetTimestamp());
                    Thread.Sleep(1);
                }

                return until == null;
            }

            void Expect(double seconds, Func<bool> until, string what, int id)
            {
                bool came = Wait(seconds, until);
                all &= came;
                Say(came ? what : "NOT within " + seconds.ToString(CultureInfo.InvariantCulture) + " s: " + what, id);
            }

            ObjectPose Now(int id) => link.Frames[^1].Poses[id];
            double Off(int id) => 1000 * Distance(Now(id), home[id].middle);
            bool Home(int id) => Off(id) <= 5 && Turn(Now(id)) <= 3;
            bool Elsewhere(int id) => Off(id) > 5 || Turn(Now(id)) > 5;

            if (!Wait(5, () => link.Status is { Running: true } && link.StatusSha != null && link.StatusSha.AsSpan().SequenceEqual(sha) && link.Frames.Count > 0))
            {
                Console.Error.WriteLine("scan-film: no status names this scan: nothing was sent");
                return 1;
            }

            Say("the table stands as scanned");
            Expect(30, () => moved.Any(Elsewhere), "set to its new place, as on the real table", moved[0]);
            if (all) Say("the first one that was set", moved.First(Elsewhere));
            Wait(5);

            double[] last = push.way[0];
            void Follow(IEnumerable<double[]> points)
            {
                long tick = Stopwatch.GetTimestamp();
                foreach (double[] p in points)
                {
                    var targets = new JointTarget[plan.motors.Length];
                    for (int m = 0; m < targets.Length; m++)
                    {
                        targets[m] = new JointTarget((byte)plan.motors[m], (float)p[m], (float)Math.Clamp(Math.Abs(p[m] - last[m]) / plan.tick_s / plan.speed_scale, 0.1, 4.0));
                    }

                    last = p;
                    link.Command(targets);
                    tick += (long)(plan.tick_s * tps);
                    Wait(Math.Max(0, (tick - Stopwatch.GetTimestamp()) / (double)tps));
                }
            }

            link.MotionOn = true;
            Say("the arm sets off");
            Follow(push.way);
            Say("the arm pushes", push.target);
            Follow(push.push);
            Follow(Enumerable.Repeat(push.push[^1], 50));
            bool gone = Elsewhere(push.target);
            all &= gone;
            Say(gone ? "pushed away; the arm leaves" : "NOT pushed; the arm leaves", push.target);
            Follow(push.back);
            Say("the arm is back");
            Expect(15, () => Home(push.target), "set back: the real one never moved", push.target);
            Wait(2);

            // By hand only with the arm's motion off; RobotHost notices that a moment after the last heartbeat.
            link.MotionOn = false;
            double[] free = plan.moves.free;
            var place = new ObjectPose((byte)plan.moves.id, 0, (float)free[0], (float)free[1], 0.2f, (float)free[3], (float)free[4], (float)free[5], (float)free[6]);
            for (long end = Stopwatch.GetTimestamp() + 12 * tps; Stopwatch.GetTimestamp() < end;)
            {
                link.Edit(WorldEditOp.Move, place);
                Wait(2, () => link.Outcome != NoOutcome);
                if (link.Outcome != Busy) break;
                Wait(0.3);
            }

            Expect(2, () => link.Outcome == 0 && Elsewhere(plan.moves.id), $"moved by hand (outcome {link.Outcome})", plan.moves.id);
            Expect(15, () => Home(plan.moves.id), "set back after the hand", plan.moves.id);
            Wait(2);
            link.Reset();
            Expect(3, () => link.Outcome == 0 && home.Keys.All(id => link.Frames[^1].Poses.ContainsKey(id) && Home(id)), "RESET: everything as scanned", 0);
            Expect(20, () => moved.Any(Elsewhere), "set to its new place again after the RESET", moved[0]);
            Wait(4);
            Say("the end");
            return all ? 0 : 1;
        }
    }
}
