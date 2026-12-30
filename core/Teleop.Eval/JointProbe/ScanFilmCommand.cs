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
    /// <c>scan-film</c> (<c>robot/isaac/scan_film.py</c>, docs/adr/0041): stands in for a person at the headset while the live scan runs
    /// beside the simulated table. It waits until a thing that was moved on the real table has been set right, pushes another with the
    /// arm as an operator does (<see cref="OperatorHand"/>; the plan's first push), switches the motion off, moves one by hand, leaves both
    /// alone for 10 s, asks for a RESET, and looks on for 10 s more. On stdout each event is a line of JSON with this machine's monotonic
    /// clock; on stderr a row for each rule of <see cref="PersonFirst"/>, PASS or FAIL. Like scan-probe it sends no joint command before a
    /// status has named this very scan. It goes on after a failure, so that every row is judged. Exits 0 only when all of it is right.
    /// </summary>
    public static partial class ScanProbeCommand
    {
        public static int Film(string[] args)
        {
            const string usage = "usage: scan-film --remote-host <ip> --joint-port <n> --scan <file.tscan> --plan <plan.json> --profile <jetrover.json> --moved <id,id> --corrections <the session's corrections.jsonl> [--received <file: keep what RobotHost sends, for the film player>]";
            var given = new Dictionary<string, string>();
            for (int i = 1; i + 1 < args.Length; i += 2) given[args[i]] = args[i + 1];
            string Get(string name) => given.TryGetValue(name, out string? v) ? v : "";
            if (args.Length != (Get("--received").Length > 0 ? 17 : 15) || !IPAddress.TryParse(Get("--remote-host"), out IPAddress? address) || !int.TryParse(Get("--joint-port"), out int port)
                || !File.Exists(Get("--scan")) || !File.Exists(Get("--plan")) || !File.Exists(Get("--profile")) || Get("--moved").Length == 0 || Get("--corrections").Length == 0)
            {
                Console.Error.WriteLine(usage);
                return 64;
            }

            byte[] sha = SHA256.HashData(File.ReadAllBytes(Get("--scan")));
            Plan plan = ReadPlan(Get("--plan"));
            int[] moved = Get("--moved").Split(',').Select(x => int.Parse(x, CultureInfo.InvariantCulture)).ToArray();
            if (plan.pushes.Length == 0)
            {
                Console.Error.WriteLine("scan-film: nothing here can be pushed");
                return NothingToPush;
            }

            Pushing push = plan.pushes[0];
            RobotArmProfile profile = RobotArmProfileJson.Load(Get("--profile"));
            long tps = Stopwatch.Frequency;
            var home = plan.things.ToDictionary(t => t.id);
            using ReceivedLog? received = Get("--received").Length > 0 ? ReceivedLog.Create(Get("--received")) : null;
            using var link = new Session(new IPEndPoint(address, port), 0) { Received = received };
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

            // A thing the frames no longer carry is gone, as one that they carry as parked.
            ObjectPose Now(int id) => In(link.Frames[^1], id);
            static ObjectPose In(Frame frame, int id) => frame.Poses.TryGetValue(id, out ObjectPose p) ? p : new ObjectPose((byte)id, ObjectPose.FlagParked, 0, 0, 0, 1, 0, 0, 0);
            var scanned = plan.things.Select(t => new ObjectPose((byte)t.id, 0, (float)t.middle[0], (float)t.middle[1], (float)t.middle[2], 1, 0, 0, 0)).ToDictionary(p => (int)p.Id);
            bool Elsewhere(int id) => !Now(id).Parked && (PersonFirst.Mm(Now(id), scanned[id]) > 5 || Turn(Now(id)) > 5);
            var rows = new List<(string Check, string Found, string Wanted, bool Ok)>();
            void Row(string check, string found, string wanted, bool ok) => rows.Add((check, found, wanted, ok));

            if (!Wait(5, () => link.Status is { Running: true } && link.StatusSha != null && link.StatusSha.AsSpan().SequenceEqual(sha) && link.Frames.Count > 0))
            {
                Console.Error.WriteLine("scan-film: no status names this scan: nothing was sent");
                return 1;
            }

            Say("the table stands as scanned");
            Expect(30, () => moved.Any(Elsewhere), "set to its new place, as on the real table", moved[0]);
            Row("a thing moved on the real table is set right", $"{moved.Count(Elsewhere)} of {moved.Length}", "one within 30 s", all);
            Wait(5);

            int[] arm = Driver.Arm(profile);
            if (!Wait(2, () => arm.All(link.Joints.ContainsKey)))
            {
                Console.Error.WriteLine("scan-film: the arm's joints are not all measured: nothing was sent");
                return 1;
            }

            // (a) The arm pushes a thing.
            link.MotionOn = true;
            var driver = new Driver(link, profile, seconds => Wait(seconds));
            Say("the arm sets off");
            driver.Follow(push.way);
            Say("the arm pushes", push.target);
            int began = link.Frames.Count - 1;
            driver.AsideMm = 0;
            driver.Follow(push.push);
            driver.Hold(1);
            string N(double v, string format = "0.0") => v.ToString(format, CultureInfo.InvariantCulture);
            Push what = Judge(link.Frames.Skip(began).Select(x => In(x, push.target)).ToList(), plan.normal);
            Say(what.Pushed ? "pushed away; the arm leaves" : "NOT pushed; the arm leaves", push.target);
            Row($"(a) the arm pushes '{home[push.target].name}'", $"{N(what.Mm)} mm, {what.Why}; the arm asked at most {N(driver.AsideMm, "0")} mm beside the hand", "30 mm or more, not fallen", what.Pushed);
            ObjectPose leaning = Now(push.target); // from here on, not from when the arm is back: the live scan has set it back before that
            int endedAt = link.Frames.Count - 1;
            driver.Follow(push.back);
            driver.Hold(0.5);
            int pushedAt = link.Frames.FindIndex(endedAt, f => f.Arrived - link.Frames[endedAt].Arrived >= PersonFirst.LetGoSeconds * tps);
            ObjectPose pushed = In(link.Frames[pushedAt], push.target);
            var letGo = PersonFirst.Stayed(leaning, link.Frames.Skip(endedAt).Take(pushedAt + 1 - endedAt).Select(f => In(f, push.target)).ToList(), PersonFirst.LetGoMm, PersonFirst.LetGoDegrees);
            Say("the arm is back");

            // (b) A hand moves another one: only with the arm's motion off, and asked for once.
            link.MotionOn = false;
            Wait(1);
            int hand = plan.moves.id;
            double[] free = plan.moves.free;
            var place = new ObjectPose((byte)hand, 0, (float)free[0], (float)free[1], 0.2f, (float)free[3], (float)free[4], (float)free[5], (float)free[6]);
            link.Edit(WorldEditOp.Move, place);
            Wait(2, () => link.Outcome != NoOutcome);
            byte answer = link.Outcome;
            Wait(0.2); // the frames with it there; what becomes of it later is (c)
            ObjectPose put = Now(hand);
            int putAt = link.Frames.Count;
            var placed = PersonFirst.Placed(answer, place, put);
            Say(placed.Ok ? "moved by hand" : "NOT moved by hand", hand);
            Row($"(b) a hand moves '{home[hand].name}'", placed.Found, "placed, 2 mm, 1 deg", placed.Ok);

            // (c) Both stay, although the real ones never moved: the pushed one from the end of the push, the other from when it lies there.
            Wait(10);
            (int Id, string Name, ObjectPose Left, int From, bool Changed)[] both =
            {
                (push.target, "pushed", pushed, pushedAt, what.Pushed), (hand, "moved by hand", put, putAt, placed.Ok),
            };
            bool stay = true;
            foreach (var x in both.Skip(hand == push.target ? 1 : 0)) // the same thing twice: only as the hand left it
            {
                var stayed = PersonFirst.Stayed(x.Left, link.Frames.Skip(x.From).Select(f => In(f, x.Id)).ToList());
                bool ok = stayed.Ok && x.Changed && (x.From != pushedAt || letGo.Ok);
                stay &= ok;
                Row($"(c) the one {x.Name} stays for 10 s", !x.Changed ? $"it was not {x.Name}" : stayed.Found + (x.From == pushedAt ? $"; {letGo.Found} as the arm let go of it" : ""),
                    x.From == pushedAt ? "2 mm, 1 deg; 5 mm, 5 deg" : "2 mm, 1 deg", ok);
            }

            Say(stay ? "both stay where the person put them" : "NOT both stay where the person put them");

            // (d) RESET, asked for once, and (e) 10 s after it. Judged at the end: the corrections reach the file within a second or so.
            Frame before = link.Frames[^1];
            int askedAt = link.Frames.Count;
            long asked = link.Reset();
            Wait(2, () => link.Outcome != NoOutcome);
            byte reset = link.Outcome;
            long answered = link.Outcome == NoOutcome ? Stopwatch.GetTimestamp() : link.OutcomeAt;
            Say(reset == 0 ? "RESET: the table as best known" : "RESET NOT accepted");
            Wait(10);
            long until = Stopwatch.GetTimestamp();
            int seen = link.Frames.Count;
            Wait(3);
            string file = Get("--corrections");
            List<PersonFirst.Applied> corrections = PersonFirst.Read(File.Exists(file) ? Whole(file) : Array.Empty<string>());
            Dictionary<int, ObjectPose> homes = PersonFirst.Homes(scanned.Values, corrections, asked);
            List<IReadOnlyDictionary<int, ObjectPose>> after = link.Frames.Skip(askedAt).Take(seen - askedAt).Select(x => (IReadOnlyDictionary<int, ObjectPose>)x.Poses).ToList();
            var back = PersonFirst.Reset(reset, before.Poses, after, homes, new[] { push.target, hand });
            string ms = back.Frame < 0 ? "" : $", {N(1000.0 * (link.Frames[askedAt + back.Frame].Arrived - asked) / tps, "0")} ms after it was asked for";
            Row("(d) RESET: accepted at once, all home in one frame", back.Found + ms, "applied, 0.5 mm at most", back.Ok);
            var quiet = PersonFirst.Quiet(corrections, asked, until, back.Frame < 0 ? after : after.Skip(back.Frame).ToList(), homes);
            Row("(e) nothing is set again for 10 s", quiet.Found, "nothing, 2 mm at most", quiet.Ok && reset == 0);
            Say("the end");

            int width = rows.Max(r => r.Check.Length), found = rows.Max(r => r.Found.Length), wanted = rows.Max(r => r.Wanted.Length);
            foreach (var r in rows) Console.Error.WriteLine($"{r.Check.PadRight(width)} | {r.Found.PadRight(found)} | {r.Wanted.PadRight(wanted)} | {(r.Ok ? "PASS" : "FAIL")}");
            all &= rows.All(r => r.Ok);
            return all ? 0 : 1;
        }

        /// <summary>The finished lines of a file that is still being written.</summary>
        private static string[] Whole(string path)
        {
            using var reader = new StreamReader(new FileStream(path, FileMode.Open, FileAccess.Read, FileShare.ReadWrite));
            string text = reader.ReadToEnd();
            return text.Substring(0, text.LastIndexOf('\n') + 1).Split('\n', StringSplitOptions.RemoveEmptyEntries);
        }
    }
}
