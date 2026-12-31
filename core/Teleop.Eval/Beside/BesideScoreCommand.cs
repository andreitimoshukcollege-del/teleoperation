using System.Globalization;
using System.Security.Cryptography;
using System.Text;
using System.Text.Json;
using Teleop.Core.Reconstruction;
using Teleop.Eval.BuildProfile;
using Teleop.Eval.JointProbe;
using Teleop.Eval.SceneCorrect;
using Teleop.Eval.Sweep;
using Teleop.RobotHost.Live;

namespace Teleop.Eval.Beside
{
    /// <summary>
    /// <c>beside-score --runs &lt;folder&gt; --scans &lt;folder with the .tscan files&gt; --out results/&lt;name&gt;</c>: how far the simulated copy was from
    /// the second table in every run of robot/isaac/beside_measure.py found under the folder (docs/metrics.md section 14). Writes
    /// <c>metrics.csv</c> (a push or a move by hand, and a thing), <c>corrections.csv</c>, <c>runs.csv</c>, <c>summary.md</c> and <c>manifest.json</c>. A run
    /// that did not come to its end is named in all of them that list runs, never left out in silence.
    /// </summary>
    internal static class BesideScoreCommand
    {
        private const string UsageText = "usage: beside-score --runs <folder> --scans <folder with the .tscan files> --out results/<name> [--seen] [--profile <jetrover.json>]";

        internal sealed record Ended(string Dir, string Name, string Table, string Live, string Network, int Seed, bool StartFailed, string Why);

        public static int Run(string[] args)
        {
            string? runs = null, scans = null, outDir = null, profile = null;
            bool seen = false;
            for (int i = 1; i < args.Length; i++)
            {
                if (args[i] == "--runs" && i + 1 < args.Length) runs = args[++i];
                else if (args[i] == "--scans" && i + 1 < args.Length) scans = args[++i];
                else if (args[i] == "--out" && i + 1 < args.Length) outDir = args[++i];
                else if (args[i] == "--seen") seen = true;
                else if (args[i] == "--profile" && i + 1 < args.Length) profile = args[++i];
                else return Usage($"unknown argument '{args[i]}'");
            }

            if (runs == null || scans == null || outDir == null) return Usage("--runs, --scans and --out are all needed");
            if (!Directory.Exists(runs)) return Usage($"no folder '{runs}'");
            string? root = SceneCorrectCommand.RepoRoot();
            if (outDir.StartsWith("results/", StringComparison.Ordinal) && root != null) outDir = Path.Combine(root, outDir);
            if (Directory.Exists(outDir) && (seen ? File.Exists(Path.Combine(outDir, "seen-manifest.json")) : Directory.EnumerateFileSystemEntries(outDir).Any())) return Usage($"'{outDir}' is not empty");
            profile ??= Path.Combine(root ?? ".", "core", "RobotProfiles", "jetrover.json");

            var scored = new List<BesideRun>();
            var broken = new List<Ended>();
            var inputs = new List<object>();
            int starts = 0;
            var rows = new List<BesideRow>();
            var corrections = new List<BesideCorrectionRow>();
            try
            {
                HashSet<byte> joints = ScanProbeCommand.ArmMotors(RobotArmProfileJson.Load(profile)).Select(m => (byte)m).ToHashSet();
                foreach (string note in Directory.EnumerateFiles(runs, "run.json", SearchOption.AllDirectories).Order(StringComparer.Ordinal))
                {
                    string dir = Path.GetDirectoryName(note)!;
                    using JsonDocument d = JsonDocument.Parse(File.ReadAllBytes(note));
                    JsonElement e = d.RootElement;
                    string scan = e.GetProperty("scan").GetString()!;
                    bool failed = !e.TryGetProperty("start_exit", out JsonElement start) || start.ValueKind != JsonValueKind.Number || start.GetInt32() != 0;
                    starts++;
                    if (!e.TryGetProperty("drive_exit", out JsonElement exit) || exit.ValueKind != JsonValueKind.Number || !File.Exists(Path.Combine(dir, "drive", "summary.json")))
                    {
                        broken.Add(new Ended(dir, Path.GetFileName(dir), Path.GetFileNameWithoutExtension(scan), e.GetProperty("live").GetString()!, e.GetProperty("network").GetString()!,
                            e.GetProperty("seed").GetInt32(), failed, failed ? "the worlds did not start" : "the hand did not drive to its end"));
                        continue;
                    }

                    byte[] file = File.ReadAllBytes(Path.Combine(scans, scan));
                    using (JsonDocument table = JsonDocument.Parse(File.ReadAllBytes(Path.Combine(dir, "table.json"))))
                    {
                        if (table.RootElement.GetProperty("scan_sha256").GetString() != Hex(file)) throw new InvalidDataException($"{dir}: the second table was made from another {scan}");
                    }

                    BesideRun run = BesideRun.Load(dir, LiveReportReader.Parts(ReconScanDecoder.Decode(file)));
                    scored.Add(run);
                    rows.AddRange(BesideScore.Rows(run));
                    corrections.AddRange(BesideScore.Corrections(run, joints));
                    inputs.Add(new
                    {
                        run = $"{run.Table}/{run.Name}", scanSha256 = Hex(file),
                        copySha256 = Hex(File.ReadAllBytes(Path.Combine(dir, "copy", "robothost.jlog"))), realSha256 = Hex(File.ReadAllBytes(Path.Combine(dir, "real", "robothost.jlog"))),
                        reportsSha256 = Hex(File.ReadAllBytes(Path.Combine(dir, "copy", "live.jsonl"))), driveSha256 = Hex(File.ReadAllBytes(Path.Combine(dir, "drive", "summary.json"))),
                        note = e.Clone(),
                    });
                }
            }
            catch (Exception e) when (e is IOException or InvalidDataException or JsonException or ReconScanFormatException or KeyNotFoundException or InvalidOperationException or FormatException or IndexOutOfRangeException)
            {
                Console.Error.WriteLine($"beside-score: {e.Message}");
                return 65;
            }

            if (scored.Count == 0) return Usage($"no run that came to its end in '{runs}' ({broken.Count} that did not)");
            Directory.CreateDirectory(outDir);
            if (seen)
            {
                const long ms = BesideRun.Second / 1000;
                List<BesideRun> lan = scored.Where(r => r.Network == "lan").ToList(), late = scored.Where(r => r.Network == SeenCheckNetwork).ToList();
                static List<BesideSeen.Curve> Both(Func<string, IEnumerable<BesideSeen.Curve>> of) => new[] { BesideSeen.Now, BesideSeen.OnArrival }.SelectMany(of).ToList();
                List<BesideSeen.Curve> retimed = Both(a => SeenDelaysMs.SelectMany(d => lan.SelectMany(r => BesideSeen.Of(r, d * ms, a))));
                List<BesideSeen.Curve> check = Both(a => lan.SelectMany(r => BesideSeen.Of(r, 150 * ms, a))), recorded = Both(a => late.SelectMany(r => BesideSeen.Of(r, null, a)));
                List<BesideSeen.Pair> pairs = BesideSeen.PairsOf(retimed);
                File.WriteAllText(Path.Combine(outDir, "seen-events.csv"), BesideSeen.EventLines(retimed.Concat(check).Concat(recorded)));
                File.WriteAllText(Path.Combine(outDir, "seen-curves.csv"), BesideSeen.CurveLines(retimed.Concat(check).Concat(recorded)));
                File.WriteAllText(Path.Combine(outDir, "seen-pairs.csv"), BesideSeen.PairLines(pairs));
                string table = BesideSeen.Text(retimed, pairs, check, recorded);
                File.WriteAllText(Path.Combine(outDir, "seen.md"), table);
                File.WriteAllText(Path.Combine(outDir, "seen-manifest.json"), JsonSerializer.Serialize(new
                {
                    experimentId = "beside-seen", gitSha = Sha(), runs = inputs, retimedFrom = "lan", oneWayDelaysMs = SeenDelaysMs, checkedAgainst = SeenCheckNetwork,
                    seconds = BesideSeen.Seconds, stepSeconds = BesideSeen.StepSeconds, farMm = BesideSeen.FarMm, firstSeconds = BesideSeen.FirstSeconds, sameWithinMm = BesideSeen.SameMm,
                    against = new Dictionary<string, string>
                    {
                        [BesideSeen.Now] = "the view at t against the second table at t",
                        [BesideSeen.OnArrival] = "the same view at t against the second table at t + the one-way delay, when a command given at t is there",
                    },
                    command = "beside-score --seen --runs <folder> --scans <folder> --out <folder>", generatedAtUtc = DateTime.UtcNow.ToString("o"),
                }, new JsonSerializerOptions { WriteIndented = true }));
                Console.Write(table);
                return 0;
            }

            File.WriteAllText(Path.Combine(outDir, "metrics.csv"), Metrics(rows));
            File.WriteAllText(Path.Combine(outDir, "corrections.csv"), CorrectionLines(corrections));
            File.WriteAllText(Path.Combine(outDir, "runs.csv"), RunLines(scored, broken));
            string summary = BesideSummary.Text(scored, broken, starts, rows, corrections);
            File.WriteAllText(Path.Combine(outDir, "summary.md"), summary);
            var manifest = new
            {
                experimentId = "beside-score",
                gitSha = Sha(),
                runs = inputs,
                notFinished = broken.Select(b => new { run = $"{b.Table}/{b.Name}", b.Live, b.Network, b.Seed, b.StartFailed, b.Why }), starts,
                rightWithinMm = SceneBench.RightMm, rightWithinDeg = SceneBench.RightDeg,
                restWithinMm = BesideScore.RestMm, restWithinDeg = BesideScore.RestDeg, movedBeyondMm = BesideScore.MovedMm, movedBeyondDeg = BesideScore.MovedDeg,
                afterSeconds = BesideScore.AfterTicks / 1e9, touchSeconds = RecordedThings.TouchTicks / 1e9,
                command = "beside-score --runs <folder> --scans <folder> --out <folder>",
                generatedAtUtc = DateTime.UtcNow.ToString("o"),
            };
            File.WriteAllText(Path.Combine(outDir, "manifest.json"), JsonSerializer.Serialize(manifest, new JsonSerializerOptions { WriteIndented = true }));
            Console.Write(summary);
            Console.WriteLine($"written: {Path.Combine(outDir, "metrics.csv")}");
            return 0;
        }

        private static readonly int[] SeenDelaysMs = { 0, 100, 300, 800 };
        private const string SeenCheckNetwork = "150ms-20j-0.5loss";

        private static string Sha() => ManifestWriter.TryGetGitSha() is var sha && sha != "unknown" ? sha : Environment.GetEnvironmentVariable("TELEOP_GIT_SHA") ?? "unknown";

        private static string Metrics(List<BesideRow> rows)
        {
            var b = new StringBuilder("table,run,live,network,seed,slow,kind,number,thing,target,moved_real,moved_copy,travel_real_mm,before_gap_mm,before_gap_deg,moving_gap_median_mm,moving_gap_p95_mm,"
                + "moving_gap_median_deg,moving_gap_p95_deg,rest_gap_mm,rest_gap_deg,after_gap_mm,after_gap_deg,rest_s,real_rest_s,right_after_s,watched_s,picture_s,moved_s,decided_s,applied_s,"
                + "corrections,corrected_before_rest,live_said,decided,sure_mm,sure_deg,left_alone,right_only_by_symmetry,wrong_s,missing_s\n");
            foreach (BesideRow r in rows)
            {
                b.AppendJoin(',', r.Run.Table, r.Run.Name, r.Run.Live, r.Run.Network, I(r.Run.Seed), B(r.Run.Slow), r.Event.ByHand ? "by_hand" : "push", I(r.Event.Number), r.Thing, B(r.Target), B(r.MovedReal), B(r.MovedCopy), F(r.TravelRealMm),
                    F(r.Before.Mm), F(r.Before.Deg), F(r.MovingMedianMm), F(r.MovingP95Mm), F(r.MovingMedianDeg), F(r.MovingP95Deg), F(r.Rest.Mm), F(r.Rest.Deg), F(r.After.Mm), F(r.After.Deg),
                    F(r.RestSeconds), F(r.RestRealSeconds), r.RightSeconds is double s ? F(s) : "never", F(r.WatchedSeconds), F(r.PictureSeconds), F(r.MovedSeconds), F(r.DecidedSeconds), F(r.AppliedSeconds),
                    I(r.Corrections), B(r.CorrectedBeforeRest), Quoted(r.Said), Quoted(r.Decided), F(r.SureMm), F(r.SureDeg), Quoted(r.LeftAlone), B(r.RightOnlyBySymmetry), F(r.WrongSeconds), F(r.MissingSeconds)).Append('\n');
            }

            return b.ToString();
        }

        private static string CorrectionLines(List<BesideCorrectionRow> rows)
        {
            var b = new StringBuilder("table,run,live,network,seed,after,t_s,part,kind,reason,outcome,on_second_table,before_gap_mm,before_gap_deg,after_gap_mm,after_gap_deg,worse,nobody_moved_it,touched,touched_after,"
                + "arm_off_before_deg,arm_off_after_deg\n");
            foreach (BesideCorrectionRow r in rows)
            {
                BesideCorrection c = r.Correction;
                b.AppendJoin(',', r.Run.Table, r.Run.Name, r.Run.Live, r.Run.Network, I(r.Run.Seed), r.Event == null ? "" : r.Event.ByHand ? "by_hand" : "push", F(c.Ticks / 1e9 - r.Run.FirstCommandSeconds), c.Part, c.Kind.ToString(), c.Reason, Quoted(c.Applied ? "Applied" : c.Why), B(r.Known),
                    F(r.Before?.Mm), F(r.Before?.Deg), F(r.After?.Mm), F(r.After?.Deg), B(r.Worse), B(r.NobodyMoved), B(r.Touched), B(r.TouchedAfter), F(r.ArmBeforeDeg), F(r.ArmAfterDeg)).Append('\n');
            }

            return b.ToString();
        }

        private static string RunLines(List<BesideRun> runs, List<Ended> broken)
        {
            var b = new StringBuilder("table,run,live,network,seed,slow,drive_exit,pushes,moves_by_hand,moves_by_hand_done,together_share,fell_out,commands_copy,commands_real,reports,bad_reports,absent_parts,pace_copy_median,pace_copy_p5,pace_copy_worst_10s,pace_real_median,pace_real_p5,pace_real_worst_10s,load_before,load_after,passed_over,trail_median_ms,trail_p95_ms,trail_windows,trail_untold\n");
            foreach (BesideRun r in runs)
            {
                b.AppendJoin(',', r.Table, r.Name, r.Live, r.Network, I(r.Seed), B(r.Slow), I(r.DriveExit), I(r.Pushes.Count), I(r.HandMoves.Count), I(r.HandMoves.Count(m => m.Done)), F(r.TogetherShare), Quoted(string.Join("; ", BesideSummary.FellOut(r))),
                    Quoted(BesideSummary.Outcomes(r.CopyArm)), Quoted(BesideSummary.Outcomes(r.RealArm)), I(r.Reports.Count), I(r.BadReports), Quoted(string.Join(" ", r.Absent)),
                    F(BesideSummary.Pace(r, "copy", 0)), F(BesideSummary.Pace(r, "copy", 1)), F(BesideSummary.Pace(r, "copy", 2)), F(BesideSummary.Pace(r, "real", 0)), F(BesideSummary.Pace(r, "real", 1)), F(BesideSummary.Pace(r, "real", 2)),
                    F(BesideSummary.Load(r, "load")), F(BesideSummary.Load(r, "load_after")), Quoted(string.Join("; ", r.PassedOver)),
                    F(BesideSummary.TrailMs(new[] { r }, 50)), F(BesideSummary.TrailMs(new[] { r }, 95)), I(r.Trail.Count), I(r.Trail.Count(w => w.Seconds == null))).Append('\n');
            }

            foreach (Ended e in broken) b.AppendJoin(',', e.Table, e.Name, e.Live, e.Network, I(e.Seed), "", "", "0", "0", "0", "", Quoted(e.Why), "", "", "", "", "", "", "", "", "", "", "", "", "", "", "", "", "", "").Append('\n');
            return b.ToString();
        }

        private static string Hex(byte[] file) => Convert.ToHexString(SHA256.HashData(file)).ToLowerInvariant();
        private static string I(int v) => v.ToString(CultureInfo.InvariantCulture);
        private static string B(bool v) => v ? "1" : "0";
        private static string F(double? v) => v is not double d || double.IsNaN(d) ? "" : double.IsInfinity(d) ? "one-world" : d.ToString("F3", CultureInfo.InvariantCulture);
        private static string Quoted(string s) => "\"" + s.Replace("\"", "'", StringComparison.Ordinal) + "\"";

        private static int Usage(string problem)
        {
            Console.Error.WriteLine($"beside-score: {problem}");
            Console.Error.WriteLine(UsageText);
            return 64;
        }
    }
}
