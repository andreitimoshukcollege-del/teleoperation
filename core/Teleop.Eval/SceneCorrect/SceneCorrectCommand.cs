using System.Globalization;
using System.Security.Cryptography;
using System.Text;
using System.Text.Json;
using Teleop.Core.Reconstruction;
using Teleop.Core.Registry;
using Teleop.Eval.Sweep;
using Teleop.RobotHost.Live;

namespace Teleop.Eval.SceneCorrect
{
    /// <summary>
    /// <c>scene-correct --reports &lt;folder with table-*/&gt; --correctors none,snap --out results/&lt;name&gt; [--still] [--why]</c>:
    /// plays recorded reports of the live scan, whose truth is known, to every corrector and counts (docs/metrics.md section
    /// 13). Each table folder holds scan.tscan, live.jsonl, live-truth.jsonl and story.json. With --sessions nothing is played:
    /// the sessions recorded by robot/isaac/scan_live_check.py say what the simulation really did; exit 1 when it did what it must not.
    /// </summary>
    public static class SceneCorrectCommand
    {
        private const string Header = "table,corrector,mode,thing,truth,outcome,thing_position_error_mm,thing_rotation_error_deg,thing_height_error_mm,thing_tilt_error_deg," +
            "corrections,false_correction_count,change_notice_s,scene_agreement_share";

        public static int Run(string[] args)
        {
            string? reports = null, correctors = null, outDir = null, sessions = null;
            bool still = false, why = false;
            for (int i = 1; i < args.Length; i++)
            {
                if (args[i] == "--still") still = true;
                else if (args[i] == "--why") why = true;
                else if (args[i] == "--reports" && i + 1 < args.Length) reports = args[++i];
                else if (args[i] == "--correctors" && i + 1 < args.Length) correctors = args[++i];
                else if (args[i] == "--sessions" && i + 1 < args.Length) sessions = args[++i];
                else if (args[i] == "--out" && i + 1 < args.Length) outDir = args[++i];
                else return Usage($"unknown argument '{args[i]}'");
            }

            if (reports == null || correctors == null || outDir == null) return Usage("--reports, --correctors and --out are all needed");
            string[] names = correctors.Split(',', StringSplitOptions.RemoveEmptyEntries);
            if (sessions != null && (still || names.Length != 1)) return Usage("--sessions takes one corrector, the one that was recorded, and no --still");
            if (sessions != null && !Directory.Exists(sessions)) return Usage($"no folder '{sessions}'");
            foreach (string name in names)
            {
                if (!Registries.SceneCorrectors.ContainsKey(name))
                {
                    return Usage($"no corrector '{name}'; there are: {string.Join(", ", Registries.SceneCorrectors.Keys)}");
                }
            }

            if (!Directory.Exists(reports)) return Usage($"no folder '{reports}'");
            // results/ is append-only: only a folder that holds nothing yet. A path under results/ is meant from the repo root.
            if (outDir.StartsWith("results/", StringComparison.Ordinal) && RepoRoot() is string root) outDir = Path.Combine(root, outDir);
            if (Directory.Exists(outDir) && Directory.EnumerateFileSystemEntries(outDir).Any()) return Usage($"'{outDir}' is not empty");

            var tables = new List<BenchTable>();
            var inputs = new List<object>();
            try
            {
                foreach (string dir in Directory.GetDirectories(reports, "table-*").OrderBy(d => d, StringComparer.Ordinal))
                {
                    if (!File.Exists(Path.Combine(dir, "live.jsonl")) || !File.Exists(Path.Combine(dir, "story.json")))
                    {
                        Console.WriteLine($"{Path.GetFileName(dir)}: left out, no live.jsonl or story.json");
                        continue;
                    }

                    if (sessions != null && !Directory.Exists(Path.Combine(sessions, Path.GetFileName(dir))))
                    {
                        Console.WriteLine($"{Path.GetFileName(dir)}: left out, no session of it");
                        continue;
                    }

                    BenchTable table = Load(dir, out object input);
                    if (table.StillLines <= 0 && sessions == null)
                    {
                        // Not a recorded run: nothing says where the hand's change begins.
                        Console.WriteLine($"{table.Name}: left out, its story.json has no first_after_n");
                        continue;
                    }

                    tables.Add(table);
                    inputs.Add(input);
                }
            }
            catch (Exception e) when (e is IOException or InvalidDataException or JsonException or ReconScanFormatException or KeyNotFoundException or InvalidOperationException)
            {
                Console.Error.WriteLine($"scene-correct: {e.Message}");
                return 65;
            }

            if (tables.Count == 0) return Usage($"no table-*/ with reports in '{reports}'");

            var csv = new StringBuilder(Header).Append('\n');
            var whyText = new StringBuilder();
            var summary = new StringBuilder(
                "corrector  tables  moved:right/wrong/old  taken:gone/there  new:right/missing/extra  still:right/wrong  false_corr  unmatched_corr  corrections  agreement_median  notice_s_median  reports_not_later\n");
            string mode = sessions != null ? "simulation" : still ? "still" : "live";
            var faults = new List<string>();
            var answers = new List<double>();
            var recordings = new List<object>();
            foreach (string name in names)
            {
                var all = new List<ThingResult>();
                var shares = new List<double>();
                int unmatched = 0, heard = 0, notLater = 0;
                foreach (BenchTable table in tables)
                {
                    TableResult result;
                    try
                    {
                        RecordedCopy? recorded = sessions == null ? null : RecordedCopy.Load(Path.Combine(sessions, table.Name), table);
                        if (recorded is { Corrector.Length: > 0 } && recorded.Corrector != name)
                        {
                            throw new InvalidDataException($"{table.Name}: the session was recorded with '{recorded.Corrector}', not '{name}'");
                        }

                        result = SceneBench.Run(table, recorded == null ? Registries.SceneCorrectors[name] : _ => recorded, still, recorded);
                        if (recorded != null)
                        {
                            faults.AddRange(recorded.Faults.Select(f => $"{table.Name}: {f}"));
                            answers.AddRange(recorded.AnswerMs);
                            recordings.Add(new { table = table.Name, order = recorded.Order, sha256 = Hex(File.ReadAllBytes(Path.Combine(sessions!, table.Name, "robothost.jlog"))) });
                        }
                    }
                    catch (Exception e) when (e is InvalidDataException or IOException or JsonException or KeyNotFoundException or FormatException or IndexOutOfRangeException)
                    {
                        Console.Error.WriteLine($"scene-correct: {e.Message}");
                        return 65;
                    }

                    all.AddRange(result.Things);
                    shares.Add(result.AgreementShare);
                    unmatched += result.UnmatchedCorrections;
                    heard += result.Reports;
                    notLater += result.ReportsNotLater;
                    foreach (ThingResult r in result.Things)
                    {
                        csv.Append(string.Join(",", r.Table, name, mode, r.Thing, r.Truth, r.Outcome, F(r.PositionErrorMm), F(r.RotationErrorDeg), F(r.HeightErrorMm), F(r.TiltErrorDeg),
                            r.Corrections.ToString(CultureInfo.InvariantCulture), r.FalseCorrections.ToString(CultureInfo.InvariantCulture),
                            F(r.ChangeNoticeSeconds), F(result.AgreementShare))).Append('\n');
                        if (r.Why.Length > 0) whyText.Append($"{name} {r.Table} {r.Thing} [{r.Truth} -> {r.Outcome}] {r.Why}\n");
                    }
                }

                int N(string truth, string outcome) => all.Count(r => r.Truth == truth && r.Outcome == outcome);
                List<double> notices = all.Where(r => r.ChangeNoticeSeconds != null).Select(r => r.ChangeNoticeSeconds!.Value).ToList();
                summary.Append(CultureInfo.InvariantCulture,
                    $"{name,-10} {tables.Count,6}  {N("moved", "right"),3}/{N("moved", "wrong")}/{N("moved", "old"),-14} {N("taken_away", "gone"),4}/{N("taken_away", "there"),-11}")
                    .Append(CultureInfo.InvariantCulture,
                    $" {N("new", "right"),5}/{N("new", "missing")}/{N("extra", "extra"),-17} {N("still", "right"),4}/{N("still", "wrong"),-10} {all.Sum(r => r.FalseCorrections),10}  {unmatched,14}")
                    .Append(CultureInfo.InvariantCulture, $"  {all.Sum(r => r.Corrections),11}  {F(Median(shares)),16}  {F(Median(notices)),15}  {notLater} of {heard}\n");
            }

            Directory.CreateDirectory(outDir);
            File.WriteAllText(Path.Combine(outDir, "metrics.csv"), csv.ToString());
            File.WriteAllText(Path.Combine(outDir, "why.txt"), whyText.ToString());
            var manifest = new
            {
                experimentId = "scene-correct",
                // Windows git refuses a clone inside WSL; TELEOP_GIT_SHA then says which commit ran.
                gitSha = ManifestWriter.TryGetGitSha() is var sha && sha != "unknown" ? sha : Environment.GetEnvironmentVariable("TELEOP_GIT_SHA") ?? "unknown",
                correctors = names,
                mode,
                tables = inputs,
                sessions = recordings,
                stepMs = SceneBench.StepTicks / 1e6,
                commandDelaySeconds = 0.5,
                marginSeconds = 0.2,
                rightWithinMm = SceneBench.RightMm,
                rightWithinDeg = SceneBench.RightDeg,
                command = "scene-correct " + string.Join(' ', args.Skip(1)),
                generatedAtUtc = DateTime.UtcNow.ToString("o"),
            };
            File.WriteAllText(Path.Combine(outDir, "manifest.json"), JsonSerializer.Serialize(manifest, new JsonSerializerOptions { WriteIndented = true }));

            Console.Write(summary.ToString());
            if (why) Console.Write(whyText.ToString());
            Console.WriteLine($"written: {Path.Combine(outDir, "metrics.csv")}");
            if (sessions == null) return 0;
            answers.Sort();
            if (answers.Count > 0) Console.WriteLine(FormattableString.Invariant($"the simulation answered {answers.Count} changes; median {Median(answers):F0} ms, longest {answers[^1]:F0} ms"));
            foreach (string fault in faults) Console.WriteLine($"FAULT {fault}");
            Console.WriteLine(faults.Count == 0 ? "PASS: nothing untouched moved, nothing touched was set, every table was played to its end" : $"FAIL: {faults.Count} faults");
            return faults.Count == 0 ? 0 : 1;
        }

        private static BenchTable Load(string dir, out object input)
        {
            string name = Path.GetFileName(dir);
            byte[] scan = File.ReadAllBytes(Path.Combine(dir, "scan.tscan"));
            byte[] live = File.ReadAllBytes(Path.Combine(dir, "live.jsonl"));
            byte[] truth = File.ReadAllBytes(Path.Combine(dir, "live-truth.jsonl"));
            LiveScanPart[] parts = LiveReportReader.Parts(ReconScanDecoder.Decode(scan));
            string[] lines = Lines(live), truthLines = Lines(truth);
            if (lines.Length == 0 || lines.Length != truthLines.Length)
            {
                throw new InvalidDataException($"{name}: {lines.Length} reports and {truthLines.Length} lines of truth");
            }

            using JsonDocument story = JsonDocument.Parse(File.ReadAllBytes(Path.Combine(dir, "story.json")));
            int stillLines = story.RootElement.TryGetProperty("first_after_n", out JsonElement f) ? f.GetInt32() : 0;
            var unmatched = new HashSet<string>(StringComparer.Ordinal);
            input = new
            {
                table = name,
                scanSha256 = Hex(scan),
                liveSha256 = Hex(live),
                truthSha256 = Hex(truth),
            };
            return new BenchTable
            {
                Name = name,
                Parts = parts,
                Lines = lines,
                Truth = truthLines.Select(l => BenchTable.ReadTruth(l, parts, unmatched)).ToArray(),
                Unmatched = unmatched,
                StillLines = stillLines,
            };
        }

        private static string[] Lines(byte[] file) => Encoding.UTF8.GetString(file).Split('\n', StringSplitOptions.RemoveEmptyEntries);

        private static string Hex(byte[] file) => Convert.ToHexString(SHA256.HashData(file)).ToLowerInvariant();

        private static string F(double? value) => value is double v ? v.ToString("F3", CultureInfo.InvariantCulture) : "";

        private static double? Median(List<double> values)
        {
            if (values.Count == 0) return null;
            values.Sort();
            return (values[(values.Count - 1) / 2] + values[values.Count / 2]) / 2;
        }

        internal static string? RepoRoot()
        {
            for (string? dir = AppContext.BaseDirectory; dir != null; dir = Path.GetDirectoryName(dir))
            {
                if (File.Exists(Path.Combine(dir, "core", "Teleop.sln"))) return dir;
            }

            return null;
        }

        private static int Usage(string problem)
        {
            Console.Error.WriteLine($"scene-correct: {problem}");
            Console.Error.WriteLine("usage: scene-correct --reports <folder with table-*/> --correctors none,snap --out results/<name> [--still] [--why] [--sessions <folder with one recorded session per table>]");
            return 64;
        }
    }
}
