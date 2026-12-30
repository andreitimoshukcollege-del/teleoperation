#nullable enable
using System;
using System.Collections.Generic;
using System.Numerics;
using System.Text.Json;
using Teleop.Core.Reconstruction;
using Teleop.Core.Types;

namespace Teleop.RobotHost.Live
{
    // Reads one line of the live scan's live.jsonl (format "teleop-live-scan", version 1) into Core's types. RobotHost tails
    // the file with it, and Teleop.Eval compiles this same file (a link in its csproj), so the two read a line alike. It
    // does no I/O.

    /// <summary>One part of the scan the reports speak of: its name, its number (1 + its place in the file) and the middle of its bounds.</summary>
    public readonly struct LiveScanPart
    {
        public readonly string Name;
        public readonly byte Id;
        public readonly Vector3 Home;

        public LiveScanPart(string name, byte id, Vector3 home)
        {
            Name = name;
            Id = id;
            Home = home;
        }
    }

    public sealed class LiveReport
    {
        public LiveReport(in SceneReport report, ReportedThing[] things, Pose[] otherPoses, byte[] couldBe)
        {
            Report = report;
            Things = things;
            OtherPoses = otherPoses;
            CouldBe = couldBe;
        }

        public SceneReport Report { get; }
        public ReportedThing[] Things { get; }
        public Pose[] OtherPoses { get; }
        public byte[] CouldBe { get; }
    }

    /// <summary>
    /// Stateful over one file: new things get the numbers 200, 201, ... in the order in which their new_id first appears, and
    /// keep them. A line that cannot be read gives an error and leaves the state as it was.
    ///
    /// A thing's pose is "as scanned to now" (the file's) times its home pose: no turn, at the middle of the part's bounds.
    /// A new thing's pose has no turn either; it stands at the middle of its points in x and y and at its hull's lowest point.
    /// Times are the file's nanoseconds in ticks of <c>ticksPerSecond</c> plus <c>offsetTicks</c>.
    /// </summary>
    public sealed class LiveReportReader
    {
        public const string Format = "teleop-live-scan";
        public const int Version = 1;
        public const int FirstNewNumber = 200;

        private readonly Dictionary<string, LiveScanPart> _parts = new Dictionary<string, LiveScanPart>(StringComparer.Ordinal);
        private readonly long _ticksPerSecond;
        private readonly long _offsetTicks;
        private readonly string? _scanSha256;
        private Dictionary<int, (byte Id, Vector3 Place)> _new = new Dictionary<int, (byte, Vector3)>();

        public LiveReportReader(IEnumerable<LiveScanPart> parts, long ticksPerSecond = 1_000_000_000, long offsetTicks = 0, string? scanSha256 = null)
        {
            foreach (LiveScanPart p in parts) _parts.Add(p.Name, p);
            _ticksPerSecond = ticksPerSecond;
            _offsetTicks = offsetTicks;
            _scanSha256 = scanSha256;
        }

        /// <summary>The parts of a decoded scan, numbered as ScanWorldFile numbers them.</summary>
        public static LiveScanPart[] Parts(ReconScan scan)
        {
            var parts = new List<LiveScanPart>();
            for (int k = 0; k < scan.Parts.Count && k + 1 < FirstNewNumber; k++)
            {
                ReconScanPart p = scan.Parts[k];
                parts.Add(new LiveScanPart(p.Name, (byte)(k + 1), (p.BoundsMin + p.BoundsMax) * 0.5f));
            }

            return parts.ToArray();
        }

        public long Ticks(long nanoseconds) => (long)Math.Round((decimal)nanoseconds * _ticksPerSecond / 1_000_000_000m) + _offsetTicks;

        /// <summary>Reads one line. ArrivedTicks is the line's report_time; a host that hears it later puts its own time there.</summary>
        public bool TryRead(string line, out LiveReport? report, out string? error)
        {
            report = null;
            error = null;
            try
            {
                using JsonDocument document = JsonDocument.Parse(line);
                report = Read(document.RootElement);
                return true;
            }
            catch (Exception e) when (e is JsonException or FormatException or InvalidOperationException or KeyNotFoundException or ArgumentException or OverflowException)
            {
                error = e.Message;
                return false;
            }
        }

        private LiveReport Read(JsonElement root)
        {
            string format = Get(root, "format").GetString() ?? "";
            int version = Get(root, "version").GetInt32();
            if (format != Format || version != Version) throw new FormatException($"format '{format}' version {version}, this reader reads '{Format}' version {Version}");
            if (_scanSha256 != null && !string.Equals(Get(root, "scan_sha256").GetString(), _scanSha256, StringComparison.OrdinalIgnoreCase))
            {
                throw new FormatException("the report speaks of another scan file (scan_sha256)");
            }

            long number = Get(root, "n").GetInt64();
            long reportNs = Get(root, "report_time").GetInt64();
            double age = double.NaN;
            foreach (JsonProperty camera in Get(root, "picture_age_ms").EnumerateObject())
            {
                if (camera.Value.ValueKind == JsonValueKind.Null) continue;
                double a = camera.Value.GetDouble();
                if (!(age >= a)) age = a;
            }

            if (!(age >= 0)) throw new FormatException("picture_age_ms names no picture");
            bool person = Get(root, "person").GetBoolean();

            var newThings = new Dictionary<int, (byte Id, Vector3 Place)>(_new);
            var things = new List<ReportedThing>();
            var others = new List<Pose>();
            var couldBe = new List<byte>();

            // Things that are only points so far come first: they give the numbers and places.
            foreach (JsonElement entry in Get(root, "new").EnumerateArray())
            {
                int newId = Get(entry, "new_id").GetInt32();
                Vector3 min = new Vector3(float.MaxValue), max = new Vector3(float.MinValue);
                foreach (JsonElement point in Get(entry, "points").EnumerateArray())
                {
                    Vector3 v = Vector(point);
                    min = Vector3.Min(min, v);
                    max = Vector3.Max(max, v);
                }

                float low = float.MaxValue;
                foreach (JsonElement vertex in Get(Get(entry, "hull"), "vertices").EnumerateArray()) low = Math.Min(low, Vector(vertex).Z);
                if (min.X > max.X || low == float.MaxValue) throw new FormatException($"new thing {newId} has no points or no hull");
                var place = new Vector3((min.X + max.X) / 2, (min.Y + max.Y) / 2, low);
                byte id = Number(newThings, newId, place);
                int start = couldBe.Count;
                if (entry.TryGetProperty("could_be", out JsonElement names))
                {
                    foreach (JsonElement name in names.EnumerateArray()) couldBe.Add(Part(name.GetString() ?? "").Id);
                }

                things.Add(new ReportedThing(id, ReportedThingState.New, new Pose(place, Quaternion.Identity), 0f, 0f, Vector3.Zero, 0f, false,
                    0, 0, start, couldBe.Count - start));
            }

            foreach (JsonElement entry in Get(root, "things").EnumerateArray())
            {
                string name = Get(entry, "part").GetString() ?? "";
                string word = Get(entry, "state").GetString() ?? "";
                ReportedThingState state = word switch
                {
                    "there" => ReportedThingState.There,
                    "moved" => ReportedThingState.Moved,
                    "gone" => ReportedThingState.Gone,
                    "hidden" => ReportedThingState.Hidden,
                    "unsure" => ReportedThingState.Unsure,
                    _ => throw new FormatException($"{name}: unknown state '{word}'"),
                };

                byte id;
                Vector3 home;
                if (entry.TryGetProperty("new_id", out JsonElement n) && n.ValueKind != JsonValueKind.Null)
                {
                    if (!newThings.TryGetValue(n.GetInt32(), out var known)) throw new FormatException($"{name}: new thing {n.GetInt32()} was never listed under 'new'");
                    (id, home) = known;
                    if (state == ReportedThingState.There || state == ReportedThingState.Moved) state = ReportedThingState.New;
                }
                else
                {
                    LiveScanPart part = Part(name);
                    id = part.Id;
                    home = part.Home;
                }

                var pose = new Pose(home, Quaternion.Identity);
                bool placed = state == ReportedThingState.There || state == ReportedThingState.Moved || state == ReportedThingState.New;
                float errorMetres = 0f, errorRadians = 0f;
                Vector3 freeAxis = Vector3.Zero;
                int start = others.Count;
                if (placed)
                {
                    pose = Moved(Get(entry, "pose"), home, name);
                    errorMetres = (float)(Get(entry, "error_mm").GetDouble() / 1000.0);
                    errorRadians = (float)(Get(entry, "error_deg").GetDouble() * Math.PI / 180.0);
                    if (entry.TryGetProperty("other_poses", out JsonElement list))
                    {
                        foreach (JsonElement other in list.EnumerateArray()) others.Add(Moved(other, home, name));
                    }

                    if (entry.TryGetProperty("free_axis", out JsonElement axis) && axis.ValueKind != JsonValueKind.Null)
                    {
                        Vector3 direction = Vector(Get(axis, "direction"));
                        if (!(direction.Length() > 1e-6f)) throw new FormatException($"{name}: free_axis has no direction");
                        freeAxis = Vector3.Normalize(Vector3.Transform(direction, Quaternion.Conjugate(pose.Rotation)));
                    }
                }

                float seen = (float)Get(entry, "seen").GetDouble();
                bool moving = entry.TryGetProperty("moving", out JsonElement m) && m.GetBoolean();
                things.Add(new ReportedThing(id, state, pose, errorMetres, errorRadians, freeAxis, seen, moving,
                    start, others.Count - start, 0, 0));
            }

            long arrived = Ticks(reportNs);
            long picture = Ticks(reportNs - (long)Math.Round(age * 1e6));
            _new = newThings;
            return new LiveReport(new SceneReport(number, picture, arrived, person), things.ToArray(), others.ToArray(), couldBe.ToArray());
        }

        private static byte Number(Dictionary<int, (byte Id, Vector3 Place)> numbers, int newId, Vector3 place)
        {
            byte id;
            if (numbers.TryGetValue(newId, out var known)) id = known.Id;
            else
            {
                if (FirstNewNumber + numbers.Count > byte.MaxValue) throw new FormatException("more new things than there are numbers");
                id = (byte)(FirstNewNumber + numbers.Count);
            }

            numbers[newId] = (id, place);
            return id;
        }

        private LiveScanPart Part(string name) =>
            _parts.TryGetValue(name, out LiveScanPart part) ? part : throw new FormatException($"the scan has no part '{name}'");

        private static JsonElement Get(JsonElement parent, string key) =>
            parent.TryGetProperty(key, out JsonElement value) ? value : throw new FormatException($"'{key}' is missing");

        private static Vector3 Vector(JsonElement a)
        {
            if (a.GetArrayLength() != 3) throw new FormatException("a point is not 3 numbers");
            return new Vector3((float)a[0].GetDouble(), (float)a[1].GetDouble(), (float)a[2].GetDouble());
        }

        // p_now = R p_scan + t for the whole mesh, so the home pose (no turn, at `home`) goes to R, R home + t.
        private static Pose Moved(JsonElement matrix, Vector3 home, string name)
        {
            if (matrix.ValueKind != JsonValueKind.Array || matrix.GetArrayLength() != 4) throw new FormatException($"{name}: a pose is not a 4x4 matrix");
            Span<double> m = stackalloc double[12];
            for (int r = 0; r < 3; r++)
            {
                if (matrix[r].GetArrayLength() != 4) throw new FormatException($"{name}: a pose is not a 4x4 matrix");
                for (int c = 0; c < 4; c++) m[4 * r + c] = matrix[r][c].GetDouble();
            }

            for (int i = 0; i < 3; i++)
            {
                for (int j = i; j < 3; j++)
                {
                    double dot = m[i] * m[j] + m[4 + i] * m[4 + j] + m[8 + i] * m[8 + j];
                    if (Math.Abs(dot - (i == j ? 1 : 0)) > 0.01) throw new FormatException($"{name}: a pose's turn is not a rotation");
                }
            }

            // System.Numerics multiplies row vectors, so its matrix is the transpose of the file's.
            var turn = new Matrix4x4(
                (float)m[0], (float)m[4], (float)m[8], 0f,
                (float)m[1], (float)m[5], (float)m[9], 0f,
                (float)m[2], (float)m[6], (float)m[10], 0f,
                0f, 0f, 0f, 1f);
            if (turn.GetDeterminant() < 0f) throw new FormatException($"{name}: a pose mirrors the thing");
            Quaternion q = Quaternion.Normalize(Quaternion.CreateFromRotationMatrix(turn));
            var position = new Vector3(
                (float)(m[0] * home.X + m[1] * home.Y + m[2] * home.Z + m[3]),
                (float)(m[4] * home.X + m[5] * home.Y + m[6] * home.Z + m[7]),
                (float)(m[8] * home.X + m[9] * home.Y + m[10] * home.Z + m[11]));
            return new Pose(position, q);
        }
    }
}
