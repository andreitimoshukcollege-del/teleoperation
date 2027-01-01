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

    /// <summary>A thing the scan never had, as one report's "new" list has it: where it stands and its shape so far.</summary>
    public sealed class LiveNewThing
    {
        public byte Id { get; init; }

        /// <summary>The report's place of it (see <see cref="LiveReportReader"/>).</summary>
        public Vector3 Place { get; init; }

        /// <summary>The place its poses are given from: where it stood in the report that first named its finished file, before that <see cref="Place"/>.</summary>
        public Vector3 Home { get; init; }

        /// <summary>How it is turned from how it was first listed, about <see cref="Place"/>. The hull and the points are as it stands now.</summary>
        public Quaternion Turn { get; init; } = Quaternion.Identity;

        public Vector3[] Hull { get; init; } = Array.Empty<Vector3>();
        public Vector3[] Points { get; init; } = Array.Empty<Vector3>();

        /// <summary>These places of the thing as it stands now, turned back about <see cref="Place"/>: the shape that a pose with <see cref="Turn"/> puts there.</summary>
        public Vector3[] TurnedBack(Vector3[] places)
        {
            if (Turn == Quaternion.Identity) return places;
            Quaternion back = Quaternion.Conjugate(Turn);
            return Array.ConvertAll(places, v => Place + Vector3.Transform(v - Place, back));
        }

        /// <summary>The points' colours, three bytes each (sRGB, red first), or null when the report has none.</summary>
        public byte[]? Colours { get; init; }

        /// <summary>The ids of the known things that are missing and could be this one.</summary>
        public byte[] CouldBe { get; init; } = Array.Empty<byte>();

        /// <summary>Its finished file and that file's sha256, once there is one.</summary>
        public string? BuiltFile { get; init; }
        public string? BuiltSha256 { get; init; }
    }

    public sealed class LiveReport
    {
        public LiveReport(in SceneReport report, ReportedThing[] things, Pose[] otherPoses, byte[] couldBe, LiveNewThing[]? newThings = null, LiveNewThing[]? finished = null)
        {
            Finished = finished ?? Array.Empty<LiveNewThing>();
            New = newThings ?? Array.Empty<LiveNewThing>();
            Report = report;
            Things = things;
            OtherPoses = otherPoses;
            CouldBe = couldBe;
        }

        /// <summary>The robot's joints at the picture's time: motor, and rad or the gripper's 0..1. Empty when the report has none.</summary>
        public JointSample[] Joints { get; init; } = Array.Empty<JointSample>();

        public SceneReport Report { get; }
        public ReportedThing[] Things { get; }
        public Pose[] OtherPoses { get; }
        public byte[] CouldBe { get; }

        /// <summary>
        /// The new things whose finished file this report names, wherever it lists them: the live scan moves one from "new" to the end of
        /// "things" with it. The file's mesh is in base_link as the thing stood when it was finished, and so is <see cref="LiveNewThing.Home"/>.
        /// </summary>
        public LiveNewThing[] Finished { get; }
        public LiveNewThing[] New { get; }
    }

    /// <summary>
    /// Stateful over one file: new things get the numbers 200, 201, ... in the order in which their new_id first appears, and
    /// keep them; those after 254 are left out (<see cref="LeftOut"/>). A line that cannot be read gives an error and leaves the state as it was.
    ///
    /// A thing's pose is "as scanned to now" (the file's) times its home pose: no turn, at the middle of the part's bounds.
    /// A new thing's pose has no turn either; it stands at the middle of its points in x and y and at its hull's lowest point.
    /// Once it was moved the file gives the move from where it stood before: the pose is that move of the place it had then.
    /// A new thing that is looked for ("unsure") has no pose, keeps its number, and is not in <see cref="LiveReport.New"/>.
    /// From its finished file on, a pose under "things" counts from the place it had in the report that first named the file.
    /// Times are the file's nanoseconds in ticks of <c>ticksPerSecond</c> plus <c>offsetTicks</c>.
    /// </summary>
    public sealed class LiveReportReader
    {
        public const string Format = "teleop-live-scan";
        public const int Version = 1;
        public const int FirstNewNumber = 200;
        public const int LastNewNumber = 254;

        private readonly Dictionary<string, LiveScanPart> _parts = new Dictionary<string, LiveScanPart>(StringComparer.Ordinal);
        private readonly long _ticksPerSecond;
        private readonly long _offsetTicks;
        private readonly string? _scanSha256;
        private Dictionary<int, NewThing> _new = new Dictionary<int, NewThing>();

        /// <summary>First: its place in the newest report without a move. Home and Turn: how it stood in the newest report, or when it was finished.</summary>
        private readonly record struct NewThing(byte Id, Vector3 First, Vector3 Home, Quaternion Turn, bool Built);

        /// <param name="firstNewNumber">The first new thing's number: after a live scan or a host started again, above those given before.</param>
        public LiveReportReader(IEnumerable<LiveScanPart> parts, long ticksPerSecond = 1_000_000_000, long offsetTicks = 0, string? scanSha256 = null,
            int firstNewNumber = FirstNewNumber)
        {
            NextNewNumber = firstNewNumber;
            foreach (LiveScanPart p in parts) _parts.Add(p.Name, p);
            _ticksPerSecond = ticksPerSecond;
            _offsetTicks = offsetTicks;
            _scanSha256 = scanSha256;
        }

        /// <summary>The number the next new thing gets, unless it is above <see cref="LastNewNumber"/>.</summary>
        public int NextNewNumber { get; private set; }

        /// <summary>New things that got no number any more: their reports are left out.</summary>
        public int LeftOut { get; private set; }

        /// <summary>
        /// Entries of finished new things that were never listed as new: the live scan made two parts of what it had shown as one. Such an
        /// entry is left out; the rest of its report counts.
        /// </summary>
        public int Unlisted { get; private set; }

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

            var newThings = new Dictionary<int, NewThing>(_new);
            int next = NextNewNumber, leftOut = LeftOut, unlisted = Unlisted;
            var news = new List<LiveNewThing>();
            var finished = new List<LiveNewThing>();
            var things = new List<ReportedThing>();
            var others = new List<Pose>();
            var couldBe = new List<byte>();

            // Things that are only points so far come first: they give the numbers and places.
            foreach (JsonElement entry in Get(root, "new").EnumerateArray())
            {
                int newId = Get(entry, "new_id").GetInt32();
                Vector3 min = new Vector3(float.MaxValue), max = new Vector3(float.MinValue);
                var points = new List<Vector3>();
                foreach (JsonElement point in Get(entry, "points").EnumerateArray())
                {
                    Vector3 v = Vector(point);
                    points.Add(v);
                    min = Vector3.Min(min, v);
                    max = Vector3.Max(max, v);
                }

                float low = float.MaxValue;
                var hull = new List<Vector3>();
                foreach (JsonElement vertex in Get(Get(entry, "hull"), "vertices").EnumerateArray())
                {
                    hull.Add(Vector(vertex));
                    low = Math.Min(low, hull[^1].Z);
                }

                if (min.X > max.X || low == float.MaxValue) throw new FormatException($"new thing {newId} has no points or no hull");
                var place = new Vector3((min.X + max.X) / 2, (min.Y + max.Y) / 2, low);
                string? file = null, sha = null;
                if (entry.TryGetProperty("built", out JsonElement built) && built.ValueKind == JsonValueKind.Object)
                {
                    file = Get(built, "file").GetString();
                    sha = Get(built, "sha256").GetString();
                }

                byte id;
                bool had = newThings.TryGetValue(newId, out NewThing before);
                if (had) id = before.Id;
                else if (next <= LastNewNumber) id = (byte)next++;
                else
                {
                    id = 0;
                    leftOut++;
                }

                if (entry.TryGetProperty("state", out JsonElement said))
                {
                    if (said.GetString() != "unsure") throw new FormatException($"new thing {newId}: unknown state '{said}'");
                    if (!had) newThings[newId] = new NewThing(id, place, place, Quaternion.Identity, false);
                    if (id == 0) continue;
                    things.Add(new ReportedThing(id, ReportedThingState.Unsure, new Pose(had ? before.Home : place, Quaternion.Identity), 0f, 0f, Vector3.Zero, 0f, false,
                        0, 0, 0, 0));
                    continue;
                }

                string label = $"new thing {newId}";
                Vector3 first = place;
                var pose = new Pose(place, Quaternion.Identity);
                Placing? placing = null;
                if (entry.TryGetProperty("pose", out JsonElement move) && move.ValueKind != JsonValueKind.Null)
                {
                    // A reader that started after the move never heard the place before it: then it is this shape's, moved back.
                    first = had ? before.First : MovedBack(move, points, hull, label);
                    placing = Placed(entry, first, label, others);
                    pose = placing.Value.Pose;
                    place = pose.Position;
                }

                bool finishedBefore = had && before.Built;
                Vector3 home = finishedBefore ? before.Home : place;
                newThings[newId] = new NewThing(id, first, home, finishedBefore ? before.Turn : pose.Rotation, finishedBefore || file != null);
                if (id == 0) continue;
                int start = couldBe.Count;
                if (entry.TryGetProperty("could_be", out JsonElement names))
                {
                    foreach (JsonElement name in names.EnumerateArray()) couldBe.Add(Part(name.GetString() ?? "").Id);
                }

                news.Add(new LiveNewThing
                {
                    Id = id, Place = place, Home = home, Turn = pose.Rotation, Hull = hull.ToArray(), Points = points.ToArray(), Colours = Colours(entry, newId, points.Count),
                    CouldBe = couldBe.GetRange(start, couldBe.Count - start).ToArray(), BuiltFile = file, BuiltSha256 = sha,
                });
                if (file != null) finished.Add(news[^1]);

                things.Add(new ReportedThing(id, ReportedThingState.New, pose, placing?.ErrorMetres ?? 0f, placing?.ErrorRadians ?? 0f,
                    placing?.FreeAxis ?? Vector3.Zero, 0f, false, placing?.OtherStart ?? 0, placing?.OtherCount ?? 0, start, couldBe.Count - start));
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
                    if (!newThings.TryGetValue(n.GetInt32(), out var known))
                    {
                        unlisted++;
                        continue;
                    }

                    (id, home) = (known.Id, known.Home);
                    if (id == 0) continue;
                    if (entry.TryGetProperty("built", out JsonElement built) && built.ValueKind == JsonValueKind.Object)
                    {
                        finished.Add(new LiveNewThing { Id = id, Place = home, Home = home, Turn = known.Turn, BuiltFile = Get(built, "file").GetString(), BuiltSha256 = Get(built, "sha256").GetString() });
                    }

                    if (state == ReportedThingState.There || state == ReportedThingState.Moved) state = ReportedThingState.New;
                }
                else
                {
                    LiveScanPart part = Part(name);
                    id = part.Id;
                    home = part.Home;
                }

                bool placed = state == ReportedThingState.There || state == ReportedThingState.Moved || state == ReportedThingState.New;
                Placing at = placed ? Placed(entry, home, name, others) : new Placing(new Pose(home, Quaternion.Identity), 0f, 0f, Vector3.Zero, others.Count, 0);
                float seen = (float)Get(entry, "seen").GetDouble();
                bool moving = entry.TryGetProperty("moving", out JsonElement m) && m.GetBoolean();
                things.Add(new ReportedThing(id, state, at.Pose, at.ErrorMetres, at.ErrorRadians, at.FreeAxis, seen, moving,
                    at.OtherStart, at.OtherCount, 0, 0));
            }

            long arrived = Ticks(reportNs);
            long picture = Ticks(reportNs - (long)Math.Round(age * 1e6));
            _new = newThings;
            NextNewNumber = next;
            LeftOut = leftOut;
            Unlisted = unlisted;
            return new LiveReport(new SceneReport(number, picture, arrived, person), things.ToArray(), others.ToArray(), couldBe.ToArray(), news.ToArray(), finished.ToArray()) { Joints = Joints(root) };
        }

        private readonly record struct Placing(Pose Pose, float ErrorMetres, float ErrorRadians, Vector3 FreeAxis, int OtherStart, int OtherCount);

        /// <summary>An entry's pose of a thing whose home is there, its errors, and what the pictures leave open.</summary>
        private static Placing Placed(JsonElement entry, Vector3 home, string name, List<Pose> others)
        {
            int start = others.Count;
            Pose pose = Moved(Get(entry, "pose"), home, name);
            float errorMetres = (float)(Get(entry, "error_mm").GetDouble() / 1000.0);
            float errorRadians = (float)(Get(entry, "error_deg").GetDouble() * Math.PI / 180.0);
            if (entry.TryGetProperty("other_poses", out JsonElement list))
            {
                foreach (JsonElement other in list.EnumerateArray()) others.Add(Moved(other, home, name));
            }

            Vector3 freeAxis = Vector3.Zero;
            if (entry.TryGetProperty("free_axis", out JsonElement axis) && axis.ValueKind != JsonValueKind.Null)
            {
                Vector3 direction = Vector(Get(axis, "direction"));
                if (!(direction.Length() > 1e-6f)) throw new FormatException($"{name}: free_axis has no direction");
                freeAxis = Vector3.Normalize(Vector3.Transform(direction, Quaternion.Conjugate(pose.Rotation)));
            }

            return new Placing(pose, errorMetres, errorRadians, freeAxis, start, others.Count - start);
        }

        /// <summary>The place of a new thing before this move: the middle of its points in x and y and its hull's lowest point, both moved back.</summary>
        private static Vector3 MovedBack(JsonElement matrix, List<Vector3> points, List<Vector3> hull, string name)
        {
            Pose move = Moved(matrix, Vector3.Zero, name);
            Quaternion back = Quaternion.Conjugate(move.Rotation);
            Vector3 min = new Vector3(float.MaxValue), max = new Vector3(float.MinValue);
            float low = float.MaxValue;
            foreach (Vector3 v in points)
            {
                Vector3 p = Vector3.Transform(v - move.Position, back);
                (min, max) = (Vector3.Min(min, p), Vector3.Max(max, p));
            }

            foreach (Vector3 v in hull) low = Math.Min(low, Vector3.Transform(v - move.Position, back).Z);
            return new Vector3((min.X + max.X) / 2, (min.Y + max.Y) / 2, low);
        }

        private static JointSample[] Joints(JsonElement root)
        {
            if (!root.TryGetProperty("joints", out JsonElement list) || list.ValueKind == JsonValueKind.Null) return Array.Empty<JointSample>();
            var joints = new List<JointSample>();
            foreach (JsonElement joint in list.EnumerateArray())
            {
                if (joint.GetArrayLength() != 2) throw new FormatException("a joint is not a motor and its value");
                if (joint[1].ValueKind != JsonValueKind.Null) joints.Add(new JointSample(joint[0].GetByte(), (float)joint[1].GetDouble(), true));
            }

            return joints.ToArray();
        }

        private LiveScanPart Part(string name) =>
            _parts.TryGetValue(name, out LiveScanPart part) ? part : throw new FormatException($"the scan has no part '{name}'");

        private static JsonElement Get(JsonElement parent, string key) =>
            parent.TryGetProperty(key, out JsonElement value) ? value : throw new FormatException($"'{key}' is missing");

        private static byte[]? Colours(JsonElement entry, int newId, int points)
        {
            if (!entry.TryGetProperty("colours", out JsonElement list) || list.ValueKind == JsonValueKind.Null) return null;
            if (list.GetArrayLength() != points) throw new FormatException($"new thing {newId} has {points} points and {list.GetArrayLength()} colours");
            var colours = new byte[3 * points];
            int at = 0;
            foreach (JsonElement colour in list.EnumerateArray())
            {
                if (colour.GetArrayLength() != 3) throw new FormatException("a colour is not 3 numbers");
                foreach (JsonElement one in colour.EnumerateArray())
                {
                    if (!one.TryGetByte(out colours[at++])) throw new FormatException("a colour is not whole numbers from 0 to 255");
                }
            }

            return colours;
        }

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
