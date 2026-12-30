using System.Numerics;
using System.Text;
using System.Text.Json;
using Teleop.Core.Types;
using Teleop.RobotArm.Wire;
using Xunit;

namespace Teleop.RobotArm.Tests.Wire
{
    /// <summary>
    /// 0x98 (docs/recon-scan-delivery.md section 7): robot/recon/golden/last-look-v1.json has fixed messages with their bytes, and bytes that
    /// are refused. <c>just gen-last-look-golden</c> rewrites it after a deliberate change.
    /// </summary>
    public sealed class LastLookGoldenTests
    {
        [Fact]
        public void TheGoldenFile_IsWhatTheCodecWrites()
        {
            string expected = GoldenJson(), path = GoldenPath();
            if (Environment.GetEnvironmentVariable("TELEOP_WRITE_GOLDEN") == "1") File.WriteAllText(path, expected, new UTF8Encoding(false));
            Assert.True(File.Exists(path), $"{path} is missing: run `just gen-last-look-golden`");
            Assert.Equal(expected, File.ReadAllText(path).Replace("\r\n", "\n"));
        }

        [Fact]
        public void TheBytes_AreTheDocumentedOnes()
        {
            var output = new byte[JointDatagram.MaxBytes];
            Assert.True(LastLookCodec.TryEncode(LiveScanStage.Looking, true, 0x01020304, 0x0506, new[] { new LastLookThing(3, true, false), new LastLookThing(200, false, true) }, output, out int n));
            Assert.Equal(new byte[] { 0x98, 1, 1, 1, 4, 3, 2, 1, 6, 5, 0, 0, 2, 0, 3, 1, 200, 2 }, output.AsSpan(0, n).ToArray());
        }

        [Fact]
        public void AFullTable_FitsOneDatagram_AndComesBack()
        {
            var things = new LastLookThing[LastLookCodec.MaxThings];
            for (int i = 0; i < things.Length; i++) things[i] = new LastLookThing((byte)(i * 4), i % 2 == 0, i % 3 == 0);
            var output = new byte[JointDatagram.MaxBytes];
            Assert.True(LastLookCodec.TryEncode(LiveScanStage.Stopped, false, uint.MaxValue, uint.MaxValue, things, output, out int n));
            var back = new LastLookThing[LastLookCodec.MaxThings];
            Assert.True(LastLookCodec.TryDecode(output.AsSpan(0, n), out LiveScanStage stage, out bool person, out uint number, out uint age, back, out int count));
            Assert.Equal((LiveScanStage.Stopped, false, uint.MaxValue, uint.MaxValue, things.Length), (stage, person, number, age, count));
            Assert.Equal(things, back);
            Assert.False(LastLookCodec.TryDecode(output.AsSpan(0, n), out _, out _, out _, out _, new LastLookThing[1], out _));
            Assert.False(LastLookCodec.TryEncode(LiveScanStage.Looking, false, 1, 1, new LastLookThing[65], output, out _));
            Assert.False(LastLookCodec.TryEncode((LiveScanStage)3, false, 1, 1, default, output, out _));
            Assert.False(LastLookCodec.TryEncode(LiveScanStage.Looking, false, 1, 1, default, new byte[13], out _));
        }

        /// <summary>An app from before this message hands it to these, one after the other, and lets it go when none takes it.</summary>
        [Fact]
        public void TheOlderDecoders_DoNotTakeIt()
        {
            var output = new byte[JointDatagram.MaxBytes];
            Assert.True(LastLookCodec.TryEncode(LiveScanStage.Looking, false, 1, 1, new LastLookThing[LastLookCodec.MaxThings], output, out int n));
            ReadOnlySpan<byte> message = output.AsSpan(0, n);
            Assert.False(JointStateCodec.TryDecode(message, out _, out _, out _, out _, out _, out _, new JointSample[JointStateCodec.MaxJointsPerMessage], out _));
            Assert.False(WorldCorrectionCodec.TryDecode(message, out _, new WorldCorrection[WorldCorrectionCodec.MaxThings], out _));
            Assert.False(ExtraPartsCodec.TryDecode(message, out _, new ExtraPart[ExtraPartsCodec.MaxParts], out _));
        }

        [Fact]
        public void TheMarksBytes_AreTheDocumentedOnes_AndComeBack()
        {
            var output = new byte[JointDatagram.MaxBytes];
            Assert.True(LastLookMarksCodec.TryEncode(0x01020304, new[] { new LastLookMark(3, new Pose(new Vector3(1, 2, -2), new Quaternion(0, 0, 0, 1))) }, output, out int n));
            Assert.Equal(new byte[] { 0x98, 2, 4, 3, 2, 1, 1, 3, 0, 0, 0x80, 0x3f, 0, 0, 0, 0x40, 0, 0, 0, 0xc0, 0, 0, 0x80, 0x3f, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 },
                output.AsSpan(0, n).ToArray());

            var marks = Enumerable.Range(1, 8).Select(i => new LastLookMark((byte)i, new Pose(new Vector3(i, 0.5f, -i), new Quaternion(0.1f * i, 0.2f, 0.3f, 0.4f)))).ToArray();
            var back = new LastLookMark[LastLookMarksCodec.MaxMarks];
            LastLookMarksCodec.TryEncode(9, marks, output, out n);
            LastLookMarksCodec.TryDecode(output.AsSpan(0, n), out uint number, back, out int count);
            long before = GC.GetAllocatedBytesForCurrentThread();
            LastLookMarksCodec.TryEncode(9, marks, output, out n);
            LastLookMarksCodec.TryDecode(output.AsSpan(0, n), out number, back, out count);
            Assert.Equal(before, GC.GetAllocatedBytesForCurrentThread());
            Assert.Equal((9u, 8), (number, count));
            Assert.Equal(marks.Select(m => (m.Id, m.Real.Position, m.Real.Rotation)), back.Select(m => (m.Id, m.Real.Position, m.Real.Rotation)));
            Assert.False(LastLookMarksCodec.TryEncode(9, new LastLookMark[9], output, out _));
        }

        [Fact]
        public void Allocates_Nothing()
        {
            var things = new LastLookThing[8];
            var output = new byte[JointDatagram.MaxBytes];
            LastLookCodec.TryEncode(LiveScanStage.Looking, true, 1, 1, things, output, out int n);
            LastLookCodec.TryDecode(output.AsSpan(0, n), out _, out _, out _, out _, things, out _);
            long before = GC.GetAllocatedBytesForCurrentThread();
            for (uint i = 0; i < 1000; i++)
            {
                LastLookCodec.TryEncode(LiveScanStage.Looking, true, i, i, things, output, out n);
                LastLookCodec.TryDecode(output.AsSpan(0, n), out _, out _, out _, out _, things, out _);
            }

            Assert.Equal(before, GC.GetAllocatedBytesForCurrentThread());
        }

        private static string GoldenJson()
        {
            var buf = new byte[JointDatagram.MaxBytes];
            var messages = new List<Dictionary<string, object>>();
            byte[] Message(LiveScanStage stage, bool person, uint number, uint age, params LastLookThing[] things)
            {
                Assert.True(LastLookCodec.TryEncode(stage, person, number, age, things, buf, out int n));
                byte[] bytes = buf.AsSpan(0, n).ToArray();
                messages.Add(new Dictionary<string, object>
                {
                    ["stage"] = stage.ToString(), ["person"] = person, ["sequence"] = number, ["age_ms"] = age,
                    ["things"] = things.Select(t => new Dictionary<string, object> { ["id"] = (int)t.Id, ["known"] = t.Known, ["moved_in_practice"] = t.MovedInPractice }).ToArray(),
                    ["hex"] = Convert.ToHexString(bytes).ToLowerInvariant(),
                });
                return bytes;
            }

            Message(LiveScanStage.Starting, false, 1, 0);
            byte[] two = Message(LiveScanStage.Looking, true, 70_000, 412, new LastLookThing(2, true, false), new LastLookThing(3, false, false),
                new LastLookThing(4, false, true), new LastLookThing(200, true, true));
            Message(LiveScanStage.Stopped, false, uint.MaxValue, 65_536, new LastLookThing(2, true, false));

            byte[] With(int index, byte value)
            {
                byte[] copy = (byte[])two.Clone();
                copy[index] = value;
                return copy;
            }

            var rejects = new List<(string Why, byte[] Bytes)>
            {
                ("another tag", With(0, 0x94)), ("version 2", With(1, 2)), ("a stage there isn't", With(2, 3)), ("count says 5, four follow", With(12, 5)),
                ("one byte short", two[..^1]), ("one byte long", two.Append((byte)0).ToArray()), ("half a header", two[..7]),
            };
            foreach ((string why, byte[] bytes) in rejects)
            {
                Assert.False(LastLookCodec.TryDecode(bytes, out _, out _, out _, out _, new LastLookThing[LastLookCodec.MaxThings], out _), why);
            }

            // Version 2: the marks. Version 1's decoder refuses each, and version 2's each of version 1's messages.
            var marked = new List<Dictionary<string, object>>();
            byte[] Marks(uint number, params LastLookMark[] marks)
            {
                Assert.True(LastLookMarksCodec.TryEncode(number, marks, buf, out int n));
                byte[] bytes = buf.AsSpan(0, n).ToArray();
                Assert.False(LastLookCodec.TryDecode(bytes, out _, out _, out _, out _, new LastLookThing[LastLookCodec.MaxThings], out _));
                marked.Add(new Dictionary<string, object>
                {
                    ["sequence"] = number,
                    ["marks"] = marks.Select(m => new Dictionary<string, object>
                    {
                        ["id"] = (int)m.Id, ["position"] = new[] { m.Real.Position.X, m.Real.Position.Y, m.Real.Position.Z },
                        ["rotation_wxyz"] = new[] { m.Real.Rotation.W, m.Real.Rotation.X, m.Real.Rotation.Y, m.Real.Rotation.Z },
                    }).ToArray(),
                    ["hex"] = Convert.ToHexString(bytes).ToLowerInvariant(),
                });
                return bytes;
            }

            Marks(1);
            byte[] twoMarks = Marks(70_000, new LastLookMark(3, new Pose(new Vector3(0.25f, -0.125f, 0.0625f), new Quaternion(0.5f, -0.5f, 0.5f, 0.5f))),
                new LastLookMark(200, new Pose(new Vector3(-0.5f, 0f, 1f), Quaternion.Identity)));
            byte[] nan = (byte[])twoMarks.Clone();
            Array.Fill(nan, (byte)0xff, LastLookMarksCodec.HeaderBytes + 1, 4);
            byte[] nine = new byte[LastLookMarksCodec.HeaderBytes + 9 * LastLookMarksCodec.EntryBytes];
            (nine[0], nine[1], nine[6]) = (LastLookCodec.Tag, 2, 9);
            var marksRejects = new List<(string Why, byte[] Bytes)>
            {
                ("version 1", two), ("one byte short", twoMarks[..^1]), ("one byte long", twoMarks.Append((byte)0).ToArray()), ("nine marks", nine),
                ("a place that is no number", nan), ("half a header", twoMarks[..5]),
            };
            foreach ((string why, byte[] bytes) in marksRejects)
            {
                Assert.False(LastLookMarksCodec.TryDecode(bytes, out _, new LastLookMark[16], out _), why);
            }

            return JsonSerializer.Serialize(new Dictionary<string, object>
            {
                ["version"] = 1,
                ["about"] = "0x98, how old the last look at the real table is and which things' real place is known (docs/recon-scan-delivery.md section 7; " +
                    "core/Teleop.RobotArm/Wire LastLookCodec): fixed messages and their bytes, and bytes that are refused. Written by LastLookGoldenTests (just gen-last-look-golden).",
                ["messages"] = messages,
                ["rejects"] = rejects.Select(r => new Dictionary<string, object> { ["why"] = r.Why, ["hex"] = Convert.ToHexString(r.Bytes).ToLowerInvariant() }).ToArray(),
                ["about_marks"] = "The second message of 0x98, version 2 (LastLookMarksCodec): the things that are far from their real ones, and where those are.",
                ["marks_messages"] = marked,
                ["marks_rejects"] = marksRejects.Select(r => new Dictionary<string, object> { ["why"] = r.Why, ["hex"] = Convert.ToHexString(r.Bytes).ToLowerInvariant() }).ToArray(),
            }, new JsonSerializerOptions { WriteIndented = true }).Replace("\r\n", "\n") + "\n";
        }

        private static string GoldenPath()
        {
            for (DirectoryInfo? dir = new DirectoryInfo(AppContext.BaseDirectory); dir != null; dir = dir.Parent)
            {
                string candidate = Path.Combine(dir.FullName, "robot", "recon", "golden");
                if (Directory.Exists(candidate) && Directory.Exists(Path.Combine(dir.FullName, "core"))) return Path.Combine(candidate, "last-look-v1.json");
            }

            throw new DirectoryNotFoundException("could not find robot/recon/golden from the test's output folder");
        }
    }
}
