using System.Text;
using System.Text.Json;
using System.Text.RegularExpressions;
using Teleop.CameraHost.Femtod;

namespace Teleop.CameraHost.Tests.Femtod
{
    /// <summary>
    /// The tap header's test vectors (docs/femtod-protocol.md §3), pinned on both sides of the tap:
    /// <c>robot/femto/golden/femtod-tap-v1.json</c> beside the service's code, as <c>robot/isaac/golden/</c> and
    /// <c>robot/recon/golden/</c> hold the C# side's pins for their Python peers. This test checks three things against
    /// each other: the protocol document's hex lines, the golden file, and what <see cref="TapHeader"/> reads and writes.
    /// <c>just gen-femtod-tap-golden</c> rewrites the file after a deliberate change (which is a protocol change: the
    /// document's vectors must change in the same commit, or the first test fails).
    /// </summary>
    public sealed class FemtodTapGoldenTests
    {
        /// <summary>The two vectors, field by field, as the protocol states them.</summary>
        private static readonly (ushort Flags, ushort Width, ushort Height, uint Seq, long CaptureNs, int PayloadLen)[] Vectors =
        {
            (3, 1280, 720, 7, 123_456_789_012, 4),
            (0, 1280, 720, 4294967295, 0, 262_144),
        };

        [Fact]
        public void TheDocumentsVectorsAreWhatTapHeaderWrites_AndReadsBack()
        {
            string[] documented = DocumentVectors();
            Assert.Equal(Vectors.Length, documented.Length);
            for (int i = 0; i < Vectors.Length; i++)
            {
                var v = Vectors[i];
                var bytes = new byte[TapHeader.Size];
                new TapHeader(TapHeader.Size, v.Flags, v.Width, v.Height, v.Seq, v.CaptureNs, v.PayloadLen).Write(bytes);
                Assert.Equal(documented[i], Hex(bytes));

                Assert.Equal(TapHeaderError.None, TapHeader.TryRead(Convert.FromHexString(documented[i].Replace(" ", "")), out TapHeader h));
                Assert.Equal(TapHeader.Size, h.HeaderLength);
                Assert.Equal(v.Flags, h.Flags);
                Assert.Equal(v.Width, h.Width);
                Assert.Equal(v.Height, h.Height);
                Assert.Equal(v.Seq, h.Sequence);
                Assert.Equal(v.CaptureNs, h.CaptureNanoseconds);
                Assert.Equal(v.PayloadLen, h.PayloadLength);
                Assert.Equal(v.Flags == 3, h.IsMonotonic);
            }
        }

        [Fact]
        public void TheGoldenFile_IsWhatThisCodeWrites()
        {
            string expected = GoldenJson();
            string path = GoldenPath();
            if (Environment.GetEnvironmentVariable("TELEOP_WRITE_GOLDEN") == "1")
            {
                File.WriteAllText(path, expected, new UTF8Encoding(false));
            }

            Assert.True(File.Exists(path), $"{path} is missing: run `just gen-femtod-tap-golden`");
            Assert.Equal(expected, File.ReadAllText(path).Replace("\r\n", "\n"));
        }

        [Fact]
        public void TheGoldenFilesRejectsAreRejected()
        {
            using JsonDocument doc = JsonDocument.Parse(File.ReadAllText(GoldenPath()));
            int n = 0;
            foreach (JsonElement r in doc.RootElement.GetProperty("rejects").EnumerateArray())
            {
                byte[] bytes = Convert.FromHexString(r.GetProperty("hex").GetString()!);
                Assert.Equal(r.GetProperty("error").GetString(), TapHeader.TryRead(bytes, out _).ToString());
                n++;
            }

            Assert.Equal(5, n);
        }

        internal static string GoldenJson()
        {
            var vectors = new List<Dictionary<string, object>>();
            foreach (var v in Vectors)
            {
                var bytes = new byte[TapHeader.Size];
                new TapHeader(TapHeader.Size, v.Flags, v.Width, v.Height, v.Seq, v.CaptureNs, v.PayloadLen).Write(bytes);
                vectors.Add(new Dictionary<string, object>
                {
                    ["headerLen"] = TapHeader.Size, ["flags"] = (int)v.Flags, ["width"] = (int)v.Width, ["height"] = (int)v.Height,
                    ["seq"] = v.Seq, ["captureNs"] = v.CaptureNs, ["payloadLen"] = v.PayloadLen, ["hex"] = Convert.ToHexString(bytes).ToLowerInvariant(),
                });
            }

            // A 40-byte header (8 bytes of later fields, 0xEE) and its 4-byte payload: a reader skips the extra bytes.
            byte[] extended = FakeFemtod.Message(3, 1280, 720, 8, 123_490_000_000, new byte[] { 0xFF, 0xD8, 0xFF, 0xD9 }, extraHeader: 8);

            var rejects = new List<Dictionary<string, object>>();
            void Reject(string why, Action<byte[]> spoil)
            {
                byte[] b = new byte[TapHeader.Size];
                new TapHeader(TapHeader.Size, 3, 1280, 720, 7, 123_456_789_012, 4).Write(b);
                spoil(b);
                rejects.Add(new Dictionary<string, object>
                {
                    ["why"] = why, ["error"] = TapHeader.TryRead(b, out _).ToString(), ["hex"] = Convert.ToHexString(b).ToLowerInvariant(),
                });
            }

            Reject("magic FTP2", b => b[3] = (byte)'2');
            Reject("header_len 16", b => b[4] = 16);
            Reject("fourcc YUYV", b => Encoding.ASCII.GetBytes("YUYV").CopyTo(b, 28));
            Reject("payload_len 0", b => { b[24] = 0; });
            Reject("payload_len over 8 MiB", b => System.Buffers.Binary.BinaryPrimitives.WriteUInt32LittleEndian(b.AsSpan(24), TapHeader.MaxPayloadLength + 1));

            var golden = new Dictionary<string, object>
            {
                ["format"] = "femtod-tap-golden", ["version"] = 1, ["protocol"] = "docs/femtod-protocol.md section 3",
                ["headerBytes"] = TapHeader.Size, ["maxPayloadLen"] = TapHeader.MaxPayloadLength,
                ["vectors"] = vectors,
                ["extendedHeader"] = new Dictionary<string, object>
                {
                    ["headerLen"] = TapHeader.Size + 8, ["seq"] = 8u, ["captureNs"] = 123_490_000_000L, ["payloadHex"] = "ffd8ffd9",
                    ["messageHex"] = Convert.ToHexString(extended).ToLowerInvariant(),
                },
                ["rejects"] = rejects,
            };
            return JsonSerializer.Serialize(golden, new JsonSerializerOptions { WriteIndented = true }).Replace("\r\n", "\n") + "\n";
        }

        private static string Hex(byte[] bytes) => string.Join(" ", bytes.Select(b => b.ToString("x2")));

        /// <summary>The protocol document's 32-byte hex lines, in order.</summary>
        private static string[] DocumentVectors()
        {
            string doc = File.ReadAllText(Path.Combine(RepoRoot(), "docs", "femtod-protocol.md"));
            return Regex.Matches(doc, @"^(?:[0-9a-f]{2} ){31}[0-9a-f]{2}$", RegexOptions.Multiline).Select(m => m.Value).ToArray();
        }

        private static string GoldenPath()
        {
            string golden = Path.Combine(RepoRoot(), "robot", "femto", "golden");
            Directory.CreateDirectory(golden);
            return Path.Combine(golden, "femtod-tap-v1.json");
        }

        private static string RepoRoot()
        {
            for (DirectoryInfo? dir = new DirectoryInfo(AppContext.BaseDirectory); dir != null; dir = dir.Parent)
            {
                if (Directory.Exists(Path.Combine(dir.FullName, "core", "RobotProfiles")) && Directory.Exists(Path.Combine(dir.FullName, "robot")))
                {
                    return dir.FullName;
                }
            }

            throw new InvalidOperationException($"no repository root above {AppContext.BaseDirectory}");
        }
    }
}
