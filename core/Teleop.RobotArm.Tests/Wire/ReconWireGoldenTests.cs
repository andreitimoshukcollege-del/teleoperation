using System.Text;
using System.Text.Json;
using Teleop.Core.Types;
using Teleop.RobotArm.Wire;

namespace Teleop.RobotArm.Tests.Wire
{
    /// <summary>
    /// robot/recon/golden/recon-wire-v1.json: the PC side's messages on the scan port and the joint observer port
    /// (docs/recon-scan-delivery.md sections 4 and 5), with their exact bytes, and bytes both ends refuse.
    /// robot/recon/teleop_recon/robot_link.py's tests read the same file, so the Python copy cannot drift while both
    /// suites stay green. <c>just gen-recon-wire-golden</c> rewrites it after a deliberate change.
    /// </summary>
    public sealed class ReconWireGoldenTests
    {
        [Fact]
        public void TheReconWireGoldenFile_IsWhatTheseCodecsWrite()
        {
            string expected = GoldenJson();
            string path = GoldenPath();
            if (Environment.GetEnvironmentVariable("TELEOP_WRITE_GOLDEN") == "1") File.WriteAllText(path, expected, new UTF8Encoding(false));
            Assert.True(File.Exists(path), $"{path} is missing: run `just gen-recon-wire-golden`");
            Assert.Equal(expected, File.ReadAllText(path).Replace("\r\n", "\n"));
        }

        /// <summary>The scan the chunk examples cut: 2500 bytes, byte i = (i * 7 + 3) mod 256.</summary>
        internal static byte[] Scan()
        {
            var b = new byte[2500];
            for (int i = 0; i < b.Length; i++) b[i] = (byte)((i * 7 + 3) & 0xFF);
            return b;
        }

        internal static string GoldenJson()
        {
            var buf = new byte[Math.Max(JointDatagram.MaxBytes, ReconChunkCodec.MaxDatagramBytes)];
            string Hex(int n) => Convert.ToHexString(buf, 0, n).ToLowerInvariant();
            var messages = new List<Dictionary<string, object>>();
            const ulong Key = 0x0123456789ABCDEFUL;

            Assert.True(ReconChunkCodec.TryEncodeFetch(Key, 32, 64, buf, out int n));
            messages.Add(new Dictionary<string, object> { ["kind"] = "fetch", ["key"] = Key.ToString(), ["first"] = 32, ["count"] = 64, ["hex"] = Hex(n) });

            byte[] scan = Scan();
            foreach (int index in new[] { 0, 2 })
            {
                Assert.True(ReconChunkCodec.TryEncodeChunk(Key, scan, index, buf, out n));
                messages.Add(new Dictionary<string, object>
                {
                    ["kind"] = "chunk", ["key"] = Key.ToString(), ["index"] = index, ["total_size"] = scan.Length,
                    ["payload_length"] = ReconChunkCodec.ChunkLength(scan.Length, index), ["hex"] = Hex(n),
                });
            }

            Assert.True(ReconChunkCodec.TryEncodeGone(Key, buf, out n));
            messages.Add(new Dictionary<string, object> { ["kind"] = "gone", ["key"] = Key.ToString(), ["hex"] = Hex(n) });

            foreach ((int rate, long ticks) in new[] { (10, 123_456_789L), (2, -5L) })
            {
                Assert.True(JointObserverCodec.TryEncodeObserve(rate, ticks, 10_000_000L, buf, out n));
                messages.Add(new Dictionary<string, object>
                {
                    ["kind"] = "observe", ["rate_hz"] = rate, ["observer_ticks"] = ticks, ["observer_tps"] = 10_000_000L, ["hex"] = Hex(n),
                });
            }

            foreach (ObserverRefusal why in new[] { ObserverRefusal.UnknownVersion, ObserverRefusal.Displaced })
            {
                Assert.True(JointObserverCodec.TryEncodeRefuse(why, buf, out n));
                messages.Add(new Dictionary<string, object> { ["kind"] = "refuse", ["host_version"] = 1, ["reason"] = (int)why, ["hex"] = Hex(n) });
            }

            var joints = new[]
            {
                new JointSample(1, -0.0293f, true), new JointSample(2, 1.5625f, true), new JointSample(3, -1.40625f, true),
                new JointSample(4, -1.8975f, true), new JointSample(5, 0.09375f, false), new JointSample(10, 0.75f, true),
            };
            Assert.True(JointStateCodec.TryEncode(41u, 9_000_000L, 8_950_000L, 123_456_789L, 8_990_000L, 1_000_000_000L, joints, buf, out n));
            messages.Add(new Dictionary<string, object>
            {
                ["kind"] = "frame", ["sequence"] = 41, ["robot_send_ticks"] = 9_000_000L, ["sensed_ticks"] = 8_950_000L,
                ["echo_observer_ticks"] = 123_456_789L, ["echo_recv_ticks"] = 8_990_000L, ["tps"] = 1_000_000_000L,
                ["joints"] = joints.Select(j => new object[] { (int)j.MotorId, j.Value, j.Sensed }).ToArray(),
                ["hex"] = Hex(n),
            });

            // Bytes each end refuses, with the decoder that refuses them; asserted here and in Python.
            Assert.True(ReconChunkCodec.TryEncodeChunk(Key, scan, 2, buf, out n));
            byte[] chunk = buf.Take(n).ToArray();
            Assert.True(ReconChunkCodec.TryEncodeGone(Key, buf, out n));
            byte[] gone = buf.Take(n).ToArray();
            Assert.True(JointStateCodec.TryEncode(1u, 1L, 1L, 1L, 1L, 1_000L, joints, buf, out n));
            byte[] frame = buf.Take(n).ToArray();
            var rejects = new List<(string Decoder, string Why, byte[] Bytes)>
            {
                ("chunk", "version 2", With(chunk, 1, 2)),
                ("chunk", "the gone tag", With(chunk, 0, ReconChunkCodec.GoneTag)),
                ("chunk", "payload length not the last chunk's", With(chunk, 2, 0x10)),
                ("chunk", "index past the scan", With(chunk, 4, 3)),
                ("chunk", "one byte short", chunk.Take(chunk.Length - 1).ToArray()),
                ("gone", "version 2", With(gone, 1, 2)),
                ("gone", "one byte long", gone.Concat(new byte[] { 0 }).ToArray()),
                ("refuse", "the observe tag", new byte[] { JointObserverCodec.ObserveTag, 1, 1, 0 }),
                ("refuse", "three bytes", new byte[] { JointObserverCodec.RefuseTag, 1, 1 }),
                ("frame", "version 2", With(frame, 0, 2)),
                ("frame", "ticks per second 0", ZeroTps(frame)),
                ("frame", "count says 7, six follow", With(frame, 45, 7)),
            };
            var jointBuffer = new JointSample[JointStateCodec.MaxJointsPerMessage];
            foreach (var (decoder, why, bytes) in rejects)
            {
                bool accepted = decoder switch
                {
                    "chunk" => ReconChunkCodec.TryDecodeChunk(bytes, out _, out _, out _, out _),
                    "gone" => ReconChunkCodec.TryDecodeGone(bytes, out _),
                    "refuse" => JointObserverCodec.TryDecodeRefuse(bytes, out _, out _),
                    _ => JointStateCodec.TryDecode(bytes, out _, out _, out _, out _, out _, out _, jointBuffer, out _),
                };
                Assert.False(accepted, $"{decoder} accepted {why}");
            }

            var golden = new Dictionary<string, object>
            {
                ["version"] = 1,
                ["about"] = "The scan port's and the joint observer port's messages (docs/recon-scan-delivery.md sections 4 and 5; " +
                    "core/Teleop.RobotArm/Wire ReconChunkCodec, JointObserverCodec, JointStateCodec; robot/recon/teleop_recon/robot_link.py): " +
                    "fixed messages and their bytes, and bytes both ends refuse. The chunks cut a 2500-byte scan whose byte i is (i * 7 + 3) mod 256. " +
                    "Written by ReconWireGoldenTests (just gen-recon-wire-golden).",
                ["messages"] = messages,
                ["rejects"] = rejects.Select(r => new Dictionary<string, object>
                {
                    ["decoder"] = r.Decoder, ["why"] = r.Why, ["hex"] = Convert.ToHexString(r.Bytes).ToLowerInvariant(),
                }).ToArray(),
            };
            return JsonSerializer.Serialize(golden, new JsonSerializerOptions { WriteIndented = true }).Replace("\r\n", "\n") + "\n";
        }

        private static byte[] With(byte[] source, int index, byte value)
        {
            byte[] copy = (byte[])source.Clone();
            copy[index] = value;
            return copy;
        }

        private static byte[] ZeroTps(byte[] frame)
        {
            byte[] copy = (byte[])frame.Clone();
            Array.Clear(copy, 37, 8);
            return copy;
        }

        private static string GoldenPath()
        {
            for (DirectoryInfo? dir = new DirectoryInfo(AppContext.BaseDirectory); dir != null; dir = dir.Parent)
            {
                string candidate = Path.Combine(dir.FullName, "robot", "recon", "golden");
                if (Directory.Exists(candidate) && Directory.Exists(Path.Combine(dir.FullName, "core")))
                {
                    return Path.Combine(candidate, "recon-wire-v1.json");
                }
            }

            throw new DirectoryNotFoundException("could not find robot/recon/golden from the test's output folder");
        }
    }
}
