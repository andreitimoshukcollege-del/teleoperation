using System.Buffers.Binary;
using System.Text.Json;
using Teleop.Core.Reconstruction;

namespace Teleop.Core.Tests.Reconstruction
{
    /// <summary>
    /// The scan decoder against robot/recon/golden/scan-v1.tscan and its expected decoding scan-v1.json, both written by
    /// robot/recon/teleop_recon/scan_file.py (`just gen-recon-scan-golden`). The Python tests check the writer makes those
    /// same bytes, so the writer and this decoder cannot drift apart while both suites stay green.
    /// </summary>
    public sealed class ReconScanDecoderTests
    {
        private static readonly string Dir = Path.Combine(AppContext.BaseDirectory, "testdata", "recon");

        private static byte[] Golden() => File.ReadAllBytes(Path.Combine(Dir, "scan-v1.tscan"));

        private static JsonElement Expected() =>
            JsonDocument.Parse(File.ReadAllText(Path.Combine(Dir, "scan-v1.json"))).RootElement;

        [Fact]
        public void TheGoldenScan_DecodesToExactlyWhatItsJsonSays()
        {
            byte[] bytes = Golden();
            JsonElement e = Expected();
            ReconScan scan = ReconScanDecoder.Decode(bytes);

            Assert.Equal(e.GetProperty("total_bytes").GetInt32(), bytes.Length);
            Assert.Equal(e.GetProperty("version").GetInt32(), scan.Version);
            Assert.Equal(e.GetProperty("built_utc_ms").GetInt64(), scan.BuiltUtcUnixMs);
            Assert.Equal(e.GetProperty("captured_utc_ms").GetInt64(), scan.CapturedUtcUnixMs);
            Assert.Equal(e.GetProperty("scan_id").GetString(), scan.ScanId);
            Assert.Equal(e.GetProperty("frame").GetString(), scan.Frame);
            Assert.Equal(e.GetProperty("environment").GetString(), scan.Environment);
            Assert.Equal(e.GetProperty("manifest_json").GetString(), scan.ManifestJson);

            JsonElement[] joints = e.GetProperty("joints").EnumerateArray().ToArray();
            Assert.Equal(joints.Length, scan.Joints.Count);
            for (int i = 0; i < joints.Length; i++)
            {
                ReconScanJoint j = scan.Joints[i];
                Assert.Equal(joints[i].GetProperty("motor_id").GetInt32(), j.MotorId);
                Assert.Equal(joints[i].GetProperty("role").GetString(), j.Role);
                Assert.Equal((float)joints[i].GetProperty("offset_deg").GetDouble(), j.OffsetDegrees);
                Assert.Equal((float)joints[i].GetProperty("profile_zero_deg").GetDouble(), j.ProfileZeroDegrees);
            }

            JsonElement[] parts = e.GetProperty("parts").EnumerateArray().ToArray();
            Assert.Equal(parts.Length, scan.Parts.Count);
            for (int i = 0; i < parts.Length; i++)
            {
                JsonElement x = parts[i];
                ReconScanPart p = scan.Parts[i];
                Assert.Equal(x.GetProperty("name").GetString(), p.Name);
                Assert.Equal(x.GetProperty("label").GetString(), p.Label);
                Assert.Equal(x.GetProperty("tag").GetString(), p.Tag.ToString().ToLowerInvariant());
                Assert.Equal(x.GetProperty("optional").GetBoolean(), p.Optional);
                Assert.Equal(x.GetProperty("unlit").GetBoolean(), p.Unlit);
                Assert.Equal(x.GetProperty("max_mip_levels").GetInt32(), p.MaxMipLevels);
                Assert.Equal(x.GetProperty("vertex_count").GetInt32(), p.VertexCount);
                Assert.Equal(x.GetProperty("index_count").GetInt32(), p.IndexCount);
                Assert.Equal(Floats(x.GetProperty("bbox_min")), new[] { p.BoundsMin.X, p.BoundsMin.Y, p.BoundsMin.Z });
                Assert.Equal(Floats(x.GetProperty("bbox_max")), new[] { p.BoundsMax.X, p.BoundsMax.Y, p.BoundsMax.Z });
                JsonElement share = x.GetProperty("texel_completed_share");
                if (share.ValueKind == JsonValueKind.Null)
                {
                    Assert.True(float.IsNaN(p.TexelCompletedShare));
                }
                else
                {
                    Assert.Equal((float)share.GetDouble(), p.TexelCompletedShare);
                }

                Assert.Equal(Floats(x.GetProperty("positions")), p.Positions);
                Assert.Equal(Floats(x.GetProperty("normals")), p.Normals);
                Assert.Equal(Floats(x.GetProperty("uvs")), p.Uvs);
                Assert.Equal(x.GetProperty("indices").EnumerateArray().Select(v => v.GetInt32()).ToArray(), p.Indices);
                JsonElement classes = x.GetProperty("classes");
                if (classes.ValueKind == JsonValueKind.Null)
                {
                    Assert.Null(p.Classes);
                }
                else
                {
                    Assert.Equal(classes.EnumerateArray().Select(v => (byte)v.GetInt32()).ToArray(), p.Classes);
                }

                Assert.Equal(x.GetProperty("texture_png_hex").GetString(), Hex(p.TexturePng));
                Assert.Equal(x.GetProperty("class_texture_png_hex").GetString(), Hex(p.ClassTexturePng));
            }
        }

        /// <summary>Physics blocks (docs/recon-scan-format.md) stand in the manifest alone: the same decoder reads such a file, and hands
        /// the blocks on as text.</summary>
        [Fact]
        public void AScanWithPhysicsBlocks_Decodes_AndKeepsThemInTheManifest()
        {
            ReconScan scan = ReconScanDecoder.Decode(File.ReadAllBytes(Path.Combine(Dir, "scan-physics.tscan")));

            Assert.Equal(1, scan.Version);
            Assert.Equal(new[] { "support", "crate", "crane", "ring", "post" }, scan.Parts.Select(p => p.Name).ToArray());
            JsonElement manifest = JsonDocument.Parse(scan.ManifestJson).RootElement;
            Assert.Equal(1, manifest.GetProperty("physics").GetProperty("version").GetInt32());
            Assert.Equal(3, manifest.GetProperty("physics").GetProperty("table").GetProperty("normal").GetArrayLength());
            JsonElement parts = manifest.GetProperty("part_meta");
            foreach (string name in new[] { "crate", "crane", "ring" })
            {
                JsonElement physics = parts.GetProperty(name).GetProperty("physics");
                Assert.True(physics.GetProperty("movable").GetBoolean());
                Assert.InRange(physics.GetProperty("mass_kg").GetDouble(), 0.01, 1.0);
                Assert.InRange(physics.GetProperty("pieces").GetArrayLength(), 1, 32);
            }
            Assert.False(parts.GetProperty("post").GetProperty("physics").GetProperty("movable").GetBoolean());
            Assert.False(parts.GetProperty("support").TryGetProperty("physics", out _));
        }

        [Fact]
        public void TheGoldenScan_UsesEveryField()
        {
            ReconScan scan = ReconScanDecoder.Decode(Golden());
            ReconScanPart box = scan.Parts[0];
            ReconScanPart floor = scan.Parts[1];
            Assert.Equal(ReconScanTag.Mixed, box.Tag);
            Assert.NotNull(box.Classes);
            Assert.NotNull(box.ClassTexturePng);
            Assert.Equal((4, 2), ReconScanDecoder.PngSize(box.TexturePng, "box"));
            Assert.Equal(ReconScanTag.Completed, floor.Tag);
            Assert.True(floor.Optional && floor.Unlit);
            Assert.Null(floor.Classes);
            Assert.Null(floor.ClassTexturePng);
            Assert.Equal(1, floor.MaxMipLevels);
            Assert.Contains("é", floor.Label);
            Assert.Equal(2, scan.Joints.Count);
            Assert.Equal(-36.953f - -7.174f, scan.JointForMotor(2)!.EffectiveZeroDegrees, 3);
            Assert.Null(scan.JointForMotor(99));
        }

        [Fact]
        public void TheBoxWindsCounterClockwise_SeenFromOutside()
        {
            ReconScanPart box = ReconScanDecoder.Decode(Golden()).Parts[0];
            float[] p = box.Positions;
            float[] n = box.Normals;
            for (int t = 0; t < box.IndexCount; t += 3)
            {
                int a = box.Indices[t], b = box.Indices[t + 1], c = box.Indices[t + 2];
                var ab = new System.Numerics.Vector3(p[3 * b] - p[3 * a], p[3 * b + 1] - p[3 * a + 1], p[3 * b + 2] - p[3 * a + 2]);
                var ac = new System.Numerics.Vector3(p[3 * c] - p[3 * a], p[3 * c + 1] - p[3 * a + 1], p[3 * c + 2] - p[3 * a + 2]);
                var normal = new System.Numerics.Vector3(n[3 * a], n[3 * a + 1], n[3 * a + 2]);
                Assert.True(System.Numerics.Vector3.Dot(System.Numerics.Vector3.Cross(ab, ac), normal) > 0f, $"triangle {t / 3}");
            }
        }

        [Fact]
        public void DecodingTwice_GivesIdenticalResults()
        {
            byte[] bytes = Golden();
            ReconScan a = ReconScanDecoder.Decode(bytes);
            ReconScan b = ReconScanDecoder.Decode(bytes);
            for (int i = 0; i < a.Parts.Count; i++)
            {
                Assert.Equal(a.Parts[i].Positions, b.Parts[i].Positions);
                Assert.Equal(a.Parts[i].Indices, b.Parts[i].Indices);
            }
        }

        [Theory]
        [InlineData("truncated")]
        [InlineData("header-only")]
        [InlineData("magic")]
        [InlineData("version")]
        [InlineData("flags")]
        [InlineData("total")]
        [InlineData("parts-zero")]
        [InlineData("manifest-outside")]
        [InlineData("index-out-of-range")]
        [InlineData("nan-position")]
        [InlineData("bad-tag")]
        [InlineData("bad-png")]
        [InlineData("captured-after-built")]
        [InlineData("captured-zero")]
        [InlineData("built-negative")]
        public void ABrokenFile_IsRefusedWhole(string damage)
        {
            byte[] d = Golden();
            switch (damage)
            {
                case "truncated":
                    d = d.AsSpan(0, d.Length - 1).ToArray();
                    break;
                case "header-only":
                    d = d.AsSpan(0, 20).ToArray();
                    break;
                case "magic":
                    d[3] = (byte)'X';
                    break;
                case "version":
                    BinaryPrimitives.WriteUInt16LittleEndian(d.AsSpan(4), 2);
                    break;
                case "flags":
                    BinaryPrimitives.WriteUInt16LittleEndian(d.AsSpan(6), 1);
                    break;
                case "total":
                    BinaryPrimitives.WriteUInt32LittleEndian(d.AsSpan(8), (uint)d.Length + 16);
                    break;
                case "parts-zero":
                    BinaryPrimitives.WriteUInt32LittleEndian(d.AsSpan(12), 0);
                    break;
                case "manifest-outside":
                    BinaryPrimitives.WriteUInt32LittleEndian(d.AsSpan(20), (uint)d.Length - 2);
                    break;
                case "index-out-of-range":
                    {
                        (int record, _) = PartRecord(d, 1);
                        uint gOff = BinaryPrimitives.ReadUInt32LittleEndian(d.AsSpan(record + 40));
                        uint gLen = BinaryPrimitives.ReadUInt32LittleEndian(d.AsSpan(record + 44));
                        BinaryPrimitives.WriteUInt32LittleEndian(d.AsSpan((int)(gOff + gLen - 4)), 4);
                        break;
                    }
                case "nan-position":
                    {
                        (int record, _) = PartRecord(d, 0);
                        uint gOff = BinaryPrimitives.ReadUInt32LittleEndian(d.AsSpan(record + 40));
                        BinaryPrimitives.WriteInt32LittleEndian(d.AsSpan((int)gOff + 4), BitConverter.SingleToInt32Bits(float.NaN));
                        break;
                    }
                case "bad-tag":
                    {
                        (int record, _) = PartRecord(d, 0);
                        d[record] = 3;
                        break;
                    }
                case "bad-png":
                    {
                        (int record, _) = PartRecord(d, 0);
                        uint tOff = BinaryPrimitives.ReadUInt32LittleEndian(d.AsSpan(record + 48));
                        d[tOff + 1] = (byte)'X';
                        break;
                    }
                case "captured-after-built":
                    {
                        long built = BinaryPrimitives.ReadInt64LittleEndian(d.AsSpan(32));
                        BinaryPrimitives.WriteInt64LittleEndian(d.AsSpan(40), built + ReconScanDecoder.ClockSkewMs + 1);
                        break;
                    }
                case "captured-zero":
                    BinaryPrimitives.WriteInt64LittleEndian(d.AsSpan(40), 0);
                    break;
                case "built-negative":
                    BinaryPrimitives.WriteInt64LittleEndian(d.AsSpan(32), -1);
                    break;
            }

            Assert.Throws<ReconScanFormatException>(() => ReconScanDecoder.Decode(d));
        }

        [Fact]
        public void ACaptureWithinTheClockAllowance_AfterTheBuild_IsTaken()
        {
            byte[] d = Golden();
            long built = BinaryPrimitives.ReadInt64LittleEndian(d.AsSpan(32));
            BinaryPrimitives.WriteInt64LittleEndian(d.AsSpan(40), built + ReconScanDecoder.ClockSkewMs);
            Assert.Equal(built + ReconScanDecoder.ClockSkewMs, ReconScanDecoder.Decode(d).CapturedUtcUnixMs);
        }

        [Fact]
        public void TheJointCheck_WarnsAboveHalfADegree()
        {
            ReconScan scan = ReconScanDecoder.Decode(Golden());
            // The golden: base_yaw offset 2.354 (profile zero 0), proximal offset -7.174 (profile zero -36.953).
            ReconScanJointCheck agrees = ReconScanJointCheck.Compare(scan, new[] { 1, 2, 3 }, new[] { -2.354f, -29.779f, 0f });
            Assert.False(agrees.ShouldWarn);
            Assert.Equal(0, agrees.JointsOver);

            // The app today: base yaw zero 0, proximal -36.95 -> the scan's offsets are not applied.
            ReconScanJointCheck stale = ReconScanJointCheck.Compare(scan, new[] { 1, 2, 3 }, new[] { 0f, -36.953f, 0f });
            Assert.True(stale.ShouldWarn);
            Assert.Equal(2, stale.JointsOver);
            Assert.Equal(2, stale.WorstMotorId);
            Assert.Equal("proximal", stale.WorstRole);
            Assert.Equal(7.174f, stale.WorstDifferenceDegrees, 3);

            ReconScanJointCheck justInside = ReconScanJointCheck.Compare(scan, new[] { 1, 2 }, new[] { -2.354f + 0.49f, -29.779f - 0.49f });
            Assert.False(justInside.ShouldWarn);

            ReconScanJointCheck missing = ReconScanJointCheck.Compare(scan, new[] { 1 }, new[] { -2.354f });
            Assert.True(missing.ShouldWarn);
            Assert.Equal(1, missing.JointsMissing);
        }

        /// <summary>The table offset of part <paramref name="index"/>'s 64-byte record.</summary>
        private static (int Record, int After) PartRecord(byte[] d, int index)
        {
            int at = ReconScanDecoder.HeaderBytes;
            int Str() { int n = BinaryPrimitives.ReadUInt16LittleEndian(d.AsSpan(at)); at += 2 + n; return n; }
            Str(); Str(); Str();
            uint joints = BinaryPrimitives.ReadUInt32LittleEndian(d.AsSpan(16));
            for (int j = 0; j < joints; j++)
            {
                at += 12;
                Str();
            }

            for (int i = 0; ; i++)
            {
                Str(); Str();
                if (i == index)
                {
                    return (at, at + 64);
                }

                at += 64;
            }
        }

        private static float[] Floats(JsonElement array) => array.EnumerateArray().Select(v => (float)v.GetDouble()).ToArray();

        private static string Hex(byte[]? bytes) => bytes == null ? "" : Convert.ToHexString(bytes).ToLowerInvariant();
    }
}
