using System;
using Teleop.Core.Reconstruction;
using UnityEngine;
using UnityEngine.Rendering;
using CoreVec = System.Numerics.Vector3;
using Object = UnityEngine.Object;

// C# 9: block-scoped namespace only, like the rest of unity/.
namespace Teleop.Bridge
{
    /// <summary>
    /// A decoded scan part's arrays in Unity's axes, ready to upload: made by <see cref="ReconSceneMeshes.Prepare"/> on a worker
    /// thread (plain structs and arrays, no Unity object), uploaded on the main thread by <see cref="ReconSceneMeshes.Build"/>.
    /// </summary>
    public sealed class ReconPreparedPart
    {
        public ReconScanPart Source;
        public Vector3[] Vertices;
        public Vector3[] Normals;
        public Vector2[] Uv;
        public int[] Triangles;

        /// <summary>The share of triangles whose Unity front face (<c>Cross(b - a, c - a)</c>) agrees with their vertex normals.</summary>
        public float FacingAgreement;
    }

    /// <summary>What <see cref="ReconSceneMeshes.Build"/> made for one part: everything <see cref="ReconSceneMeshes.Release"/> frees.</summary>
    public sealed class ReconBuiltPart
    {
        public GameObject Object;
        public Mesh Mesh;
        public Material Material;
        public Texture2D Texture;
        public long TextureBytes;
        public int Triangles;
        public bool Ghost;
    }

    /// <summary>
    /// Mesh and texture upload for <see cref="ReconSceneBridge"/> (docs/recon-scan-format.md, docs/adr/0040 amendment 3 item 6).
    /// <para><b>Axes and winding.</b> The file is in the robot's base frame, ROS axes, triangles counter-clockwise seen from
    /// outside. Points and normals go through <see cref="CoordConversion.ToUnity(CoreVec)"/>, the one conversion site. That
    /// change of basis has determinant -1, so a triangle that was counter-clockwise from outside is clockwise in Unity's
    /// coordinates only after its last two indices swap: Unity's front faces are clockwise. The normals are kept as the
    /// file gives them (converted, not recomputed).</para>
    /// <para><b>Look.</b> Unlit cost and double-sided (the template material: the TeleopXR shader Teleop/ReconScene, culling
    /// off): the colour atlas times a cheap shade from the file's normals, a fixed light direction over an ambient floor, so
    /// shapes read as shapes and not as flat slabs. A part the file marks <c>unlit</c> gets <c>_Shade</c> 0 and is drawn flat.
    /// <b>Completed texels</b> (decision 8) are never drawn as measured: the texture's alpha carries the completion PNG
    /// (255 seen, 0 completed; a <c>completed</c> part is 0 all over) and the shader draws those texels muted, under thin
    /// diagonal lines in <see cref="CompletedTint"/>. A part whose colour is almost all invented
    /// (<see cref="GhostCompletedShare"/>, or tag <c>completed</c>) is a <b>ghost</b>: see-through, so a big invented shape
    /// never hides the console or the arm. Textures keep at most the part's <c>max_mip_levels</c> levels, made here by a box
    /// filter in linear light, so an atlas's padding is never mixed across blocks. Textures stay uncompressed RGBA32 and lose
    /// their CPU copy after upload.</para>
    /// </summary>
    public static class ReconSceneMeshes
    {
        /// <summary>
        /// Decision 8's violet: the colour of anything the scan invented rather than saw. Defined here because nothing in the
        /// repo had a value for it; docs/recon-scan-format.md cites it. sRGB.
        /// </summary>
        public static readonly Color32 CompletedTint = new Color32(143, 92, 245, 255);

        /// <summary>A part with at least this share of completed texels is drawn as a see-through ghost.</summary>
        public const float GhostCompletedShare = 0.9f;

        /// <summary>A ghost's completed texels' opacity (its hatching lines a little more).</summary>
        public const float GhostAlpha = 0.2f;

        /// <summary>Whether <paramref name="part"/> is drawn as a ghost (see the class summary).</summary>
        public static bool IsGhost(ReconScanPart part) =>
            part.Tag == ReconScanTag.Completed || (!float.IsNaN(part.TexelCompletedShare) && part.TexelCompletedShare >= GhostCompletedShare);

        /// <summary>Worker thread: the part's arrays converted to Unity's axes and winding. No Unity object is touched.</summary>
        public static ReconPreparedPart Prepare(ReconScanPart part)
        {
            int n = part.VertexCount;
            float[] p = part.Positions, nr = part.Normals, uv = part.Uvs;
            var vertices = new Vector3[n];
            var normals = new Vector3[n];
            var uvs = new Vector2[n];
            for (int i = 0; i < n; i++)
            {
                vertices[i] = CoordConversion.ToUnity(new CoreVec(p[3 * i], p[3 * i + 1], p[3 * i + 2]));
                normals[i] = CoordConversion.ToUnity(new CoreVec(nr[3 * i], nr[3 * i + 1], nr[3 * i + 2]));
                // v = 0 is the image's bottom row in the file and in Unity alike.
                uvs[i] = new Vector2(uv[2 * i], uv[2 * i + 1]);
            }

            int[] src = part.Indices;
            var triangles = new int[src.Length];
            int along = 0;
            for (int t = 0; t + 2 < src.Length; t += 3)
            {
                int a = src[t], b = src[t + 2], c = src[t + 1];
                triangles[t] = a;
                triangles[t + 1] = b;
                triangles[t + 2] = c;
                Vector3 u = vertices[b] - vertices[a], w = vertices[c] - vertices[a];
                Vector3 face = new Vector3(u.y * w.z - u.z * w.y, u.z * w.x - u.x * w.z, u.x * w.y - u.y * w.x);
                Vector3 sum = normals[a] + normals[b] + normals[c];
                if (face.x * sum.x + face.y * sum.y + face.z * sum.z > 0f) along++;
            }

            int count = src.Length / 3;
            return new ReconPreparedPart
            {
                Source = part,
                Vertices = vertices,
                Normals = normals,
                Uv = uvs,
                Triangles = triangles,
                FacingAgreement = count == 0 ? 0f : (float)along / count,
            };
        }

        /// <summary>Main thread: the part as a child of <paramref name="parent"/>, with its mesh, texture and material.</summary>
        public static ReconBuiltPart Build(ReconPreparedPart prepared, Transform parent, Material template)
        {
            ReconScanPart part = prepared.Source;
            var built = new ReconBuiltPart { Triangles = prepared.Triangles.Length / 3 };
            built.Mesh = new Mesh { name = "recon " + part.Name };
            built.Mesh.indexFormat = prepared.Vertices.Length > 65535 ? IndexFormat.UInt32 : IndexFormat.UInt16;
            built.Mesh.vertices = prepared.Vertices;
            built.Mesh.normals = prepared.Normals;
            built.Mesh.uv = prepared.Uv;
            built.Mesh.SetIndices(prepared.Triangles, MeshTopology.Triangles, 0, true);
            built.Mesh.UploadMeshData(true); // nothing reads it back: drop the CPU copy

            built.Texture = BuildTexture(part, out built.TextureBytes);
            built.Material = new Material(template) { name = "recon " + part.Name };
            built.Material.SetFloat("_Shade", part.Unlit ? 0f : 1f);
            built.Material.SetColor("_HatchColor", CompletedTint);
            if (built.Texture != null)
            {
                built.Material.SetTexture("_BaseMap", built.Texture);
                built.Material.mainTexture = built.Texture;
                built.Material.SetColor("_BaseColor", Color.white);
                built.Material.SetFloat("_CompletedAll", 0f);
            }
            else
            {
                // No colour in the file: grey, hatched all over when the part is completed.
                built.Material.SetColor("_BaseColor", new Color(0.6f, 0.6f, 0.6f));
                built.Material.SetFloat("_CompletedAll", part.Tag == ReconScanTag.Completed ? 1f : 0f);
            }
            built.Ghost = IsGhost(part);
            if (built.Ghost) MakeGhost(built.Material);

            built.Object = new GameObject(part.Name);
            built.Object.transform.SetParent(parent, false);
            built.Object.AddComponent<MeshFilter>().sharedMesh = built.Mesh;
            var renderer = built.Object.AddComponent<MeshRenderer>();
            renderer.sharedMaterial = built.Material;
            renderer.shadowCastingMode = ShadowCastingMode.Off;
            renderer.receiveShadows = false;
            return built;
        }

        /// <summary>See-through: alpha blended after the opaque scene, no depth write, back faces culled (one layer).</summary>
        private static void MakeGhost(Material m)
        {
            m.SetFloat("_Ghost", GhostAlpha);
            m.SetFloat("_SrcBlend", (float)BlendMode.SrcAlpha);
            m.SetFloat("_DstBlend", (float)BlendMode.OneMinusSrcAlpha);
            m.SetFloat("_ZWrite", 0f);
            m.SetFloat("_Cull", (float)CullMode.Back);
            m.SetOverrideTag("RenderType", "Transparent");
            m.SetShaderPassEnabled("DepthOnly", false);
            m.renderQueue = (int)RenderQueue.Transparent;
        }

        /// <summary>Destroys what <see cref="Build"/> made (in edit mode too, for the editor preview).</summary>
        public static void Release(ReconBuiltPart built)
        {
            if (built == null) return;
            Free(built.Object);
            Free(built.Mesh);
            Free(built.Material);
            Free(built.Texture);
        }

        public static void Free(Object o)
        {
            if (o == null) return;
            if (Application.isPlaying) Object.Destroy(o);
            else Object.DestroyImmediate(o);
        }

        private static Texture2D BuildTexture(ReconScanPart part, out long bytes)
        {
            bytes = 0;
            if (part.TexturePng == null) return null;
            var decoded = new Texture2D(2, 2, TextureFormat.RGBA32, false);
            Color32[] top;
            int w, h;
            try
            {
                if (!decoded.LoadImage(part.TexturePng)) throw new ReconScanFormatException($"part '{part.Name}': the colour PNG does not decode");
                w = decoded.width;
                h = decoded.height;
                top = decoded.GetPixels32();
                if (part.ClassTexturePng != null)
                {
                    if (!decoded.LoadImage(part.ClassTexturePng)) throw new ReconScanFormatException($"part '{part.Name}': the completion PNG does not decode");
                    if (decoded.width != w || decoded.height != h) throw new ReconScanFormatException($"part '{part.Name}': the completion PNG is not the colour PNG's size");
                    MarkCompletion(top, decoded.GetPixels32());
                }
                else
                {
                    MarkCompletion(top, part.Tag == ReconScanTag.Completed ? null : Array.Empty<Color32>());
                }
            }
            finally
            {
                Free(decoded);
            }

            int full = 1 + (int)Math.Floor(Math.Log(Math.Max(w, h), 2));
            int levels = part.MaxMipLevels == 0 ? full : Math.Min(part.MaxMipLevels, full);
            var texture = new Texture2D(w, h, TextureFormat.RGBA32, levels, false) { name = "recon " + part.Name };
            texture.SetPixels32(top, 0);
            bytes += 4L * w * h;
            Color32[] previous = top;
            for (int level = 1, pw = w, ph = h; level < levels; level++)
            {
                int nw = Math.Max(1, pw / 2), nh = Math.Max(1, ph / 2);
                previous = HalveSrgb(previous, pw, ph, nw, nh);
                texture.SetPixels32(previous, level);
                bytes += 4L * nw * nh;
                pw = nw;
                ph = nh;
            }

            texture.wrapMode = TextureWrapMode.Clamp;
            texture.filterMode = levels > 1 ? FilterMode.Trilinear : FilterMode.Bilinear;
            texture.anisoLevel = levels > 1 ? 4 : 1;
            texture.Apply(false, true); // upload the levels made here; drop the CPU copy
            return texture;
        }

        /// <summary>
        /// The completion into each texel's alpha, which the shader reads (255 seen, 0 completed): the inverse of
        /// <paramref name="mask"/>'s red channel (the completion PNG's grey value); every texel completed when null; every
        /// texel seen when empty. The colour PNG's own alpha is not used.
        /// </summary>
        private static void MarkCompletion(Color32[] pixels, Color32[] mask)
        {
            for (int i = 0; i < pixels.Length; i++)
            {
                byte seen = mask == null ? (byte)0 : mask.Length == 0 ? (byte)255 : (byte)(255 - mask[i].r);
                pixels[i].a = seen;
            }
        }

        private static float[] srgbToLinear;

        /// <summary>One mip level from the one above: each texel the mean of its 2x2 parents, averaged in linear light.</summary>
        private static Color32[] HalveSrgb(Color32[] src, int sw, int sh, int dw, int dh)
        {
            if (srgbToLinear == null)
            {
                var table = new float[256];
                for (int i = 0; i < 256; i++)
                {
                    double c = i / 255.0;
                    table[i] = (float)(c <= 0.04045 ? c / 12.92 : Math.Pow((c + 0.055) / 1.055, 2.4));
                }
                srgbToLinear = table;
            }

            var dst = new Color32[dw * dh];
            for (int y = 0; y < dh; y++)
            {
                int y0 = Math.Min(2 * y, sh - 1), y1 = Math.Min(2 * y + 1, sh - 1);
                for (int x = 0; x < dw; x++)
                {
                    int x0 = Math.Min(2 * x, sw - 1), x1 = Math.Min(2 * x + 1, sw - 1);
                    Color32 a = src[y0 * sw + x0], b = src[y0 * sw + x1], c = src[y1 * sw + x0], d = src[y1 * sw + x1];
                    dst[y * dw + x] = new Color32(Mean(a.r, b.r, c.r, d.r), Mean(a.g, b.g, c.g, d.g), Mean(a.b, b.b, c.b, d.b),
                        (byte)((a.a + b.a + c.a + d.a + 2) / 4));
                }
            }
            return dst;
        }

        private static byte Mean(byte p, byte q, byte r, byte t)
        {
            double linear = (srgbToLinear[p] + srgbToLinear[q] + srgbToLinear[r] + srgbToLinear[t]) * 0.25;
            double s = linear <= 0.0031308 ? linear * 12.92 : 1.055 * Math.Pow(linear, 1.0 / 2.4) - 0.055;
            int v = (int)Math.Round(s * 255.0);
            return (byte)(v < 0 ? 0 : v > 255 ? 255 : v);
        }
    }
}
