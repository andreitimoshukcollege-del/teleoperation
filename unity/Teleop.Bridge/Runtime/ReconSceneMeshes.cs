using System;
using System.Collections.Generic;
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

        /// <summary>The middle of the part's bounding box, in the scan root's (Unity) coordinates.</summary>
        public Vector3 Centre;

        /// <summary>The part's index in the file's part list; set by the caller.</summary>
        public int FileIndex = -1;

        /// <summary>The part's kind (<see cref="ReconPartMeta.KindOf"/>): object, obstacle, support, ... or "".</summary>
        public string Kind = "";

        /// <summary>Drawn as a ghost (<see cref="ReconSceneMeshes.IsGhost"/>).</summary>
        public bool Ghost;

        /// <summary>A room part (<see cref="ReconPartMeta.IsRoom"/>): context, never a ghost (<see cref="ReconSceneMeshes.MakeRoom"/>).</summary>
        public bool Room;

        /// <summary>A ghost's outline: bands along its feature edges (see <see cref="ReconSceneMeshes.EdgeBands"/>); null otherwise.</summary>
        public Vector3[] EdgeVertices;
        public Vector3[] EdgeNormals;
        public int[] EdgeTriangles;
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

        /// <summary>A room part (<see cref="ReconPartMeta.IsRoom"/>): shown only while the bridge's RoomVisible is on.</summary>
        public bool Room;

        /// <summary>The part's kind, as <see cref="ReconPreparedPart.Kind"/>.</summary>
        public string Kind = "";

        /// <summary>The part's index in the file's part list (the change detector names parts by it).</summary>
        public int FileIndex = -1;

        /// <summary>The middle of the part's bounding box, in the scan root's coordinates.</summary>
        public Vector3 Centre;

        /// <summary>A ghost's outline bands (a child object), or null.</summary>
        public Mesh EdgeMesh;
        public Material EdgeMaterial;

        /// <summary>Calls <paramref name="action"/> with the part's material and, for a ghost, its outline's.</summary>
        public void ForEachMaterial(Action<Material> action)
        {
            if (Material != null) action(Material);
            if (EdgeMaterial != null) action(EdgeMaterial);
        }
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
    /// (<see cref="GhostCompletedShare"/>; an obstacle past <see cref="ObstacleGhostShare"/>; or tag <c>completed</c>) is a <b>ghost</b>: drawn as an outline (faint faces, a rim
    /// where they turn edge-on, and solid bands along its feature edges), so a big invented shape such as a building column
    /// stays visible as an obstacle without hiding the console, the camera screen or the arm. The <b>room</b> (parts of kind
    /// <c>backdrop</c> and <c>floor</c>, which the file tags <c>completed</c> as a whole but marks texel by texel in their
    /// completion PNG, and <c>surroundings</c> and <c>rig</c>) is never a ghost: it is drawn opaque as context, seen texels in their colour and invented
    /// ones greyed and dimmed (<see cref="MakeRoom"/>), the seen/invented edge softened over a few texels. Textures keep at most the part's <c>max_mip_levels</c> levels, made here by a box
    /// filter in linear light, so an atlas's padding is never mixed across blocks. Textures stay uncompressed RGBA32 and lose
    /// their CPU copy after upload.</para>
    /// </summary>
    public static class ReconSceneMeshes
    {
        /// <summary>
        /// Decision 8's violet, muted to a lavender after the round-1 review (V3): the colour of the lines over anything the
        /// scan invented rather than saw. docs/recon-scan-format.md cites it. sRGB.
        /// </summary>
        public static readonly Color32 CompletedTint = new Color32(158, 148, 184, 255);

        /// <summary>A ghost's colour: the same family, lighter, so its outline reads on the dark lab.</summary>
        public static readonly Color32 GhostTint = new Color32(184, 168, 235, 255);

        /// <summary>A part with at least this share of completed texels is drawn as a ghost.</summary>
        public const float GhostCompletedShare = 0.9f;

        /// <summary>
        /// An obstacle (<c>part_meta</c> kind <c>obstacle</c>: a tall structure in reach, such as a building column) with more
        /// than this share of completed texels is drawn as a ghost: a mostly invented surface must never read as a measured
        /// wall (ADR 0040, "What this decides" item 5). Objects keep <see cref="GhostCompletedShare"/>.
        /// </summary>
        public const float ObstacleGhostShare = 0.5f;

        /// <summary>A ghost's faces' opacity where they face the eye.</summary>
        public const float GhostAlpha = 0.06f;

        /// <summary>A ghost's faces' extra opacity where they turn edge-on.</summary>
        public const float GhostRimAlpha = 0.35f;

        /// <summary>A ghost's edge bands' opacity.</summary>
        public const float GhostEdgeAlpha = 0.65f;

        /// <summary>A ghost's edge bands' width on each face, at most (a narrow face gets a narrower band).</summary>
        public const float GhostEdgeWidthMetres = 0.012f;

        /// <summary>An edge between two faces is drawn when they meet at more than this angle (degrees), or it is open.</summary>
        public const float GhostEdgeAngleDegrees = 35f;

        /// <summary>A ghost with more feature edges than this gets no bands (a noisy mesh would be all bands).</summary>
        public const int GhostEdgeMax = 20000;

        /// <summary>Ghosts draw after the opaque scene and before text (TextMeshPro's 3000), so labels stay on top.</summary>
        public const int GhostQueue = 2900;

        /// <summary>Whether <paramref name="part"/>, of kind <paramref name="kind"/>, is drawn as a ghost (see the class summary).</summary>
        public static bool IsGhost(ReconScanPart part, string kind)
        {
            if (part.Tag == ReconScanTag.Completed) return true;
            float share = part.TexelCompletedShare;
            if (float.IsNaN(share)) return false;
            return kind == ReconPartMeta.Obstacle ? share > ObstacleGhostShare : share >= GhostCompletedShare;
        }

        /// <summary>Worker thread: the part's arrays converted to Unity's axes and winding. No Unity object is touched.</summary>
        public static ReconPreparedPart Prepare(ReconScanPart part, string kind)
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
            var prepared = new ReconPreparedPart
            {
                Source = part,
                Vertices = vertices,
                Normals = normals,
                Uv = uvs,
                Triangles = triangles,
                FacingAgreement = count == 0 ? 0f : (float)along / count,
            };
            if (n > 0)
            {
                Vector3 lo = vertices[0], hi = vertices[0];
                for (int i = 1; i < n; i++)
                {
                    Vector3 v = vertices[i];
                    lo = new Vector3(Math.Min(lo.x, v.x), Math.Min(lo.y, v.y), Math.Min(lo.z, v.z));
                    hi = new Vector3(Math.Max(hi.x, v.x), Math.Max(hi.y, v.y), Math.Max(hi.z, v.z));
                }
                prepared.Centre = new Vector3((lo.x + hi.x) * 0.5f, (lo.y + hi.y) * 0.5f, (lo.z + hi.z) * 0.5f);
            }
            prepared.Kind = kind ?? "";
            prepared.Room = ReconPartMeta.IsRoom(prepared.Kind);
            prepared.Ghost = !prepared.Room && IsGhost(part, prepared.Kind);
            if (prepared.Ghost) EdgeBands(prepared);
            return prepared;
        }

        /// <summary>
        /// Worker thread: a ghost's outline. Points are welded on a 1 mm grid; an edge is a feature when it is open (one
        /// face), shared by more than two faces, or its two faces meet at more than <see cref="GhostEdgeAngleDegrees"/>. Each
        /// feature edge gets a band on each of its faces: a quad from the edge toward the face's third corner, at most
        /// <see cref="GhostEdgeWidthMetres"/> wide and at most a third of the face's height, wound and shaded like the face.
        /// </summary>
        public static void EdgeBands(ReconPreparedPart p)
        {
            Vector3[] v = p.Vertices;
            int[] tri = p.Triangles;
            int faces = tri.Length / 3;
            if (faces == 0) return;

            var weld = new Dictionary<long, int>();
            var id = new int[v.Length];
            for (int i = 0; i < v.Length; i++)
            {
                long key = Quantise(v[i].x) | (Quantise(v[i].y) << 21) | (Quantise(v[i].z) << 42);
                if (!weld.TryGetValue(key, out int w))
                {
                    w = weld.Count;
                    weld.Add(key, w);
                }
                id[i] = w;
            }

            var normal = new Vector3[faces];
            for (int f = 0; f < faces; f++)
            {
                Vector3 a = v[tri[3 * f]], b = v[tri[3 * f + 1]], c = v[tri[3 * f + 2]];
                Vector3 u = b - a, w = c - a;
                var cross = new Vector3(u.y * w.z - u.z * w.y, u.z * w.x - u.x * w.z, u.x * w.y - u.y * w.x);
                float length = (float)Math.Sqrt(cross.x * cross.x + cross.y * cross.y + cross.z * cross.z);
                normal[f] = length > 1e-12f ? cross * (1f / length) : default;
            }

            // Each undirected welded edge: its first two faces and how many faces share it.
            var edges = new Dictionary<long, (int F0, int F1, int Count)>();
            for (int f = 0; f < faces; f++)
            {
                for (int e = 0; e < 3; e++)
                {
                    int i0 = id[tri[3 * f + e]], i1 = id[tri[3 * f + (e + 1) % 3]];
                    if (i0 == i1) continue;
                    long key = i0 < i1 ? ((long)i0 << 32) | (uint)i1 : ((long)i1 << 32) | (uint)i0;
                    edges[key] = edges.TryGetValue(key, out var r) ? (r.F0, r.Count == 1 ? f : r.F1, r.Count + 1) : (f, -1, 1);
                }
            }

            float cosLimit = (float)Math.Cos(GhostEdgeAngleDegrees * Math.PI / 180.0);
            var feature = new HashSet<long>();
            foreach (KeyValuePair<long, (int F0, int F1, int Count)> kv in edges)
            {
                (int f0, int f1, int count) = kv.Value;
                bool sharp = count != 2;
                if (!sharp)
                {
                    Vector3 n0 = normal[f0], n1 = normal[f1];
                    sharp = n0.x * n1.x + n0.y * n1.y + n0.z * n1.z < cosLimit;
                }
                if (sharp) feature.Add(kv.Key);
            }
            if (feature.Count == 0 || feature.Count > GhostEdgeMax) return;

            var bandVertices = new List<Vector3>();
            var bandNormals = new List<Vector3>();
            var bandTriangles = new List<int>();
            for (int f = 0; f < faces; f++)
            {
                for (int e = 0; e < 3; e++)
                {
                    int va = tri[3 * f + e], vb = tri[3 * f + (e + 1) % 3], vo = tri[3 * f + (e + 2) % 3];
                    int i0 = id[va], i1 = id[vb];
                    if (i0 == i1) continue;
                    long key = i0 < i1 ? ((long)i0 << 32) | (uint)i1 : ((long)i1 << 32) | (uint)i0;
                    if (!feature.Contains(key)) continue;

                    Vector3 a = v[va], b = v[vb], o = v[vo];
                    Vector3 ab = b - a, ao = o - a;
                    float abLength2 = ab.x * ab.x + ab.y * ab.y + ab.z * ab.z;
                    if (abLength2 < 1e-12f) continue;
                    float along = (ao.x * ab.x + ao.y * ab.y + ao.z * ab.z) / abLength2;
                    Vector3 foot = a + ab * along, up = o - foot;
                    float height = (float)Math.Sqrt(up.x * up.x + up.y * up.y + up.z * up.z);
                    if (height < 1e-5f) continue;
                    float k = Math.Min(GhostEdgeWidthMetres, height / 3f) / height;

                    // a, b, then b and a moved toward o: the face's own corner order (a then b), so its winding is kept.
                    int start = bandVertices.Count;
                    bandVertices.Add(a);
                    bandVertices.Add(b);
                    bandVertices.Add(b + (o - b) * k);
                    bandVertices.Add(a + (o - a) * k);
                    for (int q = 0; q < 4; q++) bandNormals.Add(normal[f]);
                    bandTriangles.Add(start);
                    bandTriangles.Add(start + 1);
                    bandTriangles.Add(start + 2);
                    bandTriangles.Add(start);
                    bandTriangles.Add(start + 2);
                    bandTriangles.Add(start + 3);
                }
            }
            if (bandTriangles.Count == 0) return;
            p.EdgeVertices = bandVertices.ToArray();
            p.EdgeNormals = bandNormals.ToArray();
            p.EdgeTriangles = bandTriangles.ToArray();
        }

        /// <summary>A coordinate on the 1 mm weld grid, as 21 unsigned bits (about ±1 km).</summary>
        private static long Quantise(float metres) => ((long)Math.Round(metres * 1000.0) + (1L << 20)) & ((1L << 21) - 1);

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

            built.Texture = BuildTexture(part, prepared.Room ? RoomSoftTexels : 0, out built.TextureBytes);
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
            built.Ghost = prepared.Ghost;
            built.Room = prepared.Room;
            built.Kind = prepared.Kind;
            built.Centre = prepared.Centre;
            built.FileIndex = prepared.FileIndex;
            if (built.Ghost) MakeGhost(built.Material, GhostAlpha, GhostRimAlpha);
            if (built.Room) MakeRoom(built.Material, built.Kind, built.Texture == null && part.Tag == ReconScanTag.Completed);

            built.Object = new GameObject(part.Name);
            built.Object.transform.SetParent(parent, false);
            built.Object.AddComponent<MeshFilter>().sharedMesh = built.Mesh;
            var renderer = built.Object.AddComponent<MeshRenderer>();
            renderer.sharedMaterial = built.Material;
            renderer.shadowCastingMode = ShadowCastingMode.Off;
            renderer.receiveShadows = false;

            if (built.Ghost && prepared.EdgeTriangles != null)
            {
                built.EdgeMesh = new Mesh { name = "recon " + part.Name + " edges" };
                built.EdgeMesh.indexFormat = prepared.EdgeVertices.Length > 65535 ? IndexFormat.UInt32 : IndexFormat.UInt16;
                built.EdgeMesh.vertices = prepared.EdgeVertices;
                built.EdgeMesh.normals = prepared.EdgeNormals;
                built.EdgeMesh.SetIndices(prepared.EdgeTriangles, MeshTopology.Triangles, 0, true);
                built.EdgeMesh.UploadMeshData(true);
                built.EdgeMaterial = new Material(template) { name = "recon " + part.Name + " edges" };
                built.EdgeMaterial.SetFloat("_Shade", part.Unlit ? 0f : 1f);
                built.EdgeMaterial.SetColor("_BaseColor", Color.white);
                built.EdgeMaterial.SetFloat("_CompletedAll", 1f);
                MakeGhost(built.EdgeMaterial, GhostEdgeAlpha, 0f);
                var edges = new GameObject("edges");
                edges.transform.SetParent(built.Object.transform, false);
                edges.AddComponent<MeshFilter>().sharedMesh = built.EdgeMesh;
                var edgeRenderer = edges.AddComponent<MeshRenderer>();
                edgeRenderer.sharedMaterial = built.EdgeMaterial;
                edgeRenderer.shadowCastingMode = ShadowCastingMode.Off;
                edgeRenderer.receiveShadows = false;
            }
            return built;
        }

        /// <summary>
        /// An outline: alpha blended after the opaque scene and before text, no depth write, back faces culled (one layer),
        /// completed texels in <see cref="GhostTint"/> at <paramref name="alpha"/> plus <paramref name="rim"/> edge-on.
        /// </summary>
        private static void MakeGhost(Material m, float alpha, float rim)
        {
            m.SetFloat("_Ghost", alpha);
            m.SetFloat("_Rim", rim);
            m.SetColor("_GhostColor", GhostTint);
            m.SetFloat("_SrcBlend", (float)BlendMode.SrcAlpha);
            m.SetFloat("_DstBlend", (float)BlendMode.OneMinusSrcAlpha);
            m.SetFloat("_ZWrite", 0f);
            m.SetFloat("_Cull", (float)CullMode.Back);
            m.SetOverrideTag("RenderType", "Transparent");
            m.SetShaderPassEnabled("DepthOnly", false);
            m.renderQueue = GhostQueue;
        }

        /// <summary>
        /// How much the room keeps of an invented texel's brightness, and how much of its colour goes to grey: the room is
        /// the orbit renders' fog-grey surround with what the cameras saw standing out in its own colour, never the bench's
        /// violet hatching (which would paint a 2.5 m cylinder violet around the operator).
        /// </summary>
        public const float RoomUnseenBrightness = 0.62f, RoomUnseenDesaturate = 0.85f;

        /// <summary>The seen/invented edge in the room's alpha is blurred over about this many texels each side (~5 cm at
        /// the backdrop's 1 cm texels): the colour already fades into fog grey past the strict mask, so a hard edge would show
        /// a seam where the fade starts.</summary>
        public const int RoomSoftTexels = 5;

        /// <summary>The room draws after every other opaque (ghosts, at <see cref="GhostQueue"/>, come later still): it covers
        /// most of the view, and the bench, robot and lab in front of it fill depth first.</summary>
        public const int RoomQueue = 2449;

        /// <summary>
        /// A room part (<see cref="ReconPartMeta.IsRoom"/>): opaque, never clipped to the bench (the shader's <c>_Room</c>),
        /// seen texels as the file gives them and invented ones (alpha 0) greyed and dimmed by
        /// <see cref="RoomUnseenDesaturate"/> and <see cref="RoomUnseenBrightness"/>, without hatching. A completed room part
        /// without colour is invented all over; a measured one without colour (a camera model) is drawn as measured. Every room
        /// part but the floor keeps <see cref="RoomHeadClear"/> clear around the operator's head.
        /// </summary>
        private static void MakeRoom(Material m, string kind, bool inventedAll)
        {
            m.SetFloat("_Room", 1f);
            m.SetFloat("_RoomUnseen", RoomUnseenBrightness);
            m.SetFloat("_RoomDesaturate", RoomUnseenDesaturate);
            m.SetFloat("_RoomHeadClear", kind == ReconPartMeta.Floor ? 0f : RoomHeadClear);
            if (inventedAll) m.SetFloat("_CompletedAll", 1f);
            m.renderQueue = RoomQueue;
        }

        /// <summary>
        /// Nothing of the room but its floor is drawn within this horizontal distance of the eye (m), at any height, so the
        /// operator never stands inside a scanned tripod or chair; it fades out over the next 0.1 m (the shader).
        /// </summary>
        public const float RoomHeadClear = 0.4f;

        /// <summary>
        /// Worker thread: the floor kept at or under world height <paramref name="floorY"/>. The floor stays where the scan
        /// puts it in the robot's frame, so what stands on it in the scan (the surroundings, a camera's tripod) still stands
        /// on it; only if its highest vertex is above <paramref name="floorY"/> is the whole floor moved straight down by the
        /// excess (<paramref name="worldDownInRoot"/>: one metre of world down in the root's frame), so the drawn floor is
        /// never above the operator's feet. The real floor is a table height under the scanned table and the lab's bench is
        /// lower than the real table, so in practice the floor is about 0.1 m under the app's floor and is not moved.
        /// Returns how far it was moved (m).
        /// </summary>
        public static float KeepBelow(ReconPreparedPart p, Matrix4x4 rootToWorld, Vector3 worldDownInRoot, float floorY)
        {
            float top = float.NegativeInfinity;
            for (int i = 0; i < p.Vertices.Length; i++)
            {
                float y = rootToWorld.MultiplyPoint3x4(p.Vertices[i]).y;
                if (y > top) top = y;
            }
            float excess = top - floorY;
            if (!(excess > 0f)) return 0f;
            Vector3 shift = worldDownInRoot * excess;
            for (int i = 0; i < p.Vertices.Length; i++) p.Vertices[i] = p.Vertices[i] + shift;
            p.Centre = p.Centre + shift;
            return excess;
        }

        /// <summary>Destroys what <see cref="Build"/> made (in edit mode too, for the editor preview).</summary>
        public static void Release(ReconBuiltPart built)
        {
            if (built == null) return;
            Free(built.Object);
            Free(built.Mesh);
            Free(built.Material);
            Free(built.Texture);
            Free(built.EdgeMesh);
            Free(built.EdgeMaterial);
        }

        public static void Free(Object o)
        {
            if (o == null) return;
            if (Application.isPlaying) Object.Destroy(o);
            else Object.DestroyImmediate(o);
        }

        private static Texture2D BuildTexture(ReconScanPart part, int softTexels, out long bytes)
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
                    if (softTexels > 0) SoftenAlpha(top, w, h, softTexels);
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

        /// <summary>
        /// The alpha channel blurred in place by two box passes each way (a tent about 2r+1 texels wide each side of an
        /// edge), so the seen/invented boundary ramps instead of stepping. Colour is untouched. Clamped at the borders.
        /// </summary>
        private static void SoftenAlpha(Color32[] pixels, int w, int h, int r)
        {
            var a = new int[pixels.Length];
            var tmp = new int[pixels.Length];
            for (int i = 0; i < pixels.Length; i++) a[i] = pixels[i].a;
            for (int pass = 0; pass < 2; pass++)
            {
                BoxRows(a, tmp, w, h, r);
                BoxColumns(tmp, a, w, h, r);
            }
            for (int i = 0; i < pixels.Length; i++) pixels[i].a = (byte)a[i];
        }

        private static void BoxRows(int[] src, int[] dst, int w, int h, int r)
        {
            int n = 2 * r + 1;
            for (int y = 0; y < h; y++)
            {
                int row = y * w, sum = 0;
                for (int k = -r; k <= r; k++) sum += src[row + Math.Min(Math.Max(k, 0), w - 1)];
                for (int x = 0; x < w; x++)
                {
                    dst[row + x] = (sum + n / 2) / n;
                    sum += src[row + Math.Min(x + r + 1, w - 1)] - src[row + Math.Max(x - r, 0)];
                }
            }
        }

        private static void BoxColumns(int[] src, int[] dst, int w, int h, int r)
        {
            int n = 2 * r + 1;
            for (int x = 0; x < w; x++)
            {
                int sum = 0;
                for (int k = -r; k <= r; k++) sum += src[Math.Min(Math.Max(k, 0), h - 1) * w + x];
                for (int y = 0; y < h; y++)
                {
                    dst[y * w + x] = (sum + n / 2) / n;
                    sum += src[Math.Min(y + r + 1, h - 1) * w + x] - src[Math.Max(y - r, 0) * w + x];
                }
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
