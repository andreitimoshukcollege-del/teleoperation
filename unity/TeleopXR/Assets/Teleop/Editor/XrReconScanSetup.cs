using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using Teleop.Bridge;
using Teleop.RobotArm.Kinematics;
using Teleop.RobotArm.Types;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.Rendering;
using UnityEngine.SceneManagement;
using CoreVec = System.Numerics.Vector3;
using SQuat = System.Numerics.Quaternion;
using Object = UnityEngine.Object;

// C# 9: block-scoped namespace only, like the rest of unity/.
namespace Teleop.XR.Editor
{
    /// <summary>
    /// Draws a scene reconstruction (a <c>teleop-recon-scan</c> export, <see cref="ReconScanManifest"/>) around the arm in
    /// <c>JetRoverLabXR</c>: <c>just unity-recon-scan-xr export=&lt;dir&gt;</c>. The recipe copies the export to
    /// <c>unity/TeleopXR/ReconSource/&lt;scan_id&gt;/</c> (outside <c>Assets/</c>, so Unity never imports the raw files);
    /// this reads it from there, writes meshes, textures and materials under
    /// <c>Assets/Teleop/Lab/Generated/Recon/&lt;scan_id&gt;/</c> and replaces the scene's <see cref="RootName"/> root. The
    /// hand-edited scene is otherwise left alone, as <see cref="XrJetRoverWorldSetup"/> leaves it.
    /// <para><b>Frame.</b> The export is in a URDF link's frame (its <c>frame</c>, ROS axes). The rig's <c>baseAnchor</c>
    /// is the profile's arm frame, which is URDF <c>base_link</c>: <c>robot/jetrover/urdf</c> is generated from
    /// <c>jetrover.json</c> with the base-yaw joint at <c>base_link</c>'s origin and the shoulder <c>baseHeight</c> above it.
    /// So the root sits at <c>baseAnchor</c> and every point is taken from the export frame into <c>base_link</c> by the
    /// inverse of <c>urdf_links_at_zero["base_link"]</c> (the identity when the export is already in <c>base_link</c>), then
    /// to Unity's axes by <see cref="CoordConversion.ToUnity(CoreVec)"/>, the one conversion site.</para>
    /// <para><b>Winding.</b> The export's triangles are counter-clockwise seen from outside in its right-handed frame.
    /// <c>ToUnity</c> is a change of basis, so a triangle still looks counter-clockwise from outside in Unity, whose front
    /// faces are clockwise: every triangle is reversed. The import measures it: the share of triangles whose
    /// <c>Cross(b - a, c - a)</c> (Unity's face normal) agrees with the converted vertex normals.</para>
    /// <para><b>Proof of the frame.</b> Each <c>check_points</c> entry is a joint reading of the robot and where the scan's
    /// calibration put <c>gripper_link</c> (the wrist pivot) for it. The import runs Teleop.RobotArm's FK on the reading
    /// with the profile and the export's <c>joint_offsets_deg</c> and fails above <see cref="CheckToleranceMetres"/>; it also
    /// logs the gap with the readings alone, which is how far the drawn arm sits from the scan.</para>
    /// <para>Parts marked <c>optional</c> (floor, backdrop) are skipped. Materials are URP Unlit: the textures carry the
    /// scan's baked shading; culling follows <c>render_hint.culling</c> (none: double-sided, like the source renderer).</para>
    /// </summary>
    public static class XrReconScanSetup
    {
        public const string RootName = "JetRoverReconScan";

        /// <summary>Where the recipe copies exports, relative to the project folder (<c>unity/TeleopXR</c>).</summary>
        public const string SourceFolder = "ReconSource";

        public const string GeneratedFolder = LabPaths.Generated + "/Recon";

        /// <summary>FK against the scan's own calibration, offsets included, must land this close.</summary>
        public const float CheckToleranceMetres = 0.010f;

        /// <summary>FK's gripper orientation against the scan's (which, unlike the position, includes the wrist joint).</summary>
        public const float CheckToleranceDegrees = 1.0f;

        /// <summary>
        /// The export's texture blocks are cropped with this much padding (FORMAT.md), so mip levels past log2 of it mix
        /// neighbouring blocks: the chain stops at <see cref="AtlasMipLevels"/>.
        /// </summary>
        public const int AtlasPaddingTexels = 8;
        public const int AtlasMipLevels = 4; // levels 0..3: the padding is one texel wide at level 3

        /// <summary>Parts whose texture is one small cell per triangle (FORMAT.md): any mip level would bleed cells together.</summary>
        private static readonly HashSet<string> NoMipParts = new HashSet<string> { "residual_mesh" };

        /// <summary>The JetRover profile <c>robot/jetrover/urdf</c> was generated from, as Core's default carries it.</summary>
        private const string ProfileFile = "../../core/RobotProfiles/jetrover.json";

        private const string Tag = "[recon-scan]";

        /// <summary>Batch entry point: <c>-executeMethod Teleop.XR.Editor.XrReconScanSetup.Run -teleopReconScan &lt;scan_id&gt;</c>.</summary>
        public static void Run()
        {
            try
            {
                string id = Arg("-teleopReconScan") ?? throw new ArgumentException("-teleopReconScan <scan_id> is required");
                EditorSceneManager.OpenScene(XrLabSceneBuilder.ScenePath, OpenSceneMode.Single);
                Import(id);
                EditorSceneManager.SaveScene(SceneManager.GetActiveScene());
                AssetDatabase.SaveAssets();
                Debug.Log($"{Tag} PASS: {RootName} ({id}) in {XrLabSceneBuilder.ScenePath}");
                EditorApplication.Exit(0);
            }
            catch (Exception e)
            {
                Debug.LogError($"{Tag} FAILED: {e}");
                EditorApplication.Exit(1);
            }
        }

        /// <summary>Whether <c>JetRoverLabXR</c> has a scan root (opens it when it is not the open scene).</summary>
        public static bool SceneHasScan()
        {
            Scene scene = SceneManager.GetActiveScene();
            if (scene.path != XrLabSceneBuilder.ScenePath) scene = EditorSceneManager.OpenScene(XrLabSceneBuilder.ScenePath, OpenSceneMode.Single);
            return scene.GetRootGameObjects().Any(g => g.name == RootName);
        }

        /// <summary>Imports scan <paramref name="id"/> from <see cref="SourceFolder"/> into the open JetRover scene.</summary>
        public static void Import(string id)
        {
            if (string.IsNullOrWhiteSpace(id) || id.IndexOfAny(new[] { '/', '\\' }) >= 0 || id.Contains("..")) throw new ArgumentException($"scan id '{id}' is not a plain folder name");
            string source = Path.Combine(SourceFolder, id);
            if (!Directory.Exists(source)) throw new DirectoryNotFoundException($"{Path.GetFullPath(source)}: no export there (just unity-recon-scan-xr copies it)");
            ReconScanManifest manifest = ReconScanManifest.Load(source);
            if (manifest.ScanId != id) throw new InvalidDataException($"{source}: manifest scan_id '{manifest.ScanId}' is not its folder's name '{id}'");

            ReconScanManifest.Rigid frameToBase = FrameToBase(manifest);
            RobotArmProfile profile = CheckedProfile();
            var bridge = Object.FindAnyObjectByType<JetRoverOperatorBridge>(FindObjectsInactive.Include)
                ?? throw new InvalidOperationException($"{XrLabSceneBuilder.ScenePath} has no JetRoverOperatorBridge");
            Transform armBase = XrJetRoverWorldSetup.ArmBase(bridge);
            CheckRigHeight(bridge, armBase, profile);
            CheckPoints(manifest, frameToBase, profile, true);

            string folder = $"{GeneratedFolder}/{id}";
            LabPaths.EnsureFolder(folder + "/Meshes");
            LabPaths.EnsureFolder(folder + "/Textures");
            LabPaths.EnsureFolder(folder + "/Materials");
            bool doubleSided = manifest.Culling.StartsWith("none", StringComparison.OrdinalIgnoreCase);
            Shader unlit = Shader.Find("Universal Render Pipeline/Unlit") ?? throw new InvalidOperationException("URP Unlit shader not found");

            Scene scene = SceneManager.GetActiveScene();
            foreach (GameObject old in scene.GetRootGameObjects().Where(g => g.name == RootName).ToArray()) Object.DestroyImmediate(old);
            var root = new GameObject(RootName).transform;
            root.SetPositionAndRotation(armBase.position, armBase.rotation);

            var kept = new HashSet<string>();
            long triangles = 0;
            foreach (ReconScanManifest.Part part in manifest.Parts)
            {
                if (part.Optional)
                {
                    Debug.Log($"{Tag} {part.Name}: optional, skipped");
                    continue;
                }
                ReconScanManifest.Buffers buffers = ReconScanManifest.Read(source, part);
                Mesh mesh = SaveMesh($"{folder}/Meshes/{part.Name}.asset", part.Name, buffers, frameToBase, out float agree);
                if (agree < 0.5f) throw new InvalidDataException($"{part.Name}: only {agree:P1} of its triangles face along their normals after the winding is reversed; the export's winding is not what the format says");
                Texture2D texture = part.Texture == null ? null : SaveTexture(source, part, $"{folder}/Textures/{part.Name}.asset");
                Material material = SaveMaterial($"{folder}/Materials/{part.Name}.mat", unlit, texture, doubleSided);
                kept.Add(part.Name);

                var go = new GameObject(part.Name);
                go.transform.SetParent(root, false);
                go.AddComponent<MeshFilter>().sharedMesh = mesh;
                var renderer = go.AddComponent<MeshRenderer>();
                renderer.sharedMaterial = material;
                renderer.shadowCastingMode = ShadowCastingMode.Off;
                renderer.receiveShadows = false;
                renderer.lightProbeUsage = LightProbeUsage.Off;
                renderer.reflectionProbeUsage = ReflectionProbeUsage.Off;
                triangles += part.IndexCount / 3;
                Bounds b = renderer.bounds;
                Debug.Log($"{Tag} {part.Name}: {part.VertexCount} vertices, {part.IndexCount / 3} triangles, {agree:P1} facing along their normals, " +
                    $"texture {(texture == null ? "none" : texture.width + "x" + texture.height)}, world bounds {b.min:F3}..{b.max:F3}");
            }
            RemoveStale(folder, kept);
            Debug.Log($"{Tag} {RootName}: {kept.Count} parts, {triangles} triangles, {(doubleSided ? "double-sided" : "back faces culled")}, at the arm base {armBase.position:F3}; source {Path.GetFullPath(source)}");
        }

        /// <summary>The export frame into <c>base_link</c>: the inverse of <c>base_link</c>'s pose in that frame.</summary>
        private static ReconScanManifest.Rigid FrameToBase(ReconScanManifest manifest)
        {
            if (manifest.LinksAtZero.TryGetValue("base_link", out ReconScanManifest.Rigid baseInFrame)) return baseInFrame;
            if (manifest.Frame == "base_link") return new ReconScanManifest.Rigid(CoreVec.Zero, System.Numerics.Quaternion.Identity);
            throw new InvalidDataException($"the export is in '{manifest.Frame}' and gives no urdf_links_at_zero[\"base_link\"] to place it at the arm base");
        }

        /// <summary>
        /// Core's JetRover default, after checking that <c>jetrover.json</c> (what RobotHost and the URDF use) has the same
        /// link lengths: the FK check would otherwise prove a frame nothing else uses.
        /// </summary>
        private static RobotArmProfile CheckedProfile()
        {
            RobotArmProfile p = RobotArmProfile.JetRoverMeasuredDefault;
            var json = (Dictionary<string, object>)ReconScanManifest.MiniJson.Parse(File.ReadAllText(ProfileFile));
            foreach ((string key, float value) in new[] { ("baseHeight", p.BaseHeight), ("proximalLinkLength", p.ProximalLinkLength), ("distalLinkLength", p.DistalLinkLength) })
            {
                double file = Convert.ToDouble(json[key], CultureInfo.InvariantCulture);
                if (Math.Abs(file - value) > 1e-6) throw new InvalidDataException($"{ProfileFile}: {key} {file} but Core's JetRover default has {value}; the check below would use the wrong arm");
            }
            return p;
        }

        /// <summary>The rig's shoulder pivot must sit <c>baseHeight</c> above <c>baseAnchor</c>, or the anchor is not <c>base_link</c>.</summary>
        private static void CheckRigHeight(JetRoverOperatorBridge bridge, Transform armBase, in RobotArmProfile profile)
        {
            var rig = new SerializedObject(bridge).FindProperty("armRig").objectReferenceValue as JetRoverArmRig;
            var shoulder = new SerializedObject(rig).FindProperty("lowerPitchPivot")?.objectReferenceValue as Transform;
            if (shoulder == null)
            {
                Debug.LogWarning($"{Tag} the rig has no lowerPitchPivot; the anchor's height is not checked");
                return;
            }
            Vector3 local = armBase.InverseTransformPoint(shoulder.position);
            // Only the height is the frame's: the drawn rig puts its shoulder a little to the side of the yaw axis (its
            // ShoulderOffset, copied from TeleopVR), which the profile, the IK and the URDF do not have.
            Debug.Log($"{Tag} the rig's shoulder pivot is {local.y * 1000f:F1} mm above baseAnchor (the profile's baseHeight is {profile.BaseHeight * 1000f:F1} mm), " +
                $"and drawn {new Vector2(local.x, local.z).magnitude * 1000f:F1} mm to the side of the yaw axis (Unity x {local.x * 1000f:F1}, z {local.z * 1000f:F1} mm; the profile has none)");
            if (Mathf.Abs(local.y - profile.BaseHeight) > 0.002f)
                throw new InvalidOperationException("JetRoverArmRig.baseAnchor is not the profile's arm frame (base_link): the scan would be placed wrong");
        }

        /// <summary>
        /// FK of each check point's reading against the scan's gripper position, both in <c>base_link</c>. Returns the
        /// largest gap with the export's joint offsets; fails above <see cref="CheckToleranceMetres"/> when
        /// <paramref name="enforce"/>.
        /// </summary>
        internal static float CheckPoints(ReconScanManifest manifest, ReconScanManifest.Rigid frameToBase, in RobotArmProfile profile, bool enforce)
        {
            float worst = 0f, worstRaw = 0f, worstDeg = 0f, worstDegRaw = 0f;
            int n = 0;
            foreach (ReconScanManifest.CheckPoint cp in manifest.CheckPoints)
            {
                if (cp.Link != "gripper_link")
                {
                    Debug.Log($"{Tag} check point on {cp.Link}: only gripper_link (the wrist pivot) is checked");
                    continue;
                }
                (float yaw, float prox, float dist) raw = Reading(manifest, cp, false), off = Reading(manifest, cp, true);
                CoreVec scan = frameToBase.ApplyInverse(cp.Position);
                float withOffsets = CoreVec.Distance(ArmKinematics.Forward(profile, off.yaw, off.prox, off.dist), scan);
                float readingsOnly = CoreVec.Distance(ArmKinematics.Forward(profile, raw.yaw, raw.prox, raw.dist), scan);
                worst = Math.Max(worst, withOffsets);
                worstRaw = Math.Max(worstRaw, readingsOnly);
                string turn = "";
                if (cp.Rotation.HasValue)
                {
                    SQuat scanRotation = SQuat.Concatenate(cp.Rotation.Value, SQuat.Conjugate(frameToBase.Rotation)); // base_from_frame * frame_from_link
                    float degOff = AngleDegrees(GripperRotation(manifest, cp, true), scanRotation), degRaw = AngleDegrees(GripperRotation(manifest, cp, false), scanRotation);
                    worstDeg = Math.Max(worstDeg, degOff);
                    worstDegRaw = Math.Max(worstDegRaw, degRaw);
                    turn = $"; orientation {degOff:F2} deg with the offsets, {degRaw:F1} deg alone";
                }
                Debug.Log($"{Tag} check point {n}: FK {withOffsets * 1000f:F2} mm from the scan's gripper with its joint offsets, {readingsOnly * 1000f:F1} mm with the readings alone{turn} ({Short(cp.Source)})");
                n++;
            }
            if (n == 0)
            {
                Debug.LogWarning($"{Tag} no gripper_link check points: the frame is not checked");
                return 0f;
            }
            Debug.Log($"{Tag} frame residual over {n} check points: at most {worst * 1000f:F2} mm and {worstDeg:F2} deg with the scan's joint offsets; " +
                $"at most {worstRaw * 1000f:F1} mm and {worstDegRaw:F1} deg with the readings alone (where the drawn arm sits relative to the scan)");
            if (enforce && worst > CheckToleranceMetres)
                throw new InvalidDataException($"FK is {worst * 1000f:F1} mm from the scan's own gripper positions (limit {CheckToleranceMetres * 1000f:F0} mm): the export's frame is not base_link as this importer reads it");
            if (enforce && worstDeg > CheckToleranceDegrees)
                throw new InvalidDataException($"FK's gripper orientation is {worstDeg:F2} deg from the scan's (limit {CheckToleranceDegrees:F0} deg): the joint mapping or the frame is not what this importer reads");
            return worst;
        }

        /// <summary>A check point's base yaw, shoulder and elbow (profile radians), with or without the export's offsets.</summary>
        internal static (float, float, float) Reading(ReconScanManifest manifest, ReconScanManifest.CheckPoint cp, bool withOffsets)
        {
            float Joint(string name, int defaultMotor)
            {
                int motor = manifest.JointMotorIds.TryGetValue(name, out int m) ? m : defaultMotor;
                if (!cp.JointsRad.TryGetValue(motor.ToString(CultureInfo.InvariantCulture), out double rad)) throw new InvalidDataException($"check point lacks motor {motor} ({name})");
                double offset = withOffsets && manifest.JointOffsetsDeg.TryGetValue(name, out double deg) ? deg * Math.PI / 180.0 : 0.0;
                return (float)(rad + offset);
            }
            return (Joint("base_yaw", 1), Joint("proximal", 2), Joint("distal", 3));
        }

        /// <summary>
        /// <c>gripper_link</c>'s orientation in <c>base_link</c> by the URDF's chain: yaw about z, then the shoulder, elbow and
        /// wrist about -y (their axes are <c>0 -1 0</c>), then roll about x.
        /// </summary>
        private static SQuat GripperRotation(ReconScanManifest manifest, ReconScanManifest.CheckPoint cp, bool withOffsets)
        {
            float Joint(string name, int defaultMotor)
            {
                int motor = manifest.JointMotorIds.TryGetValue(name, out int m) ? m : defaultMotor;
                double rad = cp.JointsRad.TryGetValue(motor.ToString(CultureInfo.InvariantCulture), out double r) ? r : 0.0;
                double offset = withOffsets && manifest.JointOffsetsDeg.TryGetValue(name, out double deg) ? deg * Math.PI / 180.0 : 0.0;
                return (float)(rad + offset);
            }
            float pitch = Joint("proximal", 2) + Joint("distal", 3) + Joint("wrist", 4);
            SQuat yaw = SQuat.CreateFromAxisAngle(CoreVec.UnitZ, Joint("base_yaw", 1));
            SQuat bend = SQuat.CreateFromAxisAngle(-CoreVec.UnitY, pitch);
            SQuat roll = SQuat.CreateFromAxisAngle(CoreVec.UnitX, Joint("roll", 5));
            return yaw * bend * roll;
        }

        private static float AngleDegrees(SQuat a, SQuat b)
        {
            float dot = Math.Abs(SQuat.Dot(SQuat.Normalize(a), SQuat.Normalize(b)));
            return (float)(2.0 * Math.Acos(Math.Min(1.0, dot)) * 180.0 / Math.PI);
        }

        private static string Short(string s) => string.IsNullOrEmpty(s) ? "no source" : s.Length <= 90 ? s : s.Substring(0, 90) + "...";

        /// <summary>
        /// One part as a Mesh asset: positions and normals into <c>base_link</c> then Unity's axes, UVs as they are (v = 0 is
        /// the image's bottom row in both), triangles reversed. An asset already at <paramref name="path"/> is refilled, so
        /// its GUID (and the scene's reference) stays. <paramref name="agree"/>: the share of triangles facing along their normals.
        /// </summary>
        private static Mesh SaveMesh(string path, string name, ReconScanManifest.Buffers b, ReconScanManifest.Rigid frameToBase, out float agree)
        {
            int n = b.Positions.Length;
            var vertices = new Vector3[n];
            var normals = new Vector3[n];
            var uv = new Vector2[n];
            for (int i = 0; i < n; i++)
            {
                vertices[i] = CoordConversion.ToUnity(frameToBase.ApplyInverse(b.Positions[i]));
                normals[i] = CoordConversion.ToUnity(frameToBase.RotateInverse(b.Normals[i])).normalized;
                uv[i] = new Vector2(b.Uv[2 * i], b.Uv[2 * i + 1]);
            }
            var indices = new int[b.Indices.Length];
            int along = 0, triangles = indices.Length / 3;
            for (int t = 0; t < indices.Length; t += 3)
            {
                int i0 = (int)b.Indices[t], i1 = (int)b.Indices[t + 2], i2 = (int)b.Indices[t + 1];
                indices[t] = i0;
                indices[t + 1] = i1;
                indices[t + 2] = i2;
                Vector3 face = Vector3.Cross(vertices[i1] - vertices[i0], vertices[i2] - vertices[i0]);
                if (Vector3.Dot(face, normals[i0] + normals[i1] + normals[i2]) > 0f) along++;
            }
            agree = triangles == 0 ? 0f : (float)along / triangles;

            var mesh = AssetDatabase.LoadAssetAtPath<Mesh>(path);
            bool created = mesh == null;
            if (created) mesh = new Mesh();
            mesh.Clear();
            mesh.name = name;
            mesh.indexFormat = n > 65535 ? IndexFormat.UInt32 : IndexFormat.UInt16;
            mesh.vertices = vertices;
            mesh.normals = normals;
            mesh.uv = uv;
            mesh.SetIndices(indices, MeshTopology.Triangles, 0, true);
            mesh.RecalculateBounds();
            if (created) AssetDatabase.CreateAsset(mesh, path);
            // Nothing reads the vertices at run time: not keeping a CPU copy halves its memory on the headset.
            var so = new SerializedObject(mesh);
            so.FindProperty("m_IsReadable").boolValue = false;
            so.ApplyModifiedPropertiesWithoutUndo();
            EditorUtility.SetDirty(mesh);
            return mesh;
        }

        /// <summary>
        /// The part's PNG as a Texture2D asset: sRGB, clamped, ASTC 6x6, with mipmaps capped at
        /// <see cref="AtlasMipLevels"/> (the export's blocks have <see cref="AtlasPaddingTexels"/> of padding, so later levels
        /// mix neighbouring blocks) and none at all for <see cref="NoMipParts"/>. The importer cannot cap a mip chain, so the
        /// levels are made here (box filter in linear light) and compressed once, for every platform. An asset already at
        /// <paramref name="path"/> is overwritten in place, so its GUID stays.
        /// </summary>
        private static Texture2D SaveTexture(string source, ReconScanManifest.Part part, string path)
        {
            var decoded = new Texture2D(2, 2, TextureFormat.RGBA32, false);
            if (!decoded.LoadImage(File.ReadAllBytes(Path.Combine(source, part.Texture)))) throw new InvalidDataException($"{part.Texture}: not a PNG");
            int w = decoded.width, h = decoded.height;
            if (w > 4096 || h > 4096) throw new InvalidDataException($"{part.Texture}: {w}x{h}, over the 4096 the format allows");
            Color32[] top = decoded.GetPixels32();
            Object.DestroyImmediate(decoded);

            int full = 1 + (int)Math.Floor(Math.Log(Math.Max(w, h), 2));
            int levels = NoMipParts.Contains(part.Name) ? 1 : Math.Min(AtlasMipLevels, full);
            var texture = new Texture2D(w, h, TextureFormat.RGBA32, levels, false) { name = part.Name };
            texture.SetPixels32(top, 0);
            Color32[] previous = top;
            for (int level = 1, pw = w, ph = h; level < levels; level++)
            {
                int nw = Math.Max(1, pw / 2), nh = Math.Max(1, ph / 2);
                previous = HalveSrgb(previous, pw, ph, nw, nh);
                texture.SetPixels32(previous, level);
                pw = nw;
                ph = nh;
            }
            texture.Apply(false, false);
            EditorUtility.CompressTexture(texture, TextureFormat.ASTC_6x6, TextureCompressionQuality.Best);
            texture.wrapMode = TextureWrapMode.Clamp;
            texture.filterMode = levels > 1 ? FilterMode.Trilinear : FilterMode.Bilinear;
            texture.anisoLevel = levels > 1 ? 4 : 1;

            var existing = AssetDatabase.LoadAssetAtPath<Texture2D>(path);
            if (existing != null)
            {
                EditorUtility.CopySerialized(texture, existing);
                Object.DestroyImmediate(texture);
                texture = existing;
            }
            else
            {
                AssetDatabase.CreateAsset(texture, path);
            }
            var so = new SerializedObject(texture);
            so.FindProperty("m_IsReadable").boolValue = false; // no CPU copy on the headset
            so.ApplyModifiedPropertiesWithoutUndo();
            EditorUtility.SetDirty(texture);
            Debug.Log($"{Tag} {part.Name}: texture {w}x{h}, ASTC 6x6, {levels} mip level(s)");
            return texture;
        }

        private static float[] srgbToLinear;

        /// <summary>One mip level from the one above: each texel the mean of its 2x2 parents, averaged in linear light.</summary>
        private static Color32[] HalveSrgb(Color32[] src, int sw, int sh, int dw, int dh)
        {
            if (srgbToLinear == null)
            {
                srgbToLinear = new float[256];
                for (int i = 0; i < 256; i++) srgbToLinear[i] = Mathf.GammaToLinearSpace(i / 255f);
            }
            var dst = new Color32[dw * dh];
            for (int y = 0; y < dh; y++)
            {
                int y0 = Math.Min(2 * y, sh - 1), y1 = Math.Min(2 * y + 1, sh - 1);
                for (int x = 0; x < dw; x++)
                {
                    int x0 = Math.Min(2 * x, sw - 1), x1 = Math.Min(2 * x + 1, sw - 1);
                    Color32 a = src[y0 * sw + x0], b = src[y0 * sw + x1], c = src[y1 * sw + x0], d = src[y1 * sw + x1];
                    byte Mean(byte p, byte q, byte r, byte t)
                    {
                        float linear = (srgbToLinear[p] + srgbToLinear[q] + srgbToLinear[r] + srgbToLinear[t]) * 0.25f;
                        return (byte)Mathf.Clamp(Mathf.RoundToInt(Mathf.LinearToGammaSpace(linear) * 255f), 0, 255);
                    }
                    dst[y * dw + x] = new Color32(Mean(a.r, b.r, c.r, d.r), Mean(a.g, b.g, c.g, d.g), Mean(a.b, b.b, c.b, d.b), 255);
                }
            }
            return dst;
        }

        private static Material SaveMaterial(string path, Shader shader, Texture2D texture, bool doubleSided)
        {
            var material = AssetDatabase.LoadAssetAtPath<Material>(path);
            if (material == null)
            {
                material = new Material(shader);
                AssetDatabase.CreateAsset(material, path);
            }
            material.shader = shader;
            material.SetTexture("_BaseMap", texture);
            material.SetColor("_BaseColor", Color.white);
            material.SetFloat("_Cull", doubleSided ? (float)CullMode.Off : (float)CullMode.Back);
            material.doubleSidedGI = doubleSided;
            EditorUtility.SetDirty(material);
            return material;
        }

        /// <summary>Deletes this scan's generated assets for parts the export no longer has (or now marks optional).</summary>
        private static void RemoveStale(string folder, HashSet<string> kept)
        {
            foreach (string sub in new[] { "Meshes", "Textures", "Materials" })
            {
                foreach (string guid in AssetDatabase.FindAssets("", new[] { $"{folder}/{sub}" }))
                {
                    string path = AssetDatabase.GUIDToAssetPath(guid);
                    if (!kept.Contains(Path.GetFileNameWithoutExtension(path)))
                    {
                        AssetDatabase.DeleteAsset(path);
                        Debug.Log($"{Tag} removed stale {path}");
                    }
                }
            }
        }

        // ---- preview (just unity-preview-recon-xr) ----

        private static readonly (string Name, Vector3 From, Vector3 To, float Fov)[] Views =
        {
            // The operator's default view (LabCapture's 1_operator): standing at the console, looking at the arm.
            ("01-operator", new Vector3(0f, 1.62f, -0.05f), new Vector3(0.25f, 1.12f, 0.9f), 76f),
            // Closer: beside the arm, the scanned table and its objects in front of it (set from the arm base below).
            ("02-table", Vector3.zero, Vector3.zero, 60f),
            // The whole scan from above and behind the operator.
            ("03-overview", Vector3.zero, Vector3.zero, 70f),
        };

        /// <summary>
        /// Batch entry point (<c>just unity-preview-recon-xr</c>): renders the JetRover scene with its scan from three
        /// viewpoints into <c>-teleopPreviewDir &lt;dir&gt;</c>. The commanded arm is posed at the first check point's
        /// reading (what the headset would draw for it) and a small sphere marks where the scan's calibration put the wrist
        /// pivot for that reading. Nothing is saved.
        /// </summary>
        public static void Preview()
        {
            try
            {
                string dir = Arg("-teleopPreviewDir") ?? throw new ArgumentException("-teleopPreviewDir <dir> is required");
                EditorSceneManager.OpenScene(XrLabSceneBuilder.ScenePath, OpenSceneMode.Single);
                Transform root = SceneManager.GetActiveScene().GetRootGameObjects().FirstOrDefault(g => g.name == RootName)?.transform
                    ?? throw new InvalidOperationException($"{XrLabSceneBuilder.ScenePath} has no {RootName}: run just unity-recon-scan-xr first");
                var bridge = Object.FindAnyObjectByType<JetRoverOperatorBridge>(FindObjectsInactive.Include);
                Transform armBase = XrJetRoverWorldSetup.ArmBase(bridge);
                PoseAtCheckPoint(root, armBase);
                HideWorldTwin();

                Directory.CreateDirectory(dir);
                Vector3 a = armBase.position;
                var go = new GameObject("ReconPreviewCamera");
                var cam = go.AddComponent<Camera>();
                cam.nearClipPlane = 0.02f;
                cam.farClipPlane = 50f;
                foreach ((string name, Vector3 from, Vector3 to, float fov) v in Views)
                {
                    (Vector3 from, Vector3 to) = v.name switch
                    {
                        "02-table" => (a + new Vector3(-0.35f, 0.32f, -0.30f), a + new Vector3(0.05f, -0.18f, 0.35f)),
                        "03-overview" => (a + new Vector3(0.9f, 1.5f, -1.4f), a + new Vector3(0f, -0.2f, 0.2f)),
                        _ => (v.from, v.to),
                    };
                    go.transform.SetPositionAndRotation(from, Quaternion.LookRotation(to - from, Vector3.up));
                    cam.fieldOfView = v.fov;
                    Texture2D image = LabCapture.Render(cam, 1600, 1200);
                    string file = Path.Combine(dir, v.name + ".png");
                    File.WriteAllBytes(file, image.EncodeToPNG());
                    Object.DestroyImmediate(image);
                    Debug.Log($"{Tag} preview {file}");
                }
                Object.DestroyImmediate(go);
                Debug.Log($"{Tag} PASS: previews in {dir}");
                EditorApplication.Exit(0);
            }
            catch (Exception e)
            {
                Debug.LogError($"{Tag} FAILED: {e}");
                EditorApplication.Exit(1);
            }
        }

        /// <summary>
        /// Hides the Isaac world twin's objects and ghosts, as the app does until RobotHost poses them (and always on the
        /// real robot, which reports no world): in the editor they all sit at the scene file's defaults around the arm.
        /// </summary>
        private static void HideWorldTwin()
        {
            foreach (SerialChainWorldTwin twin in Object.FindObjectsByType<SerialChainWorldTwin>(FindObjectsInactive.Include))
            {
                var so = new SerializedObject(twin);
                foreach (string list in new[] { "objects", "ghosts" })
                {
                    SerializedProperty items = so.FindProperty(list);
                    for (int i = 0; items != null && i < items.arraySize; i++)
                        if (items.GetArrayElementAtIndex(i).objectReferenceValue is Component c) c.gameObject.SetActive(false);
                }
            }
        }

        /// <summary>Poses every JetRover rig at the first check point's reading and marks the scan's wrist pivot for it.</summary>
        private static void PoseAtCheckPoint(Transform root, Transform armBase)
        {
            // Assets/Teleop/Lab/Generated/Recon/<id>/Meshes/<part>.asset
            string[] meshPath = root.GetComponentsInChildren<MeshFilter>().Select(f => AssetDatabase.GetAssetPath(f.sharedMesh)).FirstOrDefault(p => !string.IsNullOrEmpty(p))?.Split('/');
            string id = meshPath != null && meshPath.Length >= 3 ? meshPath[meshPath.Length - 3] : null;
            string source = id == null ? null : Path.Combine(SourceFolder, id);
            if (source == null || !File.Exists(Path.Combine(source, "manifest.json")))
            {
                Debug.LogWarning($"{Tag} no source manifest for the scan: the arm stays as the scene has it");
                return;
            }
            ReconScanManifest manifest = ReconScanManifest.Load(source);
            ReconScanManifest.CheckPoint cp = manifest.CheckPoints.FirstOrDefault(c => c.Link == "gripper_link");
            if (cp == null) return;
            (float yaw, float prox, float dist) = Reading(manifest, cp, false);
            int motor = manifest.JointMotorIds.TryGetValue("wrist", out int w) ? w : 4;
            float wrist = cp.JointsRad.TryGetValue(motor.ToString(CultureInfo.InvariantCulture), out double wr) ? (float)wr : 0f;
            foreach (JetRoverArmRig rig in Object.FindObjectsByType<JetRoverArmRig>(FindObjectsInactive.Exclude))
                rig.ApplyAngles(yaw, prox, dist, wrist, false);

            var marker = GameObject.CreatePrimitive(PrimitiveType.Sphere);
            marker.name = "ReconPreviewWristMarker";
            Object.DestroyImmediate(marker.GetComponent<Collider>());
            marker.transform.localScale = Vector3.one * 0.015f;
            marker.transform.position = armBase.TransformPoint(CoordConversion.ToUnity(FrameToBase(manifest).ApplyInverse(cp.Position)));
            var mat = new Material(Shader.Find("Universal Render Pipeline/Unlit")) { color = new Color(1f, 0.1f, 0.6f) };
            mat.SetColor("_BaseColor", new Color(1f, 0.1f, 0.6f));
            marker.GetComponent<MeshRenderer>().sharedMaterial = mat;
            Debug.Log($"{Tag} preview: arm at the first check point's reading (yaw {yaw * Mathf.Rad2Deg:F1}, shoulder {prox * Mathf.Rad2Deg:F1}, elbow {dist * Mathf.Rad2Deg:F1}, wrist {wrist * Mathf.Rad2Deg:F1} deg); magenta sphere = the scan's wrist pivot for it");
        }

        private static string Arg(string name)
        {
            string[] args = Environment.GetCommandLineArgs();
            for (int i = 0; i < args.Length - 1; i++)
            {
                if (args[i] == name) return args[i + 1];
            }
            return null;
        }
    }
}
