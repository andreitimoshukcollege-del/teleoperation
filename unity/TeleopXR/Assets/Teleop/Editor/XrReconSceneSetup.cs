using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using Teleop.Bridge;
using Teleop.Core.Reconstruction;
using Teleop.RobotArm.Kinematics;
using Teleop.RobotArm.Types;
using TMPro;
using Unity.XR.CoreUtils;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.Rendering;
using UnityEngine.SceneManagement;
using CoreVec = System.Numerics.Vector3;
using Debug = UnityEngine.Debug;
using Object = UnityEngine.Object;
using SQuat = System.Numerics.Quaternion;

// C# 9: block-scoped namespace only, like the rest of unity/.
namespace Teleop.XR.Editor
{
    /// <summary>
    /// The scene scan on the headset (docs/adr/0040 amendment 3, item 6), editor side.
    /// <list type="bullet">
    /// <item><see cref="Apply"/>, from <see cref="XrJetRoverWorldSetup.Apply"/> (<c>just unity-world-jetrover-xr</c>): the
    /// <see cref="RootName"/> root with a <see cref="ReconSceneBridge"/> at the arm's base anchor (the world twin's frame), the
    /// bench's top and ESD mat as what it hides while a scan is shown, and the SCAN switch (<see cref="ReconSceneButton"/>)
    /// left of the twin's arm switches. Nothing of a scan is in the scene: the app loads the file the PC pushes
    /// (<c>just push-galaxy-scene</c>) while it runs.</item>
    /// <item><see cref="Preview"/> (<c>just unity-preview-recon-xr</c>): loads a scan file through the same runtime path,
    /// checks its frame against Teleop.RobotArm's FK with the scan's own check points, renders three views and times the
    /// scan's drawing. Nothing is saved.</item>
    /// </list>
    /// </summary>
    public static class XrReconSceneSetup
    {
        public const string RootName = "JetRoverReconScene";

        /// <summary>The phase-1 root with a scan baked into the scene; <see cref="Apply"/> removes it.</summary>
        public const string LegacyRootName = "JetRoverReconScan";

        public const string SwitchName = "ScanSwitch";

        /// <summary>The bench parts the scan's table replaces (LabRoom.BuildBench's Bench/Top and Bench/EsdMat).</summary>
        public static readonly string[] BenchPartNames = { "Top", "EsdMat" };

        /// <summary>FK against the scan's own calibration, offsets included, must land this close.</summary>
        public const float CheckToleranceMetres = 0.010f;

        /// <summary>FK's gripper orientation against the scan's (which, unlike the position, includes the wrist joint).</summary>
        public const float CheckToleranceDegrees = 1.0f;

        private const string Tag = "[recon-scene]";

        /// <summary>The scan root, its switch and its template material, replacing any earlier ones.</summary>
        public static ReconSceneBridge Apply(JetRoverOperatorBridge bridge, XROrigin origin)
        {
            Transform armBase = XrJetRoverWorldSetup.ArmBase(bridge);
            Scene scene = SceneManager.GetActiveScene();
            foreach (GameObject old in scene.GetRootGameObjects().Where(g => g.name == RootName || g.name == LegacyRootName).ToArray())
            {
                if (old.name == LegacyRootName) Debug.Log($"{Tag} removed the baked scan root {LegacyRootName}");
                Object.DestroyImmediate(old);
            }

            var root = new GameObject(RootName).transform;
            root.SetPositionAndRotation(armBase.position, armBase.rotation);
            var recon = root.gameObject.AddComponent<ReconSceneBridge>();

            Material template = Template();
            XrFr3SceneBuilder.SetReference(recon, "unlitTemplate", template);
            XrFr3SceneBuilder.SetReferences(recon, "hideWhileShown", BenchRenderers(scene));

            BuildSwitch(root, recon, origin);
            XrJetRoverWorldSetup.WarnOverlaps(root);
            Transform[] controls = BenchControls(scene);
            XrFr3SceneBuilder.SetReferences(recon, "liftWhileShown", controls.Cast<Object>().ToArray());
            Debug.Log($"{Tag} {RootName} at the arm base {armBase.position:F3}: loads {ReconSceneBridge.FolderName}/{ReconSceneBridge.FileName} from the app's storage; hides {string.Join(", ", BenchPartNames)} while shown; raises {controls.Length} bench controls onto the scanned surface while shown");
            return recon;
        }

        /// <summary>
        /// The bench's controls, each as the one transform that moves it with its labels: every button (a transform with a
        /// child named Plinth: the console's, the twin switches, power and pause, the course's, RECORD and the world buttons,
        /// SCAN) and every slider, standing on the bench top within the bench's footprint. While a scan is shown the
        /// ReconSceneBridge raises them onto the scanned surface (its liftWhileShown), so the table never buries their labels.
        /// </summary>
        internal static Transform[] BenchControls(Scene scene)
        {
            float top = LabLayout.BenchTop;
            return scene.GetRootGameObjects()
                .SelectMany(g => g.GetComponentsInChildren<Transform>(true))
                .Where(t => t.Find("Plinth") != null || t.GetComponent<SpeedSlider>() != null)
                .Where(t => Mathf.Abs(t.position.y - top) < 0.01f
                            && Mathf.Abs(t.position.x - LabLayout.ArmBase.x) < LabLayout.BenchHalfWidth + 0.05f
                            && t.position.z > LabLayout.BenchNearZ - 0.05f && t.position.z < LabLayout.BenchNearZ + LabLayout.BenchDepth + 0.05f)
                .OrderBy(t => t.name, StringComparer.Ordinal).ThenBy(t => t.position.x).ThenBy(t => t.position.z)
                .ToArray();
        }

        /// <summary>The scan's shader (Assets/Teleop/Shaders/ReconScene.shader): unlit cost, shaded from the file's normals.</summary>
        public const string ShaderName = "Teleop/ReconScene";

        /// <summary>The asset every scan part's material is copied from; the scene's reference to it keeps the shader in the player.</summary>
        public const string TemplatePath = LabPaths.Materials + "/ReconSceneUnlit.mat";

        /// <summary>The template material, made afresh (same asset, same GUID) whenever its shader is not <see cref="ShaderName"/>.</summary>
        private static Material Template()
        {
            Shader shader = Shader.Find(ShaderName) ?? throw new InvalidOperationException($"shader '{ShaderName}' not found (Assets/Teleop/Shaders/ReconScene.shader)");
            LabPaths.EnsureFolder(LabPaths.Materials);
            var fresh = new Material(shader) { name = "ReconSceneUnlit" };
            fresh.SetColor("_BaseColor", Color.white);
            fresh.SetFloat("_Cull", (float)CullMode.Off);
            fresh.SetFloat("_Shade", 1f);
            fresh.globalIlluminationFlags = MaterialGlobalIlluminationFlags.EmissiveIsBlack;
            fresh.doubleSidedGI = true;
            Material m = AssetDatabase.LoadAssetAtPath<Material>(TemplatePath);
            if (m == null)
            {
                AssetDatabase.CreateAsset(fresh, TemplatePath);
                return fresh;
            }
            if (m.shader != shader)
            {
                EditorUtility.CopySerialized(fresh, m);
                Debug.Log($"{Tag} {TemplatePath} now uses {ShaderName}");
            }
            Object.DestroyImmediate(fresh);
            m.SetColor("_BaseColor", Color.white);
            m.SetFloat("_Cull", (float)CullMode.Off);
            EditorUtility.SetDirty(m);
            return m;
        }

        /// <summary>The lab bench's top and ESD mat: exactly one renderer each, or the setup fails.</summary>
        private static Object[] BenchRenderers(Scene scene)
        {
            var found = new List<Object>();
            foreach (string name in BenchPartNames)
            {
                MeshRenderer[] matches = scene.GetRootGameObjects()
                    .SelectMany(g => g.GetComponentsInChildren<MeshRenderer>(true))
                    .Where(r => r.gameObject.name == name && r.transform.parent != null && r.transform.parent.name == "Room")
                    .ToArray();
                if (matches.Length != 1) throw new InvalidOperationException($"expected one bench part '{name}' under the lab's Room, found {matches.Length}");
                found.Add(matches[0]);
            }
            return found.ToArray();
        }

        /// <summary>
        /// Where SCAN stands: the console's network row (XrControlSetup.BuildConsole: LAG, JITTER and LOSS from x = -0.75,
        /// z = BenchNearZ + 0.48), 0.13 m right of LOSS and behind the last predictor button. Out of the arm's reach (0.48 m
        /// from its base), seen over the power button's label, and clear of the real column, which the 12-03 scan puts at
        /// x 0.29 to 0.64, z 0.13 to 0.34: the right wing's buttons are inside it or behind it from the operator's eye. Not beside
        /// the twin's switches: left of PREDICTED is the power button, and right of MEASURED is the arm's reach.
        /// </summary>
        internal static Vector3 SwitchPosition => new Vector3(-0.42f, LabLayout.BenchTop, LabLayout.BenchNearZ + 0.48f);

        /// <summary>SCAN, a switch like the twin's (XrControlSetup.BuildTwinSwitches), at <see cref="SwitchPosition"/>.</summary>
        private static void BuildSwitch(Transform parent, ReconSceneBridge recon, XROrigin origin)
        {
            var button = new GameObject(SwitchName).transform;
            button.SetParent(parent, true);
            button.SetPositionAndRotation(SwitchPosition, Quaternion.identity);

            GameObject plinth = GameObject.CreatePrimitive(PrimitiveType.Cube);
            plinth.name = "Plinth";
            plinth.transform.SetParent(button, false);
            plinth.transform.localPosition = new Vector3(0f, 0.01f, 0f);
            plinth.transform.localScale = new Vector3(0.06f, 0.02f, 0.06f);
            plinth.GetComponent<Renderer>().sharedMaterial = LabMaterials.Lit("MotionButtonPlinth", new Color(0.06f, 0.062f, 0.068f), 0.6f, 0.5f);
            GameObject cap = GameObject.CreatePrimitive(PrimitiveType.Cylinder);
            cap.name = "Cap";
            cap.transform.SetParent(button, false);
            cap.transform.localPosition = new Vector3(0f, 0.025f, 0f);
            cap.transform.localScale = new Vector3(0.036f, 0.005f, 0.036f);
            cap.GetComponent<Renderer>().sharedMaterial = LabMaterials.Unlit("TwinSwitchCap", Color.white);
            foreach (Collider collider in button.GetComponentsInChildren<Collider>()) Object.DestroyImmediate(collider);

            var violet = new Color(0.56f, 0.36f, 0.96f);
            TextMeshPro label = LabParts.Label("Label", button, new Vector3(0f, 0.006f, -0.042f), Quaternion.Euler(60f, 0f, 0f),
                "SCAN", 0.11f, violet, new Vector2(0.085f, 0.02f), TextAlignmentOptions.Center, FontStyles.Bold);
            // Right of the plinth, leaning back, wrapping at 0.2 m and growing away from the operator.
            TextMeshPro info = LabParts.Label("Info", button, new Vector3(0.04f, 0.004f, -0.02f), Quaternion.Euler(50f, 0f, 0f),
                "no scan", 0.08f, new Color(0.8f, 0.72f, 1f), new Vector2(0.2f, 0.03f), TextAlignmentOptions.BottomLeft);
            info.textWrappingMode = TextWrappingModes.Normal;
            info.rectTransform.pivot = Vector2.zero;

            var toggle = button.gameObject.AddComponent<ReconSceneButton>();
            XrFr3SceneBuilder.SetReference(toggle, "scan", recon);
            XrFr3SceneBuilder.SetReference(toggle, "origin", origin);
            XrFr3SceneBuilder.SetReference(toggle, "cap", cap.GetComponent<Renderer>());
            XrFr3SceneBuilder.SetReference(toggle, "label", label);
            XrFr3SceneBuilder.SetReference(toggle, "info", info);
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
            // The SCAN switch and its info lines, from where the operator stands (set from the switch below).
            ("04-scan-switch", Vector3.zero, Vector3.zero, 50f),
            // Close up: the console's rows, the twin switches and the power button where the scanned table meets them.
            ("05-console", Vector3.zero, Vector3.zero, 55f),
        };

        /// <summary>
        /// Batch entry point (<c>just unity-preview-recon-xr</c>): <c>-teleopReconFile &lt;scan file&gt; -teleopPreviewDir
        /// &lt;dir&gt;</c>. Loads the file into the scene's <see cref="ReconSceneBridge"/> as the app does, checks the frame with
        /// the check points (fails above <see cref="CheckToleranceMetres"/>), poses the arm at the first check point's reading
        /// with a magenta sphere where the scan puts the wrist pivot, renders five views (the last two of the SCAN switch and the console), and times the operator's view with
        /// and without the scan (<c>timing.txt</c>). Nothing is saved.
        /// </summary>
        public static void Preview()
        {
            try
            {
                string file = Arg("-teleopReconFile") ?? throw new ArgumentException("-teleopReconFile <scan file> is required");
                string dir = Arg("-teleopPreviewDir") ?? throw new ArgumentException("-teleopPreviewDir <dir> is required");
                EditorSceneManager.OpenScene(XrLabSceneBuilder.ScenePath, OpenSceneMode.Single);
                var recon = Object.FindAnyObjectByType<ReconSceneBridge>(FindObjectsInactive.Include)
                    ?? throw new InvalidOperationException($"{XrLabSceneBuilder.ScenePath} has no ReconSceneBridge: run just unity-world-jetrover-xr");
                var bridge = Object.FindAnyObjectByType<JetRoverOperatorBridge>(FindObjectsInactive.Include);
                Transform armBase = XrJetRoverWorldSetup.ArmBase(bridge);

                byte[] data = File.ReadAllBytes(file);
                var watch = Stopwatch.StartNew();
                recon.LoadNow(data);
                recon.Visible = true;
                double loadMs = watch.Elapsed.TotalMilliseconds;
                ReconScan scan = recon.Scan;
                Debug.Log($"{Tag} loaded '{scan.ScanId}' from {file}: {data.Length} bytes, {recon.TriangleCount} triangles drawn, " +
                          $"{recon.TextureBytes / (1024.0 * 1024.0):F1} MiB of textures, {loadMs:F0} ms in the editor; {(recon.OffsetWarning.Length > 0 ? recon.OffsetWarning : "joint offsets agree with the app's profile")}");

                var so = new SerializedObject(recon);
                SerializedProperty liftProperty = so.FindProperty("liftWhileShown");
                var lifts = new List<string>();
                for (int i = 0; liftProperty != null && i < liftProperty.arraySize && i < recon.Lifts.Count; i++)
                {
                    if (recon.Lifts[i] > 0f && liftProperty.GetArrayElementAtIndex(i).objectReferenceValue is Transform t)
                        lifts.Add($"{t.name} {recon.Lifts[i] * 1000f:F1}");
                }
                Debug.Log($"{Tag} {lifts.Count} of {recon.Lifts.Count} bench controls raised onto the scanned surface (mm): {string.Join(", ", lifts)}");

                ReconScanManifest manifest = ReconScanManifest.FromJson(scan.ManifestJson, file);
                if (scan.Frame != "base_link") throw new InvalidDataException($"the scan is in '{scan.Frame}'; the headset places it at base_link");
                CheckRigHeight(bridge, armBase, CheckedProfile());
                CheckPoints(manifest, CheckedProfile());
                PoseAtCheckPoint(manifest, armBase);
                HideWorldTwin();

                Directory.CreateDirectory(dir);
                Vector3 a = armBase.position;
                var button = Object.FindAnyObjectByType<ReconSceneButton>(FindObjectsInactive.Include)
                    ?? throw new InvalidOperationException("the scene has no SCAN switch (ReconSceneButton)");
                Vector3 sw = button.transform.position;
                // The info lines refresh in Update, which edit mode does not run: show what the app would.
                if (button.transform.Find("Info")?.GetComponent<TMP_Text>() is TMP_Text infoText)
                    infoText.text = recon.AgeText + (recon.OffsetWarning.Length > 0 ? "\n" + recon.OffsetWarning : "");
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
                        "04-scan-switch" => (sw + new Vector3(0.05f, 0.42f, -0.45f), sw + new Vector3(0.08f, 0.01f, 0.02f)),
                        "05-console" => (new Vector3(-0.36f, LabLayout.BenchTop + 0.36f, -0.08f), new Vector3(-0.40f, LabLayout.BenchTop, 0.40f)),
                        _ => (v.from, v.to),
                    };
                    go.transform.SetPositionAndRotation(from, Quaternion.LookRotation(to - from, Vector3.up));
                    cam.fieldOfView = v.fov;
                    Texture2D image = LabCapture.Render(cam, 1600, 1200);
                    string png = Path.Combine(dir, v.name + ".png");
                    File.WriteAllBytes(png, image.EncodeToPNG());
                    Object.DestroyImmediate(image);
                    Debug.Log($"{Tag} preview {png}");
                }

                go.transform.SetPositionAndRotation(Views[0].From, Quaternion.LookRotation(Views[0].To - Views[0].From, Vector3.up));
                cam.fieldOfView = Views[0].Fov;
                string timing = TimeDrawing(cam, recon, scan, data.Length, loadMs);
                File.WriteAllText(Path.Combine(dir, "timing.txt"), timing);
                Debug.Log($"{Tag} {timing}");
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
        /// The closest headless stand-in for <c>recon_render_ms</c>: the operator's view rendered at about one Galaxy XR eye
        /// (2048 x 2048, 4x MSAA), each frame waited for by a one-pixel read back, with the scan shown and hidden, alternating
        /// blocks; the median difference is the scan's cost on this machine's GPU. Not the headset's number.
        /// </summary>
        private static string TimeDrawing(Camera cam, ReconSceneBridge recon, ReconScan scan, int fileBytes, double loadMs)
        {
            const int Size = 2048, Blocks = 6, PerBlock = 20;
            var target = new RenderTexture(Size, Size, 24, RenderTextureFormat.ARGB32, RenderTextureReadWrite.sRGB) { antiAliasing = 4 };
            var pixel = new Texture2D(1, 1, TextureFormat.RGBA32, false);
            cam.targetTexture = target;
            var on = new List<double>();
            var off = new List<double>();
            try
            {
                for (int i = 0; i < 10; i++) Frame(cam, target, pixel); // warm-up: shader variants, uploads
                recon.Visible = false;
                for (int i = 0; i < 10; i++) Frame(cam, target, pixel);
                for (int b = 0; b < 2 * Blocks; b++)
                {
                    bool shown = b % 2 == 0;
                    recon.Visible = shown;
                    Frame(cam, target, pixel);
                    for (int i = 0; i < PerBlock; i++) (shown ? on : off).Add(Frame(cam, target, pixel));
                }
            }
            finally
            {
                recon.Visible = true;
                cam.targetTexture = null;
                target.Release();
                Object.DestroyImmediate(target);
                Object.DestroyImmediate(pixel);
            }

            double mOn = Median(on), mOff = Median(off);
            return string.Format(CultureInfo.InvariantCulture,
                "scan '{0}' ({1} bytes): {2} triangles, {3:F1} MiB of textures, editor load {4:F0} ms. " +
                "Operator view at {5}x{5} 4xMSAA, {6} frames each, frame waited for: median {7:F2} ms with the scan, {8:F2} ms without, " +
                "difference {9:F2} ms (p90 {10:F2} vs {11:F2}). GPU: {12}. Editor stand-in for recon_render_ms, not the headset.",
                scan.ScanId, fileBytes, recon.TriangleCount, recon.TextureBytes / (1024.0 * 1024.0), loadMs, Size, on.Count, mOn, mOff,
                mOn - mOff, Percentile(on, 0.9), Percentile(off, 0.9), SystemInfo.graphicsDeviceName);
        }

        private static double Frame(Camera cam, RenderTexture target, Texture2D pixel)
        {
            var watch = Stopwatch.StartNew();
            cam.Render();
            RenderTexture previous = RenderTexture.active;
            RenderTexture.active = target;
            pixel.ReadPixels(new Rect(0, 0, 1, 1), 0, 0, false); // waits for the GPU
            RenderTexture.active = previous;
            return watch.Elapsed.TotalMilliseconds;
        }

        private static double Median(List<double> v) => Percentile(v, 0.5);

        private static double Percentile(List<double> v, double q)
        {
            if (v.Count == 0) return double.NaN;
            double[] s = v.OrderBy(x => x).ToArray();
            return s[(int)Math.Min(s.Length - 1, Math.Floor(q * s.Length))];
        }

        /// <summary>The JetRover profile <c>robot/jetrover/urdf</c> was generated from, as Core's default carries it.</summary>
        private const string ProfileFile = "../../core/RobotProfiles/jetrover.json";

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
            Debug.Log($"{Tag} the rig's shoulder pivot is {local.y * 1000f:F1} mm above baseAnchor (the profile's baseHeight is {profile.BaseHeight * 1000f:F1} mm)");
            if (Mathf.Abs(local.y - profile.BaseHeight) > 0.002f)
                throw new InvalidOperationException("JetRoverArmRig.baseAnchor is not the profile's arm frame (base_link): the scan would be placed wrong");
        }

        /// <summary>
        /// FK of each check point's reading against the scan's gripper position, both in <c>base_link</c>; fails above
        /// <see cref="CheckToleranceMetres"/> or <see cref="CheckToleranceDegrees"/> with the scan's joint offsets.
        /// </summary>
        private static void CheckPoints(ReconScanManifest manifest, in RobotArmProfile profile)
        {
            float worst = 0f, worstRaw = 0f, worstDeg = 0f, worstDegRaw = 0f;
            int n = 0;
            foreach (ReconScanManifest.CheckPoint cp in manifest.CheckPoints)
            {
                if (cp.Link != "gripper_link") continue;
                (float yaw, float prox, float dist) raw = Reading(manifest, cp, false), off = Reading(manifest, cp, true);
                float withOffsets = CoreVec.Distance(ArmKinematics.Forward(profile, off.yaw, off.prox, off.dist), cp.Position);
                float readingsOnly = CoreVec.Distance(ArmKinematics.Forward(profile, raw.yaw, raw.prox, raw.dist), cp.Position);
                worst = Math.Max(worst, withOffsets);
                worstRaw = Math.Max(worstRaw, readingsOnly);
                if (cp.Rotation.HasValue)
                {
                    worstDeg = Math.Max(worstDeg, AngleDegrees(GripperRotation(manifest, cp, true), cp.Rotation.Value));
                    worstDegRaw = Math.Max(worstDegRaw, AngleDegrees(GripperRotation(manifest, cp, false), cp.Rotation.Value));
                }
                n++;
            }
            if (n == 0)
            {
                Debug.LogWarning($"{Tag} no gripper_link check points: the frame is not checked");
                return;
            }
            Debug.Log($"{Tag} frame residual over {n} check points: at most {worst * 1000f:F2} mm and {worstDeg:F2} deg with the scan's joint offsets; " +
                $"at most {worstRaw * 1000f:F1} mm and {worstDegRaw:F1} deg with the readings alone (where the drawn arm sits relative to the scan)");
            if (worst > CheckToleranceMetres)
                throw new InvalidDataException($"FK is {worst * 1000f:F1} mm from the scan's own gripper positions (limit {CheckToleranceMetres * 1000f:F0} mm): the scan's frame is not base_link as the headset reads it");
            if (worstDeg > CheckToleranceDegrees)
                throw new InvalidDataException($"FK's gripper orientation is {worstDeg:F2} deg from the scan's (limit {CheckToleranceDegrees:F0} deg): the joint mapping or the frame is not what the headset reads");
        }

        /// <summary>A check point's base yaw, shoulder and elbow (profile radians), with or without the scan's offsets.</summary>
        private static (float, float, float) Reading(ReconScanManifest manifest, ReconScanManifest.CheckPoint cp, bool withOffsets) =>
            (Joint(manifest, cp, "base_yaw", 1, withOffsets, true), Joint(manifest, cp, "proximal", 2, withOffsets, true), Joint(manifest, cp, "distal", 3, withOffsets, true));

        private static float Joint(ReconScanManifest manifest, ReconScanManifest.CheckPoint cp, string name, int defaultMotor, bool withOffsets, bool required)
        {
            int motor = manifest.JointMotorIds.TryGetValue(name, out int m) ? m : defaultMotor;
            if (!cp.JointsRad.TryGetValue(motor.ToString(CultureInfo.InvariantCulture), out double rad))
            {
                if (required) throw new InvalidDataException($"check point lacks motor {motor} ({name})");
                rad = 0.0;
            }
            double offset = withOffsets && manifest.JointOffsetsDeg.TryGetValue(name, out double deg) ? deg * Math.PI / 180.0 : 0.0;
            return (float)(rad + offset);
        }

        /// <summary>
        /// <c>gripper_link</c>'s orientation in <c>base_link</c> by the URDF's chain: yaw about z, then the shoulder, elbow and
        /// wrist about -y (their axes are <c>0 -1 0</c>), then roll about x.
        /// </summary>
        private static SQuat GripperRotation(ReconScanManifest manifest, ReconScanManifest.CheckPoint cp, bool withOffsets)
        {
            float pitch = Joint(manifest, cp, "proximal", 2, withOffsets, false) + Joint(manifest, cp, "distal", 3, withOffsets, false) + Joint(manifest, cp, "wrist", 4, withOffsets, false);
            SQuat yaw = SQuat.CreateFromAxisAngle(CoreVec.UnitZ, Joint(manifest, cp, "base_yaw", 1, withOffsets, false));
            SQuat bend = SQuat.CreateFromAxisAngle(-CoreVec.UnitY, pitch);
            SQuat roll = SQuat.CreateFromAxisAngle(CoreVec.UnitX, Joint(manifest, cp, "roll", 5, withOffsets, false));
            return yaw * bend * roll;
        }

        private static float AngleDegrees(SQuat a, SQuat b)
        {
            float dot = Math.Abs(SQuat.Dot(SQuat.Normalize(a), SQuat.Normalize(b)));
            return (float)(2.0 * Math.Acos(Math.Min(1.0, dot)) * 180.0 / Math.PI);
        }

        /// <summary>
        /// Hides the Isaac world twin's objects and ghosts, as the app does until RobotHost poses them (and always on the
        /// real robot, which reports no world): in the editor they all sit at the scene file's defaults around the arm.
        /// </summary>
        private static void HideWorldTwin()
        {
            foreach (SerialChainWorldTwin twin in Object.FindObjectsByType<SerialChainWorldTwin>(FindObjectsInactive.Include, FindObjectsSortMode.None))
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
        private static void PoseAtCheckPoint(ReconScanManifest manifest, Transform armBase)
        {
            ReconScanManifest.CheckPoint cp = manifest.CheckPoints.FirstOrDefault(c => c.Link == "gripper_link");
            if (cp == null)
            {
                Debug.LogWarning($"{Tag} no gripper_link check point: the arm stays as the scene has it");
                return;
            }
            (float yaw, float prox, float dist) = Reading(manifest, cp, false);
            float wrist = Joint(manifest, cp, "wrist", 4, false, false);
            foreach (JetRoverArmRig rig in Object.FindObjectsByType<JetRoverArmRig>(FindObjectsInactive.Exclude, FindObjectsSortMode.None))
                rig.ApplyAngles(yaw, prox, dist, wrist, false);

            var marker = GameObject.CreatePrimitive(PrimitiveType.Sphere);
            marker.name = "ReconPreviewWristMarker";
            Object.DestroyImmediate(marker.GetComponent<Collider>());
            marker.transform.localScale = Vector3.one * 0.015f;
            marker.transform.position = armBase.TransformPoint(CoordConversion.ToUnity(cp.Position));
            var mat = new Material(Shader.Find("Universal Render Pipeline/Unlit"));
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
