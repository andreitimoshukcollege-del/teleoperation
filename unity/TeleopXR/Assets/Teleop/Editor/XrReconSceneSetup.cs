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
    public static partial class XrReconSceneSetup
    {
        public const string RootName = "JetRoverReconScene";

        /// <summary>The phase-1 root with a scan baked into the scene; <see cref="Apply"/> removes it.</summary>
        public const string LegacyRootName = "JetRoverReconScan";

        public const string SwitchName = "ScanSwitch";
        public const string PanelName = "ScenePanel";
        public const string RescanName = "RescanButton";
        public const string AutoName = "AutoRescanButton";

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
            Renderer[] shell = LabShell(scene, out Renderer labFloor);
            XrFr3SceneBuilder.SetReferences(recon, "hideWithRoom", shell.Cast<Object>().ToArray());
            XrFr3SceneBuilder.SetReferences(recon, "floorWithRoom", new Object[] { labFloor });

            BuildSwitch(root, recon, origin);
            ReconScenePanel panel = BuildPanel(root, recon, origin, bridge);
            XrJetRoverWorldSetup.WarnOverlaps(root);
            Transform[] controls = BenchControls(scene);
            Transform[] labels = FlatLabels(scene, controls);
            XrFr3SceneBuilder.SetReferences(recon, "liftWhileShown", controls.Concat(labels).Cast<Object>().ToArray());
            XrFr3SceneBuilder.SetReferences(panel, "handNear", controls.Cast<Object>().ToArray());

            // The bench volume (V1): the scan is drawn only over the bench, from just under its top to well above the arm's
            // reach, so nothing scanned behind or beside the bench (walls, the room) can stand between the eye and the screens.
            var so = new SerializedObject(recon);
            so.FindProperty("clipToBench").boolValue = true;
            so.FindProperty("clipMin").vector3Value = ClipMin;
            so.FindProperty("clipMax").vector3Value = ClipMax;
            // A ghost (mostly invented colour: the column behind the right console) stays low and is only a rim over the
            // console (round-2 review N1).
            so.FindProperty("ghostCeiling").floatValue = GhostCeiling;
            so.FindProperty("ghostRimMin").vector2Value = GhostRimMin;
            so.FindProperty("ghostRimMax").vector2Value = GhostRimMax;
            so.FindProperty("ghostRimFloor").floatValue = LabLayout.BenchTop;
            so.ApplyModifiedPropertiesWithoutUndo();
            Debug.Log($"{Tag} the scan's room hides {shell.Length} renderers of the virtual lab's shell (all of {LabDressing.RootName}/Room but {string.Join(", ", KeptWithRoom)}) and its Floor while drawn");
            Debug.Log($"{Tag} {RootName} at the arm base {armBase.position:F3}: loads {ReconSceneBridge.FolderName}/{ReconSceneBridge.FileName} from the app's storage; hides {string.Join(", ", BenchPartNames)} while shown; raises {controls.Length} bench controls and {labels.Length} flat labels onto the scanned surface while shown; drawn only inside {ClipMin:F2} to {ClipMax:F2}, a ghost no higher than {GhostCeiling:F2} and only as a rim at x > {GhostRimMin.x:F2}, z < {GhostRimMax.y:F2} or in front of it from the eye (down to y {LabLayout.BenchTop:F2})");
            return recon;
        }

        /// <summary>The bench volume the scan is drawn in (world): the bench's footprint, from 2 cm under its top to 0.6 m above.</summary>
        internal static Vector3 ClipMin => new Vector3(LabLayout.ArmBase.x - 0.85f, LabLayout.BenchTop - 0.02f, LabLayout.BenchNearZ);

        internal static Vector3 ClipMax => new Vector3(LabLayout.ArmBase.x + 0.85f, LabLayout.BenchTop + 0.6f, LabLayout.BenchNearZ + LabLayout.BenchDepth);

        /// <summary>A ghost part is drawn no higher than this (world y): a little under the arm's reach above the bench (0.37 m).</summary>
        internal static float GhostCeiling => LabLayout.BenchTop + 0.30f;

        /// <summary>The right console's footprint (world x, z): RECORD, PREV/NEXT, DISCARD LAST, TRAIN and their labels. A ghost is only a rim there.</summary>
        internal static Vector2 GhostRimMin => new Vector2(0.25f, LabLayout.BenchNearZ - 1f);

        internal static Vector2 GhostRimMax => new Vector2(ClipMax.x + 1f, LabLayout.BenchNearZ + 0.55f);

        /// <summary>
        /// Labels lying flat on the bench top (the console's row names and the like) that no lifted control carries: lifted on
        /// their own (V2), or the scanned table buries them.
        /// </summary>
        internal static Transform[] FlatLabels(Scene scene, Transform[] controls)
        {
            float top = LabLayout.BenchTop;
            var carried = new HashSet<Transform>(controls);
            bool Carried(Transform t)
            {
                for (Transform a = t.parent; a != null; a = a.parent)
                    if (carried.Contains(a)) return true;
                return false;
            }
            return scene.GetRootGameObjects()
                .Where(g => g.name != RootName)
                .SelectMany(g => g.GetComponentsInChildren<TextMeshPro>(true))
                .Select(t => t.transform)
                .Where(t => Mathf.Abs(t.position.y - top) < 0.01f
                            && Mathf.Abs(t.position.x - LabLayout.ArmBase.x) < LabLayout.BenchHalfWidth + 0.05f
                            && t.position.z > LabLayout.BenchNearZ - 0.05f && t.position.z < LabLayout.BenchNearZ + LabLayout.BenchDepth + 0.05f
                            && !carried.Contains(t) && !Carried(t))
                .OrderBy(t => t.name, StringComparer.Ordinal).ThenBy(t => t.position.x).ThenBy(t => t.position.z)
                .ToArray();
        }

        /// <summary>
        /// Called from <see cref="XrJetRoverWorldSetup.Apply"/> once the displays exist (BuildFeeds runs after <see cref="Apply"/>):
        /// the scan never covers any display's panel, the scene card or the notice (protectWhileShown, V1/U10), and the wrist
        /// camera's display says "Paused for a scene scan" while the scan pipeline has its video (U3).
        /// </summary>
        public static void WireDisplays(ReconSceneBridge recon, Transform[] displays)
        {
            var panel = recon.GetComponentInChildren<ReconScenePanel>(true) ?? throw new InvalidOperationException("the scan root has no scene card");
            Transform card = panel.transform.Find("Card"), toast = panel.transform.Find("Toast");
            var protect = new List<Object>();
            foreach (Transform d in displays)
            {
                Transform p = d != null ? d.Find("Panel") : null;
                if (p == null) throw new InvalidOperationException($"display '{(d != null ? d.name : "null")}' has no Panel");
                protect.Add(p);
            }
            protect.Add(card);
            protect.Add(toast);
            XrFr3SceneBuilder.SetReferences(recon, "protectWhileShown", protect.ToArray());

            foreach (Transform d in displays)
            {
                var bar = d.GetComponent<CameraStatusBar>();
                if (bar == null) continue;
                Transform p = d.Find("Panel");
                Transform old = p.Find(PausedNoticeName);
                if (old != null) Object.DestroyImmediate(old.gameObject);
                // 0.7 m wide and left of the screen's middle: the default view cuts the screen's right edge off.
                TextMeshPro notice = LabParts.Label(PausedNoticeName, p, new Vector3(PausedNoticeX, 0f, -0.03f), Quaternion.identity,
                    "Paused for a scene scan\n<size=70%>back in ~0:15</size>", 0.6f, new Color(0.9f, 0.86f, 1f), new Vector2(0.62f, 0.26f),
                    TextAlignmentOptions.Center, FontStyles.Bold);
                notice.textWrappingMode = TextWrappingModes.Normal;
                notice.enableAutoSizing = true;
                notice.fontSizeMin = 0.3f;
                notice.fontSizeMax = 0.6f;
                // An opaque dark plate behind the words, over the paused picture.
                Quad("Backing", notice.transform, new Vector3(0f, 0f, 0.002f), new Vector2(0.7f, 0.3f), LabMaterials.Unlit("ReconPausedBacking", new Color(0.035f, 0.028f, 0.055f)));
                notice.gameObject.SetActive(false);
                var so = new SerializedObject(bar);
                so.FindProperty("recon").objectReferenceValue = recon;
                so.FindProperty("pausedNotice").objectReferenceValue = notice;
                so.ApplyModifiedPropertiesWithoutUndo();
            }
            Debug.Log($"{Tag} the scan keeps clear of {displays.Length} display panels, the scene card and its notice; paused notices on the displays with a status strip");
        }

        public const string PausedNoticeName = "ScanPausedNotice";

        /// <summary>The paused notice's middle on the screen's panel (the screen is 1.2 wide): its plate spans -0.6 to 0.1.</summary>
        internal const float PausedNoticeX = -0.25f;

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
            Look(fresh);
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
            Look(m);
            EditorUtility.SetDirty(m);
            return m;
        }

        /// <summary>
        /// The template's look (V3): invented colour as a faint lavender hatching, the ghost colour for outline parts, and no
        /// ghost, rim or highlight on the template itself (the loader sets those per part).
        /// </summary>
        private static void Look(Material m)
        {
            m.SetColor("_HatchColor", new Color(0.62f, 0.58f, 0.72f));
            m.SetFloat("_HatchStrength", 0.35f);
            m.SetFloat("_HatchPeriod", 0.05f);
            m.SetFloat("_HatchWidth", 0.15f);
            m.SetColor("_GhostColor", new Color(0.72f, 0.66f, 0.92f));
            m.SetFloat("_Ghost", 0f);
            m.SetFloat("_Rim", 0f);
            m.SetFloat("_Highlight", 0f);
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
        /// What of the lab's Room (LabRoom) stays while the scan's room is drawn: its floor (hidden on its own, only while the
        /// scan has a floor: <c>floorWithRoom</c>), the bench (top and mat hidden by the scan's table anyway; the frame, shelf,
        /// boxes and underglow under it stay, as the scan has no bench legs) and the link's status ring around the arm, which
        /// shows the link. Everything else there is the virtual lab's decorative shell: walls, ceiling, the sign, racks, desks,
        /// shelving, the door wall, decor, the test area and its cones, the motion-capture cameras, the hazard tape. The camera
        /// screens, consoles, buttons, card and toast are not under Room and are never touched.
        /// </summary>
        public static readonly string[] KeptWithRoom = { "Floor", "Top", "EsdMat", "Frame", "Shelf", "Toolbox", "Crate", "Underglow", "StatusRing" };

        /// <summary>The lab's Room group (LabDressing/Room): exactly one, or the setup fails.</summary>
        internal static Transform LabRoomGroup(Scene scene)
        {
            Transform[] rooms = scene.GetRootGameObjects()
                .Where(g => g.name == LabDressing.RootName)
                .SelectMany(g => g.GetComponentsInChildren<Transform>(true))
                .Where(t => t.name == "Room" && t.parent != null && t.parent.name == LabDressing.RootName)
                .ToArray();
            if (rooms.Length != 1) throw new InvalidOperationException($"expected one {LabDressing.RootName}/Room, found {rooms.Length}");
            return rooms[0];
        }

        /// <summary>The virtual lab's shell (every renderer under its Room but <see cref="KeptWithRoom"/>'s direct children) and its floor.</summary>
        internal static Renderer[] LabShell(Scene scene, out Renderer floor)
        {
            Transform room = LabRoomGroup(scene);
            Renderer[] floors = room.Cast<Transform>().Where(t => t.name == "Floor").Select(t => t.GetComponent<Renderer>()).Where(r => r != null).ToArray();
            if (floors.Length != 1) throw new InvalidOperationException($"expected one Floor under {LabDressing.RootName}/Room, found {floors.Length}");
            floor = floors[0];
            return room.GetComponentsInChildren<Renderer>(true)
                .Where(r => !(r.transform.parent == room && KeptWithRoom.Contains(r.gameObject.name)))
                .ToArray();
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

            TextMeshPro label = ButtonLabel(button, "SCAN");
            var toggle = button.gameObject.AddComponent<ReconSceneButton>();
            XrFr3SceneBuilder.SetReference(toggle, "scan", recon);
            XrFr3SceneBuilder.SetReference(toggle, "origin", origin);
            XrFr3SceneBuilder.SetReference(toggle, "cap", cap.GetComponent<Renderer>());
            XrFr3SceneBuilder.SetReference(toggle, "label", label);
        }

        /// <summary>
        /// RESCAN and AUTO stand in a column behind SCAN, 0.10 m apart (SCAN's label sits between the plinths): left of them
        /// are the LOSS slider's track (x = -0.55), right the arm. RESCAN is 0.54 m from the arm's base and AUTO 0.61 m, both
        /// further out of its reach than SCAN (0.48 m).
        /// </summary>
        internal static Vector3 RescanPosition => SwitchPosition + new Vector3(0f, 0f, 0.10f);

        internal static Vector3 AutoPosition => SwitchPosition + new Vector3(0f, 0f, 0.20f);

        /// <summary>
        /// The scene card's top edge, centred: right of the button column, facing the operator's eye. The card hangs from it
        /// and grows down with its text (ReconScenePanel lays it out), at most <see cref="CardMaxHeight"/>. It floats: with
        /// four lines its lower edge is 0.145 m above the bench (raised 2.5 cm in round 3: a six-line card reached AUTO's cap), so objects on the scanned table in front of it (the 12-15
        /// scan's teal case, 0.1 m nearer the eye) stay under the operator's line of sight to it instead of burying it, and
        /// AUTO's cap stays in view under it. Its right edge is 0.41 m from the arm's base, out of the arm's reach; it is below
        /// and right of the console's stats panel as the operator sees it.
        /// </summary>
        internal static Vector3 CardPosition => new Vector3(-0.27f, LabLayout.BenchTop + 0.31f, LabLayout.BenchNearZ + 0.66f);

        public const float CardWidth = 0.30f, CardMaxHeight = ReconScenePanel.MaxHeight;

        /// <summary>Type sizes (TextMeshPro world units; about 1 mm of em per 0.01 at the card): body text near Android XR's
        /// comfortable size at the card's 0.95 m, the headline larger and shrunk to one line when it is long.</summary>
        public const float HeadlineSize = 0.20f, HeadlineMinSize = 0.13f, DetailSize = 0.16f, WarningSize = 0.15f;

        /// <summary>The notice: its centre 0.05 m above the card's top edge (V8: its bottom 0.03 m above it), in the card's plane.</summary>
        internal static Vector3 ToastPosition => CardPosition + FacingEye(CardPosition) * new Vector3(0f, 0.03f + ToastHeight / 2f, 0f);

        public const float ToastWidth = 0.30f, ToastHeight = 0.04f;

        /// <summary>Faces the operator's default eye: perpendicular to the line of sight, text upright.</summary>
        private static Quaternion FacingEye(Vector3 position) => Quaternion.LookRotation(position - LabLayout.OperatorEye, Vector3.up);

        /// <summary>The scene card, RESCAN, AUTO and the notice, wired to a <see cref="ReconScenePanel"/>.</summary>
        private static ReconScenePanel BuildPanel(Transform parent, ReconSceneBridge recon, XROrigin origin, JetRoverOperatorBridge bridge)
        {
            var panel = new GameObject(PanelName).transform;
            panel.SetParent(parent, true);
            panel.SetPositionAndRotation(CardPosition, Quaternion.identity);
            var ui = panel.gameObject.AddComponent<ReconScenePanel>();

            // The card: an opaque dark face (nothing of the scan shows through it, and no sorting against its text). Its origin
            // is its top edge's centre; ReconScenePanel stacks the text under the headline and fits the face and edge to it.
            var card = new GameObject("Card").transform;
            card.SetParent(panel, false);
            card.SetPositionAndRotation(CardPosition, FacingEye(CardPosition));
            float startHeight = 0.09f;
            Renderer backing = Quad("Backing", card, new Vector3(0f, -startHeight / 2f, 0.002f), new Vector2(CardWidth, startHeight), LabMaterials.Unlit("ReconCardBacking", new Color(0.035f, 0.028f, 0.055f)));
            Renderer edge = Quad("Edge", card, new Vector3(-CardWidth / 2f + 0.002f, -startHeight / 2f, 0.001f), new Vector2(0.004f, startHeight), LabMaterials.Unlit("ReconCardEdge", ReconScenePanel.Violet));
            float left = -CardWidth / 2f + 0.014f, width = CardWidth - 0.026f;
            TextMeshPro headline = CardText("Headline", card, new Vector2(left, -0.010f), new Vector2(width, 0.024f), HeadlineSize, ReconScenePanel.Normal, FontStyles.Bold);
            headline.textWrappingMode = TextWrappingModes.NoWrap;
            headline.enableAutoSizing = true;
            headline.fontSizeMin = HeadlineMinSize;
            headline.fontSizeMax = HeadlineSize;
            headline.text = "NO SCENE SCAN";
            TextMeshPro detail = CardText("Detail", card, new Vector2(left, -0.036f), new Vector2(width, 0.04f), DetailSize, new Color(0.82f, 0.8f, 0.9f), FontStyles.Normal);
            // Warnings in the body colour, each behind an amber bullet the panel writes (V6), a little apart.
            TextMeshPro warnings = CardText("Warnings", card, new Vector2(left, -0.070f), new Vector2(width, 0.03f), WarningSize, new Color(0.82f, 0.8f, 0.9f), FontStyles.Normal);
            warnings.paragraphSpacing = 27f;
            var bar = new GameObject("Progress").transform;
            bar.SetParent(card, false);
            bar.localPosition = new Vector3(left, -0.080f, 0f);
            Quad("Track", bar, new Vector3(width / 2f, 0f, 0.0005f), new Vector2(width, 0.006f), LabMaterials.Unlit("ReconCardTrack", new Color(0.16f, 0.13f, 0.22f)));
            var fill = new GameObject("Fill").transform;
            fill.SetParent(bar, false);
            Quad("Bar", fill, new Vector3(width / 2f, 0f, 0f), new Vector2(width, 0.006f), LabMaterials.Unlit("ReconCardFill", ReconScenePanel.Violet));
            fill.localScale = new Vector3(0.4f, 1f, 1f);
            bar.gameObject.SetActive(false);

            (Renderer rescanCap, TextMeshPro rescanLabel) = PanelButton(RescanName, panel, RescanPosition, "RESCAN");
            (Renderer autoCap, TextMeshPro autoLabel) = PanelButton(AutoName, panel, AutoPosition, "AUTO: OFF");

            // The notice: a dark pill, faded in and out by the panel (its colour's alpha), with one line on it.
            var toast = new GameObject("Toast").transform;
            toast.SetParent(panel, false);
            toast.SetPositionAndRotation(ToastPosition, FacingEye(ToastPosition));
            Renderer pill = Quad("Backing", toast, new Vector3(0f, 0f, 0.002f), new Vector2(ToastWidth, ToastHeight),
                LabMaterials.Transparent("ReconToastBacking", new Color(0.05f, 0.035f, 0.09f, 0.85f)));
            pill.sharedMaterial.renderQueue = (int)RenderQueue.Transparent - 10; // under the text, whatever their distances
            TextMeshPro toastText = LabParts.Label("Text", toast, Vector3.zero, Quaternion.identity,
                "Scene updated · recorded 12 s ago", 0.20f, new Color(0.9f, 0.86f, 1f), new Vector2(ToastWidth - 0.012f, ToastHeight - 0.004f), TextAlignmentOptions.Center, FontStyles.Bold);
            toastText.enableAutoSizing = true;
            toastText.fontSizeMin = 0.12f;
            toastText.fontSizeMax = 0.20f;
            toast.gameObject.SetActive(false);

            XrFr3SceneBuilder.SetReference(ui, "scan", recon);
            XrFr3SceneBuilder.SetReference(ui, "origin", origin);
            XrFr3SceneBuilder.SetReference(ui, "headline", headline);
            XrFr3SceneBuilder.SetReference(ui, "detail", detail);
            XrFr3SceneBuilder.SetReference(ui, "warnings", warnings);
            XrFr3SceneBuilder.SetReference(ui, "progress", bar);
            XrFr3SceneBuilder.SetReference(ui, "progressFill", fill);
            XrFr3SceneBuilder.SetReference(ui, "rescanCap", rescanCap);
            XrFr3SceneBuilder.SetReference(ui, "rescanLabel", rescanLabel);
            XrFr3SceneBuilder.SetReference(ui, "autoCap", autoCap);
            XrFr3SceneBuilder.SetReference(ui, "autoLabel", autoLabel);
            XrFr3SceneBuilder.SetReference(ui, "toast", toast);
            XrFr3SceneBuilder.SetReference(ui, "toastText", toastText);
            XrFr3SceneBuilder.SetReference(ui, "toastBacking", pill);
            XrFr3SceneBuilder.SetReference(ui, "cardBacking", backing.transform);
            XrFr3SceneBuilder.SetReference(ui, "cardEdge", edge.transform);
            XrFr3SceneBuilder.SetReference(ui, "operatorBridge", bridge);
            return ui;
        }

        /// <summary>A plinth and cap like SCAN's, its label in front: the panel colours the cap.</summary>
        private static (Renderer, TextMeshPro) PanelButton(string name, Transform parent, Vector3 position, string text)
        {
            var button = new GameObject(name).transform;
            button.SetParent(parent, true);
            button.SetPositionAndRotation(position, Quaternion.identity);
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
            TextMeshPro label = ButtonLabel(button, text);
            return (cap.GetComponent<Renderer>(), label);
        }

        /// <summary>
        /// A button's label left of its cap (V4), tilted up to the eye, right-aligned against the plinth: white, shrunk to fit
        /// the 6 cm between the plinth and the LOSS slider's track, on two lines when one is too long. Never in front of the cap, where the next button's plinth
        /// stands.
        /// </summary>
        private static TextMeshPro ButtonLabel(Transform button, string text)
        {
            TextMeshPro label = LabParts.Label("Label", button, new Vector3(-LabelGap, 0.012f, 0f), Quaternion.Euler(60f, 0f, 0f),
                text, LabelSize, Color.white, new Vector2(LabelWidth, LabelHeight), TextAlignmentOptions.Right, FontStyles.Bold);
            label.rectTransform.pivot = new Vector2(1f, 0.5f);
            label.textWrappingMode = TextWrappingModes.Normal; // "AUTO: OFF" breaks at its space rather than shrinking to half size
            label.enableAutoSizing = true;
            label.fontSizeMin = 0.075f;
            label.fontSizeMax = LabelSize;
            return label;
        }

        /// <summary>The label's right edge left of the button's centre, its rect's width, and its type size (V4).</summary>
        public const float LabelGap = 0.055f, LabelWidth = 0.062f, LabelSize = 0.12f, LabelHeight = 0.034f;

        /// <summary>Card text, its rect's top-left corner at <paramref name="topLeft"/>, wrapping inside its width.</summary>
        private static TextMeshPro CardText(string name, Transform card, Vector2 topLeft, Vector2 size, float fontSize, Color color, FontStyles style)
        {
            TextMeshPro t = LabParts.Label(name, card, new Vector3(topLeft.x, topLeft.y, 0f), Quaternion.identity, "", fontSize, color, size, TextAlignmentOptions.TopLeft, style);
            t.rectTransform.pivot = new Vector2(0f, 1f);
            t.textWrappingMode = TextWrappingModes.Normal;
            t.overflowMode = TextOverflowModes.Overflow;
            t.lineSpacing = -8f;
            return t;
        }

        /// <summary>A quad facing the operator (Unity's quad is seen from its -z side, like TextMeshPro's text).</summary>
        private static Renderer Quad(string name, Transform parent, Vector3 localPosition, Vector2 size, Material material)
        {
            GameObject q = GameObject.CreatePrimitive(PrimitiveType.Quad);
            q.name = name;
            Object.DestroyImmediate(q.GetComponent<Collider>());
            q.transform.SetParent(parent, false);
            q.transform.localPosition = localPosition;
            q.transform.localScale = new Vector3(size.x, size.y, 1f);
            var r = q.GetComponent<MeshRenderer>();
            r.sharedMaterial = material;
            r.shadowCastingMode = ShadowCastingMode.Off;
            r.receiveShadows = false;
            return r;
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
        /// with a magenta sphere where the scan puts the wrist pivot, renders five views (the last two of the SCAN switch and the console), with a room six more (left, right
        /// and behind the operator, a wide one, and the operator's view and the overview with the room off), and times the
        /// operator's view with no scan, the bench's scan and the scan with its room (<c>timing.txt</c>). With
        /// <c>-teleopReconMovedFile &lt;json&gt;</c> none of that but the loading: named parts moved, drawn and checked instead
        /// (<see cref="RenderMoved"/>). Nothing is saved.
        /// </summary>
        public static void Preview()
        {
            try
            {
                string file = Arg("-teleopReconFile") ?? throw new ArgumentException("-teleopReconFile <scan file> is required");
                string dir = Arg("-teleopPreviewDir") ?? throw new ArgumentException("-teleopPreviewDir <dir> is required");
                string oldFile = Arg("-teleopReconOldFile");
                EditorSceneManager.OpenScene(XrLabSceneBuilder.ScenePath, OpenSceneMode.Single);
                var recon = Object.FindAnyObjectByType<ReconSceneBridge>(FindObjectsInactive.Include)
                    ?? throw new InvalidOperationException($"{XrLabSceneBuilder.ScenePath} has no ReconSceneBridge: run just unity-world-jetrover-xr");
                var bridge = Object.FindAnyObjectByType<JetRoverOperatorBridge>(FindObjectsInactive.Include);
                Transform armBase = XrJetRoverWorldSetup.ArmBase(bridge);

                byte[] data = File.ReadAllBytes(file);
                HideWorldTwin();
                Directory.CreateDirectory(dir);
                if (Arg("-teleopReconMovedFile") is string movedFile)
                {
                    recon.LoadNow(data);
                    recon.Visible = true;
                    if (recon.Scan.Frame != "base_link") throw new InvalidDataException($"the scan is in '{recon.Scan.Frame}'; the headset places it at base_link");
                    CheckRigHeight(bridge, armBase, CheckedProfile());
                    List<string> wrong = RenderMoved(recon, armBase, data, movedFile, dir);
                    if (wrong.Count > 0) throw new InvalidOperationException($"moved parts are drawn wrong: {string.Join("; ", wrong)}");
                    Debug.Log($"{Tag} PASS: moved parts drawn and checked, pictures in {dir}");
                    EditorApplication.Exit(0);
                    return;
                }
                // Every state the operator can see, the new scan arriving last (it is then drawn for the views below).
                List<string> occluded = RenderStates(recon, data, oldFile == null ? null : File.ReadAllBytes(oldFile), Path.Combine(dir, "states"));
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

                Vector3 a = armBase.position;
                var button = Object.FindAnyObjectByType<ReconSceneButton>(FindObjectsInactive.Include)
                    ?? throw new InvalidOperationException("the scene has no SCAN switch (ReconSceneButton)");
                Vector3 sw = button.transform.position;
                // The card refreshes in Update, which edit mode does not run: show what the app would, with no link.
                recon.Link = null;
                RefreshPanel(Time.realtimeSinceStartup + 100f, DateTimeOffset.UtcNow.ToUnixTimeMilliseconds());
                recon.UpdateKeepOut();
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

                // The room around the operator (left, right, behind, and from above the operator's shoulder), and the operator's
                // view and the overview with the room off (SCAN: BENCH).
                if (recon.HasRoom)
                {
                    Vector3 eye = Views[0].From;
                    var roomViews = new (string Name, Vector3 From, Vector3 To, float Fov, bool Room)[]
                    {
                        ("06-left", eye, eye + new Vector3(-1f, -0.3f, 0.35f), 76f, true),
                        ("07-right", eye, eye + new Vector3(1f, -0.3f, 0.35f), 76f, true),
                        ("08-behind", eye, eye + new Vector3(0.15f, -0.25f, -1f), 76f, true),
                        ("09-room-wide", a + new Vector3(-0.5f, 1.2f, -2.0f), a + new Vector3(0.1f, -0.45f, 0.6f), 84f, true),
                        ("10-operator-bench-only", Views[0].From, Views[0].To, Views[0].Fov, false),
                        ("11-overview-bench-only", a + new Vector3(0.9f, 1.5f, -1.4f), a + new Vector3(0f, -0.2f, 0.2f), 70f, false),
                    };
                    foreach (var v in roomViews)
                    {
                        recon.RoomVisible = v.Room;
                        recon.UpdateKeepOut();
                        RefreshPanel(Time.realtimeSinceStartup + 100f, DateTimeOffset.UtcNow.ToUnixTimeMilliseconds());
                        go.transform.SetPositionAndRotation(v.From, Quaternion.LookRotation(v.To - v.From, Vector3.up));
                        cam.fieldOfView = v.Fov;
                        Texture2D image = LabCapture.Render(cam, 1600, 1200);
                        string png = Path.Combine(dir, v.Name + ".png");
                        File.WriteAllBytes(png, image.EncodeToPNG());
                        Object.DestroyImmediate(image);
                        Debug.Log($"{Tag} preview {png}");
                    }
                    recon.RoomVisible = true;
                    RefreshPanel(Time.realtimeSinceStartup + 100f, DateTimeOffset.UtcNow.ToUnixTimeMilliseconds());
                }

                go.transform.SetPositionAndRotation(Views[0].From, Quaternion.LookRotation(Views[0].To - Views[0].From, Vector3.up));
                cam.fieldOfView = Views[0].Fov;
                string timing = TimeDrawing(cam, recon, scan, data.Length, loadMs);
                File.WriteAllText(Path.Combine(dir, "timing.txt"), timing);
                Debug.Log($"{Tag} {timing}");
                Object.DestroyImmediate(go);
                if (occluded.Count > 0)
                    throw new InvalidOperationException($"the scan covers what the operator must read (states/occlusion.txt): {string.Join("; ", occluded)}");
                Debug.Log($"{Tag} PASS: previews in {dir}");
                EditorApplication.Exit(0);
            }
            catch (Exception e)
            {
                Debug.LogError($"{Tag} FAILED: {e}");
                EditorApplication.Exit(1);
            }
        }

        // ---- preview of the operator's states ----

        /// <summary>A link that reports whatever the preview sets; a request is sent under the next sequence and never answered.</summary>
        private sealed class PreviewLink : IReconScanLink
        {
            public ReconLinkStatus Status { get; set; } = ReconLinkStatus.Disconnected;
            public uint ReconSequence { get; private set; }
            public uint ReconRequestTimedOut { get; set; }
            public uint RequestRescan() => ++ReconSequence;
            public uint RequestAutoRescan(bool on) => ++ReconSequence;
        }

        /// <summary>A fresh status from a listening pipeline with a session calibration and the change detector running.</summary>
        private static ReconLinkStatus Status(ReconLinkState state, ReconLinkFlags flags = ReconLinkFlags.None, float elapsed = float.NaN,
            float eta = float.NaN, string text = "", byte reason = 0, float fetch = float.NaN, long bytes = 0, int[] parts = null,
            ReconLinkFlags drop = ReconLinkFlags.None, bool connected = true, string offered = "", bool fetchFailed = false, bool gaveUp = false)
        {
            ReconLinkStatus s = ReconLinkStatus.Disconnected;
            s.Connected = connected;
            s.State = state;
            s.Flags = (flags | ReconLinkFlags.PipelineListening | ReconLinkFlags.CalibrationReady | ReconLinkFlags.Watching) & ~drop;
            s.ElapsedSeconds = elapsed;
            s.EtaSeconds = eta;
            s.Text = text;
            s.Reason = reason;
            s.FetchProgress = fetch;
            s.FetchFailed = fetchFailed || gaveUp;
            s.FetchGaveUp = gaveUp;
            s.OfferedBytes = bytes;
            s.OfferedScanId = offered ?? "";
            s.ChangedPartIndices = parts ?? Array.Empty<int>();
            return s;
        }

        private static ReconScenePanel Panel() => Object.FindAnyObjectByType<ReconScenePanel>(FindObjectsInactive.Include)
            ?? throw new InvalidOperationException("the scene has no scene card (ReconScenePanel): run just unity-world-jetrover-xr");

        private static void RefreshPanel(float now, long nowUtcMs)
        {
            ReconScenePanel panel = Panel();
            panel.Refresh(now, nowUtcMs);
            foreach (TMP_Text t in panel.GetComponentsInChildren<TMP_Text>(true)) t.ForceMeshUpdate();
            // The SCAN switch's cap: its Update does not run in the editor either (vN3).
            foreach (ReconSceneButton b in Object.FindObjectsByType<ReconSceneButton>(FindObjectsInactive.Include, FindObjectsSortMode.None)) { b.RefreshCap(); foreach (TMP_Text t in b.GetComponentsInChildren<TMP_Text>(true)) t.ForceMeshUpdate(); }
            // The screens' paused notices: their Update does not run in the editor.
            foreach (CameraStatusBar bar in Object.FindObjectsByType<CameraStatusBar>(FindObjectsInactive.Include, FindObjectsSortMode.None))
            {
                bar.RefreshScanPause();
                foreach (TMP_Text t in bar.GetComponentsInChildren<TMP_Text>(true)) t.ForceMeshUpdate();
            }
        }

        /// <summary>
        /// The card close-up at about one Galaxy XR eye's pixel density (38 px per degree): what the operator can read of the
        /// card and its buttons from the default eye.
        /// </summary>
        private const int CloseupWidth = 1000, CloseupHeight = 920;
        private const float CloseupFov = 24f;

        /// <summary>Between the card's middle and the RESCAN button: the close-up's aim.</summary>
        private static Vector3 CloseupTarget => Vector3.Lerp(CardPosition + new Vector3(0f, -0.08f, 0f), RescanPosition + new Vector3(-0.02f, 0.02f, 0f), 0.45f);

        /// <summary>
        /// Renders each state the operator can meet with <paramref name="newData"/> as the current scan and
        /// <paramref name="oldData"/> as the one it replaces, in the order a session meets them. Each as the operator sees it
        /// (<c>operator</c>), the card and its buttons at the headset's pixel density (<c>closeup</c>), and for the scenes an
        /// overview. With the scan shown, checks that it covers no pixel of a display's screen or the card from the default eye
        /// (<c>occlusion.txt</c>), and with its room shown that the room keeps its limits (<c>room.txt</c>, <see cref="RoomCheck"/>);
        /// a scan with a room is also shown with the room off and with SCAN off (SCAN's cycle). Returns the failures.
        /// </summary>
        private static List<string> RenderStates(ReconSceneBridge recon, byte[] newData, byte[] oldData, string dir)
        {
            Directory.CreateDirectory(dir);
            var link = new PreviewLink();
            recon.Link = link;
            recon.Visible = true;
            recon.HideScanOnSwap = null;
            ReconScan newScan = ReconScanDecoder.Decode(newData);
            ReconScan oldScan = oldData == null ? newScan : ReconScanDecoder.Decode(oldData);
            long nowUtc = newScan.CapturedUtcUnixMs + 12000; // the new scene was recorded 12 s before its notice
            float now = 1000f;
            var go = new GameObject("ReconStatesCamera");
            var cam = go.AddComponent<Camera>();
            cam.nearClipPlane = 0.02f;
            cam.farClipPlane = 50f;
            var readme = new List<string>();
            var occlusion = new List<string>();
            var keepOut = new List<string>();
            var roomLines = new List<string>();
            var failures = new List<string>();
            ReconScenePanel panel = Panel();

            // settle: seconds more after the status lands, with the panel refreshed again (a notice it raises fades in).
            void Shot(string name, string what, ReconLinkStatus status, bool overview = false, float advance = 1f, bool check = false, float settle = 0f, bool keep = false)
            {
                link.Status = status;
                now += advance;
                RefreshPanel(now, nowUtc);
                if (settle > 0f)
                {
                    now += settle;
                    RefreshPanel(now, nowUtc);
                }
                recon.UpdateKeepOut();
                var views = new List<(string, Vector3, Vector3, float, int, int)>
                {
                    ("operator", Views[0].From, Views[0].To, Views[0].Fov, 1600, 1200),
                    ("closeup", Views[0].From, CloseupTarget, CloseupFov, CloseupWidth, CloseupHeight),
                };
                if (overview) views.Add(("overview", recon.transform.position + new Vector3(0.9f, 1.5f, -1.4f), recon.transform.position + new Vector3(0f, -0.2f, 0.2f), 70f, 1600, 1200));
                foreach ((string view, Vector3 from, Vector3 to, float fov, int w, int h) in views)
                {
                    go.transform.SetPositionAndRotation(from, Quaternion.LookRotation(to - from, Vector3.up));
                    cam.fieldOfView = fov;
                    Texture2D image = LabCapture.Render(cam, w, h);
                    File.WriteAllBytes(Path.Combine(dir, $"{name}-{view}.png"), image.EncodeToPNG());
                    Object.DestroyImmediate(image);
                }
                if (check && recon.Visible)
                {
                    string line = OcclusionCheck(cam, recon, name, dir, out bool ok);
                    occlusion.Add(line);
                    if (!ok) failures.Add(line);
                }
                if (check && recon.Visible && recon.RoomShown)
                {
                    string line = RoomCheck(cam, recon, name, out bool ok);
                    roomLines.Add(line);
                    if (!ok) failures.Add(line);
                }
                if (keep && recon.Visible)
                {
                    string line = KeepOutCheck(cam, recon, name, dir, out bool ok);
                    keepOut.Add(line);
                    if (!ok) failures.Add(line);
                }
                readme.Add($"{name}: {what}");
                Debug.Log($"{Tag} state {name}: {what}");
            }

            // A part the change detector could name, by its file index: the first of kind "object" (part_meta; an older scan's
            // object_N name), else the first drawn part that is not the table or the gripper.
            int ChangedPart()
            {
                ReconScan shown = recon.Scan;
                if (shown == null) return -1;
                Dictionary<string, string> kinds = ReconPartMeta.Kinds(shown.ManifestJson);
                int fallback = -1;
                for (int i = 0; i < shown.Parts.Count; i++)
                {
                    ReconScanPart p = shown.Parts[i];
                    if (p.Optional) continue;
                    if (ReconPartMeta.KindOf(p.Name, kinds) == ReconPartMeta.Object) return i;
                    if (p.Name.IndexOf("table", StringComparison.OrdinalIgnoreCase) >= 0 || p.Name.IndexOf("gripper", StringComparison.OrdinalIgnoreCase) >= 0) continue;
                    if (fallback < 0) fallback = i;
                }
                return fallback;
            }

            // --- a new place, the first scan from the PC ---
            Shot("s01-new-place", "no scan; RobotHost says scan needed (a new place, no calibration for it yet)",
                Status(ReconLinkState.ScanNeeded, drop: ReconLinkFlags.CalibrationReady | ReconLinkFlags.Watching), overview: true);
            Shot("s01b-close-app", "the PC's full scan waits for this app to close (reason CloseHeadsetApp)",
                Status(ReconLinkState.ScanNeeded, reason: ReconLinkReason.CloseHeadsetApp, drop: ReconLinkFlags.CalibrationReady | ReconLinkFlags.Watching));
            Shot("s02-hands-off", "the first scan sweeping the arm (ArmMoves): no arm commands, hands off; the camera screen is paused",
                Status(ReconLinkState.Scanning, ReconLinkFlags.ArmMoves | ReconLinkFlags.VideoInterrupted, 35f, 50f, "sweep: pose 6 of 14", drop: ReconLinkFlags.CalibrationReady | ReconLinkFlags.Watching));
            Shot("s03-building", "building the first scene: step and time left",
                Status(ReconLinkState.Building, ReconLinkFlags.None, 41f, 180f, "3/7 parts", drop: ReconLinkFlags.Watching));
            Shot("s03b-link-lost", "the link drops while it builds (the last status is kept, not fresh)",
                Status(ReconLinkState.Building, ReconLinkFlags.None, 41f, 180f, "3/7 parts", drop: ReconLinkFlags.Watching, connected: false), advance: 4f);
            Shot("s04-receiving", "the headset downloads the scan offered",
                Status(ReconLinkState.Delivered, fetch: 0.45f, bytes: (oldData ?? newData).Length, offered: oldScan.ScanId));
            Shot("s04b-fetch-failed", "the download failed its checks: it retries",
                Status(ReconLinkState.Delivered, fetch: 0.1f, bytes: (oldData ?? newData).Length, offered: oldScan.ScanId, fetchFailed: true));
            Shot("s04c-fetch-gave-up", "five downloads failed: the headset stops trying until the PC delivers again",
                Status(ReconLinkState.Delivered, bytes: (oldData ?? newData).Length, offered: oldScan.ScanId, gaveUp: true));

            recon.LoadNow(oldData ?? newData, true);
            link.Status = Status(ReconLinkState.Delivered, offered: oldScan.ScanId);
            RefreshPanel(now, nowUtc); // the swap: the notice starts now
            recon.SetFade(0.5f);
            Shot("s05-first-fade", "the first scan fading in over the bench, half-way through the 0.7 s eased fade, with its notice",
                Status(ReconLinkState.Delivered, offered: oldScan.ScanId), overview: true, advance: 0.35f);
            recon.SetFade(1f);
            Shot("s06-scene", recon.HasRoom ? "the scene with its room (SCAN: ROOM, the default), idle, auto re-scan off" : "the scene, idle, auto re-scan off",
                Status(ReconLinkState.Idle, offered: oldScan.ScanId), overview: true, advance: 12f, check: true, keep: true);
            if (recon.HasRoom)
            {
                // SCAN cycles ROOM -> BENCH -> OFF -> ROOM (ReconSceneButton.Cycle).
                ReconSceneButton scanButton = Object.FindAnyObjectByType<ReconSceneButton>(FindObjectsInactive.Include)
                    ?? throw new InvalidOperationException("the scene has no SCAN switch (ReconSceneButton)");
                scanButton.Cycle();
                Shot("s06r-bench-only", "SCAN pressed once: the bench's scan only, the virtual lab back around it (SCAN: BENCH)",
                    Status(ReconLinkState.Idle, offered: oldScan.ScanId), overview: true, check: true, keep: true);
                scanButton.Cycle();
                Shot("s06s-scan-off", "SCAN pressed again: no scan, the virtual lab (SCAN: OFF)", Status(ReconLinkState.Idle, offered: oldScan.ScanId), overview: true);
                scanButton.Cycle();
                if (!recon.Visible || !recon.RoomVisible) throw new InvalidOperationException("SCAN's third press did not bring the scan back with its room");
            }
            Shot("s06b-not-watching", "the scene with the change detector not running: a dim line says so",
                Status(ReconLinkState.Idle, offered: oldScan.ScanId, drop: ReconLinkFlags.Watching));
            panel.PressAuto(true, now + 1f);
            Shot("s06c-auto-waiting", "AUTO pressed: it waits for the robot's answer (U11)", Status(ReconLinkState.Idle, offered: oldScan.ScanId));
            link.ReconRequestTimedOut = link.ReconSequence;
            Shot("s06d-auto-no-answer", "the robot never answered AUTO: the side channel timed the request out", Status(ReconLinkState.Idle, offered: oldScan.ScanId), advance: 2.5f);
            panel.SetFeedback("", now);
            Shot("s07-changed", "the change detector's region line: RESCAN pulses", Status(ReconLinkState.SceneChanged, text: "left table: box moved", offered: oldScan.ScanId));
            int part = ChangedPart();
            string partName = part >= 0 ? recon.Scan.Parts[part].Name.Replace('_', ' ') : "none";
            Shot("s08-changed-parts", $"the detector names part {part} ({partName}): it pulses yellow with a rim",
                Status(ReconLinkState.SceneChanged, text: "box moved", parts: part >= 0 ? new[] { part } : null, offered: oldScan.ScanId), overview: true, check: true);
            Shot("s08b-auto-soon", "auto re-scan on and about to start: a countdown on the card and on the camera screen; AUTO turns it off",
                Status(ReconLinkState.SceneChanged, ReconLinkFlags.AutoRescan, eta: 12f, text: "box moved", reason: ReconLinkReason.AutoRescanSoon, parts: part >= 0 ? new[] { part } : null, offered: oldScan.ScanId));
            Shot("s08c-changed-other-scan", "the detector's part indices are for a scan the headset does not show yet: words only, nothing highlighted (uN2)",
                Status(ReconLinkState.SceneChanged, text: "box moved", parts: part >= 0 ? new[] { part } : null, offered: "a-newer-scan"));
            recon.SetChangedParts(null);

            // --- RESCAN from the headset ---
            panel.MarkRescanAccepted(now + 1f);
            panel.SetFeedback("re-scan accepted", now + 1f);
            Shot("s09-starting", "RESCAN accepted, the pipeline has not started yet", Status(ReconLinkState.SceneChanged, text: "box moved", offered: oldScan.ScanId));
            Shot("s09b-did-not-start", "31 s later and still not started", Status(ReconLinkState.SceneChanged, text: "box moved", offered: oldScan.ScanId), advance: 31f);
            panel.SetFeedback("no answer from the robot: try again, or re-scan from the PC", now + 1f, 6f);
            Shot("s09c-no-answer", "a press the robot never answered (U12)", Status(ReconLinkState.SceneChanged, text: "box moved", offered: oldScan.ScanId));
            panel.MarkRescanAccepted(now + 4f);
            Shot("s10-rescan", "the re-scan running: a Femto-only scan, the arm stays still, the camera screen paused; its cause in the notice",
                Status(ReconLinkState.Scanning, ReconLinkFlags.VideoInterrupted, 5f, 10f, offered: oldScan.ScanId), advance: 4f, check: true, settle: 0.6f);
            Shot("s11-building-warning", "building the re-scan past a failed calibration check",
                Status(ReconLinkState.Calibrating, ReconLinkFlags.Warning, 8f, 30f, "wrist hand-eye 3.9 deg", offered: oldScan.ScanId), advance: 4f);

            recon.LoadNow(newData, true);
            link.Status = Status(ReconLinkState.Delivered, offered: newScan.ScanId);
            now += 1f;
            RefreshPanel(now, nowUtc);
            recon.SetFade(0.5f);
            Shot("s12-crossfade", "the new scan replacing the old one, half-way through the 0.7 s eased fade, with its notice",
                Status(ReconLinkState.Delivered, offered: newScan.ScanId), overview: true, advance: 0.35f);
            recon.SetFade(1f);
            Shot("s13-updated", "the new scene 1.5 s later: the notice is still up, the scan's warnings in full",
                Status(ReconLinkState.Delivered, offered: newScan.ScanId), overview: true, advance: 1.15f, check: true, keep: true);
            Shot("s13b-warnings-collapsed", "11 s later: the warnings collapsed to a count", Status(ReconLinkState.Idle, offered: newScan.ScanId), advance: 11f);
            Shot("s14-failed", "a re-scan that failed: the scene stays", Status(ReconLinkState.Failed, reason: ReconLinkReason.BuildFailed, text: "no support plane", offered: newScan.ScanId), advance: 10f);
            Shot("s15-auto", "auto re-scan on, the scene changed", Status(ReconLinkState.SceneChanged, ReconLinkFlags.AutoRescan, text: "right table: new object", offered: newScan.ScanId));
            recon.Visible = false;
            Shot("s16-hidden", "the scan hidden with SCAN", Status(ReconLinkState.Idle, ReconLinkFlags.AutoRescan, offered: newScan.ScanId));
            recon.Visible = true;

            // --- after a restart: the offer is an earlier run's (PLAN D4) ---
            recon.LoadNow(newData, false); // the same id: decided below, by the status
            Shot("s17-earlier-hidden", "RobotHost restarted and offers a scan from its earlier run, the change detector not yet running: held hidden",
                Status(ReconLinkState.Idle, ReconLinkFlags.OfferFromEarlierRun, offered: newScan.ScanId, drop: ReconLinkFlags.Watching), advance: 5f);
            Shot("s18-earlier-shown", "the change detector runs and reports no change: the earlier scan is shown, with a notice",
                Status(ReconLinkState.Idle, ReconLinkFlags.OfferFromEarlierRun, offered: newScan.ScanId), advance: 2f, settle: 1.5f);

            recon.Link = null;
            Shot("s19-no-link", "no link to the robot's scan pipeline (the file pushed by just push-galaxy-scene only)", ReconLinkStatus.Disconnected, advance: 10f);
            recon.Link = link;
            link.Status = Status(ReconLinkState.Idle, offered: newScan.ScanId);
            recon.SetChangedParts(null);
            recon.Visible = true;
            RefreshPanel(now + 30f, nowUtc);

            File.WriteAllLines(Path.Combine(dir, "states.txt"), readme);
            File.WriteAllLines(Path.Combine(dir, "occlusion.txt"), occlusion);
            File.WriteAllLines(Path.Combine(dir, "keepout.txt"), keepOut);
            if (roomLines.Count > 0) File.WriteAllLines(Path.Combine(dir, "room.txt"), roomLines);
            Object.DestroyImmediate(go);
            return failures;
        }

        /// <summary>The scan's own renderers (parts and ghost outlines): what the checks below switch off or paint.</summary>
        private static List<Renderer> ScanRenderers(ReconSceneBridge recon) =>
            recon.GetComponentsInChildren<Renderer>(false)
                .Where(r => r.sharedMaterial != null && r.sharedMaterial.shader != null && r.sharedMaterial.shader.name == ScanShaderName)
                .ToList();

        private const string ScanShaderName = "Teleop/ReconScene";

        /// <summary>The room's floor: the one room part without a head clearance (ReconSceneMeshes.MakeRoom).</summary>
        private static bool IsRoomFloor(Renderer r) =>
            r.sharedMaterial.GetFloat("_Room") > 0f && r.sharedMaterial.GetFloat("_RoomHeadClear") <= 0f;

        /// <summary>
        /// Renders with the scan's renderers off, so the lifted controls and the hidden bench stay as they are. The room's
        /// floor stays on: it is the background the lab's own (hidden) floor would otherwise be, seen through the labels'
        /// anti-aliased edges, and it cannot be in front of anything guarded (it is under them all and under the eye;
        /// <see cref="ReconSceneMeshes.KeepBelow"/>).
        /// </summary>
        private static Texture2D RenderWithoutScan(Camera cam, ReconSceneBridge recon, int w, int h)
        {
            List<Renderer> scanRenderers = ScanRenderers(recon).Where(r => !IsRoomFloor(r)).ToList();
            foreach (Renderer r in scanRenderers) r.enabled = false;
            try { return LabCapture.Render(cam, w, h); }
            finally { foreach (Renderer r in scanRenderers) r.enabled = true; }
        }

        /// <summary>The right console's controls and their labels (V1): the lifted bench controls right of x = 0.25.</summary>
        private static List<Transform> RightConsole(ReconSceneBridge recon)
        {
            var so = new SerializedObject(recon);
            SerializedProperty lifts = so.FindProperty("liftWhileShown");
            var list = new List<Transform>();
            for (int i = 0; lifts != null && i < lifts.arraySize; i++)
                if (lifts.GetArrayElementAtIndex(i).objectReferenceValue is Transform t && t != null && t.gameObject.activeInHierarchy && t.position.x > 0.25f)
                    list.Add(t);
            return list;
        }

        /// <summary>
        /// Which pixels of the default eye's view the given objects cover, eroded by two pixels (the 4x MSAA edges): they
        /// alone, drawn flat white (labels in their own colour) on black, on a spare layer.
        /// </summary>
        private static bool[] Mask(Camera cam, IEnumerable<Transform> roots, int w, int h)
        {
            const int Layer = 31;
            var white = new Material(Shader.Find("Universal Render Pipeline/Unlit"));
            white.SetColor("_BaseColor", Color.white);
            white.SetColor("_Color", Color.white);
            var layers = new List<(GameObject, int)>();
            var materials = new List<(Renderer, Material[])>();
            int mask = cam.cullingMask;
            CameraClearFlags clear = cam.clearFlags;
            Color background = cam.backgroundColor;
            try
            {
                foreach (Transform root in roots)
                foreach (Transform t in root.GetComponentsInChildren<Transform>(false))
                {
                    layers.Add((t.gameObject, t.gameObject.layer));
                    t.gameObject.layer = Layer;
                    if (t.GetComponent<TMP_Text>() == null && t.TryGetComponent(out Renderer r))
                    {
                        materials.Add((r, r.sharedMaterials));
                        r.sharedMaterials = Enumerable.Repeat(white, r.sharedMaterials.Length).ToArray();
                    }
                }
                cam.cullingMask = 1 << Layer;
                cam.clearFlags = CameraClearFlags.SolidColor;
                cam.backgroundColor = Color.black;
                Texture2D image = LabCapture.Render(cam, w, h);
                Color32[] px = image.GetPixels32();
                Object.DestroyImmediate(image);
                var on = new bool[w * h];
                for (int i = 0; i < on.Length; i++) on[i] = px[i].r > 40 || px[i].g > 40 || px[i].b > 40;
                for (int pass = 0; pass < 2; pass++)
                {
                    var next = new bool[w * h];
                    for (int y = 1; y < h - 1; y++)
                    for (int x = 1; x < w - 1; x++)
                    {
                        int i = y * w + x;
                        next[i] = on[i] && on[i - 1] && on[i + 1] && on[i - w] && on[i + w] && on[i - w - 1] && on[i - w + 1] && on[i + w - 1] && on[i + w + 1];
                    }
                    on = next;
                }
                return on;
            }
            finally
            {
                foreach ((Renderer r, Material[] m) in materials) r.sharedMaterials = m;
                foreach ((GameObject g, int layer) in layers) g.layer = layer;
                cam.cullingMask = mask;
                cam.clearFlags = clear;
                cam.backgroundColor = background;
                Object.DestroyImmediate(white);
            }
        }

        /// <summary>
        /// Renders the operator's default view with the scan drawn and with its renderers off, and compares the pixels inside
        /// each display's screen and the card's face (each projected quad, inset 3 px), and the right console's controls with
        /// their labels (a per-pixel mask, eroded 2 px): the scan may change none of them (V1/U10, vN1). Within the screens the
        /// video is the same colour bars both times, so any change is the scan in front. A failing console writes
        /// <c>{name}-console-diff.png</c> beside the shots.
        /// </summary>
        private static string OcclusionCheck(Camera cam, ReconSceneBridge recon, string name, string dir, out bool ok)
        {
            const int W = 1600, H = 1200;
            const float Allowed = 0.002f;
            cam.transform.SetPositionAndRotation(Views[0].From, Quaternion.LookRotation(Views[0].To - Views[0].From, Vector3.up));
            cam.fieldOfView = Views[0].Fov;
            cam.aspect = (float)W / H;
            var quads = new List<(string, Vector2[])>();
            foreach (MeshRenderer r in Object.FindObjectsByType<MeshRenderer>(FindObjectsInactive.Exclude, FindObjectsSortMode.None))
            {
                bool screen = r.name == "Screen" && r.transform.parent != null && r.transform.parent.name == "Panel";
                bool card = r.name == "Backing" && r.transform.parent != null && r.transform.parent.name == "Card";
                if (!screen && !card) continue;
                var corners = new Vector2[4];
                bool visible = true;
                for (int i = 0; i < 4; i++)
                {
                    var local = new Vector3(i == 1 || i == 2 ? 0.5f : -0.5f, i >= 2 ? 0.5f : -0.5f, 0f);
                    Vector3 v = cam.WorldToViewportPoint(r.transform.TransformPoint(local));
                    if (v.z <= 0f) visible = false;
                    corners[i] = new Vector2(v.x * W, v.y * H);
                }
                if (visible) quads.Add(((card ? "card" : r.transform.parent.parent.name), corners));
            }
            recon.Visible = true;
            recon.UpdateKeepOut();
            Texture2D shown = LabCapture.Render(cam, W, H);
            Texture2D without = RenderWithoutScan(cam, recon, W, H);
            List<Transform> console = RightConsole(recon);
            bool[] consoleMask = Mask(cam, console, W, H);
            Color32[] a = shown.GetPixels32(), b = without.GetPixels32();
            bool Differs(int i) => Math.Abs(a[i].r - b[i].r) > 8 || Math.Abs(a[i].g - b[i].g) > 8 || Math.Abs(a[i].b - b[i].b) > 8;
            var parts = new List<string>();
            ok = true;
            foreach ((string what, Vector2[] q) in quads)
            {
                int inside = 0, changed = 0;
                float x0 = q.Min(c => c.x), x1 = q.Max(c => c.x), y0 = q.Min(c => c.y), y1 = q.Max(c => c.y);
                for (int y = Mathf.Max(0, (int)y0); y < Mathf.Min(H, (int)y1 + 1); y++)
                for (int x = Mathf.Max(0, (int)x0); x < Mathf.Min(W, (int)x1 + 1); x++)
                {
                    if (!InsideInset(q, new Vector2(x + 0.5f, y + 0.5f), 3f)) continue;
                    inside++;
                    if (Differs(y * W + x)) changed++;
                }
                float share = inside > 0 ? (float)changed / inside : 0f;
                if (share > Allowed) ok = false;
                parts.Add(string.Format(CultureInfo.InvariantCulture, "{0} {1}/{2} px ({3:P2})", what, changed, inside, share));
            }
            {
                int inside = 0, changed = 0;
                var diff = new Color32[a.Length];
                for (int i = 0; i < a.Length; i++)
                {
                    diff[i] = new Color32((byte)(a[i].r / 3), (byte)(a[i].g / 3), (byte)(a[i].b / 3), 255);
                    if (!consoleMask[i]) continue;
                    inside++;
                    if (Differs(i))
                    {
                        changed++;
                        diff[i] = new Color32(255, 0, 255, 255);
                    }
                    else diff[i] = new Color32(0, 160, 0, 255);
                }
                float share = inside > 0 ? (float)changed / inside : 0f;
                bool consoleOk = share <= Allowed && inside > 0;
                if (!consoleOk) ok = false;
                parts.Add(string.Format(CultureInfo.InvariantCulture, "right console ({0} controls and labels) {1}/{2} px ({3:P2})", console.Count, changed, inside, share));
                if (!consoleOk)
                {
                    // Which parts: each drawn alone over the scene without the scan.
                    var culprits = new List<string>();
                    List<Renderer> all = ScanRenderers(recon);
                    foreach (Renderer part in all.Where(r => r.gameObject.name != "edges" && !IsRoomFloor(r)))
                    {
                        foreach (Renderer r in all) r.enabled = r == part || IsRoomFloor(r) || (r.gameObject.name == "edges" && r.transform.parent == part.transform);
                        Texture2D alone = LabCapture.Render(cam, W, H);
                        foreach (Renderer r in all) r.enabled = true;
                        Color32[] c = alone.GetPixels32();
                        Object.DestroyImmediate(alone);
                        int n = 0;
                        for (int i = 0; i < c.Length; i++)
                            if (consoleMask[i] && (Math.Abs(c[i].r - b[i].r) > 8 || Math.Abs(c[i].g - b[i].g) > 8 || Math.Abs(c[i].b - b[i].b) > 8)) n++;
                        if (n > 0)
                            culprits.Add(string.Format(CultureInfo.InvariantCulture, "{0}{1} {2} px", part.gameObject.name.Replace('_', ' '),
                                part.sharedMaterial.GetFloat("_Ghost") > 0f ? " (ghost)" : "", n));
                    }
                    parts[parts.Count - 1] += culprits.Count > 0 ? $" [by {string.Join(", ", culprits)}]" : "";
                    var image = new Texture2D(W, H, TextureFormat.RGB24, false);
                    image.SetPixels32(diff);
                    image.Apply();
                    File.WriteAllBytes(Path.Combine(dir, name + "-console-diff.png"), image.EncodeToPNG());
                    Object.DestroyImmediate(image);
                }
            }
            Object.DestroyImmediate(shown);
            Object.DestroyImmediate(without);
            return $"{name}: {(ok ? "PASS" : "FAIL")} scan changes {string.Join(", ", parts)} of the default eye's view (limit {Allowed:P1})";
        }

        /// <summary>
        /// The room's limits (ReconScene.shader's ReconRoomLimits) from the default eye. Guarded: the bench (a slab over the
        /// bench volume's footprint, its top <see cref="RoomTableBand"/> over the bench top, where the shader's solid table
        /// band ends; it stays in the shots, so what the room puts under it does not count), the arms, the bench's controls
        /// with their labels, the camera screens and the card. Three tests, each painting room geometry flat magenta and
        /// rendering it with the room's limits on and off:
        /// <list type="bullet">
        /// <item>the scan's own room parts: of their pixels in front of what is guarded, at most <see cref="RoomFaintLimit"/>
        /// may be drawn (the faint dither keeps about 0.3);</item>
        /// <item>a test post (a tripod's leg, 1.7 m tall) on the left of the default view, 0.56 m from the eye: the same limit,
        /// and it must be in front of something guarded, or the test tests nothing. From the default eye nothing outside the bench
        /// volume and the head clearance can stand in front of the bench, so the post stands inside the volume;</item>
        /// <item>a test tripod around the operator's feet (legs 0.3 m from the eye's axis): no pixel drawn, and visible with the
        /// head clearance off, or the test tests nothing.</item>
        /// </list>
        /// Magenta already in the shot (the colour bars' last stripe) is not counted. Each room part is listed with its world
        /// height range and how near the eye's axis its vertices come.
        /// </summary>
        private static string RoomCheck(Camera cam, ReconSceneBridge recon, string name, out bool ok)
        {
            const int W = 800, H = 600, MinPixels = 50;
            cam.transform.SetPositionAndRotation(Views[0].From, Quaternion.LookRotation(Views[0].To - Views[0].From, Vector3.up));
            cam.fieldOfView = Views[0].Fov;
            cam.aspect = (float)W / H;
            List<Renderer> room = ScanRenderers(recon).Where(r => r.sharedMaterial.GetFloat("_Room") > 0f).ToList();
            Renderer roomTemplate = room.FirstOrDefault(r => r.sharedMaterial.GetFloat("_RoomHeadClear") > 0f) ?? room.FirstOrDefault()
                ?? throw new InvalidOperationException("the room is shown but has no part");
            var material = new Material(roomTemplate.sharedMaterial) { name = "RoomCheck" };
            material.DisableKeyword("RECON_DISSOLVE");
            material.SetFloat("_Dissolve", 1f);
            material.SetFloat("_RoomHeadClear", ReconSceneMeshes.RoomHeadClear);
            var made = new List<GameObject>();
            GameObject Box(string what, Vector3 centre, Vector3 size, bool test)
            {
                GameObject g = GameObject.CreatePrimitive(PrimitiveType.Cube);
                g.name = "RoomCheck " + what;
                Object.DestroyImmediate(g.GetComponent<Collider>());
                if (test) g.transform.SetParent(recon.transform, true);
                g.transform.SetPositionAndRotation(centre, Quaternion.identity);
                g.transform.localScale = size;
                if (test) g.GetComponent<Renderer>().sharedMaterial = material;
                made.Add(g);
                return g;
            }

            // What is guarded.
            Vector3 lo = ClipMin, hi = ClipMax;
            GameObject slab = Box("bench", new Vector3((lo.x + hi.x) / 2f, LabLayout.BenchTop + RoomTableBand - 0.01f, (lo.z + hi.z) / 2f), new Vector3(hi.x - lo.x, 0.02f, hi.z - lo.z), false);
            var guardedRoots = new List<Transform> { slab.transform };
            guardedRoots.AddRange(Object.FindObjectsByType<JetRoverArmRig>(FindObjectsInactive.Exclude, FindObjectsSortMode.None).Select(r => r.transform));
            var so = new SerializedObject(recon);
            SerializedProperty lifts = so.FindProperty("liftWhileShown");
            for (int i = 0; lifts != null && i < lifts.arraySize; i++)
                if (lifts.GetArrayElementAtIndex(i).objectReferenceValue is Transform t && t != null && t.gameObject.activeInHierarchy) guardedRoots.Add(t);
            foreach (MeshRenderer r in Object.FindObjectsByType<MeshRenderer>(FindObjectsInactive.Exclude, FindObjectsSortMode.None))
            {
                if (r.name == "Screen" && r.transform.parent != null && r.transform.parent.name == "Panel") guardedRoots.Add(r.transform.parent);
                if (r.name == "Backing" && r.transform.parent != null && r.transform.parent.name == "Card") guardedRoots.Add(r.transform.parent);
            }
            bool[] guarded = Mask(cam, guardedRoots, W, H);

            var block = new MaterialPropertyBlock();
            var saved = new Dictionary<Renderer, MaterialPropertyBlock>();
            void Paint(IEnumerable<Renderer> set)
            {
                foreach (Renderer r in set)
                {
                    var b = new MaterialPropertyBlock();
                    r.GetPropertyBlock(b);
                    if (!saved.ContainsKey(r)) saved[r] = b;
                    r.GetPropertyBlock(block);
                    block.SetTexture("_BaseMap", Texture2D.whiteTexture);
                    block.SetColor("_BaseColor", new Color(1f, 0f, 1f));
                    block.SetFloat("_Shade", 0f);
                    block.SetFloat("_Highlight", 0f);
                    block.SetFloat("_CompletedAll", 0f);
                    r.SetPropertyBlock(block);
                }
            }
            void Restore()
            {
                foreach (KeyValuePair<Renderer, MaterialPropertyBlock> kv in saved) if (kv.Key != null) kv.Key.SetPropertyBlock(kv.Value);
                saved.Clear();
            }
            // The room's limits off: no bench volume, no soft boxes (the head clearance is per material).
            bool[] Render(bool limits)
            {
                recon.UpdateKeepOut();
                if (!limits)
                {
                    Shader.SetGlobalFloat("_ReconClipOn", 0f);
                    Shader.SetGlobalFloat("_ReconProtectSoftCount", 0f);
                    Shader.SetGlobalFloat("_ReconProtectCount", 0f);
                }
                bool[] m = MagentaMask(LabCapture.Render(cam, W, H));
                recon.UpdateKeepOut();
                return m;
            }

            var lines = new List<string>();
            var partLines = new List<string>();
            foreach (Renderer r in room)
            {
                if (!(r is MeshRenderer) || !r.TryGetComponent(out MeshFilter mf) || mf.sharedMesh == null) continue;
                Vector3[] v = mf.sharedMesh.vertices;
                float near = float.PositiveInfinity;
                int inside = 0;
                foreach (Vector3 local in v)
                {
                    Vector3 w = r.transform.TransformPoint(local);
                    float d = new Vector2(w.x - Views[0].From.x, w.z - Views[0].From.z).magnitude;
                    near = Mathf.Min(near, d);
                    if (d < ReconSceneMeshes.RoomHeadClear) inside++;
                }
                partLines.Add(string.Format(CultureInfo.InvariantCulture, "{0} y {1:F2}..{2:F2} x {3:F2}..{4:F2} z {5:F2}..{6:F2}, nearest {7:F2} m from the eye's axis ({8}/{9} vertices inside {10:F1} m{11})",
                    r.gameObject.name, r.bounds.min.y, r.bounds.max.y, r.bounds.min.x, r.bounds.max.x, r.bounds.min.z, r.bounds.max.z, near, inside, v.Length,
                    ReconSceneMeshes.RoomHeadClear, r.sharedMaterial.GetFloat("_RoomHeadClear") > 0f ? "" : "; no head clearance"));
            }
            ok = true;
            try
            {
                bool[] baseline = Render(true);
                (int drawn, int front, int any) Count(bool[] with, bool[] without)
                {
                    int d = 0, f = 0, a = 0;
                    for (int i = 0; i < baseline.Length; i++)
                    {
                        if (baseline[i]) continue;
                        if (with[i]) a++;
                        if (!guarded[i]) continue;
                        if (without[i]) f++;
                        if (with[i]) d++;
                    }
                    return (d, f, a);
                }

                // The scan's room parts.
                Paint(room);
                (int drawn, int front, int _) = Count(Render(true), Render(false));
                Restore();
                bool partsOk = front < MinPixels || (float)drawn / front <= RoomFaintLimit;
                ok &= partsOk;
                lines.Add(front < MinPixels
                    ? string.Format(CultureInfo.InvariantCulture, "{0}room parts ({1}) in front of nothing guarded ({2} px)", partsOk ? "" : "FAIL ", room.Count, front)
                    : string.Format(CultureInfo.InvariantCulture, "{0}room parts ({1}) drawn on {2}/{3} px in front of what is guarded ({4:P0})", partsOk ? "" : "FAIL ", room.Count, drawn, front, (float)drawn / front));

                // A post beside the bench, in front of its left end.
                Vector3 eye = Views[0].From;
                GameObject post = Box("post", new Vector3(PostAt.x, 0.85f, PostAt.y), new Vector3(0.05f, 1.7f, 0.05f), true);
                Renderer postRenderer = post.GetComponent<Renderer>();
                Paint(new[] { postRenderer });
                (int pd, int pf, int _) = Count(Render(true), Render(false));
                Restore();
                Object.DestroyImmediate(post);
                bool postOk = pf >= MinPixels && (float)pd / pf <= RoomFaintLimit;
                ok &= postOk;
                lines.Add(string.Format(CultureInfo.InvariantCulture, "{0}a test post {1:F2} m from the eye drawn on {2}/{3} px in front of what is guarded ({4:P0}{5})",
                    postOk ? "" : "FAIL ", new Vector2(PostAt.x - eye.x, PostAt.y - eye.z).magnitude, pd, pf, pf > 0 ? (float)pd / pf : 0f,
                    pf < MinPixels ? "; in front of nothing guarded, so it tests nothing" : ""));

                // A tripod around the operator.
                var legs = new List<Renderer>();
                for (int k = 0; k < 3; k++)
                {
                    float angle = Mathf.Deg2Rad * (60f + 120f * k);
                    var at = new Vector3(eye.x + 0.3f * Mathf.Sin(angle), 0.75f, eye.z + 0.3f * Mathf.Cos(angle));
                    legs.Add(Box("tripod leg " + k, at, new Vector3(0.03f, 1.5f, 0.03f), true).GetComponent<Renderer>());
                }
                Paint(legs);
                (int _, int _, int legsDrawn) = Count(Render(true), Render(false));
                material.SetFloat("_RoomHeadClear", 0f);
                (int _, int _, int legsBare) = Count(Render(true), Render(false));
                material.SetFloat("_RoomHeadClear", ReconSceneMeshes.RoomHeadClear);
                Restore();
                bool tripodOk = legsDrawn == 0 && legsBare >= MinPixels;
                ok &= tripodOk;
                lines.Add(string.Format(CultureInfo.InvariantCulture, "{0}a test tripod 0.3 m around the eye's axis drawn on {1} px ({2} px with the head clearance off{3})",
                    tripodOk ? "" : "FAIL ", legsDrawn, legsBare, legsBare < MinPixels ? ", so it tests nothing" : ""));
            }
            finally
            {
                Restore();
                foreach (GameObject g in made) if (g != null) Object.DestroyImmediate(g);
                Object.DestroyImmediate(material);
                recon.UpdateKeepOut();
            }
            return $"{name}: {(ok ? "PASS" : "FAIL")} room from the default eye (limit {RoomFaintLimit:P0} drawn in front of the bench, the arms, the controls, the screens and the card; nothing within {ReconSceneMeshes.RoomHeadClear:F1} m of the eye's axis): {string.Join(", ", lines)}"
                + $"\n    room parts: {string.Join("; ", partLines)}";
        }

        /// <summary>Where RoomCheck's test post stands (world x, z): inside the bench volume, on the left of the default view
        /// (27 degrees left of straight ahead; the view is turned 15 degrees right and is 45 degrees wide each side).</summary>
        private static readonly Vector2 PostAt = new Vector2(-0.25f, 0.45f);

        /// <summary>The height over the bench top up to which the room is solid inside the bench volume (ReconScene.shader's
        /// ReconRoomTableBand, 5 cm over the volume's floor, which is 2 cm under the bench top).</summary>
        private const float RoomTableBand = 0.03f;

        /// <summary>The share of room pixels in front of something guarded that may still be drawn: the faint dither's 0.3, plus edges.</summary>
        private const float RoomFaintLimit = 0.45f;

        /// <summary>
        /// The keep-out's reverse (uN4): it must not eat what it does not protect. Two magenta test cubes drawn as scan parts
        /// (5 cm, standing 6 cm clear of RECORD's plinth toward the eye; 10 cm, standing under the card), then each scan part
        /// and each cube painted flat magenta (opaque) in turn, rendered from the default eye with the keep-out on, with only
        /// the soft boxes (screens, card, toast) and with none. The controls' boxes may drop no more than
        /// <see cref="KeepOutLimit"/> of its magenta pixels; what the soft boxes leave out (the faint dither, by design) is
        /// reported, not judged. Magenta already in the shot with nothing painted is not counted; parts under 50 px are not
        /// judged. A failing part writes <c>{name}-keepout-{part}.png</c>, the dropped pixels in red.
        /// </summary>
        private static string KeepOutCheck(Camera cam, ReconSceneBridge recon, string name, string dir, out bool ok)
        {
            const int W = 800, H = 600, MinPixels = 50;
            cam.transform.SetPositionAndRotation(Views[0].From, Quaternion.LookRotation(Views[0].To - Views[0].From, Vector3.up));
            cam.fieldOfView = Views[0].Fov;
            cam.aspect = (float)W / H;
            // The room is not judged here: every box drops all of the room in front of it by design (RoomCheck judges the room).
            List<Renderer> parts = ScanRenderers(recon).Where(r => r.gameObject.name != "edges" && r.sharedMaterial.GetFloat("_Room") <= 0f).ToList();
            Renderer solid = parts.FirstOrDefault(r => r.sharedMaterial.GetFloat("_Ghost") <= 0f) ?? throw new InvalidOperationException("the scan has no opaque part to copy a material from");
            var material = new Material(solid.sharedMaterial);
            material.DisableKeyword("RECON_DISSOLVE");
            material.SetFloat("_Dissolve", 1f);
            material.SetFloat("_Highlight", 0f);
            var cubes = new List<(string, GameObject)>();
            GameObject Cube(string what, Vector3 centre, float size)
            {
                GameObject g = GameObject.CreatePrimitive(PrimitiveType.Cube);
                g.name = "KeepOutTest " + what;
                Object.DestroyImmediate(g.GetComponent<Collider>());
                g.transform.SetParent(recon.transform, true);
                g.transform.SetPositionAndRotation(centre, Quaternion.identity);
                g.transform.localScale = Vector3.one * size;
                g.GetComponent<Renderer>().sharedMaterial = material;
                cubes.Add((what, g));
                return g;
            }
            Vector3 eye = Views[0].From;
            GameObject record = GameObject.Find("RecordButton");
            if (record != null)
            {
                // 6 cm clear of RECORD's renderers toward the eye: out of its box's 3 cm reach (its box is 5 mm larger).
                Bounds rb = new Bounds(record.transform.position, Vector3.zero);
                foreach (Renderer rr in record.GetComponentsInChildren<Renderer>(false)) rb.Encapsulate(rr.bounds);
                Vector3 r = record.transform.position;
                Vector3 toward = new Vector3(eye.x - rb.center.x, 0f, eye.z - rb.center.z).normalized;
                float support = Mathf.Abs(toward.x) * rb.extents.x + Mathf.Abs(toward.z) * rb.extents.z;
                Vector3 c = new Vector3(rb.center.x, r.y + 0.025f, rb.center.z) + toward * (support + 0.06f + 0.025f);
                Cube("cube in front of RECORD", c, 0.05f);
            }
            var button = Object.FindAnyObjectByType<ReconSceneButton>(FindObjectsInactive.Exclude);
            float floor = button != null ? button.transform.position.y : LabLayout.BenchTop;
            Cube("cube under the card", new Vector3(CardPosition.x, floor + 0.05f, CardPosition.z), 0.10f);

            var items = parts.Select(r => (r.gameObject.name.Replace('_', ' '), r)).Concat(cubes.Select(c => (c.Item1, c.Item2.GetComponent<Renderer>()))).ToList();
            var block = new MaterialPropertyBlock();
            var saved = new Dictionary<Renderer, MaterialPropertyBlock>();
            foreach ((string _, Renderer r) in items)
            {
                var b = new MaterialPropertyBlock();
                r.GetPropertyBlock(b);
                saved[r] = b;
            }
            var lines = new List<string>();
            var skipped = new List<string>();
            ok = true;
            try
            {
                foreach ((string _, GameObject g) in cubes)
                {
                    Renderer r = g.GetComponent<Renderer>();
                    block.Clear();
                    block.SetColor("_BaseColor", new Color(0.5f, 0.5f, 0.5f));
                    block.SetTexture("_BaseMap", Texture2D.whiteTexture);
                    r.SetPropertyBlock(block);
                }
                // What is magenta with nothing painted (the colour bars' last stripe, behind or beside the scan) is not counted.
                recon.UpdateKeepOut();
                Shader.SetGlobalFloat("_ReconProtectCount", 0f);
                bool[] baseline = MagentaMask(LabCapture.Render(cam, W, H));
                recon.UpdateKeepOut();
                foreach ((string what, Renderer r) in items)
                {
                    r.GetPropertyBlock(block);
                    block.SetTexture("_BaseMap", Texture2D.whiteTexture);
                    block.SetColor("_BaseColor", new Color(1f, 0f, 1f));
                    block.SetFloat("_Shade", 0f);
                    block.SetFloat("_Highlight", 0f);
                    block.SetFloat("_CompletedAll", 0f);
                    block.SetFloat("_Ghost", 0f);
                    block.SetFloat("_Rim", 0f);
                    r.SetPropertyBlock(block);
                    recon.UpdateKeepOut();
                    Texture2D withImage = LabCapture.Render(cam, W, H);
                    bool[] withMask = MagentaMask(withImage, keep: true);
                    Shader.SetGlobalFloat("_ReconProtectCount", recon.SoftProtectedBoxes);
                    bool[] faintMask = MagentaMask(LabCapture.Render(cam, W, H));
                    Shader.SetGlobalFloat("_ReconProtectCount", 0f);
                    bool[] withoutMask = MagentaMask(LabCapture.Render(cam, W, H));
                    recon.UpdateKeepOut();
                    // dropped: what the controls' boxes take; faint: what the screens', card's and toast's dither leaves out.
                    int with = 0, without = 0, dropped = 0, faint = 0;
                    for (int i = 0; i < baseline.Length; i++)
                    {
                        if (baseline[i]) continue;
                        if (withMask[i]) with++;
                        if (withoutMask[i]) without++;
                        if (withoutMask[i] && !faintMask[i]) faint++;
                        if (faintMask[i] && !withMask[i]) dropped++;
                    }
                    if (cubes.Any(c => c.Item2.GetComponent<Renderer>() == r))
                    {
                        block.Clear();
                        block.SetColor("_BaseColor", new Color(0.5f, 0.5f, 0.5f));
                        block.SetTexture("_BaseMap", Texture2D.whiteTexture);
                        r.SetPropertyBlock(block);
                    }
                    else r.SetPropertyBlock(saved[r]);
                    if (without < MinPixels)
                    {
                        skipped.Add($"{what} ({without} px)");
                        continue;
                    }
                    float lost = (float)dropped / without;
                    bool partOk = lost <= KeepOutLimit;
                    if (!partOk)
                    {
                        ok = false;
                        // Where it was lost: red over the dimmed shot.
                        Color32[] px = withImage.GetPixels32();
                        for (int i = 0; i < px.Length; i++)
                            px[i] = !baseline[i] && faintMask[i] && !withMask[i] ? new Color32(255, 40, 40, 255)
                                : new Color32((byte)(px[i].r / 3), (byte)(px[i].g / 3), (byte)(px[i].b / 3), 255);
                        withImage.SetPixels32(px);
                        withImage.Apply();
                        File.WriteAllBytes(Path.Combine(dir, $"{name}-keepout-{what.Replace(' ', '-')}.png"), withImage.EncodeToPNG());
                    }
                    Object.DestroyImmediate(withImage);
                    lines.Add(string.Format(CultureInfo.InvariantCulture, "{0}{1}{5} {2}/{3} px kept (dropped {4:P1}{6})", partOk ? "" : "FAIL ", what, with, without, lost,
                        r.sharedMaterial.GetFloat("_Ghost") > 0f ? " (a ghost, tested as opaque)" : "",
                        faint > 0 ? string.Format(CultureInfo.InvariantCulture, "; {0:P0} in front of a screen, the card or the toast, drawn faint by design", (float)faint / without) : ""));
                }
            }
            finally
            {
                foreach (KeyValuePair<Renderer, MaterialPropertyBlock> kv in saved) if (kv.Key != null) kv.Key.SetPropertyBlock(kv.Value);
                foreach ((string _, GameObject g) in cubes) Object.DestroyImmediate(g);
                Object.DestroyImmediate(material);
                recon.UpdateKeepOut();
            }
            return $"{name}: {(ok ? "PASS" : "FAIL")} keep-out (limit {KeepOutLimit:P0} of each part dropped by the controls' boxes): {string.Join(", ", lines)}" +
                   (skipped.Count > 0 ? $"; not judged (under {MinPixels} px from this eye): {string.Join(", ", skipped)}" : "") +
                   (recon.RoomShown ? "; the room's parts not judged here (the controls' boxes do not apply to the room: room.txt)" : "");
        }

        /// <summary>The share of a part's pixels the keep-out may take from the default eye (uN4).</summary>
        private const float KeepOutLimit = 0.10f;

        /// <summary>Which pixels are flat magenta; frees the image unless <paramref name="keep"/>.</summary>
        private static bool[] MagentaMask(Texture2D image, bool keep = false)
        {
            Color32[] px = image.GetPixels32();
            var on = new bool[px.Length];
            for (int i = 0; i < px.Length; i++) on[i] = px[i].r > 180 && px[i].g < 90 && px[i].b > 180;
            if (!keep) Object.DestroyImmediate(image);
            return on;
        }

        /// <summary>Inside the convex quad <paramref name="q"/> by at least <paramref name="inset"/> pixels from every edge.</summary>
        private static bool InsideInset(Vector2[] q, Vector2 p, float inset)
        {
            float sign = 0f;
            for (int i = 0; i < 4; i++)
            {
                Vector2 e0 = q[i], e1 = q[(i + 1) % 4];
                Vector2 e = e1 - e0;
                float cross = (e.x * (p.y - e0.y) - e.y * (p.x - e0.x)) / Mathf.Max(e.magnitude, 1e-4f);
                if (sign == 0f) sign = Mathf.Sign(cross);
                if (cross * sign < inset) return false;
            }
            return true;
        }

        /// <summary>
        /// The closest headless stand-in for <c>recon_render_ms</c>: the operator's view rendered at about one Galaxy XR eye
        /// (2048 x 2048, 4x MSAA), each frame waited for by a one-pixel read back, in alternating blocks: no scan, the bench's
        /// scan only, and (a scan with a room) the scan with its room, the virtual lab's shell hidden as the app does. The
        /// median differences are the scan's and the room's cost on this machine's GPU. Not the headset's number.
        /// </summary>
        private static string TimeDrawing(Camera cam, ReconSceneBridge recon, ReconScan scan, int fileBytes, double loadMs)
        {
            const int Size = 2048, Blocks = 6, PerBlock = 20;
            bool hasRoom = recon.HasRoom;
            int modes = hasRoom ? 3 : 2;
            var target = new RenderTexture(Size, Size, 24, RenderTextureFormat.ARGB32, RenderTextureReadWrite.sRGB) { antiAliasing = 4 };
            var pixel = new Texture2D(1, 1, TextureFormat.RGBA32, false);
            cam.targetTexture = target;
            var times = new[] { new List<double>(), new List<double>(), new List<double>() }; // none, bench, room
            void Mode(int m)
            {
                recon.Visible = m > 0;
                recon.RoomVisible = m == 2;
            }
            try
            {
                for (int i = 0; i < 10; i++) Frame(cam, target, pixel); // warm-up: shader variants, uploads
                for (int m = 0; m < modes; m++)
                {
                    Mode(m);
                    for (int i = 0; i < 10; i++) Frame(cam, target, pixel);
                }
                for (int b = 0; b < modes * Blocks; b++)
                {
                    int m = b % modes;
                    Mode(m);
                    Frame(cam, target, pixel);
                    for (int i = 0; i < PerBlock; i++) times[m].Add(Frame(cam, target, pixel));
                }
            }
            finally
            {
                recon.Visible = true;
                recon.RoomVisible = true;
                cam.targetTexture = null;
                target.Release();
                Object.DestroyImmediate(target);
                Object.DestroyImmediate(pixel);
            }

            double mOff = Median(times[0]), mBench = Median(times[1]);
            string text = string.Format(CultureInfo.InvariantCulture,
                "scan '{0}' ({1} bytes): {2} triangles, {3:F1} MiB of textures (room included), editor load {4:F0} ms. " +
                "Operator view at {5}x{5} 4xMSAA, {6} frames each, frame waited for: median {7:F2} ms with the bench's scan, {8:F2} ms without a scan, " +
                "difference {9:F2} ms (p90 {10:F2} vs {11:F2}).",
                scan.ScanId, fileBytes, recon.TriangleCount, recon.TextureBytes / (1024.0 * 1024.0), loadMs, Size, times[1].Count, mBench, mOff,
                mBench - mOff, Percentile(times[1], 0.9), Percentile(times[0], 0.9));
            if (hasRoom)
            {
                double mRoom = Median(times[2]);
                text += string.Format(CultureInfo.InvariantCulture,
                    " With the room on (the virtual lab's shell hidden): median {0:F2} ms (p90 {1:F2}), {2:F2} ms over no scan, {3:F2} ms over the bench's scan only.",
                    mRoom, Percentile(times[2], 0.9), mRoom - mOff, mRoom - mBench);
            }
            return text + string.Format(CultureInfo.InvariantCulture, " GPU: {0}. Editor stand-in for recon_render_ms, not the headset.", SystemInfo.graphicsDeviceName);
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
