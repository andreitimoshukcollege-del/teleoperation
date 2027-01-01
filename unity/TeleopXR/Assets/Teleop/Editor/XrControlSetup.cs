using System;
using System.Linq;
using Teleop.Bridge;
using TMPro;
using Unity.XR.CoreUtils;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.SceneManagement;
using Object = UnityEngine.Object;

// C# 9: block-scoped namespace only, like the rest of unity/.
namespace Teleop.XR.Editor
{
    /// <summary>
    /// Puts clutch control and the off-hand gripper into the scene (docs/adr/0017). Idempotent, and
    /// touches only what it owns:
    /// <list type="bullet">
    /// <item>the drag target loses its grab interactable, rigidbody, collider and old highlight script, and
    /// shrinks to a marker. It stays the bridge's input; the clutch moves it now;</item>
    /// <item><see cref="HandClutchDriver"/> is added next to <see cref="JetRoverOperatorBridge"/> and
    /// wired to the arm rig, the XR Origin and the display's caption line;</item>
    /// <item><see cref="TwinGripper"/> is added on the wrist's twin visual and wired to its fingers and
    /// its roll group;</item>
    /// <item>the robot's power and pause buttons (<see cref="MotionToggleButton"/>) are built on the
    /// bench's front-left corner, and the bridge is set to start with motion <b>off</b>;</item>
    /// <item>the twin's predicted and last-measured arms, the commanded arm's ghost appearance, and
    /// three switches that show or hide each arm (docs/adr/0018).</item>
    /// </list>
    /// <see cref="LabDressing.Apply"/> calls it after every rebuild, because a rebuild replaces the twin.
    /// <b>Teleop → XR → Set Up Clutch Control</b>, or headless:
    /// <c>just _unity-batch TeleopXR Teleop.XR.Editor.XrControlSetup.Run</c>.
    /// </summary>
    public static class XrControlSetup
    {
        public const float MarkerDiameter = 0.02f;

        [MenuItem("Teleop/XR/Set Up Clutch Control")]
        public static void RunFromMenu()
        {
            Apply(SceneManager.GetActiveScene());
            EditorSceneManager.SaveOpenScenes();
        }

        public static void Run()
        {
            try
            {
                Scene scene = EditorSceneManager.OpenScene(XrLabSceneBuilder.ScenePath, OpenSceneMode.Single);
                Apply(scene);
                EditorSceneManager.SaveScene(scene);
                Debug.Log("[xr-scene] clutch control set up");
                EditorApplication.Exit(0);
            }
            catch (Exception e)
            {
                Debug.LogError($"[xr-scene] FAILED: {e}");
                EditorApplication.Exit(1);
            }
        }

        /// <summary>
        /// The arm the clutch commands: the bridge's own <c>armRig</c>. The scene also holds the
        /// predicted and measured twin arms, which are rigs too, so "any rig" is not good enough.
        /// </summary>
        public static JetRoverArmRig CommandedRig()
        {
            var bridge = Object.FindAnyObjectByType<JetRoverOperatorBridge>(FindObjectsInactive.Include);
            if (bridge != null && new SerializedObject(bridge).FindProperty("armRig").objectReferenceValue is JetRoverArmRig rig)
            {
                return rig;
            }

            return Object.FindAnyObjectByType<JetRoverArmRig>(FindObjectsInactive.Include);
        }

        public static void Apply(Scene scene)
        {
            var bridge = Object.FindAnyObjectByType<JetRoverOperatorBridge>(FindObjectsInactive.Include)
                ?? throw new InvalidOperationException("the scene has no JetRoverOperatorBridge");
            var rig = CommandedRig()
                ?? throw new InvalidOperationException("the scene has no JetRoverArmRig");
            var origin = Object.FindAnyObjectByType<XROrigin>(FindObjectsInactive.Include)
                ?? throw new InvalidOperationException("the scene has no XR Origin");
            var target = new SerializedObject(bridge).FindProperty("dragTarget").objectReferenceValue as Transform
                ?? throw new InvalidOperationException("JetRoverOperatorBridge.dragTarget is not assigned");

            StripGrab(target);

            HandClutchDriver driver = bridge.GetComponent<HandClutchDriver>() ?? bridge.gameObject.AddComponent<HandClutchDriver>();
            var driverSo = new SerializedObject(driver);
            driverSo.FindProperty("bridge").objectReferenceValue = bridge;
            driverSo.FindProperty("armRig").objectReferenceValue = rig;
            driverSo.FindProperty("origin").objectReferenceValue = origin;
            TMP_Text caption = Object.FindObjectsByType<TMP_Text>(FindObjectsInactive.Include, FindObjectsSortMode.None)
                .FirstOrDefault(t => t.name == "DisplayCaption");
            driverSo.FindProperty("statusLabel").objectReferenceValue = caption;
            driverSo.ApplyModifiedPropertiesWithoutUndo();

            // Taking the headset off turns the robot off (park, then relax).
            HeadsetRemovalGuard guard = bridge.GetComponent<HeadsetRemovalGuard>() ?? bridge.gameObject.AddComponent<HeadsetRemovalGuard>();
            var guardSo = new SerializedObject(guard);
            guardSo.FindProperty("bridge").objectReferenceValue = bridge;
            guardSo.ApplyModifiedPropertiesWithoutUndo();

            // Off until the button is pressed: nothing reaches the robot at launch.
            var bridgeSo = new SerializedObject(bridge);
            bridgeSo.FindProperty("motionEnabledAtStart").boolValue = false;
            // The marker follows what the collision-aware IK reaches, so it never sits inside the
            // robot and the clutch re-engages from the arm (docs/adr/0020).
            bridgeSo.FindProperty("snapTargetToReachable").boolValue = true;
            bridgeSo.ApplyModifiedPropertiesWithoutUndo();
            BuildMotionButton(scene, bridge, origin);

            var upper = new SerializedObject(rig).FindProperty("upperPitchPivot").objectReferenceValue as Transform;
            Transform visual = upper != null ? upper.Find(JetRoverTwin.VisualName) : null;
            if (visual != null)
            {
                TwinGripper twin = visual.GetComponent<TwinGripper>() ?? visual.gameObject.AddComponent<TwinGripper>();
                var twinSo = new SerializedObject(twin);
                twinSo.FindProperty("bridge").objectReferenceValue = bridge;
                Transform roll = visual.Find(JetRoverTwin.RollName);
                twinSo.FindProperty("rollPivot").objectReferenceValue = roll;
                twinSo.FindProperty("leftFinger").objectReferenceValue = roll != null ? roll.Find(JetRoverTwin.FingerName + "L") : null;
                twinSo.FindProperty("rightFinger").objectReferenceValue = roll != null ? roll.Find(JetRoverTwin.FingerName + "R") : null;
                // The CAD gripper's hinged jaws (JetRoverCad), when that is the model.
                Transform Find(string n) => roll == null ? null : roll.GetComponentsInChildren<Transform>(true).FirstOrDefault(t => t.name == n);
                twinSo.FindProperty("leftJaw").objectReferenceValue = Find(JetRoverCad.JawLeft);
                twinSo.FindProperty("leftJawOuter").objectReferenceValue = Find(JetRoverCad.JawLeftOuter);
                twinSo.FindProperty("rightJaw").objectReferenceValue = Find(JetRoverCad.JawRight);
                twinSo.FindProperty("rightJawOuter").objectReferenceValue = Find(JetRoverCad.JawRightOuter);
                twinSo.FindProperty("travelMeters").floatValue = JetRoverTwin.FingerTravel;
                twinSo.ApplyModifiedPropertiesWithoutUndo();
            }

            BuildTwinArms(scene, bridge, rig, origin);
            BuildSpeedSlider(scene, bridge, origin);
            BuildConsole(scene, bridge, origin);
            BuildTrainingCourse(scene, bridge, origin);
            BuildDisplayHandle(scene, driver);
            EditorSceneManager.MarkSceneDirty(scene);
        }

        public const string CourseName = "TrainingCourse";

        /// <summary>
        /// The training course (docs/adr/0024) on the bench's right, away from the robot controls on its
        /// left: START/STOP and TRAIN/TEST caps at the front, the panel standing behind them, and the
        /// targets, bead and curve it draws in the workspace (inactive until a round shows them; their
        /// positions are set at runtime). Rebuilt on every run.
        /// </summary>
        private static void BuildTrainingCourse(Scene scene, JetRoverOperatorBridge bridge, XROrigin origin)
        {
            foreach (GameObject old in scene.GetRootGameObjects().Where(r => r.name == CourseName).ToList())
            {
                Object.DestroyImmediate(old);
            }

            float top = LabLayout.BenchTop;
            var root = new GameObject(CourseName).transform;
            root.position = new Vector3(0f, top, 0f);
            var view = root.gameObject.AddComponent<TrainingCourseView>();

            Material capMaterial = LabMaterials.Unlit("CourseCap", Color.white);
            Material plinthMaterial = LabMaterials.Lit("MotionButtonPlinth", new Color(0.06f, 0.062f, 0.068f), 0.6f, 0.5f);
            Color text = new Color(0.82f, 0.86f, 0.9f);
            float frontZ = LabLayout.BenchNearZ + 0.12f;
            Renderer start = Cap(root, "Start", new Vector3(LabLayout.ArmBase.x + 0.42f, 0f, frontZ), 0.045f, capMaterial, plinthMaterial);
            TextMeshPro startLabel = LabParts.Label("Label", start.transform.parent, new Vector3(0f, 0.006f, -0.048f), Quaternion.Euler(60f, 0f, 0f),
                "START\n<size=60%>course</size>", 0.13f, Color.white, new Vector2(0.1f, 0.04f), TextAlignmentOptions.Center, FontStyles.Bold);
            Renderer purpose = Cap(root, "Purpose", new Vector3(LabLayout.ArmBase.x + 0.54f, 0f, frontZ), 0.032f, capMaterial, plinthMaterial);
            TextMeshPro purposeLabel = LabParts.Label("Label", purpose.transform.parent, new Vector3(0f, 0.006f, -0.042f), Quaternion.Euler(60f, 0f, 0f),
                "TRAIN\n<size=60%>data</size>", 0.13f, Color.white, new Vector2(0.1f, 0.04f), TextAlignmentOptions.Center, FontStyles.Bold);

            // Standing behind the caps, tilted back and turned toward the operator at x = 0, as the console's panel is on the left.
            TextMeshPro panel = LabParts.Label("Panel", root, new Vector3(LabLayout.ArmBase.x + 0.5f, 0.22f, LabLayout.BenchNearZ + 0.3f),
                Quaternion.Euler(28f, 35f, 0f), "<b>TRAINING COURSE</b>  train data\nPress START.", 0.24f, text, new Vector2(0.56f, 0.34f),
                TextAlignmentOptions.TopLeft);
            panel.richText = true;

            // What a round draws: magenta, which no arm or control uses (TwinColors).
            Color magenta = new Color(1f, 0.2f, 0.85f);
            Material targetMaterial = LabMaterials.Unlit("CourseTarget", magenta);
            var shapes = new GameObject("Shapes").transform;
            shapes.SetParent(root, false);
            var targets = new Renderer[8];
            for (int i = 0; i < targets.Length; i++)
            {
                GameObject t = GameObject.CreatePrimitive(PrimitiveType.Sphere);
                t.name = $"Target{i}";
                t.transform.SetParent(shapes, false);
                t.transform.localScale = Vector3.one * 0.035f;
                Object.DestroyImmediate(t.GetComponent<Collider>());
                Renderer r = t.GetComponent<Renderer>();
                r.sharedMaterial = targetMaterial;
                r.shadowCastingMode = UnityEngine.Rendering.ShadowCastingMode.Off;
                t.SetActive(false);
                targets[i] = r;
            }

            GameObject bead = GameObject.CreatePrimitive(PrimitiveType.Sphere);
            bead.name = "Bead";
            bead.transform.SetParent(shapes, false);
            bead.transform.localScale = Vector3.one * 0.03f;
            Object.DestroyImmediate(bead.GetComponent<Collider>());
            bead.GetComponent<Renderer>().sharedMaterial = targetMaterial;
            bead.GetComponent<Renderer>().shadowCastingMode = UnityEngine.Rendering.ShadowCastingMode.Off;
            bead.SetActive(false);

            var pathObject = new GameObject("Path");
            pathObject.transform.SetParent(shapes, false);
            var line = pathObject.AddComponent<LineRenderer>();
            line.sharedMaterial = LabMaterials.Unlit("CoursePath", magenta * 0.8f);
            line.useWorldSpace = true;
            line.loop = true;
            line.widthMultiplier = 0.004f;
            line.positionCount = 0;
            line.shadowCastingMode = UnityEngine.Rendering.ShadowCastingMode.Off;
            line.receiveShadows = false;
            pathObject.SetActive(false);

            TextMeshPro goal = LabParts.Label("GoalLabel", shapes, Vector3.zero, Quaternion.identity, "OPEN", 0.12f, Color.white,
                new Vector2(0.12f, 0.04f), TextAlignmentOptions.Center, FontStyles.Bold);
            goal.gameObject.SetActive(false);

            var so = new SerializedObject(view);
            so.FindProperty("bridge").objectReferenceValue = bridge;
            so.FindProperty("origin").objectReferenceValue = origin;
            so.FindProperty("startCap").objectReferenceValue = start;
            so.FindProperty("startLabel").objectReferenceValue = startLabel;
            so.FindProperty("purposeCap").objectReferenceValue = purpose;
            so.FindProperty("purposeLabel").objectReferenceValue = purposeLabel;
            so.FindProperty("panel").objectReferenceValue = panel;
            SerializedProperty array = so.FindProperty("targets");
            array.arraySize = targets.Length;
            for (int i = 0; i < targets.Length; i++) array.GetArrayElementAtIndex(i).objectReferenceValue = targets[i];
            so.FindProperty("goalLabel").objectReferenceValue = goal;
            so.FindProperty("bead").objectReferenceValue = bead.GetComponent<Renderer>();
            so.FindProperty("path").objectReferenceValue = line;
            so.ApplyModifiedPropertiesWithoutUndo();
        }

        public const string ConsoleName = "OperatorConsole";

        /// <summary>
        /// The operator console (docs/adr/0023) on the bench's left, behind the motion button and the
        /// twin switches: a row of predictor slots (a cap that draws the twin with that predictor and
        /// a small one beside it that turns it on or off), a row of network disturbances, and the live
        /// numbers standing behind them, tilted toward the operator. The network is three sliders (lag,
        /// jitter, loss) behind the predictor row. The slots' labels come from the
        /// config at runtime, so the scene does not change when the presets do. Rebuilt on every run.
        /// </summary>
        private static void BuildConsole(Scene scene, JetRoverOperatorBridge bridge, XROrigin origin) =>
            BuildConsole(scene, bridge, origin, new JetRoverArmConfig().JointPredictorPresets.Select(p => p.Label).ToArray());

        /// <summary>The console for either robot (docs/adr/0029 amendment): <paramref name="labels"/> are the edit-time slot labels.</summary>
        internal static void BuildConsole(Scene scene, OperatorBridgeBase bridge, XROrigin origin, string[] labels)
        {
            foreach (GameObject old in scene.GetRootGameObjects().Where(r => r.name == ConsoleName).ToList())
            {
                Object.DestroyImmediate(old);
            }

            float top = LabLayout.BenchTop;
            // Behind the motion button and the status line over the switches, and left of the arm's workcell grid.
            const float left = -0.76f, spacing = 0.068f;
            const float predictorZ = LabLayout.BenchNearZ + 0.36f, networkZ = LabLayout.BenchNearZ + 0.48f;
            var root = new GameObject(ConsoleName).transform;
            root.position = new Vector3(0f, top, 0f);
            var console = root.gameObject.AddComponent<OperatorConsole>();

            Material capMaterial = LabMaterials.Unlit("ConsoleCap", Color.white);
            Material plinthMaterial = LabMaterials.Lit("MotionButtonPlinth", new Color(0.06f, 0.062f, 0.068f), 0.6f, 0.5f);
            Color text = new Color(0.82f, 0.86f, 0.9f);
            // Edit-time labels from the robot's default config, so previews show the console; the runtime
            // replaces them with whatever presets the pushed config has.

            for (int i = 0; i < OperatorConsole.MaxPredictors; i++)
            {
                float x = left + i * spacing;
                Renderer select = Cap(root, $"Predictor{i}", new Vector3(x, 0f, predictorZ), 0.032f, capMaterial, plinthMaterial);
                TextMeshPro label = LabParts.Label("Label", select.transform.parent, new Vector3(0.012f, 0.006f, -0.034f), Quaternion.Euler(60f, 0f, 0f),
                    i < labels.Length ? labels[i] : "", 0.085f, text, new Vector2(0.068f, 0.016f), TextAlignmentOptions.Center, FontStyles.Bold);
                Wire(select, label, console, ConsoleButton.Kind.SelectPredictor, i, origin);
                Renderer toggle = Cap(root, $"PredictorOnOff{i}", new Vector3(x + 0.03f, 0f, predictorZ), 0.016f, capMaterial, plinthMaterial);
                Wire(toggle, null, console, ConsoleButton.Kind.TogglePredictor, i, origin);
            }

            // The network disturbance: three sliders behind the predictor row, running away from the
            // operator (near = none), applied together by the console once they settle.
            var network = new[]
            {
                (SpeedSlider.Setting.NetworkLag, "NetworkLag", "LAG", 1000f),
                (SpeedSlider.Setting.NetworkJitter, "NetworkJitter", "JITTER", 200f),
                (SpeedSlider.Setting.NetworkLoss, "NetworkLoss", "LOSS", 30f),
            };
            for (int i = 0; i < network.Length; i++)
            {
                BuildSlider(network[i].Item2, 0f, network[i].Item1, 0f, network[i].Item4, 0f, network[i].Item3, bridge, origin,
                    parent: root, at: new Vector3(left + 0.01f + i * 0.1f, top, networkZ), console: console, length: 0.24f);
            }

            // Standing nearly upright behind the network row, big enough to read from where the operator stands.
            TextMeshPro panel = LabParts.Label("Panel", root, new Vector3(left + 0.23f, 0.33f, networkZ + 0.14f), Quaternion.Euler(22f, -32f, 0f), // raised above the sliders, tilted and turned toward the operator at x = 0
                "<mspace=0.55em><b>PREDICTOR          ERR p50   p95   CORR p95  JIT p95  GRIP p95     n</b>\n(live numbers here once the robot's state arrives)\nnetwork: off</mspace>", 0.125f, text, new Vector2(0.56f, 0.26f), TextAlignmentOptions.TopLeft);
            panel.richText = true;

            var so = new SerializedObject(console);
            so.FindProperty("bridge").objectReferenceValue = bridge;
            so.FindProperty("panel").objectReferenceValue = panel;
            so.ApplyModifiedPropertiesWithoutUndo();
        }

        /// <summary>A level cap on a small plinth, under a child of <paramref name="parent"/>; returns the cap's renderer.</summary>
        private static Renderer Cap(Transform parent, string name, Vector3 position, float diameter, Material capMaterial, Material plinthMaterial)
        {
            var button = new GameObject(name).transform;
            button.SetParent(parent, false);
            button.localPosition = position;
            GameObject plinth = GameObject.CreatePrimitive(PrimitiveType.Cube);
            plinth.name = "Plinth";
            plinth.transform.SetParent(button, false);
            plinth.transform.localPosition = new Vector3(0f, 0.008f, 0f);
            plinth.transform.localScale = new Vector3(diameter + 0.014f, 0.016f, diameter + 0.014f);
            plinth.GetComponent<Renderer>().sharedMaterial = plinthMaterial;
            GameObject cap = GameObject.CreatePrimitive(PrimitiveType.Cylinder);
            cap.name = "Cap";
            cap.transform.SetParent(button, false);
            cap.transform.localPosition = new Vector3(0f, 0.019f, 0f);
            cap.transform.localScale = new Vector3(diameter, 0.004f, diameter); // a cylinder primitive is 2 units tall
            cap.GetComponent<Renderer>().sharedMaterial = capMaterial;
            foreach (Collider collider in button.GetComponentsInChildren<Collider>()) Object.DestroyImmediate(collider);
            return cap.GetComponent<Renderer>();
        }

        private static void Wire(Renderer cap, TMP_Text label, OperatorConsole console, ConsoleButton.Kind kind, int index, XROrigin origin)
        {
            var button = cap.transform.parent.gameObject.AddComponent<ConsoleButton>();
            var so = new SerializedObject(button);
            so.FindProperty("console").objectReferenceValue = console;
            so.FindProperty("kind").enumValueIndex = (int)kind;
            so.FindProperty("index").intValue = index;
            so.FindProperty("origin").objectReferenceValue = origin;
            so.FindProperty("cap").objectReferenceValue = cap;
            so.FindProperty("label").objectReferenceValue = label;
            so.ApplyModifiedPropertiesWithoutUndo();
        }

        public const string SpeedSliderName = "SpeedSlider", DisplayHandleName = "MoveHandle";

        /// <summary>
        /// The arm-speed slider (docs/adr/0018): a track on the bench's left, running away from the
        /// operator (near = slow, far = fast), with a knob and a readout. Rebuilt on every run.
        /// </summary>
        private static void BuildSpeedSlider(Scene scene, JetRoverOperatorBridge bridge, XROrigin origin)
        {
            foreach (GameObject root in scene.GetRootGameObjects().Where(r => r.name == SpeedSliderName || r.name == DelaySliderName).ToList())
            {
                Object.DestroyImmediate(root);
            }

            BuildSlider(SpeedSliderName, 0f, SpeedSlider.Setting.ArmSpeed, 0.5f, 6f, 3.8f, "ARM SPEED", bridge, origin);
            // Beside it: an added delay on the robot's reports (0-400 ms), to see the prediction lead on a fast LAN.
            BuildSlider(DelaySliderName, -0.07f, SpeedSlider.Setting.AddedDelay, 0f, 400f, 0f, "ADDED DELAY", bridge, origin);
        }

        public const string DelaySliderName = "DelaySlider";

        /// <summary>The added-delay slider alone, where the JetRover has it (docs/adr/0029 amendment: the FR3 Duo's shaper sets its own speed, so it has no speed slider).</summary>
        internal static void BuildDelaySlider(Scene scene, OperatorBridgeBase bridge, XROrigin origin)
        {
            foreach (GameObject root in scene.GetRootGameObjects().Where(r => r.name == DelaySliderName).ToList())
            {
                Object.DestroyImmediate(root);
            }

            BuildSlider(DelaySliderName, -0.07f, SpeedSlider.Setting.AddedDelay, 0f, 400f, 0f, "ADDED DELAY", bridge, origin);
        }

        private static void BuildSlider(string name, float xOffset, SpeedSlider.Setting setting, float min, float max, float start,
            string caption, OperatorBridgeBase bridge, XROrigin origin, Transform parent = null, Vector3? at = null,
            OperatorConsole console = null, float length = 0.26f)
        {
            float top = LabLayout.BenchTop;
            const float height = 0.012f;
            var slider = new GameObject(name).transform;
            if (parent != null) slider.SetParent(parent, false);
            slider.position = at ?? new Vector3(LabLayout.ArmBase.x - 0.70f + xOffset, top, LabLayout.BenchNearZ + 0.05f);

            GameObject track = GameObject.CreatePrimitive(PrimitiveType.Cube);
            track.name = "Track";
            track.transform.SetParent(slider, false);
            track.transform.localPosition = new Vector3(0f, height / 2f, length / 2f);
            track.transform.localScale = new Vector3(0.022f, height, length);
            track.GetComponent<Renderer>().sharedMaterial = LabMaterials.Lit("MotionButtonPlinth", new Color(0.06f, 0.062f, 0.068f), 0.6f, 0.5f);

            var slow = new GameObject("NearEnd").transform;
            slow.SetParent(slider, false);
            slow.localPosition = new Vector3(0f, height, 0.01f);
            var fast = new GameObject("FarEnd").transform;
            fast.SetParent(slider, false);
            fast.localPosition = new Vector3(0f, height, length - 0.01f);

            GameObject knob = GameObject.CreatePrimitive(PrimitiveType.Cylinder);
            knob.name = "Knob";
            knob.transform.SetParent(slider, false);
            knob.transform.localScale = new Vector3(0.03f, 0.006f, 0.03f);
            knob.transform.localPosition = new Vector3(0f, height, 0.01f);
            // Neutral white: blue, green and amber belong to the twin's arms (TwinColors).
            Color knobColor = new Color(0.88f, 0.9f, 0.93f);
            bool network = setting == SpeedSlider.Setting.NetworkLag || setting == SpeedSlider.Setting.NetworkJitter || setting == SpeedSlider.Setting.NetworkLoss;
            if (network) knobColor = new Color(1f, 0.62f, 0.15f); // the console's disturbance amber
            knob.GetComponent<Renderer>().sharedMaterial = LabMaterials.Unlit(
                setting == SpeedSlider.Setting.ArmSpeed ? "SpeedKnob" : network ? "NetworkKnob" : "DelayKnob", knobColor);
            foreach (Collider collider in slider.GetComponentsInChildren<Collider>()) Object.DestroyImmediate(collider);

            // Labels stand at the slider's near end, tilted toward the operator; the two sliders' labels alternate depth so they never overlap.
            float labelZ = setting == SpeedSlider.Setting.ArmSpeed || network ? -0.03f : -0.055f;
            TextMeshPro label = LabParts.Label("Label", slider, new Vector3(0f, 0.006f, labelZ), Quaternion.Euler(60f, 0f, 0f),
                caption, 0.1f, knobColor, new Vector2(0.2f, 0.02f), TextAlignmentOptions.Center, FontStyles.Bold);

            var component = slider.gameObject.AddComponent<SpeedSlider>();
            var so = new SerializedObject(component);
            so.FindProperty("setting").enumValueIndex = (int)setting;
            so.FindProperty("bridge").objectReferenceValue = bridge;
            so.FindProperty("console").objectReferenceValue = console;
            so.FindProperty("origin").objectReferenceValue = origin;
            so.FindProperty("trackStart").objectReferenceValue = slow;
            so.FindProperty("trackEnd").objectReferenceValue = fast;
            so.FindProperty("knob").objectReferenceValue = knob.transform;
            so.FindProperty("label").objectReferenceValue = label;
            so.FindProperty("minRadPerSec").floatValue = min;
            so.FindProperty("maxRadPerSec").floatValue = max;
            so.FindProperty("startRadPerSec").floatValue = start;
            so.ApplyModifiedPropertiesWithoutUndo();
        }

        /// <summary>
        /// A bar on top of the camera display, the <see cref="DisplayMover"/> that moves the display
        /// when the clutch hand points at it and pinches (robot motion off only), and the pointer line. Rebuilt on every run; the display itself is the
        /// lab's (LabDisplay).
        /// </summary>
        private static void BuildDisplayHandle(Scene scene, HandClutchDriver driver)
        {
            Transform display = scene.GetRootGameObjects()
                .SelectMany(r => r.GetComponentsInChildren<Transform>(true))
                .FirstOrDefault(t => t.name == "CameraDisplay");
            if (display == null)
            {
                Debug.LogWarning("[xr-scene] no CameraDisplay in the scene; the display cannot be moved (rebuild the lab)");
                return;
            }

            Transform old = display.Find(DisplayHandleName);
            if (old != null) Object.DestroyImmediate(old.gameObject);

            Bounds bounds = default;
            bool any = false;
            foreach (Renderer r in display.GetComponentsInChildren<Renderer>(true))
            {
                if (!any) { bounds = r.bounds; any = true; } else bounds.Encapsulate(r.bounds);
            }

            GameObject handle = GameObject.CreatePrimitive(PrimitiveType.Cylinder);
            handle.name = DisplayHandleName;
            handle.transform.SetParent(display, false);
            handle.transform.position = new Vector3(bounds.center.x, bounds.max.y + 0.05f, bounds.center.z);
            handle.transform.localRotation = Quaternion.Euler(0f, 0f, 90f); // along the display's width
            handle.transform.localScale = new Vector3(0.025f, 0.16f, 0.025f);
            handle.GetComponent<Renderer>().sharedMaterial = LabMaterials.Unlit("DisplayHandle", new Color(0.35f, 0.85f, 1f));
            Object.DestroyImmediate(handle.GetComponent<Collider>());

            DisplayMover mover = display.GetComponent<DisplayMover>() ?? display.gameObject.AddComponent<DisplayMover>();
            var so = new SerializedObject(mover);
            so.FindProperty("handle").objectReferenceValue = handle.GetComponent<Renderer>();
            so.FindProperty("grabMargin").floatValue = 0.05f;
            so.ApplyModifiedPropertiesWithoutUndo();

            // The pointer line, drawn from the hand to the display while the ray is on it.
            Transform oldPointer = driver.transform.Find("DisplayPointer");
            if (oldPointer != null) Object.DestroyImmediate(oldPointer.gameObject);
            var pointerObject = new GameObject("DisplayPointer");
            pointerObject.transform.SetParent(driver.transform, false);
            var line = pointerObject.AddComponent<LineRenderer>();
            line.useWorldSpace = true;
            line.positionCount = 2;
            line.startWidth = 0.004f;
            line.endWidth = 0.002f;
            line.sharedMaterial = LabMaterials.Transparent("DisplayPointer", new Color(1f, 0.85f, 0.25f, 0.8f));
            line.shadowCastingMode = UnityEngine.Rendering.ShadowCastingMode.Off;
            line.receiveShadows = false;
            line.enabled = false;

            var driverSo = new SerializedObject(driver);
            driverSo.FindProperty("displayMover").objectReferenceValue = mover;
            driverSo.FindProperty("pointer").objectReferenceValue = line;
            driverSo.ApplyModifiedPropertiesWithoutUndo();
        }

        public const string PredictedArmName = "PredictedArm", MeasuredArmName = "MeasuredArm", TwinSwitchesName = "TwinSwitches";

        /// <summary>
        /// The predicted and last-measured arms (docs/adr/0018): copies of the commanded arm's
        /// hierarchy, made after its twin visuals are built, so each is a full JetRover arm on the
        /// same base anchor. Their gripper display is fed by <see cref="TwinArmsDriver"/>, not the
        /// bridge. The commanded arm turns into a ghost and the measured one turns faint at runtime
        /// (<see cref="ArmAppearance"/>). Three fingertip switches beside the motion button show or
        /// hide each arm. Everything here is rebuilt on every run.
        /// </summary>
        private static void BuildTwinArms(Scene scene, JetRoverOperatorBridge bridge, JetRoverArmRig rig, XROrigin origin)
        {
            foreach (GameObject root in scene.GetRootGameObjects()
                         .Where(r => r.name == PredictedArmName || r.name == MeasuredArmName || r.name == TwinSwitchesName).ToList())
            {
                Object.DestroyImmediate(root);
            }

            // The commanded arm keeps its reach-warning LED red-capable; everything else turns ghostly.
            var rigSo = new SerializedObject(rig);
            var reachLed = rigSo.FindProperty("reachWarningRenderer").objectReferenceValue as Renderer;
            Color ghost = TwinColors.Commanded;
            ghost.a = 0.25f;
            SetAppearance(rig.gameObject, LabMaterials.TwinArm("TwinGhost", ghost, 1), reachLed);
            // The clutch's "you are driving" cue on the commanded arm's wrist LED is its colour too.
            var commandedRigSo = new SerializedObject(rig);
            commandedRigSo.FindProperty("highlightColor").colorValue = TwinColors.Commanded;
            commandedRigSo.ApplyModifiedPropertiesWithoutUndo();
            TintTarget(bridge);

            JetRoverArmRig predicted = CloneArm(rig, PredictedArmName, out TwinGripper predictedGripper);
            Object.DestroyImmediate(predicted.GetComponent<ArmAppearance>());
            JetRoverArmRig measured = CloneArm(rig, MeasuredArmName, out TwinGripper measuredGripper);
            Color faint = TwinColors.Measured;
            faint.a = 0.3f;
            SetAppearance(measured.gameObject, LabMaterials.TwinArm("TwinMeasured", faint, 0), null);
            // Each arm's wrist LED rests in its own colour, so even the solid predicted arm is marked.
            SetLedColor(predicted, TwinColors.Predicted);
            SetLedColor(measured, TwinColors.Measured);

            ArmDriverFor(bridge, out TwinArmsDriver driver);
            var so = new SerializedObject(driver);
            so.FindProperty("bridge").objectReferenceValue = bridge;
            so.FindProperty("predictedRig").objectReferenceValue = predicted;
            so.FindProperty("predictedGripper").objectReferenceValue = predictedGripper;
            so.FindProperty("measuredRig").objectReferenceValue = measured;
            so.FindProperty("measuredGripper").objectReferenceValue = measuredGripper;
            GameObject[] visuals = rig.GetComponentsInChildren<Transform>(true)
                .Where(t => t.name == JetRoverTwin.VisualName).Select(t => t.gameObject).ToArray();
            SerializedProperty array = so.FindProperty("commandedVisuals");
            array.arraySize = visuals.Length;
            for (int i = 0; i < visuals.Length; i++) array.GetArrayElementAtIndex(i).objectReferenceValue = visuals[i];

            TextMeshPro status = BuildTwinSwitches(scene, driver, origin);
            so.FindProperty("statusLabel").objectReferenceValue = status;
            so.ApplyModifiedPropertiesWithoutUndo();
        }

        /// <summary>
        /// The twin's three switches (PREDICTED, COMMANDED, MEASURED), a row to the right of the motion button, with the
        /// stream's status line above them; for either robot's twin (<see cref="ITwinVisibility"/>). Returns the status line.
        /// </summary>
        internal static TextMeshPro BuildTwinSwitches(Scene scene, MonoBehaviour twin, XROrigin origin)
        {
            foreach (GameObject old in scene.GetRootGameObjects().Where(r => r.name == TwinSwitchesName).ToList())
            {
                Object.DestroyImmediate(old);
            }

            float top = LabLayout.BenchTop;
            var switches = new GameObject(TwinSwitchesName).transform;
            switches.position = new Vector3(LabLayout.ArmBase.x - 0.5f + 0.13f, top, LabLayout.BenchNearZ + 0.12f);
            Material capMaterial = LabMaterials.Unlit("TwinSwitchCap", Color.white);
            Material plinthMaterial = LabMaterials.Lit("MotionButtonPlinth", new Color(0.06f, 0.062f, 0.068f), 0.6f, 0.5f);
            var arms = new[] { (TwinVisibilityButton.Arm.Predicted, "PREDICTED"), (TwinVisibilityButton.Arm.Commanded, "COMMANDED"), (TwinVisibilityButton.Arm.Measured, "MEASURED") };
            Color[] armColors = { TwinColors.Predicted, TwinColors.Commanded, TwinColors.Measured };
            for (int i = 0; i < arms.Length; i++)
            {
                var button = new GameObject(arms[i].Item2).transform;
                button.SetParent(switches, false);
                button.localPosition = new Vector3(i * 0.09f, 0f, 0f);
                GameObject plinth = GameObject.CreatePrimitive(PrimitiveType.Cube);
                plinth.name = "Plinth";
                plinth.transform.SetParent(button, false);
                plinth.transform.localPosition = new Vector3(0f, 0.01f, 0f);
                plinth.transform.localScale = new Vector3(0.06f, 0.02f, 0.06f);
                plinth.GetComponent<Renderer>().sharedMaterial = plinthMaterial;
                GameObject cap = GameObject.CreatePrimitive(PrimitiveType.Cylinder);
                cap.name = "Cap";
                cap.transform.SetParent(button, false);
                cap.transform.localPosition = new Vector3(0f, 0.025f, 0f);
                cap.transform.localScale = new Vector3(0.036f, 0.005f, 0.036f);
                cap.GetComponent<Renderer>().sharedMaterial = capMaterial;
                foreach (Collider collider in button.GetComponentsInChildren<Collider>()) Object.DestroyImmediate(collider);
                // In front of the button, tilted up toward the operator, so neighbouring labels never overlap.
                TextMeshPro label = LabParts.Label("Label", button, new Vector3(0f, 0.006f, -0.042f), Quaternion.Euler(60f, 0f, 0f),
                    arms[i].Item2, 0.11f, armColors[i], new Vector2(0.085f, 0.02f), TextAlignmentOptions.Center, FontStyles.Bold);

                var toggle = button.gameObject.AddComponent<TwinVisibilityButton>();
                var toggleSo = new SerializedObject(toggle);
                toggleSo.FindProperty("arms").objectReferenceValue = twin;
                toggleSo.FindProperty("arm").enumValueIndex = (int)arms[i].Item1;
                toggleSo.FindProperty("origin").objectReferenceValue = origin;
                toggleSo.FindProperty("cap").objectReferenceValue = cap.GetComponent<Renderer>();
                toggleSo.FindProperty("label").objectReferenceValue = label;
                toggleSo.FindProperty("onColor").colorValue = armColors[i];
                toggleSo.FindProperty("offColor").colorValue = armColors[i] * 0.18f;
                toggleSo.ApplyModifiedPropertiesWithoutUndo();
            }

            return LabParts.Label("Status", switches, new Vector3(0.09f, 0.075f, 0.05f), Quaternion.Euler(15f, 0f, 0f),
                "NO ROBOT STATE", 0.13f, new Color(0.7f, 0.85f, 1f), new Vector2(0.45f, 0.03f), TextAlignmentOptions.Center);
        }

        /// <summary>The twin's colour code (docs/adr/0018): each arm, its switch, and the target share one colour.</summary>
        internal static class TwinColors
        {
            /// <summary>Where you told it to go: the target marker, the ghost arm, the clutch cue.</summary>
            public static readonly Color Commanded = new Color(0.25f, 0.55f, 1f);

            /// <summary>Where the robot most likely is now: the solid arm, in the robot's own green.</summary>
            public static readonly Color Predicted = new Color(0.2f, 0.9f, 0.4f);

            /// <summary>The robot's last report, as received: the faint arm.</summary>
            public static readonly Color Measured = new Color(1f, 0.72f, 0.3f);
        }

        private static void SetLedColor(JetRoverArmRig rig, Color color)
        {
            var so = new SerializedObject(rig);
            so.FindProperty("normalColor").colorValue = color;
            so.ApplyModifiedPropertiesWithoutUndo();
        }

        /// <summary>The target marker takes the commanded colour; its material is the scene builder's asset.</summary>
        private static void TintTarget(JetRoverOperatorBridge bridge)
        {
            var target = new SerializedObject(bridge).FindProperty("dragTarget").objectReferenceValue as Transform;
            Renderer r = target != null ? target.GetComponent<Renderer>() : null;
            if (r == null || r.sharedMaterial == null)
            {
                return;
            }

            r.sharedMaterial.SetColor("_BaseColor", TwinColors.Commanded);
            r.sharedMaterial.SetColor("_Color", TwinColors.Commanded);
            EditorUtility.SetDirty(r.sharedMaterial);
        }

        private static JetRoverArmRig CloneArm(JetRoverArmRig rig, string name, out TwinGripper gripper)
        {
            GameObject copy = Object.Instantiate(rig.gameObject);
            copy.name = name;
            copy.transform.SetPositionAndRotation(rig.transform.position, rig.transform.rotation);
            gripper = copy.GetComponentInChildren<TwinGripper>(true);
            if (gripper != null)
            {
                var so = new SerializedObject(gripper);
                so.FindProperty("bridge").objectReferenceValue = null; // fed by TwinArmsDriver
                so.ApplyModifiedPropertiesWithoutUndo();
            }

            copy.SetActive(false); // TwinArmsDriver shows it once the robot's state arrives
            return copy.GetComponent<JetRoverArmRig>();
        }

        internal static void SetAppearance(GameObject arm, Material material, Renderer keep)
        {
            ArmAppearance appearance = arm.GetComponent<ArmAppearance>() ?? arm.AddComponent<ArmAppearance>();
            var so = new SerializedObject(appearance);
            so.FindProperty("material").objectReferenceValue = material;
            SerializedProperty keepArray = so.FindProperty("keep");
            keepArray.arraySize = keep != null ? 1 : 0;
            if (keep != null) keepArray.GetArrayElementAtIndex(0).objectReferenceValue = keep;
            so.ApplyModifiedPropertiesWithoutUndo();
        }

        private static void ArmDriverFor(JetRoverOperatorBridge bridge, out TwinArmsDriver driver)
        {
            driver = bridge.GetComponent<TwinArmsDriver>() ?? bridge.gameObject.AddComponent<TwinArmsDriver>();
        }

        public const string MotionButtonName = "MotionButton", PauseButtonName = "PauseButton";

        /// <summary>
        /// The robot's power button (red off, green on) on the bench's front-left corner, out of the arm's
        /// reach and to the left of where the right hand clutches, with a label in front; and the smaller
        /// PAUSE button to its left, between it and the speed sliders, labelled in front (docs/adr/0023
        /// decision 5). Both are rebuilt on every run.
        /// </summary>
        internal static void BuildMotionButton(Scene scene, OperatorBridgeBase bridge, XROrigin origin)
        {
            foreach (GameObject root in scene.GetRootGameObjects().Where(r => r.name == MotionButtonName || r.name == PauseButtonName).ToList())
            {
                Object.DestroyImmediate(root);
            }

            float z = LabLayout.BenchNearZ + 0.12f;
            // Its label lies flat before it, nearer than PAUSE's and the switches' labels: behind the button it covered the predictor and
            // network buttons or lay under the status line. The largest word on the bench; a long reason is fitted into the box.
            Transform power = BuildButton(MotionButtonName, new Vector3(LabLayout.ArmBase.x - 0.5f, LabLayout.BenchTop, z), 0.11f, 0.06f,
                "MotionButtonCap", new Color(0.9f, 0.12f, 0.1f), out Renderer powerCap); // red = off; recoloured at runtime
            TextMeshPro powerLabel = LabParts.Label("Label", power, new Vector3(0f, 0.012f, -0.11f), Quaternion.Euler(72f, 0f, 0f),
                "ROBOT OFF", 0.3f, Color.white, new Vector2(0.28f, 0.06f), TextAlignmentOptions.Center, FontStyles.Bold);
            LabParts.KeepInBox(powerLabel, 0.2f);
            WireButton(power, MotionToggleButton.Role.Power, powerCap, powerLabel, 0.03f);

            Transform pause = BuildButton(PauseButtonName, new Vector3(LabLayout.ArmBase.x - 0.62f, LabLayout.BenchTop, z), 0.07f, 0.04f,
                "PauseButtonCap", new Color(0.35f, 0.36f, 0.4f), out Renderer pauseCap); // grey until the robot is on
            TextMeshPro pauseLabel = LabParts.Label("Label", pause, new Vector3(0f, 0.006f, -0.05f), Quaternion.Euler(60f, 0f, 0f),
                "PAUSE", 0.13f, Color.white, new Vector2(0.1f, 0.035f), TextAlignmentOptions.Center, FontStyles.Bold);
            WireButton(pause, MotionToggleButton.Role.Pause, pauseCap, pauseLabel, 0.02f);

            Transform BuildButton(string name, Vector3 at, float plinthSize, float capSize, string capMaterial, Color capColor, out Renderer cap)
            {
                var button = new GameObject(name).transform;
                button.position = at;

                GameObject plinth = GameObject.CreatePrimitive(PrimitiveType.Cube);
                plinth.name = "Plinth";
                plinth.transform.SetParent(button, false);
                plinth.transform.localPosition = new Vector3(0f, 0.015f, 0f);
                plinth.transform.localScale = new Vector3(plinthSize, 0.03f, plinthSize);
                plinth.GetComponent<Renderer>().sharedMaterial = LabMaterials.Lit("MotionButtonPlinth", new Color(0.06f, 0.062f, 0.068f), 0.6f, 0.5f);

                GameObject capObject = GameObject.CreatePrimitive(PrimitiveType.Cylinder);
                capObject.name = "Cap";
                capObject.transform.SetParent(button, false);
                capObject.transform.localPosition = new Vector3(0f, 0.038f, 0f);
                capObject.transform.localScale = new Vector3(capSize, 0.008f, capSize); // a cylinder primitive is 2 units tall
                capObject.GetComponent<Renderer>().sharedMaterial = LabMaterials.Unlit(capMaterial, capColor);

                foreach (Collider collider in button.GetComponentsInChildren<Collider>())
                {
                    Object.DestroyImmediate(collider); // no XRI interactor may press it; the fingertip check does
                }

                cap = capObject.GetComponent<Renderer>();
                return button;
            }

            void WireButton(Transform button, MotionToggleButton.Role role, Renderer cap, TextMeshPro label, float radius)
            {
                var toggle = button.gameObject.AddComponent<MotionToggleButton>();
                var so = new SerializedObject(toggle);
                so.FindProperty("role").enumValueIndex = (int)role;
                so.FindProperty("bridge").objectReferenceValue = bridge;
                so.FindProperty("origin").objectReferenceValue = origin;
                so.FindProperty("cap").objectReferenceValue = cap;
                so.FindProperty("label").objectReferenceValue = label;
                so.FindProperty("radiusMeters").floatValue = radius;
                so.ApplyModifiedPropertiesWithoutUndo();
            }
        }

        /// <summary>Removes everything that made the target grabbable, dependents first.</summary>
        private static void StripGrab(Transform target)
        {
            // The old GrabHighlight script is gone, so an older scene shows it as a missing script.
            GameObjectUtility.RemoveMonoBehavioursWithMissingScript(target.gameObject);

            // The interactable, then its grab transformers (XRI adds them alongside), then what it required.
            foreach (MonoBehaviour behaviour in target.GetComponents<MonoBehaviour>()
                         .Where(b => b != null && b.GetType().Namespace != null
                                     && b.GetType().Namespace.StartsWith("UnityEngine.XR.Interaction.Toolkit", StringComparison.Ordinal))
                         .OrderBy(b => b is UnityEngine.XR.Interaction.Toolkit.Interactables.XRBaseInteractable ? 0 : 1)
                         .ToList())
            {
                Object.DestroyImmediate(behaviour);
            }

            foreach (Collider collider in target.GetComponents<Collider>())
            {
                Object.DestroyImmediate(collider);
            }

            if (target.TryGetComponent(out Rigidbody body))
            {
                Object.DestroyImmediate(body);
            }

            target.localScale = Vector3.one * MarkerDiameter;
            EditorUtility.SetDirty(target.gameObject);
        }
    }
}
