using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using Teleop.Bridge;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.SceneManagement;
using UnityEngine.XR.Interaction.Toolkit.Inputs;
using UnityEngine.XR.Interaction.Toolkit.Interactables;
using Object = UnityEngine.Object;

// C# 9: block-scoped namespace only, like the rest of unity/.
namespace Teleop.XR.Editor
{
    /// <summary>
    /// A headless gate for the Galaxy XR scene. <b>Teleop → XR → Check Scene</b>, or
    /// <c>just unity-check-xr</c>; <c>just build-galaxy</c> runs it before building.
    ///
    /// <para>It fails on:</para>
    /// <list type="bullet">
    /// <item>any missing script;</item>
    /// <item>broken Bridge wiring;</item>
    /// <item>clutch control not set up safely (docs/adr/0017): the target still grabbable, the
    /// clutch driver missing or unwired, a scale above 1, or the hand smoothing filter on (it filters
    /// the hand joints the clutch reads);</item>
    /// <item>controllers left in the modality manager;</item>
    /// <item>Active Input Handling without the Input System, which breaks XRI's hand interactions;</item>
    /// <item>the robot's start/stop button missing or unwired, or the scene starting with motion on;</item>
    /// <item>the twin's arms driver missing, unwired, or pointed at the commanded arm;</item>
    /// <item>Android XR Support or Hand Tracking off for Android.</item>
    /// </list>
    /// Those settings are easy to change by accident in an Inspector and invisible until the robot
    /// jumps. Read-only; exits non-zero when it finds a problem or cannot look (invariant 10).
    /// </summary>
    public static class XrSceneCheck
    {
        /// <summary>The rig's One Euro filter over every hand joint (XRI/XR Hands samples).</summary>
        public const string HandSmoothingTypeName = "HandsOneEuroFilterPostProcessor";

        /// <summary>Moves the scan's parts where the simulation has them (docs/adr/0041); <see cref="ReconScenePanel"/> adds it when the app starts.</summary>
        private const string ScanWorldTypeName = "Teleop.Bridge.ScanWorldTwin";

        [MenuItem("Teleop/XR/Check Scene")]
        public static void RunFromMenu()
        {
            if (!EditorSceneManager.SaveCurrentModifiedScenesIfUserWantsTo())
            {
                return;
            }

            Report(Check());
        }

        /// <summary>Batch entry point: <c>-executeMethod Teleop.XR.Editor.XrSceneCheck.Run</c>.</summary>
        public static void Run()
        {
            List<string> problems;
            try
            {
                problems = Check();
            }
            catch (Exception e)
            {
                Debug.LogError($"[scene-check] could not run: {e}");
                EditorApplication.Exit(2);
                return;
            }

            Report(problems);
            EditorApplication.Exit(problems.Count == 0 ? 0 : 1);
        }

        public static List<string> Check()
        {
            var problems = new List<string>();
            string path = XrLabSceneBuilder.ScenePath;
            if (AssetDatabase.LoadAssetAtPath<SceneAsset>(path) == null)
            {
                problems.Add($"{path}: not found (run `just unity-scene-xr`)");
                return problems;
            }

            Scene scene = EditorSceneManager.OpenScene(path, OpenSceneMode.Single);
            foreach (GameObject root in scene.GetRootGameObjects())
            {
                foreach (Transform t in root.GetComponentsInChildren<Transform>(true))
                {
                    int missing = GameObjectUtility.GetMonoBehavioursWithMissingScriptCount(t.gameObject);
                    if (missing > 0)
                    {
                        problems.Add($"{missing} missing script(s) on '{t.name}'");
                    }

                    foreach (MonoBehaviour behaviour in t.GetComponents<MonoBehaviour>())
                    {
                        if (behaviour != null && behaviour.GetType().Name == HandSmoothingTypeName && behaviour.isActiveAndEnabled)
                        {
                            problems.Add($"hand smoothing ({HandSmoothingTypeName}) is active on '{t.name}': it filters the pinch that moves the robot (ADR 0016 §5)");
                        }
                    }
                }
            }

            var bridge = Object.FindAnyObjectByType<JetRoverOperatorBridge>(FindObjectsInactive.Include);
            if (bridge == null)
            {
                problems.Add("no JetRoverOperatorBridge");
            }
            else
            {
                RequireReference(new SerializedObject(bridge), "dragTarget", problems);
                RequireReference(new SerializedObject(bridge), "armRig", problems);
                if (bridge.GetComponent<HandTrackingSession>() == null)
                {
                    problems.Add("no HandTrackingSession next to JetRoverOperatorBridge (hand-tracking permission, modality log)");
                }
            }

            var rig = XrControlSetup.CommandedRig();
            if (rig == null)
            {
                problems.Add("no JetRoverArmRig");
            }
            else
            {
                var so = new SerializedObject(rig);
                foreach (string field in new[] { "baseAnchor", "baseYawPivot", "lowerPitchPivot", "middlePitchPivot", "upperPitchPivot", "reachWarningRenderer" })
                {
                    RequireReference(so, field, problems);
                }

                // The reach warning only warns if it can be seen: the lab hides the old segment cubes,
                // so it must point at a renderer that is still drawn (the wrist LED).
                if (so.FindProperty("reachWarningRenderer").objectReferenceValue is Renderer warning
                    && (!warning.enabled || !warning.gameObject.activeInHierarchy))
                {
                    problems.Add($"JetRoverArmRig.reachWarningRenderer ('{warning.name}') is not drawn, so a clamped target would show nothing");
                }
            }

            var feed = Object.FindAnyObjectByType<CameraFeedBridge>(FindObjectsInactive.Include);
            if (feed == null)
            {
                problems.Add("no CameraFeedBridge");
            }
            else
            {
                var feedSo = new SerializedObject(feed);
                RequireReference(feedSo, "panel", problems);
                // With an arm rig set, CameraFeedBridge moves its panel beside the arm at start, which
                // would pull the lab display's screen out of its bezel.
                if (feedSo.FindProperty("panel").objectReferenceValue is Renderer panel && panel.GetComponentInParent<CameraStatusBar>() != null
                    && feedSo.FindProperty("armRig").objectReferenceValue != null)
                {
                    problems.Add("CameraFeedBridge.armRig is set while its panel is the lab display's screen; it would move the screen out of the display");
                }
            }

            CheckClutch(bridge, problems);
            CheckConsole(bridge, problems);
            CheckCourse(bridge, problems);
            CheckLearnedModels(problems);
            CheckWorld(bridge, problems);
            CheckReconScene(problems);

            CheckAndroidOpenXR(problems);

#if !ENABLE_INPUT_SYSTEM
            // XRI's hands rig reads its pinch and poke through Input System actions. With Active Input
            // Handling on the old Input Manager alone, hands are drawn but none of XRI's hand
            // interactions work. The project was committed like that once, because batch mode never
            // shows the dialog that offers to switch it. (The clutch reads XR Hands directly.)
            problems.Add("Player Settings > Active Input Handling excludes the Input System: XRI's hand interactions would not work (set it to Both, as in TeleopVR)");
#endif

            var modality = Object.FindAnyObjectByType<XRInputModalityManager>(FindObjectsInactive.Include);
            if (modality == null)
            {
                problems.Add("no XRInputModalityManager (the hands rig is missing)");
            }
            else if (modality.leftController != null || modality.rightController != null)
            {
                problems.Add("XRInputModalityManager still has controllers assigned; this scene is hands only (ADR 0016 §5)");
            }

            Debug.Log($"[scene-check] {path}: {problems.Count} problem(s)");
            return problems;
        }

        /// <summary>
        /// Android XR Support is what makes Unity's Android XR package mark the launcher activity
        /// immersive (PROPERTY_XR_ACTIVITY_START_MODE). Without it the headset starts the app as a
        /// 2D panel, refuses the OpenXR session ("Activity does not support immersive OpenXR
        /// sessions") and Unity aborts. Hand Tracking also brings the HAND_TRACKING permission.
        /// An editor once regenerated the OpenXR settings with both of them off.
        /// </summary>
        private static void CheckAndroidOpenXR(List<string> problems)
        {
            var settings = UnityEngine.XR.OpenXR.OpenXRSettings.GetSettingsForBuildTargetGroup(BuildTargetGroup.Android);
            if (settings == null)
            {
                problems.Add("no OpenXR settings for Android (run `just unity-setup-xr`)");
                return;
            }

            var axr = settings.GetFeature<UnityEngine.XR.OpenXR.Features.Android.AndroidXRSupportFeature>();
            if (axr == null || !axr.enabled)
                problems.Add("OpenXR (Android): Android XR Support is off, so the APK would launch as a 2D panel and crash on session creation (run `just unity-setup-xr`)");
            var hands = settings.GetFeature<UnityEngine.XR.Hands.OpenXR.HandTracking>();
            if (hands == null || !hands.enabled)
                problems.Add("OpenXR (Android): Hand Tracking is off, so no hands and no HAND_TRACKING permission (run `just unity-setup-xr`)");
        }

        /// <summary>
        /// Clutch control (docs/adr/0017) in place of the old pinch-grab. The target must no longer be
        /// grabbable: an interactable left on it would let a far pinch move it, and the robot, outside
        /// the clutch's scaling and workspace limits. The driver must be wired, and the config's
        /// scale must make the arm move no more than the hand does.
        /// </summary>
        private static void CheckClutch(JetRoverOperatorBridge bridge, List<string> problems)
        {
            if (bridge == null)
            {
                return;
            }

            var target = new SerializedObject(bridge).FindProperty("dragTarget")?.objectReferenceValue as Transform;
            if (target != null && target.GetComponent<XRBaseInteractable>() != null)
            {
                problems.Add("DragTarget still has an XR interactable: a pinch could grab it and move the robot outside the clutch's scale and workspace limits (run Teleop > XR > Set Up Clutch Control)");
            }

            var driver = Object.FindAnyObjectByType<HandClutchDriver>(FindObjectsInactive.Include);
            if (driver == null)
            {
                problems.Add("no HandClutchDriver: nothing drives the arm (run Teleop > XR > Set Up Clutch Control)");
            }
            else
            {
                var so = new SerializedObject(driver);
                foreach (string field in new[] { "bridge", "armRig", "origin" })
                {
                    RequireReference(so, field, problems);
                }

                if (so.FindProperty("bridge").objectReferenceValue != bridge)
                    problems.Add("HandClutchDriver.bridge is not the scene's JetRoverOperatorBridge");
                if (!(so.FindProperty("engageBelowMeters").floatValue < so.FindProperty("releaseAboveMeters").floatValue))
                    problems.Add("HandClutchDriver: engageBelowMeters must be below releaseAboveMeters, or the clutch chatters on and off");
                if (!driver.enabled)
                    problems.Add("HandClutchDriver is disabled");
            }

            // Taking the headset off turns the robot off: nobody can be operating it then.
            var guard = Object.FindAnyObjectByType<HeadsetRemovalGuard>(FindObjectsInactive.Include);
            if (guard == null)
                problems.Add("no HeadsetRemovalGuard: taking the headset off would leave the robot on (run Teleop > XR > Set Up Clutch Control)");
            else if (new SerializedObject(guard).FindProperty("bridge").objectReferenceValue != bridge)
                problems.Add("HeadsetRemovalGuard.bridge is not the scene's JetRoverOperatorBridge");
            else if (!guard.enabled || !guard.gameObject.activeInHierarchy)
                problems.Add("HeadsetRemovalGuard is disabled or inactive: taking the headset off would leave the robot on");

            // The robot's start/stop switch: present, wired, and the scene starts with motion off.
            if (new SerializedObject(bridge).FindProperty("motionEnabledAtStart") is SerializedProperty startOn && startOn.boolValue)
                problems.Add("JetRoverOperatorBridge.motionEnabledAtStart is on: the robot would move at launch, before anyone presses the motion button (docs/adr/0017)");
            if (new SerializedObject(bridge).FindProperty("snapTargetToReachable") is SerializedProperty snap && !snap.boolValue)
                problems.Add("JetRoverOperatorBridge.snapTargetToReachable is off: when the IK stops at the robot's body, the marker would stay inside it and the clutch would re-engage from there (docs/adr/0020)");
            // The power button starts the robot and stops it (park, then relax); the pause button holds it
            // with torque on (docs/adr/0023 decision 5). Power is the one the operator must always have.
            MotionToggleButton[] toggles = Object.FindObjectsByType<MotionToggleButton>(FindObjectsInactive.Include, FindObjectsSortMode.None);
            foreach (MotionToggleButton.Role role in new[] { MotionToggleButton.Role.Power, MotionToggleButton.Role.Pause })
            {
                MotionToggleButton[] matching = toggles.Where(t => t.ButtonRole == role).ToArray();
                if (matching.Length == 0)
                {
                    problems.Add(role == MotionToggleButton.Role.Power
                        ? "no MotionToggleButton with the Power role: there would be no way to start or stop the robot from the headset (run Teleop > XR > Set Up Clutch Control)"
                        : "no MotionToggleButton with the Pause role: the robot could only be stopped by parking and relaxing it (run Teleop > XR > Set Up Clutch Control)");
                    continue;
                }

                if (matching.Length > 1)
                    problems.Add($"{matching.Length} MotionToggleButtons with the {role} role: rerun Teleop > XR > Set Up Clutch Control");
                foreach (MotionToggleButton toggle in matching)
                {
                    var toggleSo = new SerializedObject(toggle);
                    foreach (string field in new[] { "bridge", "origin", "cap" })
                    {
                        RequireReference(toggleSo, field, problems);
                    }

                    if (!toggle.enabled || !toggle.gameObject.activeInHierarchy)
                        problems.Add($"the {role} MotionToggleButton is disabled or inactive: the robot could not be {(role == MotionToggleButton.Role.Power ? "started or stopped" : "paused")} from the headset");
                }
            }

            // The twin's predicted and measured arms (docs/adr/0018): display only, but a miswired
            // driver would draw the robot's state on the commanded arm, which is worse than nothing.
            var arms = Object.FindAnyObjectByType<TwinArmsDriver>(FindObjectsInactive.Include);
            if (arms == null)
            {
                problems.Add("no TwinArmsDriver: the twin shows only the command, never the robot (run Teleop > XR > Set Up Clutch Control)");
            }
            else
            {
                var armsSo = new SerializedObject(arms);
                foreach (string field in new[] { "bridge", "predictedRig", "measuredRig" })
                {
                    RequireReference(armsSo, field, problems);
                }

                Object commanded = new SerializedObject(bridge).FindProperty("armRig").objectReferenceValue;
                if (commanded != null && (armsSo.FindProperty("predictedRig").objectReferenceValue == commanded
                                          || armsSo.FindProperty("measuredRig").objectReferenceValue == commanded))
                    problems.Add("TwinArmsDriver drives the commanded arm: the robot's state would overwrite the command's display");
            }

            var json = Resources.Load<TextAsset>("jetrover_connection");
            if (json == null)
            {
                problems.Add("Resources/jetrover_connection.json not found (Teleop.Bridge)");
                return;
            }

            var config = new JetRoverArmConfig();
            JsonUtility.FromJsonOverwrite(json.text, config);
            if (!(config.ClutchScale > 0f && config.ClutchScale <= 1f))
                problems.Add($"jetrover_connection.json: ClutchScale {config.ClutchScale} must be in (0, 1]; above 1 the arm moves further than the hand");
            if (!(config.GripperPinchOpenMeters > config.GripperPinchClosedMeters))
                problems.Add("jetrover_connection.json: GripperPinchOpenMeters must be greater than GripperPinchClosedMeters");
        }

        /// <summary>
        /// The operator console (docs/adr/0023): present, wired to this scene's bridge and its panel, with
        /// a select and an on/off cap for every predictor slot and the lag, jitter and loss sliders. Not a safety
        /// setting -- the console moves nothing -- but an unwired one would silently show nothing.
        /// </summary>
        private static void CheckConsole(JetRoverOperatorBridge bridge, List<string> problems)
        {
            var console = Object.FindAnyObjectByType<OperatorConsole>(FindObjectsInactive.Include);
            if (console == null)
            {
                problems.Add("no OperatorConsole (run `just unity-lab-xr`, or Teleop > XR > Set Up Clutch Control)");
                return;
            }

            var so = new SerializedObject(console);
            RequireReference(so, "panel", problems);
            if (so.FindProperty("bridge").objectReferenceValue != bridge)
                problems.Add("OperatorConsole.bridge is not this scene's JetRoverOperatorBridge");
            ConsoleButton[] buttons = Object.FindObjectsByType<ConsoleButton>(FindObjectsInactive.Include, FindObjectsSortMode.None);
            int selects = buttons.Count(b => b.ButtonKind == ConsoleButton.Kind.SelectPredictor);
            int toggles = buttons.Count(b => b.ButtonKind == ConsoleButton.Kind.TogglePredictor);
            if (selects != OperatorConsole.MaxPredictors || toggles != OperatorConsole.MaxPredictors)
                problems.Add($"OperatorConsole: {selects} predictor and {toggles} on/off caps, expected {OperatorConsole.MaxPredictors} of each");
            SpeedSlider[] sliders = Object.FindObjectsByType<SpeedSlider>(FindObjectsInactive.Include, FindObjectsSortMode.None);
            foreach (string name in new[] { "NetworkLag", "NetworkJitter", "NetworkLoss" })
            {
                SpeedSlider slider = sliders.FirstOrDefault(x => x.name == name);
                if (slider == null) problems.Add($"OperatorConsole: no {name} slider");
                else if (new SerializedObject(slider).FindProperty("console").objectReferenceValue != console)
                    problems.Add($"{name} slider is not wired to the console");
            }
            foreach (ConsoleButton b in buttons)
            {
                var bso = new SerializedObject(b);
                if (bso.FindProperty("console").objectReferenceValue != console) problems.Add($"ConsoleButton '{b.name}' is not wired to the console");
                RequireReference(bso, "cap", problems);
                RequireReference(bso, "origin", problems);
            }
        }

        // The training course (docs/adr/0024): wiring only, not a safety setting. It moves nothing the
        // clutch does not; it labels the recording and sets the speed the slider would.
        private static void CheckCourse(JetRoverOperatorBridge bridge, List<string> problems)
        {
            var view = Object.FindAnyObjectByType<TrainingCourseView>(FindObjectsInactive.Include);
            if (view == null)
            {
                problems.Add("no TrainingCourseView (run `just unity-lab-xr`, or Teleop > XR > Set Up Clutch Control)");
                return;
            }

            var so = new SerializedObject(view);
            if (so.FindProperty("bridge").objectReferenceValue != bridge)
                problems.Add("TrainingCourseView.bridge is not this scene's JetRoverOperatorBridge");
            foreach (string field in new[] { "origin", "startCap", "purposeCap", "panel", "goalLabel", "bead", "path" })
            {
                RequireReference(so, field, problems);
            }

            SerializedProperty targets = so.FindProperty("targets");
            int wired = 0;
            for (int i = 0; targets != null && i < targets.arraySize; i++)
            {
                if (targets.GetArrayElementAtIndex(i).objectReferenceValue != null) wired++;
            }

            if (wired < 8) problems.Add($"TrainingCourseView: {wired} target spheres wired, a reach round needs 8");
        }

        // Every learned preset the shipped config names must find its model in the build, parse and run
        // (docs/adr/0025): the twin's default is one, and without its model it would fall back silently.
        private static void CheckLearnedModels(List<string> problems)
        {
            var asset = Resources.Load<TextAsset>("jetrover_connection");
            JetRoverArmConfig config = asset != null ? JsonUtility.FromJson<JetRoverArmConfig>(asset.text) : new JetRoverArmConfig();
            foreach (JointPredictorPresetData p in config.JointPredictorPresets ?? new JointPredictorPresetData[0])
            {
                if (p == null || p.Predictor != "learned") continue;
                if (!LearnedModels.Check(p.Model, out string modelId, out string error))
                    problems.Add($"preset '{p.Label}': {error}");
                else
                    Debug.Log($"[scene-check] preset '{p.Label}' runs {modelId}");
            }
        }

        /// <summary>
        /// The Isaac world's parts (docs/adr/0034 J6, <see cref="XrJetRoverWorldSetup"/>): the twin's ids against the scene file, the
        /// RECORD row and NEW LAYOUT, the pointer and the displays it moves, and the third-person feeds. None of them moves the robot;
        /// the one that touches the clutch is checked for the clutch's sake: it must name this scene's pointer.
        /// </summary>
        private static void CheckWorld(JetRoverOperatorBridge bridge, List<string> problems)
        {
            const string rerun = " (run `just unity-world-jetrover-xr`)";
            Teleop.RobotArm.World.WorldScene world;
            try
            {
                world = XrJetRoverWorldSetup.LoadScene();
            }
            catch (Exception e)
            {
                problems.Add($"the scene file does not load: {e.Message}");
                return;
            }

            var twin = Object.FindAnyObjectByType<SerialChainWorldTwin>(FindObjectsInactive.Include);
            if (twin == null)
            {
                problems.Add("no world twin" + rerun);
            }
            else
            {
                var so = new SerializedObject(twin);
                if (so.FindProperty("bridge").objectReferenceValue != bridge) problems.Add("the world twin is not wired to this scene's JetRoverOperatorBridge");
                SerializedProperty ids = so.FindProperty("ids");
                int[] mine = Enumerable.Range(0, ids.arraySize).Select(i => ids.GetArrayElementAtIndex(i).intValue).ToArray();
                int[] file = world.Objects.Select(o => (int)o.Id).ToArray();
                if (!mine.SequenceEqual(file)) problems.Add($"the world twin's ids ({string.Join(",", mine)}) are not the scene file's ({string.Join(",", file)})" + rerun);
                if (so.FindProperty("objects").arraySize != file.Length || so.FindProperty("ghosts").arraySize != file.Length)
                    problems.Add("the world twin's objects and ghosts are not one per scene object" + rerun);
                Transform armBase = XrJetRoverWorldSetup.ArmBase(bridge);
                if (Vector3.Distance(twin.transform.position, armBase.position) > 0.001f)
                    problems.Add("the world twin is not at the arm's base anchor" + rerun);
            }

            Fr3MotionButton[] buttons = Object.FindObjectsByType<Fr3MotionButton>(FindObjectsInactive.Include, FindObjectsSortMode.None);
            foreach (Fr3MotionButton.Role role in new[] { Fr3MotionButton.Role.Record, Fr3MotionButton.Role.ScenarioPrevious, Fr3MotionButton.Role.ScenarioNext,
                         Fr3MotionButton.Role.DiscardLast, Fr3MotionButton.Role.NewLayout, Fr3MotionButton.Role.SizeDown, Fr3MotionButton.Role.SizeUp })
            {
                Fr3MotionButton[] those = buttons.Where(b => b.ButtonRole == role).ToArray();
                if (those.Length != 1) problems.Add($"{those.Length} {role} buttons, expected one" + rerun);
                foreach (Fr3MotionButton b in those)
                {
                    var bso = new SerializedObject(b);
                    if (bso.FindProperty("bridge").objectReferenceValue != bridge) problems.Add($"the {role} button is not wired to this scene's bridge");
                    RequireReference(bso, "cap", problems);
                    RequireReference(bso, "origin", problems);
                }
            }

            foreach (Fr3MotionButton b in buttons.Where(b => b.ButtonRole == Fr3MotionButton.Role.Power || b.ButtonRole == Fr3MotionButton.Role.Recentre
                                                              || b.ButtonRole == Fr3MotionButton.Role.EditObjects))
            {
                problems.Add($"an FR3-only {b.ButtonRole} button '{b.name}': it does nothing with the JetRover");
            }

            Fr3HandPointer[] pointers = Object.FindObjectsByType<Fr3HandPointer>(FindObjectsInactive.Include, FindObjectsSortMode.None);
            if (pointers.Length != 1)
            {
                problems.Add($"{pointers.Length} hand pointers, expected one" + rerun);
            }
            else
            {
                var pso = new SerializedObject(pointers[0]);
                if (pso.FindProperty("bridge").objectReferenceValue != bridge) problems.Add("the hand pointer is not wired to this scene's bridge");
                RequireReference(pso, "origin", problems);
                SerializedProperty displays = pso.FindProperty("displays");
                int movers = Object.FindObjectsByType<DisplayMover>(FindObjectsInactive.Include, FindObjectsSortMode.None).Length;
                if (displays.arraySize != 3 || movers != 3) problems.Add($"the pointer moves {displays.arraySize} displays and the scene has {movers}, expected 3" + rerun);
                var clutch = Object.FindAnyObjectByType<HandClutchDriver>(FindObjectsInactive.Include);
                if (clutch != null && new SerializedObject(clutch).FindProperty("handPointer").objectReferenceValue != pointers[0])
                    problems.Add("HandClutchDriver.handPointer is not the scene's pointer: a pinch on a button or an object would also engage the clutch" + rerun);
            }

            CameraFeedBridge[] feeds = Object.FindObjectsByType<CameraFeedBridge>(FindObjectsInactive.Include, FindObjectsSortMode.None);
            foreach ((string name, int port, int local) in new[]
                     {
                         (XrJetRoverWorldSetup.ThirdLeftFeedName, XrJetRoverWorldSetup.ThirdLeftFeedPort, XrJetRoverWorldSetup.ThirdLeftFeedLocalPort),
                         (XrJetRoverWorldSetup.ThirdRightFeedName, XrJetRoverWorldSetup.ThirdRightFeedPort, XrJetRoverWorldSetup.ThirdRightFeedLocalPort),
                     })
            {
                CameraFeedBridge f = feeds.FirstOrDefault(x => new SerializedObject(x).FindProperty("feedName").stringValue == name);
                if (f == null)
                {
                    problems.Add($"no {name} feed" + rerun);
                    continue;
                }

                var fso = new SerializedObject(f);
                RequireReference(fso, "panel", problems);
                if (fso.FindProperty("robotPort").intValue != port || fso.FindProperty("localPort").intValue != local)
                    problems.Add($"the {name} feed is not on {port} -> {local}");
                if (fso.FindProperty("addressSource").enumValueIndex != (int)CameraFeedBridge.AddressSource.JetRover)
                    problems.Add($"the {name} feed does not ask the JetRover's address");
            }

            float open = XrJetRoverWorldSetup.JawOpenDegrees();
            foreach (TwinGripper g in Object.FindObjectsByType<TwinGripper>(FindObjectsInactive.Include, FindObjectsSortMode.None))
            {
                float mine = new SerializedObject(g).FindProperty("jawOpenDegrees").floatValue;
                if (Mathf.Abs(mine - open) > 0.01f) problems.Add($"TwinGripper '{g.name}' opens {mine:0.##} deg past the CAD, not the {open:0.##} Isaac's opening needs" + rerun);
            }

            var locals = feeds.Select(x => new SerializedObject(x).FindProperty("localPort").intValue).ToArray();
            if (locals.Distinct().Count() != locals.Length) problems.Add($"two camera feeds share a local port ({string.Join(",", locals)})");
        }

        /// <summary>
        /// The scene scan (XrReconSceneSetup): one empty ReconSceneBridge with its template and the bench's two parts to hide, and
        /// its SCAN switch and scene card (ReconScenePanel) wired. A scan baked into the scene (the phase-1 preview's root) is refused: the app loads its scan at run time.
        /// </summary>
        /// <summary>
        /// The scan's room hides the virtual lab's shell and floor (XrReconSceneSetup.LabShell): hideWithRoom is every renderer
        /// under LabDressing/Room but those KeptWithRoom names, and nothing outside it (the screens, consoles, card and the scan's
        /// own controls stay); floorWithRoom is the lab's floor alone.
        /// </summary>
        private static void CheckRoomSwitch(Scene scene, ReconSceneBridge recon, SerializedObject so, List<string> problems, string rerun)
        {
            Transform room;
            Renderer[] expected;
            Renderer labFloor;
            try
            {
                room = XrReconSceneSetup.LabRoomGroup(scene);
                expected = XrReconSceneSetup.LabShell(scene, out labFloor);
            }
            catch (InvalidOperationException e)
            {
                problems.Add($"the scan's room switch: {e.Message}" + rerun);
                return;
            }
            var listed = new List<Renderer>();
            SerializedProperty shell = so.FindProperty("hideWithRoom");
            for (int i = 0; shell != null && i < shell.arraySize; i++)
            {
                if (shell.GetArrayElementAtIndex(i).objectReferenceValue is Renderer r) listed.Add(r);
                else problems.Add($"ReconSceneBridge.hideWithRoom[{i}] is empty" + rerun);
            }
            var set = new HashSet<Renderer>(listed);
            foreach (string name in new[] { "Walls", "Ceiling", "SignTitle", "Cones", "ArenaLabel" })
                if (!listed.Any(r => r.name == name)) problems.Add($"ReconSceneBridge.hideWithRoom lacks the virtual lab's {name}: it would stand inside the scan's room" + rerun);
            foreach (Renderer r in expected.Where(r => !set.Contains(r)))
                problems.Add($"ReconSceneBridge.hideWithRoom lacks the virtual lab's {r.name}" + rerun);
            foreach (Renderer r in listed)
            {
                bool underRoom = r.transform.IsChildOf(room);
                bool kept = r.transform.parent == room && XrReconSceneSetup.KeptWithRoom.Contains(r.name);
                if (!underRoom || kept || r.transform.IsChildOf(recon.transform))
                    problems.Add($"ReconSceneBridge.hideWithRoom hides {r.name}, which is not the virtual lab's decorative shell (screens, consoles, card, bench, the status ring and the floor stay)" + rerun);
            }
            var floors = new List<Renderer>();
            SerializedProperty floor = so.FindProperty("floorWithRoom");
            for (int i = 0; floor != null && i < floor.arraySize; i++)
                if (floor.GetArrayElementAtIndex(i).objectReferenceValue is Renderer r) floors.Add(r);
            if (floors.Count != 1 || floors[0] != labFloor)
                problems.Add("ReconSceneBridge.floorWithRoom is not exactly the virtual lab's Floor: the scan's floor would be drawn under it, or another part hidden" + rerun);
        }

        private static void CheckReconScene(List<string> problems)
        {
            const string rerun = " (run `just unity-world-jetrover-xr`)";
            Scene scene = SceneManager.GetActiveScene();
            if (scene.GetRootGameObjects().Any(g => g.name == XrReconSceneSetup.LegacyRootName))
                problems.Add($"the scene still has a baked scan ({XrReconSceneSetup.LegacyRootName}); the app loads its scan from storage" + rerun);
            var recons = Object.FindObjectsByType<ReconSceneBridge>(FindObjectsInactive.Include, FindObjectsSortMode.None);
            if (recons.Length != 1)
            {
                problems.Add($"{recons.Length} ReconSceneBridges, expected one" + rerun);
                return;
            }
            ReconSceneBridge recon = recons[0];
            if (recon.transform.childCount > 2 || recon.GetComponentsInChildren<MeshFilter>(true).Any(f => f.GetComponentInParent<ReconSceneButton>(true) == null && f.GetComponentInParent<ReconScenePanel>(true) == null))
                problems.Add("ReconSceneBridge has meshes under it in the scene: a scan is baked in, not loaded" + rerun);
            var so = new SerializedObject(recon);
            RequireReference(so, "unlitTemplate", problems);
            if (so.FindProperty("unlitTemplate")?.objectReferenceValue is Material template && (template.shader == null || template.shader.name != XrReconSceneSetup.ShaderName))
                problems.Add($"ReconSceneBridge.unlitTemplate does not use {XrReconSceneSetup.ShaderName}: the scan would be drawn without its shading" + rerun);
            else if (so.FindProperty("unlitTemplate")?.objectReferenceValue is Material scanned)
            {
                if (!scanned.HasProperty(XrReconSceneSetup.PartMovedProperty)) problems.Add($"{XrReconSceneSetup.ShaderName} has no {XrReconSceneSetup.PartMovedProperty}: a part the simulation moves would be cut at the bench volume's edge");
                else if (scanned.GetFloat(XrReconSceneSetup.PartMovedProperty) != 0f) problems.Add($"the scan's template material has {XrReconSceneSetup.PartMovedProperty} on: every part would be drawn as moved");
                if (ShaderUtil.ShaderHasError(scanned.shader)) problems.Add($"{XrReconSceneSetup.ShaderName} does not compile");
            }
            // Not in the scene, so its class and the card's hold on it are what can be checked here.
            System.Type scanWorld = typeof(ReconSceneBridge).Assembly.GetType(ScanWorldTypeName);
            if (scanWorld == null || !typeof(MonoBehaviour).IsAssignableFrom(scanWorld))
                problems.Add($"no component {ScanWorldTypeName}: a simulation of the scan would move nothing the operator sees");
            else if (!typeof(ReconScenePanel).GetFields(System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Public).Any(f => f.FieldType == scanWorld))
                problems.Add($"ReconScenePanel holds no {ScanWorldTypeName}: nothing adds it when the app starts");
            SerializedProperty hide = so.FindProperty("hideWhileShown");
            var hidden = new List<string>();
            for (int i = 0; hide != null && i < hide.arraySize; i++)
                if (hide.GetArrayElementAtIndex(i).objectReferenceValue is Renderer r) hidden.Add(r.name);
            foreach (string part in XrReconSceneSetup.BenchPartNames)
                if (!hidden.Contains(part)) problems.Add($"ReconSceneBridge.hideWhileShown lacks the bench's {part}: the scan's table would fight it" + rerun);
            CheckRoomSwitch(scene, recon, so, problems, rerun);
            SerializedProperty lift = so.FindProperty("liftWhileShown");
            var lifted = new HashSet<Transform>();
            for (int i = 0; lift != null && i < lift.arraySize; i++)
            {
                if (lift.GetArrayElementAtIndex(i).objectReferenceValue is Transform t) lifted.Add(t);
                else problems.Add($"ReconSceneBridge.liftWhileShown[{i}] is missing" + rerun);
            }
            foreach (Transform control in XrReconSceneSetup.BenchControls(scene))
                if (!lifted.Contains(control)) problems.Add($"ReconSceneBridge.liftWhileShown lacks the bench control '{control.name}': a scan would bury its label" + rerun);
            var buttons = Object.FindObjectsByType<ReconSceneButton>(FindObjectsInactive.Include, FindObjectsSortMode.None);
            if (buttons.Length != 1)
            {
                problems.Add($"{buttons.Length} ReconSceneButtons (SCAN), expected one" + rerun);
                return;
            }
            var bso = new SerializedObject(buttons[0]);
            foreach (string field in new[] { "scan", "origin", "cap", "label" }) RequireReference(bso, field, problems);
            if (bso.FindProperty("scan")?.objectReferenceValue != recon) problems.Add("ReconSceneButton.scan is not the scene's ReconSceneBridge" + rerun);
            var panels = Object.FindObjectsByType<ReconScenePanel>(FindObjectsInactive.Include, FindObjectsSortMode.None);
            if (panels.Length != 1)
            {
                problems.Add($"{panels.Length} ReconScenePanels (the scene card, RESCAN, AUTO), expected one" + rerun);
                return;
            }
            var pso = new SerializedObject(panels[0]);
            foreach (string field in new[] { "scan", "origin", "headline", "detail", "warnings", "progress", "progressFill", "rescanCap", "rescanLabel", "autoCap", "autoLabel", "toast", "toastText", "toastBacking", "cardBacking", "cardEdge" })
                RequireReference(pso, field, problems);
            if (pso.FindProperty("scan")?.objectReferenceValue != recon) problems.Add("ReconScenePanel.scan is not the scene's ReconSceneBridge" + rerun);
            RequireReference(pso, "operatorBridge", problems); // hands off during a sweep, the network link, the hand's busy
            SerializedProperty near = pso.FindProperty("handNear");
            if (near == null || near.arraySize == 0) problems.Add("ReconScenePanel.handNear is empty: a new scan would swap in under the operator's finger" + rerun);

            // V1/U10: nothing of the scan may stand in front of a display or the card; the displays say when the video is paused.
            SerializedProperty protect = so.FindProperty("protectWhileShown");
            var protectedSet = new HashSet<Transform>();
            for (int i = 0; protect != null && i < protect.arraySize; i++)
                if (protect.GetArrayElementAtIndex(i).objectReferenceValue is Transform t) protectedSet.Add(t);
            foreach (DisplayMover display in Object.FindObjectsByType<DisplayMover>(FindObjectsInactive.Include, FindObjectsSortMode.None))
            {
                Transform panel = display.transform.Find("Panel");
                if (panel != null && !protectedSet.Contains(panel)) problems.Add($"ReconSceneBridge.protectWhileShown lacks display '{display.name}': a scan could cover its screen" + rerun);
            }
            foreach (string name in new[] { "Card", "Toast" })
                if (!protectedSet.Any(t => t.name == name && t.GetComponentInParent<ReconScenePanel>(true) != null))
                    problems.Add($"ReconSceneBridge.protectWhileShown lacks the scene card's {name}" + rerun);
            if (so.FindProperty("clipToBench") is SerializedProperty clip && !clip.boolValue)
                problems.Add("ReconSceneBridge.clipToBench is off: the scan's room could stand in front of the displays" + rerun);
            foreach (CameraStatusBar bar in Object.FindObjectsByType<CameraStatusBar>(FindObjectsInactive.Include, FindObjectsSortMode.None))
            {
                if (bar.GetComponent<DisplayMover>() == null) continue;
                var cso = new SerializedObject(bar);
                if (cso.FindProperty("recon")?.objectReferenceValue != recon) problems.Add($"CameraStatusBar on '{bar.name}' has no scene scan: it would say NO SIGNAL during a scan" + rerun);
                RequireReference(cso, "pausedNotice", problems);
            }
        }

        private static void RequireReference(SerializedObject so, string field, List<string> problems)
        {
            SerializedProperty property = so.FindProperty(field);
            if (property == null)
                problems.Add($"{so.targetObject.GetType().Name} has no serialized field '{field}'");
            else if (property.objectReferenceValue == null)
                problems.Add($"{so.targetObject.GetType().Name}.{field} is not assigned");
        }

        private static void Report(List<string> problems)
        {
            if (problems.Count == 0)
            {
                Debug.Log("[scene-check] PASS: JetRoverLabXR has no missing scripts, intact wiring, and clutch control set up safely");
                return;
            }

            var message = new StringBuilder($"[scene-check] FAIL: {problems.Count} problem(s)");
            foreach (string problem in problems)
            {
                message.Append("\n  - ").Append(problem);
            }

            Debug.LogError(message.ToString());
        }
    }
}
