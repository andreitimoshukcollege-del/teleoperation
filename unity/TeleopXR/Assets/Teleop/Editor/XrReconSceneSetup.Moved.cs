using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Security.Cryptography;
using System.Threading;
using Teleop.Bridge;
using Teleop.Core.Time;
using Teleop.Core.Transport;
using Teleop.RobotArm.Operator;
using Teleop.RobotArm.Types;
using Teleop.RobotArm.Wire;
using Teleop.RobotArm.World;
using TMPro;
using UnityEditor;
using UnityEngine;
using UnityEngine.Rendering;
using CoreQuat = System.Numerics.Quaternion;
using CoreVec = System.Numerics.Vector3;
using Object = UnityEngine.Object;

// C# 9: block-scoped namespace only, like the rest of unity/.
namespace Teleop.XR.Editor
{
    /// <summary>
    /// The preview's <c>moved</c> option (<c>just unity-preview-recon-xr &lt;scan&gt; &lt;out&gt; "" &lt;moved.json&gt;</c>,
    /// docs/adr/0041): plays a simulation that has named parts elsewhere, draws the operator's view of it, and checks that the
    /// shader treats a moved part as one. The way there is the app's: a status with the loaded file's sha256 and world frames,
    /// encoded as RobotHost sends them, through <see cref="OperatorSideControls"/> to <see cref="ScanWorldTwin"/> and the
    /// panel's own label. Only the socket, the clock and the frame loop, which edit mode does not run, are the preview's.
    /// </summary>
    public static partial class XrReconSceneSetup
    {
        /// <summary>The shader's per-part switch: 0 stands as scanned, 1 moved by the simulation.</summary>
        public const string PartMovedProperty = "_PartMoved";

        /// <summary>The file: poses in <c>base_link</c> (ROS axes, metres), of each part's bounding-box middle.</summary>
        [Serializable]
        private sealed class MovedDocument
        {
            public float[] arm;    // yaw, shoulder, elbow, wrist, roll (rad), gripper (0 open, 1 closed); absent: as the scene has it
            public MovedPart[] parts;
            public string added; // optional: a thing the live scan adds, its own one-part scan file in base64
        }

        [Serializable]
        private sealed class MovedPart
        {
            public string name;
            public float[] position; // x y z
            public float[] rotation; // w x y z
        }

        /// <summary>Renders and checks; returns what is wrong (empty: all right).</summary>
        private static List<string> RenderMoved(ReconSceneBridge recon, Transform armBase, byte[] data, string file, string dir)
        {
            MovedDocument doc = JsonUtility.FromJson<MovedDocument>(File.ReadAllText(file));
            if (doc?.parts == null || doc.parts.Length == 0) throw new InvalidDataException($"{file} names no parts to move");
            using var sha = SHA256.Create();
            var feed = new WorldFeed(recon, armBase, sha.ComputeHash(data), doc.parts, file);
            var wrong = new List<string>();
            feed.CheckOtherWorld(wrong);
            feed.Start();
            feed.CheckPlaces(ScanWorldMode.Running, "SIMULATION", wrong);
            List<Renderer> moved = feed.Moved;
            if (doc.arm != null && doc.arm.Length != 0)
            {
                if (doc.arm.Length != 6) throw new InvalidDataException($"{file}: arm needs yaw, shoulder, elbow, wrist, roll and gripper");
                foreach (JetRoverArmRig rig in Object.FindObjectsByType<JetRoverArmRig>(FindObjectsInactive.Exclude, FindObjectsSortMode.None))
                    rig.ApplyAngles(doc.arm[0], doc.arm[1], doc.arm[2], doc.arm[3], false);
                foreach (TwinGripper gripper in Object.FindObjectsByType<TwinGripper>(FindObjectsInactive.Exclude, FindObjectsSortMode.None))
                    gripper.Show(doc.arm[5], doc.arm[4]);
            }

            recon.Link = null;
            RefreshPanel(Time.realtimeSinceStartup + 100f, DateTimeOffset.UtcNow.ToUnixTimeMilliseconds());
            recon.UpdateKeepOut();
            var go = new GameObject("ReconMovedCamera");
            var cam = go.AddComponent<Camera>();
            cam.nearClipPlane = 0.02f;
            cam.farClipPlane = 50f;
            Vector3 a = armBase.position;
            void Shot(string name, Vector3 from, Vector3 to, float fov)
            {
                go.transform.SetPositionAndRotation(from, Quaternion.LookRotation(to - from, Vector3.up));
                cam.fieldOfView = fov;
                Save(LabCapture.Render(cam, 1600, 1200), Path.Combine(dir, name + ".png"));
            }
            Shot("01-operator", Views[0].From, Views[0].To, Views[0].Fov);
            Vector3 centre = moved.Aggregate(Vector3.zero, (sum, r) => sum + r.bounds.center) / moved.Count;
            Shot("02-moved-parts", Views[0].From, centre, 34f);
            Shot("03-table", a + new Vector3(-0.35f, 0.32f, -0.30f), a + new Vector3(0.05f, -0.18f, 0.35f), 60f);
            Shot("04-overview", a + new Vector3(0.9f, 1.5f, -1.4f), a + new Vector3(0f, -0.2f, 0.2f), 70f);

            // Out of the bench volume, which cuts what stands as scanned: the first moved part 10 cm over the volume's top.
            float top = new SerializedObject(recon).FindProperty("clipMax").vector3Value.y;
            feed.Send(top + 0.10f - moved[0].bounds.min.y);
            Vector3 high = moved[0].bounds.center;
            Shot("05-above-the-bench-volume", high + new Vector3(-0.25f, 0.15f, -0.65f), high + new Vector3(0f, -0.1f, 0f), 50f);
            feed.Send();
            CheckLabel(cam, feed.Label, dir, "07-label-running", wrong);

            CheckByHand(cam, feed, dir, wrong);
            CheckCorrected(cam, feed, dir, wrong);
            CheckTakenUp(cam, feed, dir, wrong);
            CheckLastLook(cam, feed, dir, wrong);
            CheckNewThing(cam, feed, dir, wrong);
            CheckReach(cam, feed, recon, dir, wrong);
            if (!string.IsNullOrEmpty(doc.added)) CheckAdded(cam, feed, Convert.FromBase64String(doc.added), dir, wrong);

            // The frames end: the label says so, and the things keep their last place.
            feed.Wait(ScanWorldPoses.StoppedAfterSeconds * 0.8);
            if (feed.Twin.Mode != ScanWorldMode.Running) wrong.Add($"{feed.Twin.Mode} already {ScanWorldPoses.StoppedAfterSeconds * 0.8:F1} s after the last frame");
            feed.Wait(ScanWorldPoses.StoppedAfterSeconds * 0.4);
            feed.CheckPlaces(ScanWorldMode.Stopped, "SIMULATION STOPPED", wrong);
            Shot("06-stopped", Views[0].From, Views[0].To, Views[0].Fov);
            CheckLabel(cam, feed.Label, dir, "08-label-stopped", wrong);
            CheckBeside(cam, feed, recon, dir, wrong);

            foreach (Renderer r in moved) CheckMovedPart(cam, r, dir, wrong);
            recon.UpdateKeepOut(); // the checks set the shader's globals
            Object.DestroyImmediate(go);
            return wrong;
        }

        /// <summary>
        /// Moving a thing by hand (docs/adr/0041 decision 5): a ray from the operator's eye takes the teal box (without one, the
        /// file's first moved thing) and drags it 15 cm to its free side, where its see-through copy must stand while the thing
        /// itself stays; letting go asks for that one move. A ray on a fixed part takes nothing.
        /// </summary>
        private static void CheckByHand(Camera cam, WorldFeed feed, string dir, List<string> wrong)
        {
            const float Drag = 0.15f;
            Vector3 eye = Views[0].From;
            feed.CheckFixedParts(wrong);

            Renderer part = feed.Moved.FirstOrDefault(r => r.gameObject.name == "teal_box") ?? feed.Moved[0];
            string name = part.gameObject.name;
            CoreVec from = feed.PlaceOf(part), to = feed.FreeSide(part, Drag);
            feed.Point(eye, feed.World(from), false);
            feed.Point(eye, feed.World(from), true);
            if (feed.Held != feed.IdOf(part))
            {
                wrong.Add($"the operator's ray on '{name}' (id {feed.IdOf(part)}) takes id {feed.Held}");
                feed.Point(eye, feed.World(from), false);
                return;
            }

            for (int i = 1; i <= 5; i++) feed.Point(eye, feed.World(CoreVec.Lerp(from, to, i / 5f)), true);
            feed.CheckCopy(part, to, wrong);
            feed.CheckPlaces(ScanWorldMode.Running, "SIMULATION", wrong); // the solid thing has not moved
            if (feed.Twin.Copy != null)
            {
                cam.transform.SetPositionAndRotation(eye, Quaternion.LookRotation(feed.World((from + to) / 2f) - eye, Vector3.up));
                cam.fieldOfView = 34f;
                Texture2D with = LabCapture.Render(cam, 1600, 1200);
                feed.Twin.Copy.SetActive(false);
                Texture2D without = LabCapture.Render(cam, 1600, 1200);
                feed.Twin.Copy.SetActive(true);
                int seen = Differ(with.GetPixels32(), without.GetPixels32());
                Object.DestroyImmediate(without);
                Save(with, Path.Combine(dir, "09-by-hand.png"));
                Debug.Log($"{Tag} by hand: the copy of '{name}' changes {seen} pixels of the picture");
                if (seen < 500) wrong.Add($"the copy of '{name}' in the hand is hardly seen: it changes {seen} pixels of its picture");
            }

            feed.CheckLettingGo(part, eye, to, wrong);
            CheckRefused(cam, feed, dir, wrong);
        }

        /// <summary>
        /// The simulation refuses that move because the arm is in the way: the label says so for 3 s, the thing stays, then it says
        /// SIMULATION again. Every other refusal's words must fit the pill too, at the letter size SIMULATION has.
        /// </summary>
        private static void CheckRefused(Camera cam, WorldFeed feed, string dir, List<string> wrong)
        {
            const byte ArmInTheWay = 1; // RobotHost's PlaceOutcome.OverlapsArm
            feed.Answer(ArmInTheWay);
            feed.CheckPlaces(ScanWorldMode.Running, EditRefusalNotice.ArmInTheWay, wrong);
            CheckLabel(cam, feed.Label, dir, "10-refused-label", wrong);
            if (feed.Label != null)
            {
                string shown = feed.Label.text;
                foreach (string words in EditRefusalNotice.AllTexts)
                {
                    feed.Label.text = words;
                    feed.Label.ForceMeshUpdate();
                    Debug.Log($"{Tag} label '{words}': {feed.Label.textBounds.size.x * 1000f:F0} of {feed.Label.rectTransform.rect.width * 1000f:F0} mm, letter size {feed.Label.fontSize:F3}");
                    if (feed.Label.textInfo.lineCount != 1 || feed.Label.isTextOverflowing || feed.Label.fontSize < feed.Label.fontSizeMax - 0.001f)
                        wrong.Add($"the label '{words}' does not fit its pill at SIMULATION's letter size ({feed.Label.textInfo.lineCount} lines, size {feed.Label.fontSize:F3} of {feed.Label.fontSizeMax:F3})");
                }

                feed.Label.text = shown;
                feed.Label.ForceMeshUpdate();
            }

            const int PerSecond = 50; // the feed's frames
            for (int i = 0; i < (EditRefusalNotice.ShownSeconds - 0.2) * PerSecond; i++) feed.Send();
            feed.CheckPlaces(ScanWorldMode.Running, EditRefusalNotice.ArmInTheWay, wrong);
            for (int i = 0; i < 0.4 * PerSecond; i++) feed.Send();
            feed.CheckPlaces(ScanWorldMode.Running, "SIMULATION", wrong);
        }

        /// <summary>
        /// The live scan corrects a thing by 15 cm (docs/adr/0041 section 11): its picture must ease there without a jump, pulse
        /// yellow on the way, stand exactly there after it and stop pulsing.
        /// </summary>
        private static void CheckCorrected(Camera cam, WorldFeed feed, string dir, List<string> wrong)
        {
            const float Far = 0.15f;
            const double Frame = 0.02; // the feed's frames
            Renderer part = feed.Moved.FirstOrDefault(r => r.gameObject.name == "teal_box") ?? feed.Moved[0];
            string name = part.gameObject.name;
            CoreVec from = feed.PlaceOf(part), to = feed.FreeSide(part, Far);
            feed.SendCorrection(part, 0, true); // the counts so far: they correct nothing
            feed.Send();
            if (part.sharedMaterial.GetFloat("_Highlight") != 0f) wrong.Add($"'{name}' pulses before anything was corrected");

            feed.Place(part, to);
            feed.SendCorrection(part, 1, false);
            float left = Far, largest = 0f;
            int half = (int)(ScanWorldPoses.EaseSeconds / 2 / Frame), all = (int)(ScanWorldPoses.EaseSeconds / Frame) + 2;
            for (int i = 0; i <= all; i++)
            {
                feed.Send();
                float now = feed.OffOf(part);
                largest = Mathf.Max(largest, Mathf.Abs(left - now));
                left = now;
                if (i != half) continue;
                Debug.Log($"{Tag} corrected: '{name}' is {(Far - now) * 1000f:F0} of {Far * 1000f:F0} mm on its way after {i * Frame:F2} s");
                if (now < 0.2f * Far || now > 0.8f * Far) wrong.Add($"'{name}' is {now * 1000f:F0} mm from its new place halfway through its ease");
                int seen = ShootWithout(cam, Views[0].From, feed.World((from + to) / 2f), 34f, Path.Combine(dir, "11-corrected-halfway.png"),
                    () => part.sharedMaterial.SetFloat("_Highlight", 0f), () => part.sharedMaterial.SetFloat("_Highlight", 1f));
                Debug.Log($"{Tag} corrected: the pulse changes {seen} pixels of the picture");
                if (seen < 500) wrong.Add($"the pulse of '{name}' is hardly seen: it changes {seen} pixels of its picture");
            }

            Debug.Log($"{Tag} corrected: the largest step of a frame {largest * 1000f:F1} mm");
            if (largest > 0.2f * Far) wrong.Add($"'{name}' jumps {largest * 1000f:F0} mm in one frame of its ease");
            feed.CheckPlaces(ScanWorldMode.Running, "SIMULATION", wrong);
            for (int i = 0; i < ScanWorldPoses.PulseSeconds / Frame; i++) feed.Send();
            if (part.sharedMaterial.GetFloat("_Highlight") != 0f) wrong.Add($"'{name}' still pulses {ScanWorldPoses.PulseSeconds:F0} s after its correction");
        }

        /// <summary>
        /// The live scan sees a thing's place empty: the thing leaves the simulation, its picture stays there faint with the word at
        /// it, no ray takes it, and after ten seconds both are gone. Brought back, it is solid again. The last picture has the word.
        /// </summary>
        private static void CheckTakenUp(Camera cam, WorldFeed feed, string dir, List<string> wrong)
        {
            const byte TakeAway = 1, BringBack = 2, SeenGone = 2;
            const int PerSecond = 50; // the feed's frames
            Renderer part = feed.Moved.FirstOrDefault(r => r.gameObject.name == "teal_box") ?? feed.Moved[0];
            string name = part.gameObject.name;
            CoreVec stood = feed.PlaceOf(part);
            Vector3 eye = Views[0].From, drawn = part.bounds.center;
            Transform Word() => Object.FindObjectsByType<Transform>(FindObjectsInactive.Exclude, FindObjectsSortMode.None).FirstOrDefault(t => t.name == "TakenUpLabel");
            if (Word() != null) wrong.Add("a thing is called taken up before one was");

            feed.Place(part, new CoreVec(stood.X, stood.Y, -5f)); // where the simulation parks what is not on the table
            feed.SendCorrection(part, 2, false, TakeAway, SeenGone);
            for (int i = 0; i < PerSecond; i++) feed.Send();
            Transform word = Word();
            if (!part.gameObject.activeInHierarchy || !part.sharedMaterial.IsKeywordEnabled("RECON_DISSOLVE")) wrong.Add($"'{name}', just taken up, is not drawn faint");
            if ((part.bounds.center - drawn).magnitude > 1e-3f) wrong.Add($"'{name}', just taken up, is drawn {(part.bounds.center - drawn).magnitude * 1000f:F0} mm from where it stood");
            if (word == null) wrong.Add($"no word at '{name}', just taken up");
            else
            {
                TMP_Text text = word.GetComponentInChildren<TMP_Text>();
                text.ForceMeshUpdate();
                if (text.text != ScanTakenUp.Word || text.textInfo.lineCount != 1 || text.isTextOverflowing) wrong.Add($"the word at '{name}' reads '{text.text}' on {text.textInfo.lineCount} lines");
                int seen = ShootWithout(cam, eye, drawn, 34f, Path.Combine(dir, "13-taken-up.png"), () => part.gameObject.SetActive(false), () => part.gameObject.SetActive(true));
                int read = ShootWithout(cam, eye, drawn, 34f, Path.Combine(dir, "13-taken-up.png"), () => word.gameObject.SetActive(false), () => word.gameObject.SetActive(true));
                Debug.Log($"{Tag} taken up: '{name}' changes {seen} pixels of the picture, its word {read}");
                if (seen < 200 || read < 500) wrong.Add($"'{name}', just taken up, or its word is hardly seen: {seen} and {read} pixels");
            }

            feed.Point(eye, feed.World(stood), false);
            feed.Point(eye, feed.World(stood), true);
            if (feed.Held == feed.IdOf(part)) wrong.Add($"the ray takes '{name}', which was taken up");
            feed.Point(eye, eye + Vector3.up, true); // let go over nothing
            feed.Point(eye, eye + Vector3.up, false);

            for (int i = 0; i < ScanTakenUp.ShownSeconds * PerSecond; i++) feed.Send();
            if (part.gameObject.activeInHierarchy || Word() != null) wrong.Add($"'{name}' or its word is still drawn {ScanTakenUp.ShownSeconds + 1:F0} s after it was taken up");

            feed.Place(part, stood);
            feed.SendCorrection(part, 3, false, BringBack, 0);
            for (int i = 0; i < (ScanWorldPoses.PulseSeconds + ScanWorldPoses.EaseSeconds + 1) * PerSecond; i++) feed.Send();
            if (part.sharedMaterial.IsKeywordEnabled("RECON_DISSOLVE")) wrong.Add($"'{name}' is back and still faint");
            feed.CheckPlaces(ScanWorldMode.Running, "SIMULATION", wrong);
        }

        /// <summary>Before the start: every thing as scanned and the robot off. The marks stand over what the arm can push, and the label counts it.</summary>
        private static void CheckReach(Camera cam, WorldFeed feed, ReconSceneBridge recon, string dir, List<string> wrong)
        {
            RobotArmProfile profile = RobotArmProfile.JetRoverMeasuredDefault;
            ReachOfThing[] answers = ScanReach.Of(recon.Scan, profile);
            int can = answers.Count(a => a.Answer == ReachAnswer.Reachable);
            foreach (ReachOfThing a in answers) Debug.Log($"{Tag} in reach: '{recon.Scan.Parts[a.Index].Name}' {a.Answer}");
            if (answers.Length == 0)
            {
                Debug.Log($"{Tag} in reach: NOT CHECKED, this scan has no things to judge");
                return;
            }

            Action restore = feed.StandAsScanned();
            feed.JudgeReach(profile);
            string words = $"SIMULATION: {can}/{answers.Length} IN REACH";
            for (int i = 0; i < 400 && feed.Label != null && feed.Label.text != words; i++)
            {
                Thread.Sleep(50); // the app's worker
                feed.Send();
            }

            if (feed.Label == null || feed.Label.text != words) wrong.Add($"before the start the label shows '{(feed.Label != null ? feed.Label.text : "")}', expected '{words}'");
            else CheckLabel(cam, feed.Label, dir, "15-reach-label", wrong);
            GameObject marks = feed.Twin.ReachMarks;
            if (marks == null != (can == 0)) wrong.Add($"the marks are {(marks == null ? "not " : "")}drawn with {can} things in reach");
            if (marks != null)
            {
                int seen = ShootWithout(cam, Views[0].From, marks.GetComponent<Renderer>().bounds.center, 50f, Path.Combine(dir, "14-reach.png"), () => marks.SetActive(false), () => marks.SetActive(true));
                Debug.Log($"{Tag} in reach: {can} of {answers.Length}, the marks change {seen} pixels of the picture");
                if (seen < 50 * can) wrong.Add($"the {can} marks are hardly seen: they change {seen} pixels");
            }

            feed.RobotOn = true;
            feed.Send();
            if (feed.Twin.ReachMarks != null) wrong.Add("the marks are drawn while the robot is on");
            restore(); // the robot stays on: the later checks' label says SIMULATION alone
            feed.Send();
            feed.CheckPlaces(ScanWorldMode.Running, "SIMULATION", wrong);
        }

        /// <summary>A thing the live scan adds: drawn at the frames' place from its own file, moved with them, gone when it is told to be.</summary>
        private static void CheckAdded(Camera cam, WorldFeed feed, byte[] file, string dir, List<string> wrong)
        {
            GameObject added = feed.Add(file);
            if (added == null || !added.activeInHierarchy)
            {
                wrong.Add("the added thing is not drawn");
                return;
            }

            feed.CheckPlaces(ScanWorldMode.Running, "SIMULATION", wrong);
            int seen = ShootWithout(cam, Views[0].From, added.GetComponent<Renderer>().bounds.center, 34f, Path.Combine(dir, "12-added.png"),
                () => added.SetActive(false), () => added.SetActive(true));
            Debug.Log($"{Tag} added: '{added.name}' changes {seen} pixels of the picture");
            if (seen < 500) wrong.Add($"the added thing is hardly seen: it changes {seen} pixels of its picture");
            feed.TakeAdded();
            if (added != null && added.activeInHierarchy) wrong.Add("the added thing is told to be gone and still drawn");
        }

        /// <summary>Saves a picture and says how many of its pixels change when <paramref name="hide"/> has been done.</summary>
        private static int ShootWithout(Camera cam, Vector3 from, Vector3 to, float fov, string png, Action hide, Action show)
        {
            cam.transform.SetPositionAndRotation(from, Quaternion.LookRotation(to - from, Vector3.up));
            cam.fieldOfView = fov;
            Texture2D with = LabCapture.Render(cam, 1600, 1200);
            hide();
            Texture2D without = LabCapture.Render(cam, 1600, 1200);
            show();
            int seen = Differ(with.GetPixels32(), without.GetPixels32());
            Object.DestroyImmediate(without);
            Save(with, png);
            return seen;
        }

        /// <summary>
        /// The app's label from the operator's default eye, turned to it, at about one Galaxy XR eye's pixel density (as the
        /// card's close-up). Fails when it is not on one line in its pill or hardly any of it is seen; how well it reads is for people.
        /// </summary>
        private static void CheckLabel(Camera cam, TMP_Text label, string dir, string name, List<string> wrong)
        {
            if (label == null || !label.isActiveAndEnabled) return; // CheckPlaces has said so
            Vector3 eye = Views[0].From, to = label.transform.position - eye;
            cam.transform.SetPositionAndRotation(eye, Quaternion.LookRotation(to, Vector3.up));
            cam.fieldOfView = CloseupFov;
            Texture2D with = LabCapture.Render(cam, CloseupWidth, CloseupHeight);
            GameObject pill = label.transform.parent.gameObject;
            pill.SetActive(false);
            Texture2D without = LabCapture.Render(cam, CloseupWidth, CloseupHeight);
            pill.SetActive(true);
            int seen = Differ(with.GetPixels32(), without.GetPixels32());
            Object.DestroyImmediate(without);
            Save(with, Path.Combine(dir, name + ".png"));
            // TMP's 3D text: a font size of 1 is 0.1 units.
            float capital = label.fontSize * 0.1f * label.font.faceInfo.capLine / label.font.faceInfo.pointSize * label.transform.lossyScale.y;
            float degrees = Mathf.Atan2(capital, to.magnitude) * Mathf.Rad2Deg;
            Debug.Log($"{Tag} label '{label.text}': {to.magnitude:F2} m from the eye, {Vector3.Angle(to, Views[0].To - eye):F0} deg off the default view's middle, " +
                      $"capitals {capital * 1000f:F1} mm = {degrees:F2} deg = {degrees * CloseupHeight / CloseupFov:F0} px in the headset; {seen} pixels of the close-up are the label's");
            if (label.textInfo.lineCount != 1 || label.isTextOverflowing) wrong.Add($"the label '{label.text}' does not fit its pill ({label.textInfo.lineCount} lines)");
            if (seen < 1000) wrong.Add($"the label '{label.text}' is hidden: it changes only {seen} pixels of its close-up");
        }

        /// <summary>
        /// One part alone, completed all over with bold lines so that the pattern fills it: (a) the camera follows the part
        /// from its scanned to its moved pose, so the two pictures are the same only if the hatching goes with the part;
        /// without the lines the picture must differ, or the comparison would see nothing. (b) Outside the bench volume and
        /// (c) inside a control's box the part is dropped as scanned; moved it is whole in (b) and faint in (c). There the
        /// switch is set by a MaterialPropertyBlock, the other way the app may set it.
        /// </summary>
        private static void CheckMovedPart(Camera cam, Renderer part, string dir, List<string> wrong)
        {
            const int Size = 600, Layer = 31;
            string name = part.gameObject.name;
            Transform t = part.transform;
            Material own = part.sharedMaterial;
            var test = new Material(own);
            int layer = part.gameObject.layer;
            Vector3 movedPosition = t.localPosition;
            Quaternion movedRotation = t.localRotation;
            Matrix4x4 movedToWorld = t.localToWorldMatrix;
            var block = new MaterialPropertyBlock();
            Color32[] Pixels(string save = null)
            {
                Texture2D image = LabCapture.Render(cam, Size, Size);
                Color32[] px = image.GetPixels32();
                if (save != null) File.WriteAllBytes(Path.Combine(dir, $"check-{name}-{save}.png"), image.EncodeToPNG());
                Object.DestroyImmediate(image);
                return px;
            }
            int Drawn(float movedValue)
            {
                block.SetFloat(PartMovedProperty, movedValue);
                part.SetPropertyBlock(block);
                int n = Pixels().Count(p => p.r > 12 || p.g > 12 || p.b > 12);
                part.SetPropertyBlock(null);
                return n;
            }
            try
            {
                part.gameObject.layer = Layer;
                part.sharedMaterial = test;
                cam.cullingMask = 1 << Layer;
                cam.clearFlags = CameraClearFlags.SolidColor;
                cam.backgroundColor = Color.black;
                Shader.SetGlobalFloat("_ReconClipOn", 0f);
                Shader.SetGlobalFloat("_ReconProtectCount", 0f);
                Shader.SetGlobalFloat("_ReconProtectSoftCount", 0f);
                test.SetFloat("_Shade", 0f); // the light stays where it is while the part turns
                test.SetFloat("_CompletedAll", 1f);
                test.SetFloat("_HatchPeriod", 0.02f);
                test.SetFloat("_HatchWidth", 0.3f);
                test.SetFloat("_HatchStrength", 1f);

                t.localPosition = Vector3.zero;
                t.localRotation = Quaternion.identity;
                test.SetFloat(PartMovedProperty, 0f);
                Bounds b = part.bounds;
                Vector3 eye = b.center + new Vector3(-0.5f, 0.6f, -0.7f).normalized * (b.extents.magnitude * 3.2f);
                Quaternion look = Quaternion.LookRotation(b.center - eye, Vector3.up);
                cam.fieldOfView = 40f;
                cam.transform.SetPositionAndRotation(eye, look);
                Matrix4x4 follow = movedToWorld * t.worldToLocalMatrix;
                Color32[] scanned = Pixels("1-as-scanned");
                test.SetFloat("_HatchStrength", 0f);
                Color32[] plain = Pixels();
                test.SetFloat("_HatchStrength", 1f);

                t.localPosition = movedPosition;
                t.localRotation = movedRotation;
                test.SetFloat(PartMovedProperty, 1f);
                cam.transform.SetPositionAndRotation(follow.MultiplyPoint3x4(eye), follow.rotation * look);
                Color32[] after = Pixels("2-moved-camera-with-it");

                int covered = scanned.Count(p => p.r > 12 || p.g > 12 || p.b > 12);
                float lines = Differ(scanned, plain) / (float)Math.Max(1, covered), slip = Differ(scanned, after) / (float)Math.Max(1, covered);
                Debug.Log($"{Tag} '{name}': {covered} pixels; the lines change {lines:P1} of them, moving the part with the camera {slip:P1}");
                if (covered < 2000) wrong.Add($"'{name}' covers only {covered} pixels of the check's picture");
                if (lines < 0.1f) wrong.Add($"'{name}': the hatching changes only {lines:P1} of the picture, so nothing shows whether it moves");
                if (slip > 0.02f) wrong.Add($"'{name}': {slip:P1} of the picture changes when part and camera move together: the hatching does not stay on the part");

                // (b) A bench volume that is somewhere else.
                Shader.SetGlobalVector("_ReconClipMin", new Vector4(100f, 100f, 100f, 0f));
                Shader.SetGlobalVector("_ReconClipMax", new Vector4(101f, 101f, 101f, 0f));
                Shader.SetGlobalFloat("_ReconClipOn", 1f);
                int whole = Drawn(1f), cut = Drawn(0f);
                Shader.SetGlobalFloat("_ReconClipOn", 0f);

                // (c) One control's box (a 2 m cube) around the part and the camera.
                Vector3 c = part.bounds.center;
                Shader.SetGlobalVectorArray("_ReconProtectRow0", Row(new Vector4(1f, 0f, 0f, -c.x)));
                Shader.SetGlobalVectorArray("_ReconProtectRow1", Row(new Vector4(0f, 1f, 0f, -c.y)));
                Shader.SetGlobalVectorArray("_ReconProtectRow2", Row(new Vector4(0f, 0f, 1f, -c.z)));
                Shader.SetGlobalFloat("_ReconProtectCount", 1f);
                int faint = Drawn(1f), dropped = Drawn(0f);
                Shader.SetGlobalFloat("_ReconProtectCount", 0f);
                Debug.Log($"{Tag} '{name}': outside the bench volume {whole} pixels moved, {cut} as scanned; in a control's box {faint} moved, {dropped} as scanned");
                if (whole < covered * 0.98f || cut != 0) wrong.Add($"'{name}' outside the bench volume: {whole} of {covered} pixels drawn when moved (expected all), {cut} as scanned (expected none)");
                if (faint < covered * 0.1f || dropped != 0) wrong.Add($"'{name}' in a control's box: {faint} of {covered} pixels drawn when moved (expected a faint share), {dropped} as scanned (expected none)");
            }
            finally
            {
                part.SetPropertyBlock(null);
                part.sharedMaterial = own;
                part.gameObject.layer = layer;
                t.localPosition = movedPosition;
                t.localRotation = movedRotation;
                Object.DestroyImmediate(test);
            }
        }

        private static Vector4[] Row(Vector4 first)
        {
            var rows = new Vector4[ReconSceneBridge.MaxProtectBoxes];
            rows[0] = first;
            return rows;
        }

        /// <summary>Pixels where any channel differs by more than a tenth of its range.</summary>
        private static int Differ(Color32[] a, Color32[] b)
        {
            int n = 0;
            for (int i = 0; i < a.Length; i++)
                if (Math.Abs(a[i].r - b[i].r) > 25 || Math.Abs(a[i].g - b[i].g) > 25 || Math.Abs(a[i].b - b[i].b) > 25) n++;
            return n;
        }

        /// <summary>
        /// RobotHost's side of a simulated scan, as datagrams: the table's things in each world frame (parts of kind object, and
        /// whatever the file moves), the file's where it has them, the rest as scanned. The fixed parts are in no frame, as in
        /// the simulation. Each step runs what the app's frame does after them.
        /// </summary>
        private sealed partial class WorldFeed
        {
            private readonly ManualClock _clock = new ManualClock();
            private readonly JointPortSideChannels _side;
            private readonly OperatorSideControls _controls;
            private readonly ReconScenePanel _panel;
            private readonly byte[] _sha, _datagram = new byte[JointDatagram.MaxBytes], _received = new byte[JointDatagram.MaxBytes];
            private readonly List<(Renderer Part, ObjectPose Pose, CoreVec Middle, bool Moved)> _things = new List<(Renderer, ObjectPose, CoreVec, bool)>();
            private readonly HashSet<int> _carried = new HashSet<int>(); // the ids the frames name
            private readonly LoopbackTransport _sent = new LoopbackTransport(JointDatagram.MaxBytes, 4);
            private readonly Dictionary<uint, (WorldEditOp Op, ObjectPose Pose)> _asked = new Dictionary<uint, (WorldEditOp, ObjectPose)>();
            private readonly Transform _armBase;
            private uint _snapshot;
            private ObjectPose? _new; // an added thing the frames name and nothing draws yet
            private ExtraPart _added;

            public WorldFeed(ReconSceneBridge recon, Transform armBase, byte[] sha256, MovedPart[] moves, string file)
            {
                _sha = sha256;
                _armBase = armBase;
                TextAsset own = Resources.Load<TextAsset>(XrJetRoverWorldSetup.SceneResource);
                using var sha = SHA256.Create();
                _side = new JointPortSideChannels(_sent, _clock, new WorldState(XrJetRoverWorldSetup.LoadScene(), sha.ComputeHash(own.bytes)));
                _controls = new OperatorSideControls(_side, _clock, () => armBase, () => RobotOn);
                _panel = Panel();
                Twin = _panel.MakeWorldParts();

                // A thing's id is its part's place in the file's table, from 0, plus 1 (docs/adr/0041 decision 1).
                List<string> table = recon.Scan.Parts.Select(p => p.Name).ToList();
                Dictionary<string, string> kinds = ReconPartMeta.Kinds(recon.Scan.ManifestJson);
                foreach (Renderer r in ScanRenderers(recon).Where(r => r.sharedMaterial.GetFloat("_Room") <= 0f))
                {
                    int index = table.IndexOf(r.gameObject.name);
                    if (index < 0) continue; // an outline
                    CoreVec m = (recon.Scan.Parts[index].BoundsMin + recon.Scan.Parts[index].BoundsMax) / 2f;
                    _things.Add((r, new ObjectPose((byte)(index + 1), 0, m.X, m.Y, m.Z, 1f, 0f, 0f, 0f), m, false));
                    if (ReconPartMeta.KindOf(r.gameObject.name, kinds) == ReconPartMeta.Object) _carried.Add(index + 1);
                }
                foreach (MovedPart move in moves)
                {
                    int[] named = Enumerable.Range(0, _things.Count).Where(i => _things[i].Part.gameObject.name == move.name).ToArray();
                    if (named.Length != 1) throw new InvalidDataException($"{named.Length} parts named '{move.name}' in the scan, expected one of: {string.Join(", ", _things.Select(t => t.Part.gameObject.name))}");
                    if (move.position?.Length != 3 || move.rotation?.Length != 4) throw new InvalidDataException($"{file}: '{move.name}' needs position [x, y, z] and rotation [w, x, y, z]");
                    float[] p = move.position, q = move.rotation;
                    var thing = _things[named[0]];
                    _things[named[0]] = (thing.Part, new ObjectPose(thing.Pose.Id, 0, p[0], p[1], p[2], q[0], q[1], q[2], q[3]), thing.Middle, true);
                    Moved.Add(thing.Part);
                    _carried.Add(thing.Pose.Id);
                    Debug.Log($"{Tag} '{move.name}' (id {thing.Pose.Id}) moves by {(new CoreVec(p[0], p[1], p[2]) - thing.Middle).Length() * 1000f:F0} mm");
                }
            }

            public ScanWorldTwin Twin { get; }
            public bool RobotOn { get; set; }
            public TMP_Text Label { get; private set; }

            /// <summary>The parts the file moves, in its order.</summary>
            public List<Renderer> Moved { get; } = new List<Renderer>();

            /// <summary>The control: the same frames under another file's sha256 must move nothing and show no label.</summary>
            public void CheckOtherWorld(List<string> wrong)
            {
                byte[] other = (byte[])_sha.Clone();
                other[0] ^= 0xFF;
                SendStatus(other);
                Send();
                if (Twin.Mode != ScanWorldMode.None || (Label != null && Label.isActiveAndEnabled)) wrong.Add($"another file's simulation is taken for this scan's ({Twin.Mode})");
                foreach (var t in _things)
                    if (Off(t.Part, t.Middle, new ObjectPose(0, 0, t.Middle.X, t.Middle.Y, t.Middle.Z, 1f, 0f, 0f, 0f)) > 1e-4f || t.Part.sharedMaterial.GetFloat(PartMovedProperty) != 0f)
                        wrong.Add($"another file's simulation moves '{t.Part.gameObject.name}'");
            }

            /// <summary>The status that names the loaded file, then the first frames.</summary>
            public void Start()
            {
                SendStatus(_sha);
                Send();
            }

            /// <summary>One snapshot of the whole table; the file's first part <paramref name="lift"/> metres higher.</summary>
            public void Send(float lift = 0f)
            {
                _clock.AdvanceTicks(_clock.TicksPerSecond / 50);
                _snapshot++;
                ObjectPose[] poses = _things.Where(t => _carried.Contains(t.Pose.Id)).Select(t => t.Part != Moved[0] ? t.Pose
                    : new ObjectPose(t.Pose.Id, 0, t.Pose.X, t.Pose.Y, t.Pose.Z + lift, t.Pose.Qw, t.Pose.Qx, t.Pose.Qy, t.Pose.Qz)).ToArray();
                if (_new.HasValue) poses = poses.Append(_new.Value).ToArray();
                int most = WorldCodec.MaxObjectsPerFrame, frames = (poses.Length + most - 1) / most;
                for (int i = 0; i < frames; i++)
                {
                    ReadOnlySpan<ObjectPose> some = poses.AsSpan(i * most, Math.Min(most, poses.Length - i * most));
                    if (!WorldCodec.TryEncodeFrame(_snapshot, _clock.NowTicks, (byte)i, (byte)frames, some, _datagram, out int n)) throw new InvalidOperationException("a world frame could not be encoded");
                    Receive(n);
                }
                Step();
            }

            /// <summary>Time passes and nothing arrives.</summary>
            public void Wait(double seconds)
            {
                _clock.AdvanceTicks((long)(seconds * _clock.TicksPerSecond));
                Step();
            }

            /// <summary>Mode, label, and every part: the file's where it says and marked moved, the others as scanned.</summary>
            public void CheckPlaces(ScanWorldMode mode, string words, List<string> wrong)
            {
                if (Twin.Mode != mode) wrong.Add($"the simulation counts as {Twin.Mode}, expected {mode}");
                if (Label == null || !Label.isActiveAndEnabled || Label.text != words) wrong.Add($"the label shows '{(Label != null && Label.isActiveAndEnabled ? Label.text : "")}', expected '{words}'");
                float worst = 0f;
                foreach (var t in _things)
                {
                    float off = Off(t.Part, t.Middle, t.Pose), value = t.Part.sharedMaterial.GetFloat(PartMovedProperty);
                    worst = Mathf.Max(worst, off);
                    if (!t.Part.gameObject.activeInHierarchy) wrong.Add($"'{t.Part.gameObject.name}' is hidden");
                    if (off > 1e-4f) wrong.Add($"'{t.Part.gameObject.name}' is {off * 1000f:F2} mm from where the frames have it");
                    if (value != (t.Moved ? 1f : 0f)) wrong.Add($"'{t.Part.gameObject.name}' has {PartMovedProperty} {value}, expected {(t.Moved ? 1 : 0)}");
                }
                Debug.Log($"{Tag} {Twin.Mode}, '{words}': {_things.Count} parts, {Moved.Count} moved, the worst corner {worst * 1000f:F3} mm from where the frames have it");
            }

            // --- corrected and added by the live scan --------------------------------------------------------------------

            /// <summary>The frames have <paramref name="part"/> at <paramref name="to"/> from the next one on.</summary>
            public void Place(Renderer part, CoreVec to)
            {
                int i = _things.FindIndex(t => t.Part == part);
                var thing = _things[i];
                ObjectPose p = thing.Pose;
                _things[i] = (thing.Part, new ObjectPose(p.Id, 0, to.X, to.Y, to.Z, p.Qw, p.Qx, p.Qy, p.Qz), thing.Middle, thing.Moved);
            }

            /// <summary>The frames have every thing where it was scanned from the next one on; calling the answer puts them back.</summary>
            public Action StandAsScanned()
            {
                var before = _things.ToArray();
                for (int i = 0; i < before.Length; i++)
                {
                    CoreVec m = before[i].Middle;
                    _things[i] = (before[i].Part, new ObjectPose(before[i].Pose.Id, 0, m.X, m.Y, m.Z, 1f, 0f, 0f, 0f), m, false);
                }

                return () =>
                {
                    _things.Clear();
                    _things.AddRange(before);
                };
            }

            public void JudgeReach(RobotArmProfile profile) => _controls.ReachProfile = profile;

            /// <param name="kind">0: placed.</param>
            public void SendCorrection(Renderer part, byte counter, bool baseline, byte kind = 0, byte reason = 0)
            {
                Span<WorldCorrection> one = stackalloc WorldCorrection[1];
                one[0] = new WorldCorrection(Find(part).Pose.Id, counter, kind, reason);
                if (!WorldCorrectionCodec.TryEncode(baseline ? _snapshot : _snapshot + 1, one, _datagram, out int n)) throw new InvalidOperationException("the correction could not be encoded");
                Receive(n);
            }

            /// <summary>How far the worst corner of the drawn part is from where the frames have it, metres.</summary>
            public float OffOf(Renderer part)
            {
                var t = Find(part);
                return Off(t.Part, t.Middle, t.Pose);
            }

            /// <summary>What the app's fetch does once it has the file: the list (0x97), the decoded shape, then the frames name it.</summary>
            public GameObject Add(byte[] file)
            {
                using var sha = SHA256.Create();
                _added = new ExtraPart(ExtraPartsCodec.MinId, 1, true, (uint)file.Length, sha.ComputeHash(file));
                SendAdded(1);
                ScanExtraShape shape = ScanExtraShapes.Decode(_added.Key, file);
                _controls.ExtraShapes = new ScanExtraShapes();
                _controls.ExtraShapes.Put(_added.Id, shape);
                CoreVec m = (shape.Part.BoundsMin + shape.Part.BoundsMax) / 2f;
                _new = new ObjectPose(_added.Id, 0, m.X, m.Y, m.Z, 1f, 0f, 0f, 0f);
                Send();
                GameObject drawn = Twin.AddedObject(_added.Id);
                if (drawn == null) return null;
                _things.Add((drawn.GetComponent<Renderer>(), _new.Value, m, true));
                _carried.Add(_added.Id);
                _new = null;
                return drawn;
            }

            public void TakeAdded()
            {
                Span<byte> sha = stackalloc byte[ExtraPartsCodec.Sha256Bytes];
                _added.CopySha256To(sha);
                _added = new ExtraPart(_added.Id, 2, false, _added.Bytes, sha);
                _things.RemoveAll(t => t.Pose.Id == _added.Id);
                _carried.Remove(_added.Id);
                SendAdded(2);
                Send();
            }

            private void SendAdded(uint list)
            {
                Span<ExtraPart> one = stackalloc ExtraPart[1];
                one[0] = _added;
                if (!ExtraPartsCodec.TryEncode(list, one, _datagram, out int n)) throw new InvalidOperationException("the list of added things could not be encoded");
                Receive(n);
            }

            // --- by hand -------------------------------------------------------------------------------------------------

            /// <summary>The id of the thing the ray holds; 0 none.</summary>
            public int Held => _controls.PointerDragging ? _controls.EditDraggedId : 0;

            public int IdOf(Renderer part) => Find(part).Pose.Id;

            public CoreVec PlaceOf(Renderer part) => At(Find(part).Pose);

            /// <summary>A point of the arm's base frame in the scene.</summary>
            public Vector3 World(CoreVec p) => _armBase.TransformPoint(CoordConversion.ToUnity(p));

            /// <summary>One frame of the right hand: a ray from <paramref name="from"/> through <paramref name="through"/>, pinching or not.</summary>
            public void Point(Vector3 from, Vector3 through, bool pinched)
            {
                _controls.UpdatePointer(1, true, pinched, from, (through - from).normalized);
                Send();
            }

            /// <summary>The place <paramref name="metres"/> along x or y from the thing that is farthest from every other thing.</summary>
            public CoreVec FreeSide(Renderer part, float metres)
            {
                CoreVec from = PlaceOf(part);
                CoreVec[] sides = { new CoreVec(metres, 0f, 0f), new CoreVec(-metres, 0f, 0f), new CoreVec(0f, metres, 0f), new CoreVec(0f, -metres, 0f) };
                return sides.Select(side => from + side)
                    .OrderByDescending(p => _things.Where(t => t.Part != part && _carried.Contains(t.Pose.Id))
                        .Select(t => new Vector2(t.Pose.X - p.X, t.Pose.Y - p.Y).magnitude).DefaultIfEmpty(1f).Min())
                    .First();
            }

            /// <summary>Each fixed part from straight above, at a spot where no thing is over or under it: the pinch takes nothing.</summary>
            public void CheckFixedParts(List<string> wrong)
            {
                const int Steps = 12;
                int tried = 0;
                foreach (var t in _things.Where(t => !_carried.Contains(t.Pose.Id)))
                {
                    Bounds b = t.Part.bounds;
                    for (int i = 0; i < Steps * Steps; i++)
                    {
                        var spot = new Vector3(Mathf.Lerp(b.min.x, b.max.x, (i % Steps + 0.5f) / Steps), b.center.y, Mathf.Lerp(b.min.z, b.max.z, (i / Steps + 0.5f) / Steps));
                        if (_things.Any(o => _carried.Contains(o.Pose.Id) && Mathf.Abs(spot.x - o.Part.bounds.center.x) < o.Part.bounds.extents.x + 0.02f &&
                                             Mathf.Abs(spot.z - o.Part.bounds.center.z) < o.Part.bounds.extents.z + 0.02f)) continue;
                        Vector3 above = spot + Vector3.up;
                        Point(above, spot, false);
                        float hit = _controls.PointerHit(above, Vector3.down);
                        Point(above, spot, true);
                        if (Held != 0 || hit >= 0f) wrong.Add($"the ray on the fixed part '{t.Part.gameObject.name}' takes id {Held} (hit at {hit:F2} m)");
                        Point(above, spot, false);
                        tried++;
                        break;
                    }
                }

                Debug.Log($"{Tag} by hand: {tried} fixed parts pointed at");
                if (tried == 0) wrong.Add("no fixed part could be pointed at, so nothing shows that one cannot be taken");
            }

            /// <summary>The copy: the thing's own mesh, where the ray has it and where <see cref="OperatorSideControls.EditPreview"/> says.</summary>
            public void CheckCopy(Renderer part, CoreVec to, List<string> wrong)
            {
                string name = part.gameObject.name;
                GameObject copy = Twin.Copy;
                if (copy == null || !copy.activeInHierarchy)
                {
                    wrong.Add($"'{name}' is held and no copy of it is shown");
                    return;
                }

                ObjectPose preview = ObjectPose.Of((byte)IdOf(part), 0, _controls.EditPreview);
                float aim = (At(preview) - to).Length(), off = Off(copy.GetComponent<Renderer>(), Find(part).Middle, preview);
                Debug.Log($"{Tag} by hand: '{name}' held {(At(preview) - PlaceOf(part)).Length() * 1000f:F0} mm from where it stands, {aim * 1000f:F2} mm from where the ray points; the copy's worst corner {off * 1000f:F3} mm from the preview");
                if (aim > 1e-3f) wrong.Add($"the ray holds '{name}' {aim * 1000f:F1} mm from where it points");
                if (off > 1e-4f) wrong.Add($"the copy of '{name}' is {off * 1000f:F2} mm from where the preview has it");
                if (copy.GetComponent<MeshFilter>().sharedMesh != part.GetComponent<MeshFilter>().sharedMesh) wrong.Add($"the copy of '{name}' has another mesh");
            }

            /// <summary>Letting go: the copy goes, and one move of this thing to the preview's place is asked, however often it is sent.</summary>
            public void CheckLettingGo(Renderer part, Vector3 eye, CoreVec to, List<string> wrong)
            {
                string name = part.gameObject.name;
                if (_asked.Count != 0) wrong.Add($"{_asked.Count} edits were asked before '{name}' was let go");
                Point(eye, World(to), false);
                for (int i = 0; i < 40; i++) Send(); // 0.8 s: unanswered, the same edit goes out again
                if (Twin.Copy != null || Held != 0) wrong.Add($"'{name}' is let go and still in the hand");
                Debug.Log($"{Tag} by hand: let go, {_asked.Count} edit(s) asked: {string.Join("; ", _asked.Values.Select(e => $"{e.Op} {e.Pose.Id} to ({e.Pose.X:F3}, {e.Pose.Y:F3}, {e.Pose.Z:F3})"))}");
                if (_asked.Count != 1) wrong.Add($"letting go of '{name}' asks for {_asked.Count} edits, expected one");
                else if (_asked.Values.First() is var edit && (edit.Op != WorldEditOp.Move || edit.Pose.Id != IdOf(part) || (At(edit.Pose) - to).Length() > 1e-3f))
                    wrong.Add($"letting go of '{name}' asks for {edit.Op} {edit.Pose.Id} to ({edit.Pose.X:F3}, {edit.Pose.Y:F3}, {edit.Pose.Z:F3})");
                CheckPlaces(ScanWorldMode.Running, "SIMULATION", wrong); // only the frames move the thing
            }

            /// <summary>RobotHost's status answers the last edit asked, then the frames go on.</summary>
            public void Answer(byte outcome)
            {
                SendStatus(_sha, _side.WorldEditSequence, outcome);
                Send();
            }

            private (Renderer Part, ObjectPose Pose, CoreVec Middle, bool Moved) Find(Renderer part) => _things.First(t => t.Part == part);

            private static CoreVec At(in ObjectPose p) => new CoreVec(p.X, p.Y, p.Z);

            private void SendStatus(byte[] sha, uint edit = 0, byte outcome = 0)
            {
                var status = new WorldStatus(WorldStatus.FlagRunning | WorldStatus.FlagPhysics, (byte)_carried.Count, 0, 0, edit, outcome, 0);
                if (!WorldCodec.TryEncodeStatus(status, sha, _clock.NowTicks, _datagram, out int n)) throw new InvalidOperationException("the world status could not be encoded");
                Receive(n);
            }

            private void Receive(int bytes)
            {
                if (!_side.TryHandle(_datagram.AsSpan(0, bytes), _clock.NowTicks, 0)) throw new InvalidOperationException("the joint port did not take a world datagram");
            }

            private void Step()
            {
                _side.SendDue(_clock.NowTicks); // as the app's link does each tick: this is what puts an asked edit on the wire
                _side.Release(_clock.NowTicks);
                _controls.Update(_clock.NowTicks);
                while (_sent.TryReceive(_clock.NowTicks, _received, out int n, out _))
                    if (WorldCodec.TryDecodeEdit(_received.AsSpan(0, n), out WorldEditOp op, out uint sequence, out _, out ObjectPose pose)) _asked[sequence] = (op, pose);
                Twin.Step(_controls);
                Label = _panel.UpdateWorldLabel();
                _panel.UpdateTakenUp(Views[0].From);
                if (Label != null) Label.ForceMeshUpdate();
            }

            /// <summary>How far the worst corner of the mesh's box is from R (v - middle) + p, worked out here and not by the app's code.</summary>
            private static float Off(Renderer part, CoreVec middle, in ObjectPose pose)
            {
                Quaternion turn = CoordConversion.ToUnity(new CoreQuat(pose.Qx, pose.Qy, pose.Qz, pose.Qw)).normalized;
                Vector3 place = CoordConversion.ToUnity(new CoreVec(pose.X, pose.Y, pose.Z)), m = CoordConversion.ToUnity(middle);
                Bounds b = part.GetComponent<MeshFilter>().sharedMesh.bounds;
                Transform t = part.transform;
                float worst = 0f;
                for (int i = 0; i < 8; i++)
                {
                    Vector3 v = b.center + Vector3.Scale(b.extents, new Vector3((i & 1) * 2 - 1, (i & 2) - 1, (i & 4) / 2 - 1));
                    worst = Mathf.Max(worst, (t.localPosition + t.localRotation * v - (place + turn * (v - m))).magnitude);
                }
                return worst;
            }
        }

        private static void Save(Texture2D image, string png)
        {
            File.WriteAllBytes(png, image.EncodeToPNG());
            Object.DestroyImmediate(image);
            Debug.Log($"{Tag} preview {png}");
        }
    }
}
