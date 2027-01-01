using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Security.Cryptography;
using Teleop.Bridge;
using Teleop.Core.Contracts;
using Teleop.Core.Types;
using Teleop.RobotArm.Operator;
using Teleop.RobotArm.Types;
using Teleop.RobotArm.Wire;
using Teleop.RobotArm.World;
using TMPro;
using UnityEditor;
using UnityEngine;
using CoreVec = System.Numerics.Vector3;
using Object = UnityEngine.Object;

// C# 9: block-scoped namespace only, like the rest of unity/.
namespace Teleop.XR.Editor
{
    /// <summary>
    /// The <c>moved</c> preview's check of the simulated copy beside the robot (docs/adr/0041 section 8). Two hosts answer the app's own
    /// two links; <see cref="JetRoverBeside"/>, <see cref="TwinArmsDriver"/>, <see cref="ScanWorldTwin"/> and the panel do what they do
    /// in a frame of the app. Each situation gets one line "beside: row ... PASS" or "FAIL" and one picture (20-beside-...).
    /// </summary>
    public static partial class XrReconSceneSetup
    {
        private static void CheckBeside(Camera cam, WorldFeed feed, ReconSceneBridge recon, string dir, List<string> wrong)
        {
            const double WithinSeconds = 0.5; // of the check's clock
            const float Aside = 0.15f;
            float[] both = { 0.10f, 0.35f, -0.55f, -0.50f, 0.20f, 0.30f };
            float[] copys = { 0.26f, 0.51f, -0.71f, -0.66f, 0.04f, 0.70f }; // each arm joint under BesideRobot.FarDegrees from the robot's
            Color amber = new Color(1f, 0.75f, 0.25f), red = new Color(1f, 0.31f, 0.31f);
            WorldFeed.BesideRun run;
            try
            {
                run = new WorldFeed.BesideRun(feed, recon, both);
                MakeFaint(run.Faint);
            }
            catch (Exception e)
            {
                wrong.Add($"beside: the check could not be set up: {e.Message}");
                return;
            }

            string row = "";
            int before = 0;
            void Row(string name) => (row, before) = (name, wrong.Count);
            void Bad(string what) => wrong.Add($"beside, {row}: {what}");
            void Done() => Debug.Log($"{Tag} beside: row {row}: {(wrong.Count == before ? "PASS" : $"FAIL ({wrong.Count - before} things wrong)")}");
            string Png(string name) => Path.Combine(dir, $"20-beside-{name}.png");
            void Says(string words, Color colour)
            {
                TMP_Text label = run.Label;
                if (label == null || !label.isActiveAndEnabled || label.text != words)
                {
                    Bad($"the label shows '{(label != null && label.isActiveAndEnabled ? label.text : "")}', expected '{words}'");
                    return;
                }

                if (((Vector4)(label.color - colour)).magnitude > 0.01f) Bad($"'{words}' has the colour {label.color}, expected {colour}");
                if (label.textInfo.lineCount > 2 || label.isTextOverflowing) Bad($"'{words}' does not fit its pill ({label.textInfo.lineCount} lines, letter size {label.fontSize:F3})");
            }
            void Until(Func<bool> there, double seconds, string what)
            {
                double took = run.Until(there, seconds);
                Debug.Log($"{Tag} beside: {row}: {what} after {(double.IsNaN(took) ? "more than " + seconds : took.ToString("F2"))} s");
                if (double.IsNaN(took)) Bad($"not {what} within {seconds:F1} s; the stage is {run.Beside.Stage}, the words '{run.Beside.Text}'");
            }
            int Seen(GameObject what, Vector3 at, float fov, string png) =>
                ShootWithout(cam, Views[0].From, at, fov, png, () => what.SetActive(false), () => what.SetActive(true));
            void RobotAlone()
            {
                if (run.Beside.DrawCopy) Bad("the copy is still drawn");
                run.CheckArm(true, both, "the robot's", Bad);
                if (run.Faint.gameObject.activeInHierarchy) Bad("the faint arm is still drawn beside the robot's own");
            }

            Renderer part = feed.Moved.FirstOrDefault(r => r.gameObject.name == "teal_box") ?? feed.Moved[0];
            string name = part.gameObject.name;
            CoreVec stood = feed.PlaceOf(part), aside = feed.FreeSide(part, Aside);

            // Together: from the same joints on; then the simulated arm goes ahead, so that the two can be told apart.
            Row("1 together");
            Until(() => run.RobotPredicted, 5, "the robot's own arm drawn");
            RobotAlone(); // the copy is held back half a second longer: until then today's view of the robot
            Until(() => run.Beside.DrawCopy, 5, "together");
            run.CopyHost.Joints = copys;
            run.Run(0.2);
            run.CheckArm(true, copys, "the copy's", Bad);
            run.CheckArm(false, both, "the robot's", Bad);
            if (!run.FaintGripperShown) Bad("the faint arm has no gripper though the robot reports it");
            Says("REAL ROBOT + SIMULATION", amber);
            run.CheckThings(Bad);
            Vector3 arms = (Middle(run.Solid.gameObject) + Middle(run.Faint.gameObject)) / 2f;
            int faint = Seen(run.Faint.gameObject, arms, 50f, Png("1-together")), solid = Seen(run.Solid.gameObject, arms, 50f, Png("1-together"));
            Debug.Log($"{Tag} beside: {row}: the faint robot changes {faint} pixels of the picture, the solid copy {solid}");
            if (faint < 500) Bad($"the faint robot is hardly seen: it changes {faint} pixels");
            if (solid < 2000) Bad($"the solid copy is hardly seen: it changes {solid} pixels");
            foreach (ArmAppearance look in Object.FindObjectsByType<ArmAppearance>(FindObjectsInactive.Exclude))
                CheckSeeThrough(cam, look.gameObject, Png(look.gameObject == run.Faint.gameObject ? "1-see-through" : "1-see-through-target"), Bad);
            run.CheckCommands(true, Bad);
            Done();

            Row("2 a mark");
            run.Mark = (part, aside);
            run.Run(0.1);
            GameObject outline = feed.Twin.RealPlaceOf((byte)feed.IdOf(part));
            if (outline == null || !outline.activeInHierarchy) Bad($"'{name}' has no outline at its real place");
            else
            {
                float off = feed.OffFrom(outline.GetComponent<Renderer>(), part, aside);
                int seen = Seen(outline, feed.World((stood + aside) / 2f), 34f, Png("2-mark"));
                Debug.Log($"{Tag} beside: {row}: the outline of '{name}' is {off * 1000f:F2} mm from the real place and changes {seen} pixels of the picture");
                if (off > 1e-4f) Bad($"the outline of '{name}' is {off * 1000f:F1} mm from the real place");
                if (seen < 500) Bad($"the outline of '{name}' is hardly seen: it changes {seen} pixels");
                if (outline.GetComponent<MeshFilter>().sharedMesh != part.GetComponent<MeshFilter>().sharedMesh) Bad($"the outline of '{name}' has another mesh");
            }

            run.CheckThings(Bad); // the solid one stays where the simulation has it
            run.Mark = null;
            run.Run(0.1);
            if (feed.Twin.RealPlaceOf((byte)feed.IdOf(part)) != null || (outline != null && outline.activeInHierarchy)) Bad($"the outline of '{name}' is still drawn after its mark ended");
            Done();

            Row("3 somebody at the table");
            run.Person = true;
            Until(() => run.Beside.Text == BesideRobot.PersonText, WithinSeconds, "said");
            Says(BesideRobot.PersonText, amber);
            if (!run.Beside.DrawCopy) Bad("the copy is not drawn any more");
            if (run.Label != null) Seen(run.Label.transform.parent.gameObject, run.Label.transform.position, CloseupFov, Png("3-person"));
            run.Person = false;
            Until(() => run.Beside.Text == null, 2, "not said any more");
            Says("REAL ROBOT + SIMULATION", amber);
            Done();

            Row("3b the real arm elsewhere");
            run.CopyHost.Joints = new[] { 0.80f, 0.51f, -0.71f, -0.66f, 0.04f, 0.70f };
            Until(() => run.Beside.Text == BesideRobot.RealElsewhereText, BesideRobot.ElsewhereSeconds + WithinSeconds, "said");
            Says(BesideRobot.RealElsewhereText, red);
            if (!run.Beside.DrawCopy) Bad("the copy is not drawn any more");
            run.CopyHost.Joints = copys;
            Until(() => run.Beside.Text == null, WithinSeconds, "not said any more");
            Says("REAL ROBOT + SIMULATION", amber);
            Done();

            // The simulated arm's frames end; its world's go on and have a thing elsewhere, which must not be drawn.
            Row("4 the copy silent");
            run.RememberThings();
            run.CopyHost.Silent = true;
            Until(() => !run.Beside.DrawCopy, WithinSeconds, "back at today's view");
            feed.Place(part, aside);
            run.Run(0.5);
            RobotAlone();
            Says(BesideRobot.LostText, red);
            run.CheckStill(Bad);
            feed.Place(part, stood);
            run.CheckCommands(false, Bad);
            if (run.Label != null)
            {
                int words = Seen(run.Label.transform.parent.gameObject, run.Label.transform.position, CloseupFov, Png("4-lost-word"));
                Debug.Log($"{Tag} beside: {row}: the word changes {words} pixels of its close-up");
                if (words < 1000) Bad($"the word is hidden: it changes {words} pixels of its close-up");
            }

            Seen(run.Solid.gameObject, arms, 50f, Png("4-lost"));
            run.CopyHost.Joints = both;
            run.CopyHost.Silent = false;
            Until(() => run.Beside.DrawCopy, 3, "together again");
            run.Run(0.2);
            run.CheckThings(Bad);
            Done();

            Row("5 the robot off");
            run.CopyHost.Joints = copys;
            run.Run(0.2);
            run.CheckArm(true, copys, "the copy's", Bad); // or the next lines would show nothing
            run.RememberThings();
            run.RobotHost.Power = ArmPowerState.Relaxed;
            Until(() => !run.Beside.DrawCopy, WithinSeconds, "back at today's view");
            feed.Place(part, aside);
            run.Run(0.3);
            RobotAlone();
            Says(BesideRobot.RobotOffText, amber);
            run.CheckStill(Bad);
            run.CheckCommands(false, Bad);
            Seen(run.Solid.gameObject, arms, 50f, Png("5-robot-off"));
            feed.Place(part, stood);
            Done();

            Row("6 every word fits");
            run.CheckWords(Bad);
            Done();

            // Whatever of the copy throws, the robot's frame goes on. The app's log says it as an error, which does not end this check.
            run.RobotHost.Power = ArmPowerState.Holding;
            run.CopyHost.Joints = both;
            Row("7 the copy's link throws");
            Until(() => run.Beside.DrawCopy, 3, "together");
            run.CopyClock.Throws = true;
            try
            {
                run.CheckCommands(false, Bad, () =>
                {
                    run.Frame();
                    if (run.Beside.Stage != BesideStage.Lost) Bad($"after the first such frame the stage is {run.Beside.Stage}, expected {BesideStage.Lost}");
                    Says(BesideRobot.LostText, red);
                });
            }
            catch (Exception e)
            {
                Bad($"the frame threw, so the robot got no command: {e.Message}");
            }

            run.CopyClock.Throws = false;
            run.Run(BesideRobot.AgainHoldSeconds - 0.1);
            if (run.Beside.DrawCopy) Bad("together again before the hold was over");
            Until(() => run.Beside.DrawCopy, WithinSeconds, "together again");
            Done();

            // The later checks find the things where they were.
            Row("the end");
            run.Run(0.2);
            run.CheckThings(Bad);
            run.End();
        }

        /// <summary>
        /// What is behind the faint arm shows through it: a plain wall put up right behind it must change most of the pixels the arm is
        /// drawn in. An arm drawn solid hides the wall, so none of them change.
        /// </summary>
        private static void CheckSeeThrough(Camera cam, GameObject faint, string png, Action<string> bad)
        {
            const float MostOfIt = 0.8f;
            const int Alone = 31; // a layer nothing is on: the arm and the wall are the whole picture
            const int Changed = 12; // of 255, the sum over the three colours: over the renderer's own rounding
            Vector3 eye = Views[0].From, middle = Middle(faint), ahead = (middle - eye).normalized;
            Bounds all = faint.GetComponentsInChildren<Renderer>().Select(r => r.bounds).Aggregate((a, b) => { a.Encapsulate(b); return a; });
            float far = 0f;
            for (int i = 0; i < 8; i++)
                far = Mathf.Max(far, Vector3.Dot(all.center + Vector3.Scale(all.extents, new Vector3((i & 1) * 2 - 1, (i & 2) - 1, (i & 4) / 2 - 1)) - eye, ahead));
            GameObject wall = GameObject.CreatePrimitive(PrimitiveType.Quad);
            var paint = new Material(Shader.Find("Universal Render Pipeline/Unlit"));
            paint.SetColor("_BaseColor", Color.magenta);
            var drawn = wall.GetComponent<MeshRenderer>();
            drawn.sharedMaterial = paint;
            drawn.shadowCastingMode = UnityEngine.Rendering.ShadowCastingMode.Off;
            wall.transform.SetPositionAndRotation(eye + ahead * (far + 0.02f), Quaternion.LookRotation(ahead, Vector3.up));
            wall.transform.localScale = new Vector3(4f, 4f, 1f);
            cam.transform.SetPositionAndRotation(eye, Quaternion.LookRotation(ahead, Vector3.up));
            cam.fieldOfView = 50f;
            Color32[] Take(bool arm, bool behind, string save = null)
            {
                faint.SetActive(arm);
                wall.SetActive(behind);
                Texture2D image = LabCapture.Render(cam, 1600, 1200);
                Color32[] pixels = image.GetPixels32();
                if (save != null) Save(image, save);
                else Object.DestroyImmediate(image);
                return pixels;
            }

            bool Other(Color32 a, Color32 b) => Math.Abs(a.r - b.r) + Math.Abs(a.g - b.g) + Math.Abs(a.b - b.b) > Changed;
            Dictionary<GameObject, int> layers = faint.GetComponentsInChildren<Transform>(true).ToDictionary(t => t.gameObject, t => t.gameObject.layer);
            int mask = cam.cullingMask;
            cam.cullingMask = 1 << Alone;
            wall.layer = Alone;
            foreach (GameObject part in layers.Keys) part.layer = Alone;
            Color32[] arm = Take(true, false), without = Take(false, false), walled = Take(true, true, png);
            foreach (KeyValuePair<GameObject, int> was in layers) was.Key.layer = was.Value;
            cam.cullingMask = mask;
            faint.SetActive(true);
            Object.DestroyImmediate(wall);
            Object.DestroyImmediate(paint);
            int of = 0, through = 0;
            for (int i = 0; i < arm.Length; i++)
            {
                if (!Other(arm[i], without[i])) continue;
                of++;
                if (Other(arm[i], walled[i])) through++;
            }

            float share = of == 0 ? 0f : through / (float)of;
            Debug.Log($"{Tag} beside: 1 together: behind '{faint.name}' a wall shows through {through} of its {of} pixels, {share * 100f:F0} %");
            if (share < MostOfIt) bad($"'{faint.name}' is not see-through: what is behind it shows in {share * 100f:F0} % of its pixels, expected {MostOfIt * 100f:F0}");
        }

        /// <summary>The see-through look that the robot's arm and the operator's target arm take at the app's start, which edit mode does not run. The scene is never saved with it.</summary>
        private static void MakeFaint(JetRoverArmRig arm)
        {
            if (arm.GetComponent<ArmAppearance>() == null) throw new InvalidOperationException($"'{arm.name}' has no {nameof(ArmAppearance)}");
            foreach (ArmAppearance look in Object.FindObjectsByType<ArmAppearance>(FindObjectsInactive.Include)) look.Apply();
        }

        private static Vector3 Middle(GameObject arm)
        {
            Renderer[] all = arm.GetComponentsInChildren<Renderer>();
            return all.Length == 0 ? arm.transform.position : all.Aggregate(Vector3.zero, (sum, r) => sum + r.bounds.center) / all.Length;
        }

        private sealed partial class WorldFeed
        {
            /// <summary>The worst corner of <paramref name="drawn"/> from where <paramref name="part"/>'s own mesh would be with its middle at <paramref name="at"/>, metres.</summary>
            public float OffFrom(Renderer drawn, Renderer part, CoreVec at)
            {
                var t = Find(part);
                return Off(drawn, t.Middle, new ObjectPose(t.Pose.Id, 0, at.X, at.Y, at.Z, t.Pose.Qw, t.Pose.Qx, t.Pose.Qy, t.Pose.Qz));
            }

            /// <summary>The check's clock as the copy's link reads it; it throws while the switch is on.</summary>
            public sealed class ThrowingClock : ITimeAuthority
            {
                private readonly ITimeAuthority _clock;

                public ThrowingClock(ITimeAuthority clock) => _clock = clock;

                public bool Throws { get; set; }
                public long TicksPerSecond => _clock.TicksPerSecond;
                public long NowTicks => Throws ? throw new InvalidOperationException("the check's own error") : _clock.NowTicks;
            }

            /// <summary>The app's frame with a robot and its copy, on this feed's clock and things.</summary>
            public sealed class BesideRun
            {
                private const double FrameSeconds = 0.02;
                private readonly WorldFeed _feed;
                private readonly JetRoverJointStateLink _robot;
                private readonly OperatorSideControls _both;
                private readonly TwinArmsDriver _driver;
                private readonly TwinGripper _solidGripper, _faintGripper;
                private readonly List<(BesideCheckHost To, byte[] Bytes)> _orders = new List<(BesideCheckHost, byte[])>();
                private readonly byte[] _bytes = new byte[JointDatagram.MaxBytes];
                private readonly byte _motor;
                private readonly bool _solidWas, _faintWas;
                private readonly Dictionary<Renderer, (Vector3 At, Quaternion Turn)> _where = new Dictionary<Renderer, (Vector3, Quaternion)>();
                private uint _command, _lookSequence;
                private int _frames, _sent;

                public BesideRun(WorldFeed feed, ReconSceneBridge recon, float[] joints)
                {
                    _feed = feed;
                    _driver = Object.FindAnyObjectByType<TwinArmsDriver>(FindObjectsInactive.Include);
                    if (_driver == null) throw new InvalidOperationException("the scene has no TwinArmsDriver");
                    var fields = new SerializedObject(_driver);
                    T Field<T>(string name) where T : Object =>
                        fields.FindProperty(name)?.objectReferenceValue as T ?? throw new InvalidOperationException($"TwinArmsDriver has no {name}");
                    Solid = Field<JetRoverArmRig>("predictedRig");
                    Faint = Field<JetRoverArmRig>("measuredRig");
                    _solidGripper = Field<TwinGripper>("predictedGripper");
                    _faintGripper = Field<TwinGripper>("measuredGripper");
                    if (!_driver.ShowPredicted || !_driver.ShowMeasured) throw new InvalidOperationException("the scene has the predicted or the measured arm switched off");
                    (_solidWas, _faintWas) = (Solid.gameObject.activeSelf, Faint.gameObject.activeSelf);

                    RobotArmProfile profile = RobotArmProfile.JetRoverMeasuredDefault;
                    long tps = feed._clock.TicksPerSecond;
                    _motor = profile.Joints[0].MotorId;
                    RobotHost = new BesideCheckHost(profile, tps, _orders) { Joints = joints };
                    CopyHost = new BesideCheckHost(profile, tps, _orders) { Joints = joints };
                    byte[] own = Resources.Load<TextAsset>(XrJetRoverWorldSetup.SceneResource).bytes;
                    using var sha = SHA256.Create();
                    byte[] scene = sha.ComputeHash(own);
                    var sync = new ClockSyncConfig(32, 0.2f, 2 * tps, 3.0, 3);
                    JetRoverJointStateLink Link(BesideCheckHost host, ITimeAuthority clock) => new JetRoverJointStateLink(host, clock, profile, sync,
                        new[] { new JointPredictorPresetData { Label = "hold-last", Predictor = "hold-last" } }, "hold-last", 200, 0.4f, new byte[0], null,
                        new WorldState(XrJetRoverWorldSetup.LoadScene(), scene));
                    _robot = Link(RobotHost, feed._clock);
                    JetRoverJointStateLink copy = Link(CopyHost, CopyClock = new ThrowingClock(feed._clock));
                    _both = new OperatorSideControls(copy.Side, feed._clock, () => feed._armBase, () => true);
                    _both.ScanWorld.SetScan(recon.Scan.Parts, feed._sha); // the twin does this when a scan comes; this one is drawn already
                    Beside = new JetRoverBeside(RobotHost, _robot, CopyHost, copy, _both, tps);
                    _robot.SetMotionMode(JetRoverMotionMode.On, feed._clock.NowTicks);
                    Beside.SetMotionMode(JetRoverMotionMode.On, feed._clock.NowTicks);
                }

                public BesideCheckHost RobotHost { get; }
                public BesideCheckHost CopyHost { get; }
                public ThrowingClock CopyClock { get; }
                public JetRoverBeside Beside { get; }
                public JetRoverArmRig Solid { get; }
                public JetRoverArmRig Faint { get; }
                public TMP_Text Label { get; private set; }

                /// <summary>What the copy's last look says.</summary>
                public bool Person { get; set; }

                /// <summary>A thing that is really somewhere else.</summary>
                public (Renderer Part, CoreVec At)? Mark { get; set; }

                /// <summary>The robot's link knows its clock and predicts, as today.</summary>
                public bool RobotPredicted => _robot.TryGetPredicted(_feed._clock.NowTicks, out _);

                public bool FaintGripperShown => _faintGripper.GetComponentsInChildren<Renderer>().Any(r => r.enabled);

                /// <summary>One frame as the bridge, the twins and the panel have it, then one turn of both hosts.</summary>
                public void Frame()
                {
                    _feed._clock.AdvanceTicks((long)(FrameSeconds * _feed._clock.TicksPerSecond));
                    long now = _feed._clock.NowTicks;
                    _robot.Tick(now);
                    Beside.Step(now, JetRoverMotionMode.On);
                    if (Mark is var (part, at))
                    {
                        ObjectPose p = _feed.Find(part).Pose;
                        _both.AddRealPlace(p.Id, new RigidTransform(at.X, at.Y, at.Z, p.Qw, p.Qx, p.Qy, p.Qz));
                    }

                    _both.Update(now);
                    Span<JointTarget> targets = stackalloc JointTarget[1];
                    targets[0] = new JointTarget(_motor, RobotHost.Joints[0], 0f);
                    if (!JointCommandCodec.TryEncode(++_command, now, targets, _bytes, out int n)) throw new InvalidOperationException("a command could not be encoded");
                    Beside.Send(_bytes.AsSpan(0, n), now);
                    _sent++;
                    _robot.OnJointCommandSent(now, targets);
                    Beside.OnJointCommandSent(now, targets);

                    _feed.Twin.Step(_both);
                    Label = _feed._panel.UpdateWorldLabel();
                    if (Label != null) Label.ForceMeshUpdate();
                    _driver.Step(_robot, Beside, false, now);

                    RobotHost.Step(now);
                    CopyHost.Step(now);
                    SendWorld(now);
                }

                public void Run(double seconds)
                {
                    for (int i = 0, n = (int)Math.Round(seconds / FrameSeconds); i < n; i++) Frame();
                }

                /// <summary>Frames until it is so; the seconds that took, not a number if they weren't enough.</summary>
                public double Until(Func<bool> there, double seconds)
                {
                    int most = (int)Math.Round(seconds / FrameSeconds);
                    for (int i = 1; i <= most; i++)
                    {
                        Frame();
                        if (there()) return i * FrameSeconds;
                    }

                    return double.NaN;
                }

                private void SendWorld(long now)
                {
                    if (_frames++ % 10 == 0)
                    {
                        var status = new WorldStatus(WorldStatus.FlagRunning | WorldStatus.FlagPhysics, (byte)_feed._carried.Count, 0, 0, 0, 0, 0);
                        if (!WorldCodec.TryEncodeStatus(status, _feed._sha, now, _bytes, out int n)) throw new InvalidOperationException("the world status could not be encoded");
                        CopyHost.Put(_bytes.AsSpan(0, n));
                        Span<LastLookThing> one = stackalloc LastLookThing[1];
                        one[0] = new LastLookThing((byte)_feed.IdOf(_feed.Moved[0]), true, false);
                        if (!LastLookCodec.TryEncode(LiveScanStage.Looking, Person, ++_lookSequence, 300, one, _bytes, out n)) throw new InvalidOperationException("the last look could not be encoded");
                        CopyHost.Put(_bytes.AsSpan(0, n));
                    }

                    ObjectPose[] poses = _feed._things.Where(t => _feed._carried.Contains(t.Pose.Id)).Select(t => t.Pose).ToArray();
                    int most = WorldCodec.MaxObjectsPerFrame, frames = (poses.Length + most - 1) / most;
                    _feed._snapshot++;
                    for (int i = 0; i < frames; i++)
                    {
                        ReadOnlySpan<ObjectPose> some = poses.AsSpan(i * most, Math.Min(most, poses.Length - i * most));
                        if (!WorldCodec.TryEncodeFrame(_feed._snapshot, now, (byte)i, (byte)frames, some, _bytes, out int n)) throw new InvalidOperationException("a world frame could not be encoded");
                        CopyHost.Put(_bytes.AsSpan(0, n));
                    }
                }

                // --- what is drawn ---------------------------------------------------------------------------------------

                /// <summary>The solid or the faint arm is drawn, every joint of it and its gripper as those angles pose it.</summary>
                public void CheckArm(bool solid, float[] joints, string whose, Action<string> bad)
                {
                    (JetRoverArmRig rig, TwinGripper gripper, string arm) = solid ? (Solid, _solidGripper, "the solid arm") : (Faint, _faintGripper, "the faint arm");
                    if (!rig.gameObject.activeInHierarchy)
                    {
                        bad($"{arm} is not drawn");
                        return;
                    }

                    Transform[] all = rig.GetComponentsInChildren<Transform>(true).Union(gripper.GetComponentsInChildren<Transform>(true)).ToArray();
                    Quaternion[] turned = all.Select(t => t.localRotation).ToArray();
                    rig.ApplyAngles(joints[0], joints[1], joints[2], joints[3], false);
                    gripper.Show(joints[5], joints[4]);
                    int worst = 0;
                    float most = 0f;
                    for (int i = 0; i < all.Length; i++)
                    {
                        float off = Quaternion.Angle(turned[i], all[i].localRotation);
                        if (off > most) (most, worst) = (off, i);
                    }

                    Debug.Log($"{Tag} beside: {arm}'s worst joint is {most:F2} deg from {whose} reported ones");
                    if (most > 0.2f) bad($"{arm} is not {whose}: '{all[worst].name}' is {most:F1} deg from where it reports it");
                }

                /// <summary>Every thing stands where the simulation's frames have it.</summary>
                public void CheckThings(Action<string> bad)
                {
                    foreach (var t in _feed._things)
                    {
                        float off = Off(t.Part, t.Middle, t.Pose);
                        if (off > 1e-4f) bad($"'{t.Part.gameObject.name}' is {off * 1000f:F1} mm from where the simulation has it");
                    }
                }

                public void RememberThings()
                {
                    foreach (var t in _feed._things) _where[t.Part] = (t.Part.transform.localPosition, t.Part.transform.localRotation);
                }

                /// <summary>Every thing is drawn and stands where it was remembered.</summary>
                public void CheckStill(Action<string> bad)
                {
                    foreach (var t in _feed._things)
                    {
                        float moved = (t.Part.transform.localPosition - _where[t.Part].At).magnitude, turned = Quaternion.Angle(t.Part.transform.localRotation, _where[t.Part].Turn);
                        if (!t.Part.gameObject.activeInHierarchy) bad($"'{t.Part.gameObject.name}' is hidden");
                        if (moved > 1e-4f || turned > 0.1f) bad($"'{t.Part.gameObject.name}' moved by {moved * 1000f:F0} mm and {turned:F0} deg though the copy is not beside the robot");
                    }
                }

                /// <summary>What a second of commands does, and those of <paramref name="first"/> before it: the robot gets each, and first; the copy the same bytes, or none.</summary>
                public void CheckCommands(bool copyToo, Action<string> bad, Action first = null)
                {
                    _orders.Clear();
                    _sent = 0;
                    first?.Invoke();
                    Run(1);
                    int robot = _orders.Count(o => o.To == RobotHost), copy = _orders.Count - robot, expected = copyToo ? _sent : 0;
                    Debug.Log($"{Tag} beside: of {_sent} commands the robot got {robot}, the copy {copy}");
                    if (robot != _sent) bad($"the robot got {robot} of {_sent} commands");
                    if (copy != expected) bad($"the copy got {copy} commands, expected {expected}");
                    if (!copyToo || robot != _sent || copy != _sent) return;
                    for (int i = 0; i < _orders.Count; i += 2)
                    {
                        if (_orders[i].To == RobotHost && _orders[i + 1].To == CopyHost && _orders[i].Bytes.SequenceEqual(_orders[i + 1].Bytes)) continue;
                        bad($"command {i / 2 + 1} did not go to the robot first and then, the same, to the copy");
                        return;
                    }
                }

                /// <summary>Everything that can be said about the copy, in the pill it is said in.</summary>
                public void CheckWords(Action<string> bad)
                {
                    if (Label == null || !Label.isActiveAndEnabled || !_feed.Twin.SaysBeside)
                    {
                        bad("nothing is said about the copy, so its pill cannot be tried");
                        return;
                    }

                    string shown = Label.text;
                    var all = new List<string>
                    {
                        BesideRobot.NoConnectionText, BesideRobot.NoTableText, BesideRobot.ArmOffText, BesideRobot.ArmElsewhereText, BesideRobot.LostText, BesideRobot.PersonText,
                        BesideRobot.RealElsewhereText, BesideRobot.NotShownText, BesideRobot.RealElsewherePersonText, BesideRobot.NotShownPersonText,
                        BesideRobot.RobotParkingText, BesideRobot.RobotSilentText, BesideRobot.RobotBoardText, BesideRobot.RobotConnectingText,
                        JetRoverBeside.NoAddressText, JetRoverBeside.SameHostText, JetRoverBeside.FailedText,
                    };
                    foreach (string head in new[] { BesideRobot.RobotOffText, BesideRobot.RobotNotOffText, BesideRobot.RobotRefusesText })
                        foreach (ArmPowerReason reason in Enum.GetValues(typeof(ArmPowerReason)))
                            all.Add(reason == ArmPowerReason.None ? head : head + ": " + ArmPowerCodec.Describe(reason).ToUpperInvariant());
                    float smallest = float.PositiveInfinity;
                    foreach (string words in all)
                    {
                        Label.text = words;
                        Label.ForceMeshUpdate();
                        smallest = Mathf.Min(smallest, Label.fontSize);
                        if (Label.textInfo.lineCount > 2 || Label.isTextOverflowing) bad($"'{words}' does not fit its pill ({Label.textInfo.lineCount} lines, letter size {Label.fontSize:F3})");
                    }

                    Debug.Log($"{Tag} beside: {all.Count} texts tried, the smallest letter size {smallest:F3}");
                    Label.text = shown;
                    Label.ForceMeshUpdate();
                }

                /// <summary>The arms are shown or hidden as they were.</summary>
                public void End()
                {
                    Solid.gameObject.SetActive(_solidWas);
                    Faint.gameObject.SetActive(_faintWas);
                }
            }
        }
    }
}
