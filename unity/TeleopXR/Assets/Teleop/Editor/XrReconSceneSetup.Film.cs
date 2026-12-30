using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Security.Cryptography;
using Teleop.Bridge;
using Teleop.Core.Time;
using Teleop.Core.Transport;
using Teleop.RobotArm.Operator;
using Teleop.RobotArm.Types;
using Teleop.RobotArm.Wire;
using Teleop.RobotArm.World;
using TMPro;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using Object = UnityEngine.Object;

namespace Teleop.XR.Editor
{
    // A recorded session of the scan as a simulation, played through the app's own classes and drawn picture by picture from the
    // operator's eye (just unity-film-recon-xr). Its input is robot/isaac/scan_film_input.py's. A session that kept what RobotHost sent
    // the headset is played from those very datagrams, each at the second it came; only for an older one are the messages built again here.
    public static partial class XrReconSceneSetup
    {
        private const float FilmLookUp = -4f; // the operator's eye looks this much higher, degrees, so that the labels are whole in the picture
        private const double FilmFrame = 0.02; // RobotHost sends the things 50 times a second; a session keeps the changes

        [Serializable]
        private sealed class FilmDocument
        {
            public double from, to;
            public FilmArm[] arm;
            public FilmThings[] frames;
            public FilmCorrection[] corrections;
            public FilmAdded[] added;
            public FilmDatagram[] received;
            public FilmMotion[] motion;
        }

        [Serializable] private sealed class FilmDatagram { public double t; public string data; }
        [Serializable] private sealed class FilmMotion { public double t; public bool on; }

        /// <summary>A line of labels.jsonl beside the pictures: what the app's own labels say in a picture, and where they are in it.</summary>
        [Serializable]
        private sealed class FilmLabels
        {
            public int picture, last_look_colour, taken_up;
            public double second;
            public string simulation, last_look;
            public List<string> names = new List<string>();
            public List<float> boxes = new List<float>(); // left, top, right, bottom of each, in pixels
            public List<int> grey = new List<int>(); // whose real place isn't known now, by the panel's own rule
        }

        [Serializable] private sealed class FilmArm { public double t; public float[] q; } // yaw, shoulder, elbow, wrist, roll, gripper
        [Serializable] private sealed class FilmThings { public double t; public float[] things; } // id x y z w x y z, one after another
        [Serializable] private sealed class FilmCorrection { public double t; public int id, kind; }
        [Serializable] private sealed class FilmAdded { public int id; public string file; }

        /// <summary>-teleopReconFile scan, -teleopFilmFile session, -teleopPreviewDir pictures, -teleopFilmFps pictures a second.</summary>
        public static void Film()
        {
            try
            {
                byte[] data = File.ReadAllBytes(Arg("-teleopReconFile") ?? throw new ArgumentException("-teleopReconFile <scan file> is required"));
                FilmDocument film = JsonUtility.FromJson<FilmDocument>(File.ReadAllText(Arg("-teleopFilmFile") ?? throw new ArgumentException("-teleopFilmFile <session> is required")));
                string dir = Arg("-teleopPreviewDir") ?? throw new ArgumentException("-teleopPreviewDir <dir> is required");
                int fps = int.Parse(Arg("-teleopFilmFps") ?? "15");
                Directory.CreateDirectory(dir);
                EditorSceneManager.OpenScene(XrLabSceneBuilder.ScenePath, OpenSceneMode.Single);
                var recon = Object.FindAnyObjectByType<ReconSceneBridge>(FindObjectsInactive.Include);
                Transform armBase = XrJetRoverWorldSetup.ArmBase(Object.FindAnyObjectByType<JetRoverOperatorBridge>(FindObjectsInactive.Include));
                HideWorldTwin();
                recon.LoadNow(data);
                recon.Visible = true;
                if (recon.Scan.Frame != "base_link") throw new InvalidDataException($"the scan is in '{recon.Scan.Frame}'; the headset places it at base_link");
                PlayFilm(recon, armBase, data, film, dir, fps);
                EditorApplication.Exit(0);
            }
            catch (Exception e)
            {
                Debug.LogError($"{Tag} FAILED: {e}");
                EditorApplication.Exit(1);
            }
        }

        private static readonly string[] FilmLabelNames = { "SimulationLabel", "LastLookLabel", "TakenUpLabel" };

        /// <summary>The label's box in the picture, from the corners of all it draws.</summary>
        private static void LabelBox(Camera cam, Transform label, FilmLabels line)
        {
            float left = float.MaxValue, top = float.MaxValue, right = float.MinValue, bottom = float.MinValue;
            foreach (Renderer r in label.GetComponentsInChildren<Renderer>())
            {
                Bounds b = r.localBounds;
                for (int i = 0; i < 8; i++)
                {
                    Vector3 corner = b.center + Vector3.Scale(b.extents, new Vector3((i & 1) * 2 - 1, (i & 2) - 1, (i & 4) / 2 - 1));
                    Vector3 at = cam.WorldToScreenPoint(r.transform.TransformPoint(corner));
                    (left, right) = (Mathf.Min(left, at.x), Mathf.Max(right, at.x));
                    (top, bottom) = (Mathf.Min(top, cam.pixelHeight - at.y), Mathf.Max(bottom, cam.pixelHeight - at.y));
                }
            }

            line.names.Add(label.name);
            line.boxes.AddRange(new[] { left, top, right, bottom });
        }

        private static void PlayFilm(ReconSceneBridge recon, Transform armBase, byte[] data, FilmDocument film, string dir, int fps)
        {
            const int Width = 1280, Height = 720;
            var clock = new ManualClock();
            bool asSent = film.received != null && film.received.Length > 0, motionOn = false;
            TextAsset own = Resources.Load<TextAsset>(XrJetRoverWorldSetup.SceneResource);
            using var sha = SHA256.Create();
            var side = new JointPortSideChannels(new LoopbackTransport(JointDatagram.MaxBytes, 4), clock, new WorldState(XrJetRoverWorldSetup.LoadScene(), sha.ComputeHash(own.bytes)));
            var controls = new OperatorSideControls(side, clock, () => armBase, () => motionOn) { ExtraShapes = new ScanExtraShapes() };
            ReconScenePanel panel = Panel();
            ScanWorldTwin twin = panel.MakeWorldParts();
            byte[] scanSha = sha.ComputeHash(data), datagram = new byte[JointDatagram.MaxBytes];
            uint snapshot = 0;
            void Receive(int n)
            {
                if (!side.TryHandle(datagram.AsSpan(0, n), clock.NowTicks, 0)) throw new InvalidOperationException("the joint port did not take a datagram");
            }

            void Status(int things)
            {
                if (!WorldCodec.TryEncodeStatus(new WorldStatus(WorldStatus.FlagRunning | WorldStatus.FlagPhysics, (byte)things, 0, 0, 0, 0, 0), scanSha, clock.NowTicks, datagram, out int n))
                    throw new InvalidOperationException("the world status could not be encoded");
                Receive(n);
            }

            void Things(float[] v)
            {
                var poses = new ObjectPose[v.Length / 8];
                for (int i = 0; i < poses.Length; i++)
                    poses[i] = new ObjectPose((byte)v[8 * i], 0, v[8 * i + 1], v[8 * i + 2], v[8 * i + 3], v[8 * i + 4], v[8 * i + 5], v[8 * i + 6], v[8 * i + 7]);
                int most = WorldCodec.MaxObjectsPerFrame, messages = (poses.Length + most - 1) / most;
                snapshot++;
                for (int i = 0; i < messages; i++)
                {
                    if (!WorldCodec.TryEncodeFrame(snapshot, clock.NowTicks, (byte)i, (byte)messages, poses.AsSpan(i * most, Math.Min(most, poses.Length - i * most)), datagram, out int n))
                        throw new InvalidOperationException("a world frame could not be encoded");
                    Receive(n);
                }
            }

            // The counts of the corrections, per thing, as RobotHost sends them (0x94); the added things' list (0x97).
            var counts = new SortedDictionary<int, (byte Counter, byte Kind)>();
            foreach (FilmCorrection c in film.corrections) counts[c.id] = (0, 0);
            void Corrections()
            {
                WorldCorrection[] all = counts.Select(c => new WorldCorrection((byte)c.Key, c.Value.Counter, c.Value.Kind, 0)).ToArray();
                for (int i = 0; i < all.Length; i += WorldCorrectionCodec.MaxThings)
                {
                    if (!WorldCorrectionCodec.TryEncode(snapshot + 1, all.AsSpan(i, Math.Min(WorldCorrectionCodec.MaxThings, all.Length - i)), datagram, out int n))
                        throw new InvalidOperationException("the corrections could not be encoded");
                    Receive(n);
                }
            }

            void Added(int id)
            {
                FilmAdded one = film.added.LastOrDefault(a => a.id == id) ?? throw new InvalidDataException($"the thing {id} is added and its file is not in the session");
                byte[] file = Convert.FromBase64String(one.file);
                var part = new ExtraPart[] { new ExtraPart((byte)id, 1, true, (uint)file.Length, sha.ComputeHash(file)) };
                if (!ExtraPartsCodec.TryEncode((uint)id, part, datagram, out int n)) throw new InvalidOperationException("the list of added things could not be encoded");
                Receive(n);
                controls.ExtraShapes.Put((byte)id, ScanExtraShapes.Decode(part[0].Key, file));
            }

            // As the app takes them: every datagram that has come by now, the switch of the arm's motion, and a new thing's file as soon as
            // RobotHost has named it (the app fetches it over the scan port, which takes a moment more).
            int came = 0, switched = 0;
            var files = new Dictionary<ulong, byte[]>(); // by the name RobotHost gives a file on the scan port
            foreach (FilmAdded one in film.added)
            {
                byte[] file = Convert.FromBase64String(one.file);
                files[System.Buffers.Binary.BinaryPrimitives.ReadUInt64LittleEndian(sha.ComputeHash(file))] = file;
            }

            void AsSent(double t)
            {
                while (switched < film.motion.Length && film.motion[switched].t <= t) motionOn = film.motion[switched++].on;
                for (; came < film.received.Length && film.received[came].t <= t; came++)
                {
                    byte[] sent = Convert.FromBase64String(film.received[came].data);
                    side.TryHandle(sent, (long)(film.received[came].t * clock.TicksPerSecond), 0);
                    if (sent[0] != ExtraPartsCodec.Tag) continue;
                    var told = new ExtraPart[ExtraPartsCodec.MaxParts];
                    if (!ExtraPartsCodec.TryDecode(sent, out _, told, out int n)) throw new InvalidDataException("RobotHost's list of added things cannot be read");
                    foreach (ExtraPart one in told.Take(n))
                    {
                        if (!one.Present || controls.ExtraShapes[one.Id]?.Key == one.Key) continue;
                        if (!files.TryGetValue(one.Key, out byte[] file)) throw new InvalidDataException($"the file RobotHost names for the thing {one.Id} is not in the session");
                        controls.ExtraShapes.Put(one.Id, ScanExtraShapes.Decode(one.Key, file));
                        Debug.Log($"{Tag} film: {t:F2} s, the thing {one.Id} is drawn from its file, {file.Length} bytes");
                    }
                }
            }

            // Only the scan, the arm and the simulation's labels: the bench's controls and the cards stand before the table.
            long begun = 0;
            if (asSent)
            {
                controls.ReachProfile = RobotArmProfile.JetRoverMeasuredDefault;
                begun = (long)Math.Ceiling(film.from / FilmFrame);
                clock.AdvanceTicks((long)(begun * FilmFrame * clock.TicksPerSecond));
                AsSent(begun * FilmFrame);
            }
            else
            {
                Status(film.frames[0].things.Length / 8);
                Things(film.frames[0].things);
            }

            side.Release(clock.NowTicks);
            controls.Update(clock.NowTicks);
            twin.Step(controls);
            // The app works out what the arm can reach on another thread, and shows it when it is done; here the first picture waits for it.
            for (int i = 0; asSent && i < 600 && twin.Mode == ScanWorldMode.Running && twin.ReachMarks == null; i++)
            {
                System.Threading.Thread.Sleep(50);
                twin.Step(controls);
            }

            TMP_Text label = panel.UpdateWorldLabel();
            if (asSent && twin.Mode == ScanWorldMode.None) throw new InvalidDataException("RobotHost's messages do not name this scan as the simulation's world");
            Transform[] labels = Object.FindObjectsByType<Transform>(FindObjectsInactive.Include, FindObjectsSortMode.None).Where(t => FilmLabelNames.Contains(t.name)).ToArray();
            JetRoverArmRig[] rigs = Object.FindObjectsByType<JetRoverArmRig>(FindObjectsInactive.Exclude, FindObjectsSortMode.None);
            TwinGripper[] grippers = Object.FindObjectsByType<TwinGripper>(FindObjectsInactive.Exclude, FindObjectsSortMode.None);
            Transform parts = ScanRenderers(recon)[0].transform.parent;
            var shown = new List<Transform>(rigs.Select(r => r.transform)) { parts };
            shown.AddRange(grippers.Select(g => g.transform));
            shown.AddRange(labels);
            var hidden = new List<string>();
            foreach (Renderer r in Object.FindObjectsByType<Renderer>(FindObjectsInactive.Exclude, FindObjectsSortMode.None))
            {
                if (shown.Any(t => r.transform.IsChildOf(t))) continue;
                r.enabled = false;
                hidden.Add(r.name);
            }

            foreach (Canvas c in Object.FindObjectsByType<Canvas>(FindObjectsInactive.Exclude, FindObjectsSortMode.None)) c.enabled = false;
            Debug.Log($"{Tag} film: {rigs.Length} arm rigs, {hidden.Count} renderers left out");
            recon.UpdateKeepOut();

            var go = new GameObject("ReconFilmCamera");
            var cam = go.AddComponent<Camera>();
            cam.nearClipPlane = 0.02f;
            cam.farClipPlane = 50f;
            cam.fieldOfView = 46f;
            Vector3 eye = Views[0].From, middle = armBase.position + new Vector3(0f, -0.10f, 0.36f);
            go.transform.SetPositionAndRotation(eye, Quaternion.LookRotation(middle - eye, Vector3.up) * Quaternion.Euler(FilmLookUp, 0f, 0f));
            var msaa = new RenderTexture(Width, Height, 24, RenderTextureFormat.ARGB32, RenderTextureReadWrite.sRGB) { antiAliasing = 4 };
            var resolved = new RenderTexture(Width, Height, 0, RenderTextureFormat.ARGB32, RenderTextureReadWrite.sRGB);
            var picture = new Texture2D(Width, Height, TextureFormat.RGB24, false);
            cam.targetTexture = msaa;
            cam.Render(); // the first may still be compiling shader variants

            int frame = 0, arm = 0, correction = 0, pictures = 0;
            var watch = System.Diagnostics.Stopwatch.StartNew();
            // From second 0 on, so that the counts and the places are right where the pictures begin.
            using var said = new StreamWriter(Path.Combine(dir, "labels.jsonl"));
            void Rebuilt(long step, double t)
            {
                while (frame + 1 < film.frames.Length && film.frames[frame + 1].t <= t) frame++;
                bool changed = step == 1;
                while (correction < film.corrections.Length && film.corrections[correction].t <= film.frames[frame].t)
                {
                    FilmCorrection c = film.corrections[correction++];
                    counts[c.id] = ((byte)(counts[c.id].Counter + 1), (byte)c.kind);
                    if (c.kind == 3) Added(c.id);
                    changed = true;
                    Debug.Log($"{Tag} film: {t:F2} s, thing {c.id} corrected (kind {c.kind})");
                }

                if (step == 1) foreach (int id in counts.Keys.ToArray()) if (counts[id].Counter != 0) throw new InvalidDataException("a correction before the first frame");
                if (changed && counts.Count > 0) Corrections();
                if (step % 50 == 0) Status(film.frames[frame].things.Length / 8);
                Things(film.frames[frame].things);
            }

            for (long step = begun + 1; pictures <= (film.to - film.from) * fps; step++)
            {
                double t = step * FilmFrame;
                clock.AdvanceTicks((long)(FilmFrame * clock.TicksPerSecond));
                if (asSent) AsSent(t);
                else Rebuilt(step, t);
                side.Release(clock.NowTicks);
                controls.Update(clock.NowTicks);
                twin.Step(controls);
                if (t < film.from + (double)pictures / fps - 1e-6) continue;

                while (arm + 1 < film.arm.Length && film.arm[arm + 1].t <= t) arm++;
                float[] q = film.arm[arm].q;
                foreach (JetRoverArmRig rig in rigs) rig.ApplyAngles(q[0], q[1], q[2], q[3], false);
                foreach (TwinGripper gripper in grippers) gripper.Show(q[5], q[4]);
                label = panel.UpdateWorldLabel();
                if (label != null) label.ForceMeshUpdate();
                TMP_Text look = panel.UpdateLastLook(); // the panel's own words in every picture, as its Update does
                if (look != null) look.ForceMeshUpdate();
                panel.UpdateTakenUp(eye);
                var line = new FilmLabels { picture = pictures, second = t, simulation = twin.LabelText, last_look = twin.LastLookText, last_look_colour = twin.LastLookColourIndex, taken_up = twin.FaintCount };
                foreach (Transform one in labels) if (one.gameObject.activeInHierarchy) LabelBox(cam, one, line);
                for (int id = 1; id < 256; id++) if (side.LastLook.IsGrey((byte)id)) line.grey.Add(id);
                said.WriteLine(JsonUtility.ToJson(line));
                // The yellow pulse runs on the editor's own clock: wait for the film's phase, or it flickers.
                if (parts.GetComponentsInChildren<Renderer>().Any(r => r.sharedMaterial != null && r.sharedMaterial.HasProperty("_Highlight") && r.sharedMaterial.GetFloat("_Highlight") > 0f))
                    while (((Time.realtimeSinceStartupAsDouble - t) % 1.0 + 1.0) % 1.0 > 0.02) System.Threading.Thread.Sleep(1);
                cam.Render();
                Graphics.Blit(msaa, resolved);
                RenderTexture.active = resolved;
                picture.ReadPixels(new Rect(0, 0, Width, Height), 0, 0, false);
                RenderTexture.active = null;
                File.WriteAllBytes(Path.Combine(dir, $"{pictures:D5}.jpg"), picture.EncodeToJPG(92));
                pictures++;
            }

            if (asSent) Debug.Log($"{Tag} film: {came} of RobotHost's {film.received.Length} datagrams played as sent");
            Debug.Log($"{Tag} PASS: film of {pictures} pictures, {watch.Elapsed.TotalSeconds / pictures:F3} s each, {twin.Mode} at the end");
        }
    }
}
