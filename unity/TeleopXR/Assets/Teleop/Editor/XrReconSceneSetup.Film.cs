using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Security.Cryptography;
using Teleop.Bridge;
using Teleop.Core.Time;
using Teleop.Core.Transport;
using Teleop.RobotArm.Operator;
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
    // operator's eye (just unity-film-recon-xr). Its input is robot/isaac/scan_film_input.py's.
    public static partial class XrReconSceneSetup
    {
        private const double FilmFrame = 0.02; // RobotHost sends the things 50 times a second; a session keeps the changes

        [Serializable]
        private sealed class FilmDocument
        {
            public double from, to;
            public FilmArm[] arm;
            public FilmThings[] frames;
            public FilmCorrection[] corrections;
            public FilmAdded[] added;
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

        private static void PlayFilm(ReconSceneBridge recon, Transform armBase, byte[] data, FilmDocument film, string dir, int fps)
        {
            const int Width = 1280, Height = 720;
            var clock = new ManualClock();
            TextAsset own = Resources.Load<TextAsset>(XrJetRoverWorldSetup.SceneResource);
            using var sha = SHA256.Create();
            var side = new JointPortSideChannels(new LoopbackTransport(JointDatagram.MaxBytes, 4), clock, new WorldState(XrJetRoverWorldSetup.LoadScene(), sha.ComputeHash(own.bytes)));
            var controls = new OperatorSideControls(side, clock, () => armBase, () => false) { ExtraShapes = new ScanExtraShapes() };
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

            // Only the scan, the arm and the simulation's label: the bench's controls and the cards stand before the table.
            Status(film.frames[0].things.Length / 8);
            Things(film.frames[0].things);
            side.Release(clock.NowTicks);
            controls.Update(clock.NowTicks);
            twin.Step(controls);
            TMP_Text label = panel.UpdateWorldLabel();
            JetRoverArmRig[] rigs = Object.FindObjectsByType<JetRoverArmRig>(FindObjectsInactive.Exclude, FindObjectsSortMode.None);
            TwinGripper[] grippers = Object.FindObjectsByType<TwinGripper>(FindObjectsInactive.Exclude, FindObjectsSortMode.None);
            Transform parts = ScanRenderers(recon)[0].transform.parent;
            var shown = new List<Transform>(rigs.Select(r => r.transform)) { parts };
            shown.AddRange(grippers.Select(g => g.transform));
            if (label != null) shown.Add(label.transform.parent);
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
            go.transform.SetPositionAndRotation(eye, Quaternion.LookRotation(middle - eye, Vector3.up));
            var msaa = new RenderTexture(Width, Height, 24, RenderTextureFormat.ARGB32, RenderTextureReadWrite.sRGB) { antiAliasing = 4 };
            var resolved = new RenderTexture(Width, Height, 0, RenderTextureFormat.ARGB32, RenderTextureReadWrite.sRGB);
            var picture = new Texture2D(Width, Height, TextureFormat.RGB24, false);
            cam.targetTexture = msaa;
            cam.Render(); // the first may still be compiling shader variants

            int frame = 0, arm = 0, correction = 0, pictures = 0;
            var watch = System.Diagnostics.Stopwatch.StartNew();
            // From second 0 on, so that the counts and the places are right where the pictures begin.
            for (long step = 1; pictures <= (film.to - film.from) * fps; step++)
            {
                double t = step * FilmFrame;
                clock.AdvanceTicks((long)(FilmFrame * clock.TicksPerSecond));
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

            Debug.Log($"{Tag} PASS: film of {pictures} pictures, {watch.Elapsed.TotalSeconds / pictures:F3} s each, {twin.Mode} at the end");
        }
    }
}
