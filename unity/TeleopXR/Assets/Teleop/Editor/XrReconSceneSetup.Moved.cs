using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using Teleop.Bridge;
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
    /// docs/adr/0041): puts named parts where a simulation has them, draws the operator's view of it, and checks that the
    /// shader treats a moved part as one. The preview sets the poses itself; the app's own code for that is not used here.
    /// </summary>
    public static partial class XrReconSceneSetup
    {
        /// <summary>The shader's per-part switch: 0 stands as scanned, 1 moved by the simulation.</summary>
        public const string PartMovedProperty = "_PartMoved";

        /// <summary>The file: poses in <c>base_link</c> (ROS axes, metres), of each part's bounding-box middle.</summary>
        [Serializable]
        private sealed class MovedDocument
        {
            public string label;   // drawn over the pictures by the preview; empty for none
            public float[] arm;    // yaw, shoulder, elbow, wrist, roll (rad), gripper (0 open, 1 closed); absent: as the scene has it
            public MovedPart[] parts;
        }

        [Serializable]
        private sealed class MovedPart
        {
            public string name;
            public float[] position; // x y z
            public float[] rotation; // w x y z
        }

        /// <summary>Renders and checks; returns what is wrong (empty: all right).</summary>
        private static List<string> RenderMoved(ReconSceneBridge recon, Transform armBase, string file, string dir)
        {
            MovedDocument doc = JsonUtility.FromJson<MovedDocument>(File.ReadAllText(file));
            if (doc?.parts == null || doc.parts.Length == 0) throw new InvalidDataException($"{file} names no parts to move");
            List<Renderer> all = ScanRenderers(recon);
            var moved = new List<Renderer>();
            foreach (MovedPart part in doc.parts)
            {
                Renderer[] named = all.Where(r => r.gameObject.name == part.name).ToArray();
                if (named.Length != 1) throw new InvalidDataException($"{named.Length} parts named '{part.name}' in the scan, expected one of: {string.Join(", ", all.Select(r => r.gameObject.name))}");
                if (part.position?.Length != 3 || part.rotation?.Length != 4) throw new InvalidDataException($"{file}: '{part.name}' needs position [x, y, z] and rotation [w, x, y, z]");
                Transform t = named[0].transform;
                Vector3 middle = named[0].GetComponent<MeshFilter>().sharedMesh.bounds.center;
                Quaternion turn = CoordConversion.ToUnity(new CoreQuat(part.rotation[1], part.rotation[2], part.rotation[3], part.rotation[0])).normalized;
                Vector3 place = CoordConversion.ToUnity(new CoreVec(part.position[0], part.position[1], part.position[2]));
                t.localRotation = turn;
                t.localPosition = place - turn * middle;
                named[0].sharedMaterial.SetFloat(PartMovedProperty, 1f);
                moved.Add(named[0]);
                Debug.Log($"{Tag} moved '{part.name}' by {(place - middle).magnitude * 1000f:F0} mm, turned {Quaternion.Angle(Quaternion.identity, turn):F0} deg");
            }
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
            GameObject label = string.IsNullOrEmpty(doc.label) ? null : StandInLabel(go.transform, doc.label);
            Vector3 a = armBase.position;
            void Shot(string name, Vector3 from, Vector3 to, float fov)
            {
                go.transform.SetPositionAndRotation(from, Quaternion.LookRotation(to - from, Vector3.up));
                cam.fieldOfView = fov;
                // The same size and place in the picture whatever the field of view.
                float wide = Mathf.Tan(fov * Mathf.Deg2Rad / 2f) / Mathf.Tan(38f * Mathf.Deg2Rad);
                if (label != null) label.transform.localScale = new Vector3(wide, wide, 1f);
                Save(LabCapture.Render(cam, 1600, 1200), Path.Combine(dir, name + ".png"));
            }
            Shot("01-operator", Views[0].From, Views[0].To, Views[0].Fov);
            Vector3 centre = moved.Aggregate(Vector3.zero, (sum, r) => sum + r.bounds.center) / moved.Count;
            Shot("02-moved-parts", Views[0].From, centre, 34f);
            Shot("03-table", a + new Vector3(-0.35f, 0.32f, -0.30f), a + new Vector3(0.05f, -0.18f, 0.35f), 60f);
            Shot("04-overview", a + new Vector3(0.9f, 1.5f, -1.4f), a + new Vector3(0f, -0.2f, 0.2f), 70f);

            // Out of the bench volume, which cuts what stands as scanned: the first moved part 10 cm over the volume's top.
            Transform first = moved[0].transform;
            Vector3 home = first.position;
            float top = new SerializedObject(recon).FindProperty("clipMax").vector3Value.y;
            first.position += Vector3.up * (top + 0.10f - moved[0].bounds.min.y);
            Vector3 high = moved[0].bounds.center;
            Shot("05-above-the-bench-volume", high + new Vector3(-0.25f, 0.15f, -0.65f), high + new Vector3(0f, -0.1f, 0f), 50f);
            first.position = home;
            if (label != null) Object.DestroyImmediate(label);

            var wrong = new List<string>();
            foreach (Renderer r in moved) CheckMovedPart(cam, r, dir, wrong);
            recon.UpdateKeepOut(); // the checks set the shader's globals
            Object.DestroyImmediate(go);
            return wrong;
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

        /// <summary>The label's words at the top of the picture, fixed to the camera: a stand-in, not the app's own label.</summary>
        private static GameObject StandInLabel(Transform camera, string text)
        {
            var root = new GameObject("StandInLabel");
            root.transform.SetParent(camera, false);
            var backing = GameObject.CreatePrimitive(PrimitiveType.Quad);
            Object.DestroyImmediate(backing.GetComponent<Collider>());
            backing.transform.SetParent(root.transform, false);
            backing.transform.localPosition = new Vector3(0f, 0.099f, 0.1505f);
            backing.transform.localScale = new Vector3(0.095f, 0.017f, 1f);
            var dark = new Material(Shader.Find("Universal Render Pipeline/Unlit"));
            dark.SetColor("_BaseColor", new Color(0.035f, 0.028f, 0.055f));
            backing.GetComponent<MeshRenderer>().sharedMaterial = dark;
            TextMeshPro words = LabParts.Label("Text", root.transform, new Vector3(0f, 0.099f, 0.15f), Quaternion.identity, text, 0.12f,
                new Color(1f, 0.75f, 0.2f), new Vector2(0.095f, 0.017f), TextAlignmentOptions.Center, FontStyles.Bold);
            words.ForceMeshUpdate();
            return root;
        }

        private static void Save(Texture2D image, string png)
        {
            File.WriteAllBytes(png, image.EncodeToPNG());
            Object.DestroyImmediate(image);
            Debug.Log($"{Tag} preview {png}");
        }
    }
}
