using System;
using System.Collections.Generic;
using System.IO;
using System.Security.Cryptography;
using Teleop.Bridge;
using Teleop.RobotArm.Types;
using Teleop.RobotArm.Wire;
using Teleop.RobotArm.World;
using TMPro;
using UnityEngine;
using CoreVec = System.Numerics.Vector3;
using Object = UnityEngine.Object;

// C# 9: block-scoped namespace only, like the rest of unity/.
namespace Teleop.XR.Editor
{
    /// <summary>
    /// The preview's check of a new thing (docs/adr/0041 section 11): first an outline with "new?" over it, then the solid thing in
    /// its own colours. A small bright cube behind it says which of the two is seen through.
    /// </summary>
    public static partial class XrReconSceneSetup
    {
        private static readonly CoreVec NewMiddle = new CoreVec(0.325f, 0.15f, 0.025f), NewRedEnd = new CoreVec(0.325f, 0.20f, 0.025f), NewBlueEnd = new CoreVec(0.325f, 0.13f, 0.025f); // left of the arm

        private static void CheckNewThing(Camera cam, WorldFeed feed, string dir, List<string> wrong)
        {
            const int PerSecond = 50; // the feed's frames
            Vector3 eye = Views[0].From, middle = feed.World(NewMiddle);
            float boxes = Shader.GetGlobalFloat("_ReconProtectCount");
            Shader.SetGlobalFloat("_ReconProtectCount", 0f); // in front of a card everything of the scan is drawn faint; not what this is about
            Transform Word()
            {
                foreach (Transform t in Object.FindObjectsByType<Transform>(FindObjectsInactive.Exclude, FindObjectsSortMode.None))
                    if (t.name == "MaybeNewLabel") return t;
                return null;
            }

            GameObject marker = GameObject.CreatePrimitive(PrimitiveType.Cube);
            var bright = new Material(Shader.Find("Universal Render Pipeline/Unlit")) { color = Color.magenta };
            marker.GetComponent<Renderer>().sharedMaterial = bright;
            marker.transform.localScale = Vector3.one * 0.02f;
            marker.transform.position = middle + (middle - eye).normalized * 0.08f;
            int Marker(string png) => ShootWithout(cam, eye, middle, 34f, Path.Combine(dir, png), () => marker.SetActive(false), () => marker.SetActive(true));
            int free = Marker("check-new-marker-alone.png");
            if (free < 500) wrong.Add($"the marker behind the new thing changes only {free} pixels: something else hides it, so nothing is known of the new thing");
            if (Word() != null) wrong.Add("a thing is called perhaps new before one was");

            // Perhaps a known one that is missing: an outline.
            GameObject outline = feed.ShowNew(Convert.FromBase64String(NewOutlineFile), true, 255);
            Transform word = Word();
            if (outline == null || !outline.activeInHierarchy) wrong.Add("the outline of a new thing is not drawn");
            else
            {
                float off = (outline.GetComponent<Renderer>().bounds.center - middle).magnitude;
                if (off > 1e-3f) wrong.Add($"the outline is {off * 1000f:F0} mm from where its file has it");
                int through = Marker("check-new-outline.png");
                marker.SetActive(false);
                int seen = ShootWithout(cam, eye, middle, 34f, Path.Combine(dir, "14-new-outline.png"), () => outline.SetActive(false), () => outline.SetActive(true));
                Debug.Log($"{Tag} new?: the outline changes {seen} pixels; of the marker behind it {through} of {free} are seen");
                if (seen < 500) wrong.Add($"the outline of a new thing is hardly seen: {seen} pixels");
                if (through < free / 2) wrong.Add($"the outline hides what is behind it: {through} of {free} pixels are seen");
            }

            if (word == null) wrong.Add("no word over the outline of a new thing");
            else
            {
                TMP_Text text = word.GetComponentInChildren<TMP_Text>();
                text.ForceMeshUpdate();
                if (text.text != ScanWorldPoses.MaybeNewWord || text.textInfo.lineCount != 1 || text.isTextOverflowing) wrong.Add($"the word over the outline reads '{text.text}' on {text.textInfo.lineCount} lines");
                int read = ShootWithout(cam, eye, middle, 34f, Path.Combine(dir, "14-new-outline.png"), () => word.gameObject.SetActive(false), () => word.gameObject.SetActive(true));
                Debug.Log($"{Tag} new?: its word changes {read} pixels");
                if (read < 300) wrong.Add($"the word over the outline is hardly seen: {read} pixels");
            }

            feed.Point(eye, middle, false);
            feed.Point(eye, middle, true);
            if (feed.Held == WorldFeed.NewId) wrong.Add("the ray takes the outline of a new thing");
            feed.Point(eye, eye + Vector3.up, true); // let go over nothing
            feed.Point(eye, eye + Vector3.up, false);

            // Surely new: the solid thing, in the picture in which the outline goes.
            GameObject solid = feed.ShowNew(Convert.FromBase64String(NewColouredFile), false, 1);
            if (Word() != null) wrong.Add("the word is still there with the solid new thing");
            if (solid == null || !solid.activeInHierarchy) wrong.Add("the solid new thing is not drawn");
            else
            {
                marker.SetActive(true);
                int through = Marker("check-new-solid.png");
                marker.SetActive(false);
                int seen = ShootWithout(cam, eye, middle, 34f, Path.Combine(dir, "15-new-solid.png"), () => solid.SetActive(false), () => solid.SetActive(true));
                Color red = ColourAt(cam, feed.World(NewRedEnd)), blue = ColourAt(cam, feed.World(NewBlueEnd));
                Debug.Log($"{Tag} new thing: it changes {seen} pixels; of the marker behind it {through} of {free} are seen; its ends are {red} and {blue}");
                if (seen < 2000) wrong.Add($"the solid new thing is hardly seen: {seen} pixels");
                if (through > free / 50) wrong.Add($"the solid new thing is seen through: {through} of {free} pixels of what is behind it");
                if (red.r < 1.5f * red.b || red.r < 1.5f * red.g) wrong.Add($"the new thing's red end is drawn {red}");
                if (blue.b < 1.5f * blue.r || blue.b < 1.5f * blue.g) wrong.Add($"the new thing's blue end is drawn {blue}");
            }

            feed.EndNew(); // it was in the simulation, so it stays faint for a while, like every thing taken up
            for (int i = 0; i < (ScanTakenUp.ShownSeconds + 1) * PerSecond; i++) feed.Send();
            if (solid != null && solid.activeInHierarchy) wrong.Add($"the new thing is still drawn {ScanTakenUp.ShownSeconds + 1:F0} s after it was told to be gone");
            Shader.SetGlobalFloat("_ReconProtectCount", boxes);
            Object.DestroyImmediate(marker);
            Object.DestroyImmediate(bright);
        }

        /// <summary>The mean of 9 x 9 pixels where the camera, as it stands, sees <paramref name="point"/>.</summary>
        private static Color ColourAt(Camera cam, Vector3 point)
        {
            const int Width = 1600, Height = 1200;
            Texture2D image = LabCapture.Render(cam, Width, Height);
            Vector3 p = cam.transform.InverseTransformPoint(point);
            float scale = Height / 2f / (p.z * Mathf.Tan(cam.fieldOfView * Mathf.Deg2Rad / 2f));
            int x = Mathf.Clamp(Mathf.RoundToInt(Width / 2f + p.x * scale), 4, Width - 5), y = Mathf.Clamp(Mathf.RoundToInt(Height / 2f + p.y * scale), 4, Height - 5);
            Color sum = Color.clear;
            foreach (Color c in image.GetPixels(x - 4, y - 4, 9, 9)) sum += c;
            Object.DestroyImmediate(image);
            return sum / 81f;
        }

        private sealed partial class WorldFeed
        {
            public const byte NewId = ExtraPartsCodec.MinId + 1; // CheckAdded's is MinId

            /// <summary>What RobotHost and the app's fetch do: the list, the file, and for a thing in the simulation a frame that names it.</summary>
            public GameObject ShowNew(byte[] file, bool outline, byte revision)
            {
                using var sha = SHA256.Create();
                _added = new ExtraPart(NewId, revision, !outline, (uint)file.Length, sha.ComputeHash(file), outline);
                SendAdded(revision);
                ScanExtraShape shape = ScanExtraShapes.Decode(_added.Key, file);
                _controls.ExtraShapes ??= new ScanExtraShapes();
                _controls.ExtraShapes.Put(NewId, shape);
                CoreVec m = (shape.Part.BoundsMin + shape.Part.BoundsMax) / 2f;
                _new = outline ? (ObjectPose?)null : new ObjectPose(NewId, 0, m.X, m.Y, m.Z, 1f, 0f, 0f, 0f);
                Send();
                return Twin.AddedObject(NewId);
            }

            public void EndNew()
            {
                Span<byte> sha = stackalloc byte[ExtraPartsCodec.Sha256Bytes];
                _added.CopySha256To(sha);
                _added = new ExtraPart(NewId, 2, false, _added.Bytes, sha);
                _new = null;
                SendAdded(2);
                Send();
            }
        }

        // Both written by RobotHost's NewThingFile, for a box of 5 x 14 x 5 cm in the air over the table, under
        // the height at which outlines end (GhostCeiling): Rough, from points that are
        // red over its left half and blue over its right one, and Outline.
        private const string NewColouredFile =
            "VFNDTgEAAAD7BwAAAQAAAAAAAACgAAAAJgEAAAAAAAABAAAAAAAAAAEAAAAAAAAABQBuZXctMQkAYmFzZV9saW5rAAAFAG5ldy0xCQBuZXcgdGhpbmcAAAEAJAAAACQAAACamZk+Ctej" +
            "PQAAAAAzM7M+rkdhPs3MTD0AAAAA0AEAABAFAADgBgAAGwEAAAAAAAAAAAAAAAAAAAAAAAAAAHsicGh5c2ljcyI6eyJ2ZXJzaW9uIjoxfSwicGFydF9tZXRhIjp7Im5ldy0xIjp7InBo" +
            "eXNpY3MiOnsibW92YWJsZSI6dHJ1ZSwicGllY2VzIjpbeyJodWxsIjpbWzAuMDI1LC0wLjA3LC0wLjAyNV0sWy0wLjAyNSwtMC4wNywtMC4wMjVdLFstMC4wMjUsMC4wNywtMC4wMjVd" +
            "LFstMC4wMjUsLTAuMDcsMC4wMjVdLFswLjAyNSwtMC4wNywwLjAyNV0sWy0wLjAyNSwwLjA3LDAuMDI1XSxbMC4wMjUsMC4wNywwLjAyNV0sWzAuMDI1LDAuMDcsLTAuMDI1XV19XSwi" +
            "bWFzc19rZyI6MC4xMDUsImNvbSI6WzAsLTAsLTBdfX19fQAAAAAAAAAAAACamZk+CtejPQAAAACamZk+rkdhPgAAAAAzM7M+rkdhPgAAAACamZk+CtejPQAAAAAzM7M+rkdhPgAAAAAz" +
            "M7M+CtejPQAAAACamZk+CtejPc3MTD2amZk+CtejPQAAAAAzM7M+CtejPQAAAACamZk+CtejPc3MTD0zM7M+CtejPQAAAAAzM7M+CtejPc3MTD0zM7M+CtejPc3MTD0zM7M+CtejPQAA" +
            "AAAzM7M+rkdhPgAAAAAzM7M+CtejPc3MTD0zM7M+rkdhPgAAAAAzM7M+rkdhPs3MTD2amZk+CtejPQAAAACamZk+CtejPc3MTD2amZk+rkdhPs3MTD2amZk+CtejPQAAAACamZk+rkdh" +
            "Ps3MTD2amZk+rkdhPgAAAACamZk+rkdhPgAAAACamZk+rkdhPs3MTD0zM7M+rkdhPs3MTD2amZk+rkdhPgAAAAAzM7M+rkdhPs3MTD0zM7M+rkdhPgAAAACamZk+rkdhPs3MTD2amZk+" +
            "CtejPc3MTD0zM7M+CtejPc3MTD2amZk+rkdhPs3MTD0zM7M+CtejPc3MTD0zM7M+rkdhPs3MTD0AAAAAAAAAAAAAgL8AAAAAAAAAAAAAgL8AAAAAAAAAAAAAgL8AAAAAAAAAAAAAgL8A" +
            "AAAAAAAAAAAAgL8AAAAAAAAAAAAAgL8AAACAAACAvwAAAIAAAACAAACAvwAAAIAAAACAAACAvwAAAIAAAACAAACAvwAAAIAAAACAAACAvwAAAIAAAACAAACAvwAAAIAAAIA/AAAAgAAA" +
            "AIAAAIA/AAAAgAAAAIAAAIA/AAAAgAAAAIAAAIA/AAAAgAAAAIAAAIA/AAAAgAAAAIAAAIA/AAAAgAAAAIAAAIC/AAAAgAAAAIAAAIC/AAAAgAAAAIAAAIC/AAAAgAAAAIAAAIC/AAAA" +
            "gAAAAIAAAIC/AAAAgAAAAIAAAIC/AAAAgAAAAIAAAAAAAACAPwAAAAAAAAAAAACAPwAAAAAAAAAAAACAPwAAAAAAAAAAAACAPwAAAAAAAAAAAACAPwAAAAAAAAAAAACAPwAAAAAAAAAA" +
            "AAAAAAAAgD8AAAAAAAAAAAAAgD8AAAAAAAAAAAAAgD8AAAAAAAAAAAAAgD8AAAAAAAAAAAAAgD8AAAAAAAAAAAAAgD8AAAA8AAB+PwAAeD4AAH4/AAAAPAAAQj8AAIQ+AAB+PwAA/D4A" +
            "AH4/AACEPgAAQj8AAAI/AAB+PwAAPj8AAH4/AAACPwAAQj8AAEI/AAB+PwAAfj8AAH4/AABCPwAAQj8AAAA8AAA+PwAAeD4AAD4/AAAAPAAAAj8AAIQ+AAA+PwAA/D4AAD4/AACEPgAA" +
            "Aj8AAAI/AAA+PwAAPj8AAD4/AAACPwAAAj8AAEI/AAA+PwAAfj8AAD4/AABCPwAAAj8AAAA8AAD8PgAAeD4AAPw+AAAAPAAAhD4AAIQ+AAD8PgAA/D4AAPw+AACEPgAAhD4AAAI/AAD8" +
            "PgAAPj8AAPw+AAACPwAAhD4AAEI/AAD8PgAAfj8AAPw+AABCPwAAhD4AAAAAAQAAAAIAAAADAAAABAAAAAUAAAAGAAAABwAAAAgAAAAJAAAACgAAAAsAAAAMAAAADQAAAA4AAAAPAAAA" +
            "EAAAABEAAAASAAAAEwAAABQAAAAVAAAAFgAAABcAAAAYAAAAGQAAABoAAAAbAAAAHAAAAB0AAAAeAAAAHwAAACAAAAAhAAAAIgAAACMAAACJUE5HDQoaCgAAAA1JSERSAAAAQAAAAEAI" +
            "AgAAACUL5okAAADiSURBVHic7ZbBEcNACANdhN95p/96XEwasB0QSuCS1dzTo9EajmPbn8fpOR776XF97zpbKs0aADfpFwC4Tz8d4G360QCR9HMBgumHAsTTTwRIpQeACtBCXGKm0M+N" +
            "UZfRpwGu/D0AQsVc/gYAreVc/lUA+c64/EsAlUvv8tcBilPL5S8CBN1lgLi/AhB31wBS/umHbNoBgArQQt09QAW6f+GqFci+Ylff9wAIz/AgAG2PmAIgL0IjACqbXD9AcRVtBqjv0p0A" +
            "8fQTAVLpAaACtBCXmCn09TGKEEIIIYQQ+lu9AF/G3YVeeRsHAAAAAElFTkSuQmCC";

        private const string NewOutlineFile =
            "VFNDTgEAAAAoBwAAAQAAAAAAAACgAAAAJgEAAAAAAAABAAAAAAAAAAEAAAAAAAAABQBuZXctMQkAYmFzZV9saW5rAAAFAG5ldy0xCQBuZXcgdGhpbmcBAAEAJAAAACQAAACamZk+Ctej" +
            "PQAAAAAzM7M+rkdhPs3MTD0AAIA/0AEAABAFAADgBgAASAAAAAAAAAAAAAAAAAAAAAAAAAAAAHsicGh5c2ljcyI6eyJ2ZXJzaW9uIjoxfSwicGFydF9tZXRhIjp7Im5ldy0xIjp7InBo" +
            "eXNpY3MiOnsibW92YWJsZSI6dHJ1ZSwicGllY2VzIjpbeyJodWxsIjpbWzAuMDI1LC0wLjA3LC0wLjAyNV0sWy0wLjAyNSwtMC4wNywtMC4wMjVdLFstMC4wMjUsMC4wNywtMC4wMjVd" +
            "LFstMC4wMjUsLTAuMDcsMC4wMjVdLFswLjAyNSwtMC4wNywwLjAyNV0sWy0wLjAyNSwwLjA3LDAuMDI1XSxbMC4wMjUsMC4wNywwLjAyNV0sWzAuMDI1LDAuMDcsLTAuMDI1XV19XSwi" +
            "bWFzc19rZyI6MC4xMDUsImNvbSI6WzAsLTAsLTBdfX19fQAAAAAAAAAAAACamZk+CtejPQAAAACamZk+rkdhPgAAAAAzM7M+rkdhPgAAAACamZk+CtejPQAAAAAzM7M+rkdhPgAAAAAz" +
            "M7M+CtejPQAAAACamZk+CtejPc3MTD2amZk+CtejPQAAAAAzM7M+CtejPQAAAACamZk+CtejPc3MTD0zM7M+CtejPQAAAAAzM7M+CtejPc3MTD0zM7M+CtejPc3MTD0zM7M+CtejPQAA" +
            "AAAzM7M+rkdhPgAAAAAzM7M+CtejPc3MTD0zM7M+rkdhPgAAAAAzM7M+rkdhPs3MTD2amZk+CtejPQAAAACamZk+CtejPc3MTD2amZk+rkdhPs3MTD2amZk+CtejPQAAAACamZk+rkdh" +
            "Ps3MTD2amZk+rkdhPgAAAACamZk+rkdhPgAAAACamZk+rkdhPs3MTD0zM7M+rkdhPs3MTD2amZk+rkdhPgAAAAAzM7M+rkdhPs3MTD0zM7M+rkdhPgAAAACamZk+rkdhPs3MTD2amZk+" +
            "CtejPc3MTD0zM7M+CtejPc3MTD2amZk+rkdhPs3MTD0zM7M+CtejPc3MTD0zM7M+rkdhPs3MTD0AAAAAAAAAAAAAgL8AAAAAAAAAAAAAgL8AAAAAAAAAAAAAgL8AAAAAAAAAAAAAgL8A" +
            "AAAAAAAAAAAAgL8AAAAAAAAAAAAAgL8AAACAAACAvwAAAIAAAACAAACAvwAAAIAAAACAAACAvwAAAIAAAACAAACAvwAAAIAAAACAAACAvwAAAIAAAACAAACAvwAAAIAAAIA/AAAAgAAA" +
            "AIAAAIA/AAAAgAAAAIAAAIA/AAAAgAAAAIAAAIA/AAAAgAAAAIAAAIA/AAAAgAAAAIAAAIA/AAAAgAAAAIAAAIC/AAAAgAAAAIAAAIC/AAAAgAAAAIAAAIC/AAAAgAAAAIAAAIC/AAAA" +
            "gAAAAIAAAIC/AAAAgAAAAIAAAIC/AAAAgAAAAIAAAAAAAACAPwAAAAAAAAAAAACAPwAAAAAAAAAAAACAPwAAAAAAAAAAAACAPwAAAAAAAAAAAACAPwAAAAAAAAAAAACAPwAAAAAAAAAA" +
            "AAAAAAAAgD8AAAAAAAAAAAAAgD8AAAAAAAAAAAAAgD8AAAAAAAAAAAAAgD8AAAAAAAAAAAAAgD8AAAAAAAAAAAAAgD8AAAA/AAAAPwAAAD8AAAA/AAAAPwAAAD8AAAA/AAAAPwAAAD8A" +
            "AAA/AAAAPwAAAD8AAAA/AAAAPwAAAD8AAAA/AAAAPwAAAD8AAAA/AAAAPwAAAD8AAAA/AAAAPwAAAD8AAAA/AAAAPwAAAD8AAAA/AAAAPwAAAD8AAAA/AAAAPwAAAD8AAAA/AAAAPwAA" +
            "AD8AAAA/AAAAPwAAAD8AAAA/AAAAPwAAAD8AAAA/AAAAPwAAAD8AAAA/AAAAPwAAAD8AAAA/AAAAPwAAAD8AAAA/AAAAPwAAAD8AAAA/AAAAPwAAAD8AAAA/AAAAPwAAAD8AAAA/AAAA" +
            "PwAAAD8AAAA/AAAAPwAAAD8AAAA/AAAAPwAAAD8AAAA/AAAAPwAAAD8AAAAAAQAAAAIAAAADAAAABAAAAAUAAAAGAAAABwAAAAgAAAAJAAAACgAAAAsAAAAMAAAADQAAAA4AAAAPAAAA" +
            "EAAAABEAAAASAAAAEwAAABQAAAAVAAAAFgAAABcAAAAYAAAAGQAAABoAAAAbAAAAHAAAAB0AAAAeAAAAHwAAACAAAAAhAAAAIgAAACMAAACJUE5HDQoaCgAAAA1JSERSAAAABAAAAAQI" +
            "AgAAACaTCSkAAAAPSURBVHjaY5iGBBiI4wAA25IcIc5zHToAAAAASUVORK5CYII=";
    }
}
