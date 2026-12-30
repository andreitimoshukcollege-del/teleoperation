using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using Teleop.RobotArm.Wire;
using Teleop.RobotArm.World;
using TMPro;
using UnityEngine;
using Object = UnityEngine.Object;

// C# 9: block-scoped namespace only, like the rest of unity/.
namespace Teleop.XR.Editor
{
    /// <summary>
    /// The <c>moved</c> preview's check of what the live scan knows of the real table (docs/adr/0041 section 12): the label with the age
    /// of the last look, and the grey of a thing whose real place isn't known. The messages are encoded as RobotHost sends them.
    /// </summary>
    public static partial class XrReconSceneSetup
    {
        private static void CheckLastLook(Camera cam, WorldFeed feed, string dir, List<string> wrong)
        {
            const string Age = "LAST LOOK AT THE REAL TABLE ";
            Color white = Color.white, amber = new Color(1f, 0.75f, 0.25f), red = new Color(1f, 0.31f, 0.31f);
            Renderer part = feed.Moved.FirstOrDefault(r => r.gameObject.name == "teal_box") ?? feed.Moved[0];
            string name = part.gameObject.name;
            if (Object.FindObjectsByType<Transform>(FindObjectsInactive.Exclude, FindObjectsSortMode.None).Any(t => t.name == "LastLookLabel"))
                wrong.Add("the last look's label is drawn without a live scan");

            // The words and colours; each stage stands 0.6 s, so an age is up to that much older than sent.
            var stages = new (LiveScanStage Stage, uint AgeMs, string Words, Color Colour, string Png)[]
            {
                (LiveScanStage.Starting, 0, LastLookNotice.StartingText, white, "16-last-look-1-starting"),
                (LiveScanStage.Looking, 300, Age, white, "16-last-look-2-white"),
                (LiveScanStage.Looking, 3000, Age, amber, "16-last-look-3-amber"),
                (LiveScanStage.Looking, 8000, Age, red, "16-last-look-4-red"),
                (LiveScanStage.Stopped, 9000, LastLookNotice.StoppedText, red, "16-last-look-5-stopped"),
            };
            TMP_Text label = null;
            foreach (var stage in stages)
            {
                label = feed.LastLook(stage.Stage, stage.AgeMs, part, true, false);
                if (label == null || !label.isActiveAndEnabled)
                {
                    wrong.Add($"the last look's label is not drawn ({stage.Png})");
                    continue;
                }

                if (!label.text.StartsWith(stage.Words, StringComparison.Ordinal)) wrong.Add($"the last look's label reads '{label.text}', expected '{stage.Words}'");
                if (((Vector4)(label.color - stage.Colour)).magnitude > 0.01f) wrong.Add($"'{label.text}' has the colour {label.color}, expected {stage.Colour}");
                CheckLabel(cam, label, dir, stage.Png, wrong);
            }

            if (label == null) return;
            GameObject mine = label.transform.parent.gameObject;

            // SIMULATION: as many of its pixels are seen with this label as without.
            GameObject simulation = feed.Label.transform.parent.gameObject;
            Vector3 eye = Views[0].From, at = simulation.transform.position;
            int Seen() => ShootWithout(cam, eye, at, CloseupFov, Path.Combine(dir, "16-last-look-6-both.png"), () => simulation.SetActive(false), () => simulation.SetActive(true));
            mine.SetActive(false);
            int alone = Seen();
            mine.SetActive(true);
            int both = Seen();
            Debug.Log($"{Tag} last look: SIMULATION changes {alone} pixels alone and {both} under the last look's label");
            if (alone < 1000 || both < alone * 0.99f) wrong.Add($"the last look's label covers SIMULATION: {both} of {alone} pixels are left");

            CheckGrey(cam, feed, part, name, dir, wrong);
            Renderer whitish = feed.Moved.FirstOrDefault(r => r.gameObject.name == "white_block"); // without a colour to lose
            if (whitish != null && whitish != part) CheckGreyWhite(cam, feed, whitish, whitish.gameObject.name, dir, wrong);
            feed.LastLook(LiveScanStage.Looking, 300, part, true, false);
            mine.SetActive(false); // the pictures after this one are about other things; nothing in the preview shows it again
        }

        /// <summary>
        /// The same thing known and not known: most of its colour goes, and a bright board put behind it is seen through neither.
        /// The controls' and screens' boxes, which may draw any part faint, are off meanwhile.
        /// </summary>
        private static void CheckGrey(Camera cam, WorldFeed feed, Renderer part, string name, string dir, List<string> wrong)
        {
            float Grey() => part.sharedMaterial.GetFloat("_PartGrey");
            feed.LastLook(LiveScanStage.Looking, 300, part, true, false);
            if (Grey() != 0f) wrong.Add($"'{name}' is grey while its real place is known");
            if (part.sharedMaterial.GetFloat("_Highlight") != 0f) wrong.Add($"'{name}' still pulses, so its grey cannot be checked");

            float boxes = Shader.GetGlobalFloat("_ReconProtectCount");
            Shader.SetGlobalFloat("_ReconProtectCount", 0f);
            Vector3 eye = Views[0].From, middle = part.bounds.center, along = (middle - eye).normalized;
            GameObject board = GameObject.CreatePrimitive(PrimitiveType.Quad);
            var paint = new Material(Shader.Find("Universal Render Pipeline/Unlit"));
            paint.SetColor("_BaseColor", Color.magenta);
            board.GetComponent<Renderer>().sharedMaterial = paint;
            board.transform.SetPositionAndRotation(middle + along * (part.bounds.extents.magnitude + 0.01f), Quaternion.LookRotation(along, Vector3.up));
            board.transform.localScale = Vector3.one * (part.bounds.size.magnitude * 1.5f);

            Color32[] Shoot(bool withPart, bool withBoard, string file = null)
            {
                part.enabled = withPart;
                board.SetActive(withBoard);
                cam.transform.SetPositionAndRotation(eye, Quaternion.LookRotation(along, Vector3.up));
                cam.fieldOfView = 34f;
                Texture2D image = LabCapture.Render(cam, 1600, 1200);
                Color32[] pixels = image.GetPixels32();
                if (file != null) Save(image, Path.Combine(dir, "17-grey-" + file));
                else Object.DestroyImmediate(image);
                part.enabled = true;
                return pixels;
            }

            Color32[] known = Shoot(true, false, "1-known.png"), empty = Shoot(false, false), emptyBoard = Shoot(false, true);
            feed.LastLook(LiveScanStage.Looking, 300, part, false, false);
            if (Grey() != 1f) wrong.Add($"'{name}' is not grey while its real place is not known");
            Color32[] grey = Shoot(true, false, "2-not-known.png"), greyBoard = Shoot(true, true, "3-board-behind.png");
            Object.DestroyImmediate(board);
            Object.DestroyImmediate(paint);
            Shader.SetGlobalFloat("_ReconProtectCount", boxes);

            // The thing's pixels: where taking it away shows the board. Its edge pixels are mixed with what is behind.
            int own = 0, changed = 0, through = 0;
            double colourKnown = 0, colourGrey = 0, lightKnown = 0, lightGrey = 0;
            for (int i = 0; i < known.Length; i++)
            {
                if (!Apart(emptyBoard[i], greyBoard[i]) || !Apart(emptyBoard[i], empty[i])) continue;
                own++;
                if (Apart(known[i], grey[i])) changed++;
                if (Apart(grey[i], greyBoard[i])) through++;
                colourKnown += Colourfulness(known[i]);
                colourGrey += Colourfulness(grey[i]);
                lightKnown += (known[i].r + known[i].g + known[i].b) / 3.0;
                lightGrey += (grey[i].r + grey[i].g + grey[i].b) / 3.0;
            }

            int n = Math.Max(1, own);
            Debug.Log($"{Tag} grey: '{name}' covers {own} pixels, {changed} change when its place is not known, {through} let the board through; " +
                      $"colour {colourKnown / n:F0} -> {colourGrey / n:F0}, brightness {lightKnown / n:F0} -> {lightGrey / n:F0} of 255");
            if (own < 500) wrong.Add($"'{name}' covers only {own} pixels before the board, so its grey is not checked");
            if (changed < own * 0.5) wrong.Add($"'{name}' hardly changes when its place is not known: {changed} of {own} pixels");
            if (through > own * 0.05) wrong.Add($"'{name}', grey, is seen through at {through} of {own} pixels");
            if (colourKnown / n > 30 && colourGrey > colourKnown * 0.5) wrong.Add($"'{name}', grey, keeps {colourGrey / colourKnown:P0} of its colour");

            feed.LastLook(LiveScanStage.Looking, 300, part, false, true);
            if (Grey() != 0f) wrong.Add($"'{name}', moved in practice, is grey");
            feed.LastLook(LiveScanStage.Looking, 300, part, false, false);
            feed.LastLook(LiveScanStage.Looking, 300, part, true, false);
            if (Grey() != 0f) wrong.Add($"'{name}' stays grey after its real place is known again");
        }

        /// <summary>A white thing on the table: it has no colour to lose, so its stripes and the darker grey have to tell.</summary>
        private static void CheckGreyWhite(Camera cam, WorldFeed feed, Renderer part, string name, string dir, List<string> wrong)
        {
            Color32[] Shoot(bool withPart, string file)
            {
                part.enabled = withPart;
                Vector3 eye = Views[0].From;
                cam.transform.SetPositionAndRotation(eye, Quaternion.LookRotation(part.bounds.center - eye, Vector3.up));
                cam.fieldOfView = CloseupFov;
                Texture2D image = LabCapture.Render(cam, 1600, 1200);
                Color32[] pixels = image.GetPixels32();
                if (file != null) Save(image, Path.Combine(dir, file));
                else Object.DestroyImmediate(image);
                part.enabled = true;
                return pixels;
            }

            feed.LastLook(LiveScanStage.Looking, 300, part, true, false);
            Color32[] known = Shoot(true, "18-grey-white-1-known.png"), empty = Shoot(false, null);
            feed.LastLook(LiveScanStage.Looking, 300, part, false, false);
            Color32[] grey = Shoot(true, "18-grey-white-2-not-known.png");
            int own = 0, changed = 0;
            for (int i = 0; i < known.Length; i++)
            {
                if (!Apart(known[i], empty[i])) continue;
                own++;
                if (Apart(known[i], grey[i])) changed++;
            }

            Debug.Log($"{Tag} grey: '{name}' covers {own} pixels, {changed} change when its place is not known");
            if (own < 500) wrong.Add($"'{name}' covers only {own} pixels, so its grey is not checked");
            if (changed < own * 0.8) wrong.Add($"'{name}' hardly changes when its place is not known: {changed} of {own} pixels");
        }

        private static bool Apart(Color32 a, Color32 b) => Math.Abs(a.r - b.r) > 25 || Math.Abs(a.g - b.g) > 25 || Math.Abs(a.b - b.b) > 25;

        private static int Colourfulness(Color32 c) => Math.Max(c.r, Math.Max(c.g, c.b)) - Math.Min(c.r, Math.Min(c.g, c.b));

        private sealed partial class WorldFeed
        {
            private uint _look;

            /// <summary>One 0x98 that names <paramref name="part"/> alone, then 0.6 s of frames: longer than a text stands. Returns the label's text.</summary>
            public TMP_Text LastLook(LiveScanStage stage, uint ageMs, Renderer part, bool known, bool movedInPractice)
            {
                Span<LastLookThing> one = stackalloc LastLookThing[1];
                one[0] = new LastLookThing((byte)IdOf(part), known, movedInPractice);
                if (!LastLookCodec.TryEncode(stage, false, ++_look, ageMs, one, _datagram, out int n)) throw new InvalidOperationException("the last look could not be encoded");
                Receive(n);
                TMP_Text label = null;
                for (int i = 0; i < 30; i++)
                {
                    Send();
                    label = _panel.UpdateLastLook();
                }

                if (label != null) label.ForceMeshUpdate();
                return label;
            }
        }
    }
}
