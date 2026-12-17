using Teleop.Bridge;
using TMPro;
using Unity.XR.CoreUtils;
using UnityEngine;

// C# 9: block-scoped namespace only, like the rest of unity/.
namespace Teleop.XR
{
    /// <summary>
    /// The SCAN switch beside the twin's arm switches (docs/adr/0040 amendment 3, item 6): shows or hides the scene scan
    /// <see cref="ReconSceneBridge"/> draws. The same fingertip press as <see cref="TwinVisibilityButton"/>. A scan with a room
    /// (backdrop and floor) cycles three ways, its label saying which: SCAN: ROOM (the bench's scan and the real room around
    /// it, the virtual lab's shell hidden; what a press from off gives), SCAN: BENCH (the bench's scan in the virtual lab), and
    /// SCAN: OFF. A scan without a room toggles, labelled SCAN. Lit in the scan's white while the scan is shown, the off
    /// grey-violet while it is hidden (its label stays white; dimmed with no scan). The scene card beside it (<see cref="ReconScenePanel"/>) says which scan
    /// it is, how old, and what is wrong; the optional <c>info</c> text (none in the scene since the card) says it in short,
    /// refreshed once a second.
    /// </summary>
    public sealed class ReconSceneButton : MonoBehaviour
    {
        [SerializeField] private ReconSceneBridge scan;
        [SerializeField] private XROrigin origin;
        [SerializeField] private Renderer cap;
        [Tooltip("The switch's own label: SCAN.")]
        [SerializeField] private TMP_Text label;
        [Tooltip("Optional: the scan's name and age, a refused file, or the joint offset warning (the scene card says it instead).")]
        [SerializeField] private TMP_Text info;
        [SerializeField] private Color onColor = Color.white;
        [SerializeField] private Color offColor = new Color(0.22f, 0.18f, 0.32f);

        private static readonly Color Normal = new Color(0.8f, 0.72f, 1f);
        private static readonly Color Warning = new Color(1f, 0.72f, 0.3f);

        private FingertipPress _press;
        private int _shown = -1;
        private MaterialPropertyBlock _block;
        private float _nextText;

        private void Update()
        {
            if (scan == null || cap == null) return;

            _press ??= new FingertipPress(0.022f, 0.012f, 0.05f, 0.4f);
            if (_press.Update(cap, origin))
            {
                Cycle();
                _nextText = 0f;
            }

            RefreshCap(false);

            if (info != null && Time.unscaledTime >= _nextText)
            {
                _nextText = Time.unscaledTime + 1f;
                bool warn = scan.Status.Length > 0 || scan.OffsetWarning.Length > 0;
                string line = scan.HasScan ? scan.AgeText : scan.Loading ? "loading scan..." : "no scan";
                if (scan.HasScan && !scan.Visible) line += " (hidden)";
                if (scan.Loading && scan.HasScan) line += "\nloading a new scan...";
                if (scan.OffsetWarning.Length > 0) line += "\n" + scan.OffsetWarning;
                if (scan.Status.Length > 0) line += "\n" + scan.Status;
                info.text = line;
                info.color = warn ? Warning : Normal;
            }
        }

        /// <summary>
        /// One press: off to shown with the room, then to the bench only, then off; without a room, shown and off. The editor
        /// preview calls it too.
        /// </summary>
        public void Cycle()
        {
            if (scan == null) return;
            if (!scan.Visible)
            {
                scan.RoomVisible = true;
                scan.Visible = true;
            }
            else if (scan.HasRoom && scan.RoomVisible) scan.RoomVisible = false;
            else scan.Visible = false;
        }

        /// <summary>The label for the state: SCAN: ROOM, SCAN: BENCH or SCAN: OFF with a room, SCAN without.</summary>
        public static string LabelFor(bool hasRoom, bool visible, bool roomVisible) =>
            !hasRoom ? "SCAN" : !visible ? "SCAN: OFF" : roomVisible ? "SCAN: ROOM" : "SCAN: BENCH";

        /// <summary>
        /// Colours the cap for the scan's state: on, off, or no scan (its label dimmed). Only when the state changed unless
        /// <paramref name="force"/>; the editor preview calls it forced, since Update does not run in edit mode.
        /// </summary>
        public void RefreshCap(bool force = true)
        {
            if (scan == null || cap == null) return;
            bool hasRoom = scan.HasRoom;
            int state = (scan.Visible && scan.HasScan ? 1 : scan.HasScan ? 0 : 2) + (hasRoom ? 4 : 0) + (scan.RoomVisible ? 8 : 0);
            if (state == _shown && !force) return;
            _shown = state;
            Color color = (state & 3) == 1 ? onColor : offColor;
            _block ??= new MaterialPropertyBlock();
            cap.GetPropertyBlock(_block);
            _block.SetColor("_BaseColor", color);
            _block.SetColor("_Color", color);
            cap.SetPropertyBlock(_block);
            if (label != null)
            {
                label.text = LabelFor(hasRoom, scan.Visible && scan.HasScan, scan.RoomVisible);
                label.alpha = (state & 3) == 2 ? 0.6f : 1f;
            }
        }
    }
}
