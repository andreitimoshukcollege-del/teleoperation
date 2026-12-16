using System;
using Teleop.Bridge;
using TMPro;
using Unity.XR.CoreUtils;
using UnityEngine;

// C# 9: block-scoped namespace only, like the rest of unity/.
namespace Teleop.XR
{
    /// <summary>
    /// The scene card beside the SCAN switch (docs/adr/0040 amendment 3, docs/recon-scan-delivery.md): one headline saying
    /// what the scene scan is doing, a detail line, amber warnings and a progress bar, with two buttons under it: RESCAN (asks
    /// the PC for a Femto-only re-scan, which moves nothing) and AUTO (automatic re-scans on or off). A brief notice
    /// ("Scene updated · recorded 12 s ago") floats over the table when a new scan is swapped in.
    /// <para>What it shows comes from the <see cref="ReconSceneBridge"/> (the scan drawn, loading, a refused file, joint and
    /// calibration warnings) and, when one is set, its <see cref="ReconSceneBridge.Link"/> (the pipeline's state). Without a
    /// link the buttons are dark and the card says only what the local file says.</para>
    /// <para>One headline at a time, most urgent first: receiving, loading, scanning, building, failed, scene changed, scan
    /// needed, then the scan's age. Text is refreshed four times a second; nothing here decides anything about the scan.</para>
    /// </summary>
    public sealed class ReconScenePanel : MonoBehaviour
    {
        [SerializeField] private ReconSceneBridge scan;
        [SerializeField] private XROrigin origin;
        [SerializeField] private TMP_Text headline;
        [SerializeField] private TMP_Text detail;
        [SerializeField] private TMP_Text warnings;
        [Tooltip("The progress bar's root: hidden when there is no progress to show.")]
        [SerializeField] private Transform progress;
        [Tooltip("The bar's fill, scaled in x from its left edge (its parent's origin).")]
        [SerializeField] private Transform progressFill;
        [SerializeField] private Renderer rescanCap;
        [SerializeField] private TMP_Text rescanLabel;
        [SerializeField] private Renderer autoCap;
        [SerializeField] private TMP_Text autoLabel;
        [SerializeField] private Transform toast;
        [SerializeField] private TMP_Text toastText;
        [SerializeField] private Renderer toastBacking;
        [Tooltip("The card's face: fitted under the text, from the card's top edge (its parent's origin) down.")]
        [SerializeField] private Transform cardBacking;
        [Tooltip("The card's violet left edge, fitted like the face.")]
        [SerializeField] private Transform cardEdge;

        public static readonly Color Violet = new Color(0.56f, 0.36f, 0.96f);
        public static readonly Color Dark = new Color(0.1f, 0.065f, 0.17f);
        public static readonly Color Normal = new Color(0.88f, 0.85f, 1f);
        public static readonly Color Busy = new Color(0.74f, 0.64f, 1f);
        public static readonly Color Amber = new Color(1f, 0.72f, 0.3f);
        public static readonly Color Changed = new Color(1f, 0.84f, 0.2f);
        public static readonly Color Failed = new Color(1f, 0.45f, 0.38f);
        public static readonly Color Ready = new Color(0.86f, 0.82f, 1f);

        /// <summary>How long the notice stays, its last half second fading.</summary>
        public const float ToastSeconds = 4f;

        /// <summary>How long a button's answer stays on the card.</summary>
        public const float FeedbackSeconds = 3f;

        private const float RefreshSeconds = 0.25f;

        // The card's stacking, in its own metres: the headline's line, the gap between blocks, the margin under the last.
        private const float HeadlineLine = 0.026f, BlockGap = 0.006f, BottomMargin = 0.010f, BarHeight = 0.010f, MaxHeight = 0.16f;
        private string _laidDetail, _laidWarnings;
        private bool _laidBar;

        private FingertipPress _rescanPress, _autoPress;
        private MaterialPropertyBlock _block;
        private float _nextRefresh;
        private View _view;
        private int _seenSwaps;
        private float _toastStart = float.NegativeInfinity;
        private Color _toastBackColor = new Color(0.05f, 0.035f, 0.09f, 0.85f);

        // A button's answer: the line, and until when it shows; the request's echo is waited for.
        private string _feedback = "";
        private float _feedbackUntil;
        private bool _awaitingEcho;
        private uint _sequenceAtPress;
        private float _pressTime;
        private bool _autoWanted, _autoPending;

        /// <summary>What the card shows, worked out from the scan and the link.</summary>
        public struct View
        {
            public string Headline;
            public Color HeadlineColor;
            public string Detail;
            public string Warnings;
            /// <summary>0 to 1, NaN for no bar.</summary>
            public float Progress;
            public bool RescanEnabled;
            /// <summary>RESCAN is what the card asks for (the scene changed): its cap pulses.</summary>
            public bool RescanOffered;
            public bool AutoOn;
            public bool AutoEnabled;
        }

        private void Update()
        {
            if (scan == null) return;
            float now = Time.unscaledTime;
            HandlePresses(now);
            if (now >= _nextRefresh || scan.SwapCount != _seenSwaps)
            {
                _nextRefresh = now + RefreshSeconds;
                Refresh(now, DateTimeOffset.UtcNow.ToUnixTimeMilliseconds());
            }
            PulseRescan(now);
            UpdateToast(now);
        }

        /// <summary>Reads the scan and the link and redraws the card (the editor preview calls it with a chosen time).</summary>
        public void Refresh(float now, long nowUtcMs)
        {
            if (scan == null) return;
            ReconLinkStatus status = scan.Link?.Status ?? ReconLinkStatus.Disconnected;
            if (scan.SwapCount != _seenSwaps)
            {
                _seenSwaps = scan.SwapCount;
                if (scan.HasScan) ShowToast((_seenSwaps == 1 ? "Scene loaded" : "Scene updated") + " · recorded " + AgoShort(nowUtcMs - scan.CapturedUtcUnixMs), now);
            }
            UpdateFeedback(status, now);

            _view = Describe(scan, scan.Link != null, status, nowUtcMs);
            if (_autoPending) _view.AutoOn = _autoWanted;
            if (now < _feedbackUntil && _feedback.Length > 0) _view.Detail = _feedback + (_view.Detail.Length > 0 ? "\n" + _view.Detail : "");

            scan.SetChangedParts(status.State == ReconLinkState.SceneChanged ? status.ChangedParts : null);

            if (headline != null)
            {
                headline.text = _view.Headline;
                headline.color = _view.HeadlineColor;
            }
            if (detail != null) detail.text = _view.Detail;
            if (warnings != null) warnings.text = _view.Warnings;
            if (progress != null)
            {
                bool bar = !float.IsNaN(_view.Progress);
                if (progress.gameObject.activeSelf != bar) progress.gameObject.SetActive(bar);
                if (bar && progressFill != null) progressFill.localScale = new Vector3(Mathf.Clamp(_view.Progress, 0.02f, 1f), 1f, 1f);
            }
            Layout();
            SetCap(rescanCap, rescanLabel, _view.RescanEnabled ? Ready : Dark, _view.RescanEnabled ? 1f : 0.4f);
            SetCap(autoCap, autoLabel, _view.AutoOn ? Violet : Dark, _view.AutoEnabled ? (_view.AutoOn ? 1f : 0.7f) : 0.35f);
            UpdateToast(now);
        }

        /// <summary>
        /// Stacks the detail and warnings under the headline, the bar under them, and fits the card's face to what is shown, so
        /// the card is as small as its text and nothing overlaps whatever wraps. Only when the text or the bar changed.
        /// </summary>
        private void Layout()
        {
            if (headline == null || detail == null || warnings == null) return;
            bool bar = progress != null && progress.gameObject.activeSelf;
            if (detail.text == _laidDetail && warnings.text == _laidWarnings && bar == _laidBar) return;
            _laidDetail = detail.text;
            _laidWarnings = warnings.text;
            _laidBar = bar;

            float width = detail.rectTransform.rect.width;
            float y = headline.rectTransform.localPosition.y - HeadlineLine;
            y = Stack(detail, y, width);
            y = Stack(warnings, y, width);
            if (bar)
            {
                Vector3 p = progress.localPosition;
                progress.localPosition = new Vector3(p.x, y - BarHeight / 2f, p.z);
                y -= BarHeight;
            }
            float height = Mathf.Min(-y + BottomMargin, MaxHeight);
            Fit(cardBacking, height);
            Fit(cardEdge, height);
        }

        private static float Stack(TMP_Text text, float top, float width)
        {
            Vector3 p = text.rectTransform.localPosition;
            text.rectTransform.localPosition = new Vector3(p.x, top, p.z);
            if (string.IsNullOrEmpty(text.text)) return top;
            return top - text.GetPreferredValues(text.text, width, 0f).y - BlockGap;
        }

        private static void Fit(Transform face, float height)
        {
            if (face == null) return;
            Vector3 p = face.localPosition, s = face.localScale;
            face.localPosition = new Vector3(p.x, -height / 2f, p.z);
            face.localScale = new Vector3(s.x, height, s.z);
        }

        /// <summary>The card for this scan and link status; pure, so the preview can show every state.</summary>
        public static View Describe(ReconSceneBridge scan, bool linked, in ReconLinkStatus s, long nowUtcMs)
        {
            var v = new View { Progress = float.NaN, Warnings = Warnings(scan, s) };
            bool connected = linked && s.Connected;
            v.AutoOn = connected && s.Has(ReconLinkFlags.AutoRescan);
            v.AutoEnabled = connected;
            v.RescanEnabled = connected && s.Has(ReconLinkFlags.PipelineListening) && !s.Busy;
            string text = s.Text ?? "";
            string keep = scan.HasScan ? "the current scene stays until it is ready" : "";

            if (connected && !float.IsNaN(s.FetchProgress))
            {
                v.Headline = $"RECEIVING SCAN · {Mathf.RoundToInt(100f * Mathf.Clamp01(s.FetchProgress))} %";
                v.HeadlineColor = Busy;
                v.Detail = s.OfferedBytes > 0
                    ? $"{s.FetchProgress * s.OfferedBytes / 1e6f:0.0} of {s.OfferedBytes / 1e6f:0.0} MB from the robot"
                    : "from the robot";
                v.Progress = s.FetchProgress;
            }
            else if (scan.Loading)
            {
                v.Headline = "LOADING SCAN";
                v.HeadlineColor = Busy;
                v.Detail = scan.HasScan ? "the new scene fades in when it is ready" : "";
            }
            else if (connected && s.State == ReconLinkState.Scanning)
            {
                v.Headline = "SCANNING" + (float.IsNaN(s.ElapsedSeconds) ? "" : " · " + Clock(s.ElapsedSeconds));
                v.HeadlineColor = Busy;
                string video = s.Has(ReconLinkFlags.VideoInterrupted)
                    ? "Third-person video paused" + (float.IsNaN(s.EtaSeconds) ? " while the cameras record" : " for ~" + Clock(s.EtaSeconds))
                    : float.IsNaN(s.EtaSeconds) ? "" : "about " + Clock(s.EtaSeconds) + " left";
                v.Detail = Lines(video, s.Has(ReconLinkFlags.ArmMoves) ? "The arm sweeps: keep its workspace clear" : "", text);
                v.Progress = StageProgress(s);
            }
            else if (connected && s.Busy)
            {
                v.Headline = "BUILDING SCENE" + (float.IsNaN(s.EtaSeconds) ? "" : " · ~" + Clock(s.EtaSeconds) + " left");
                v.HeadlineColor = Busy;
                string stage = s.State switch
                {
                    ReconLinkState.Copying => "copying the recordings",
                    ReconLinkState.Calibrating => "checking the calibration",
                    ReconLinkState.Building => "fitting the scene",
                    _ => "sending it to the robot",
                };
                v.Detail = Lines(text.Length > 0 ? stage + ": " + text : stage, keep);
                v.Progress = StageProgress(s);
            }
            else if (connected && s.State == ReconLinkState.Failed)
            {
                v.Headline = "SCAN FAILED";
                v.HeadlineColor = Failed;
                string reason = ReconLinkStatus.ReasonText(s.Reason);
                v.Detail = Lines(text.Length > 0 && reason.Length > 0 ? reason + ": " + text : reason + text,
                    scan.HasScan ? "the scene shown is the previous scan" : "");
            }
            else if (connected && s.State == ReconLinkState.SceneChanged)
            {
                v.Headline = "SCENE CHANGED";
                v.HeadlineColor = Changed;
                string what = text.Length > 0 ? text : "the cameras see something the scan does not";
                string action = s.Has(ReconLinkFlags.AutoRescan) ? "auto re-scan starts when the arm rests"
                    : v.RescanEnabled ? "tap RESCAN to re-scan (the arm stays still)" : "re-scan from the PC";
                v.Detail = Lines(what, action);
                v.RescanOffered = v.RescanEnabled;
            }
            else if (!scan.HasScan)
            {
                bool newPlace = connected && s.State == ReconLinkState.ScanNeeded;
                v.Headline = newPlace ? "NEW PLACE · SCAN NEEDED" : "NO SCENE SCAN";
                v.HeadlineColor = Amber;
                v.Detail = scan.Status.Length > 0
                    ? "the scan file was refused (below)"
                    : "The first scan sweeps the arm. Clear its workspace, then start it on the PC: <nobr>just recon-scan</nobr>";
            }
            else if (connected && s.State == ReconLinkState.ScanNeeded)
            {
                v.Headline = "NEW PLACE · SCAN NEEDED";
                v.HeadlineColor = Amber;
                v.Detail = Lines("the scene shown is from somewhere else", "full scan on the PC (<nobr>just recon-scan</nobr>): the arm sweeps");
            }
            else
            {
                v.Headline = scan.Visible ? "SCENE" : "SCENE HIDDEN";
                v.HeadlineColor = scan.Visible ? Normal : new Color(0.6f, 0.58f, 0.68f);
                string age = "recorded " + AgoShort(nowUtcMs - scan.CapturedUtcUnixMs) + " · " + scan.ScanId;
                v.Detail = scan.Visible ? age : Lines(age, "tap SCAN to show it");
            }
            return v;
        }

        /// <summary>Calibration, joint offsets, a refused file: one amber line each.</summary>
        private static string Warnings(ReconSceneBridge scan, in ReconLinkStatus s)
        {
            string calibration = scan.CalibrationWarning;
            if (calibration.Length == 0 && s.Connected && s.Has(ReconLinkFlags.Warning) && s.Busy) calibration = "calibration check failed: the scan may sit a few mm off";
            return Lines(calibration, scan.OffsetWarning, scan.Status.Length > 0 ? "scan file refused: " + scan.Status : "");
        }

        private static float StageProgress(in ReconLinkStatus s)
        {
            if (float.IsNaN(s.ElapsedSeconds) || float.IsNaN(s.EtaSeconds)) return float.NaN;
            float total = s.ElapsedSeconds + s.EtaSeconds;
            return total > 0f ? Mathf.Clamp01(s.ElapsedSeconds / total) : float.NaN;
        }

        private static string Lines(string a, string b, string c = "")
        {
            string r = a ?? "";
            if (!string.IsNullOrEmpty(b)) r = r.Length > 0 ? r + "\n" + b : b;
            if (!string.IsNullOrEmpty(c)) r = r.Length > 0 ? r + "\n" + c : c;
            return r;
        }

        /// <summary>"0:12", "2:05".</summary>
        public static string Clock(float seconds)
        {
            int s = Mathf.Max(0, Mathf.RoundToInt(seconds));
            return $"{s / 60}:{s % 60:00}";
        }

        /// <summary>"12 s ago" under a minute, else the loader's wording ("3 min ago").</summary>
        public static string AgoShort(long ms)
        {
            if (ms >= 0 && ms < 60000) return $"{ms / 1000} s ago";
            return ReconSceneBridge.Ago(ms);
        }

        private void HandlePresses(float now)
        {
            IReconScanLink link = scan.Link;
            _rescanPress ??= new FingertipPress(0.022f, 0.012f, 0.05f, 0.6f);
            _autoPress ??= new FingertipPress(0.022f, 0.012f, 0.05f, 0.6f);
            if (rescanCap != null && _rescanPress.Update(rescanCap, origin))
            {
                if (_view.RescanEnabled && link != null)
                {
                    _sequenceAtPress = link.Status.LastSequence;
                    _awaitingEcho = true;
                    _pressTime = now;
                    link.RequestRescan();
                    SetFeedback("re-scan asked for...", now);
                }
                else
                {
                    ReconLinkStatus s = link?.Status ?? ReconLinkStatus.Disconnected;
                    SetFeedback(link == null || !s.Connected ? "RESCAN needs the robot's scan link"
                        : s.Busy ? "a scan is already running"
                        : "the PC's scan pipeline is not listening", now);
                }
                _nextRefresh = 0f;
            }
            if (autoCap != null && _autoPress.Update(autoCap, origin))
            {
                if (_view.AutoEnabled && link != null)
                {
                    _autoWanted = !_view.AutoOn;
                    _autoPending = true;
                    _pressTime = now;
                    link.RequestAutoRescan(_autoWanted);
                    SetFeedback(_autoWanted ? "auto re-scan on: after a change, once the arm rests" : "auto re-scan off", now);
                }
                else SetFeedback("AUTO needs the robot's scan link", now);
                _nextRefresh = 0f;
            }
        }

        /// <summary>Puts a button's answer on the card for <see cref="FeedbackSeconds"/>.</summary>
        public void SetFeedback(string line, float now)
        {
            _feedback = line ?? "";
            _feedbackUntil = now + FeedbackSeconds;
        }

        private void UpdateFeedback(in ReconLinkStatus s, float now)
        {
            if (_autoPending && (s.Has(ReconLinkFlags.AutoRescan) == _autoWanted || now - _pressTime > FeedbackSeconds)) _autoPending = false;
            if (!_awaitingEcho) return;
            if (s.LastSequence != _sequenceAtPress && s.LastOutcome != ReconRequestOutcome.None)
            {
                _awaitingEcho = false;
                SetFeedback(s.LastOutcome switch
                {
                    ReconRequestOutcome.Accepted => "re-scan accepted",
                    ReconRequestOutcome.Busy => "busy: a scan is already running",
                    ReconRequestOutcome.Unavailable => "the PC's scan pipeline is not listening",
                    _ => "re-scan refused",
                }, now);
            }
            else if (now - _pressTime > FeedbackSeconds)
            {
                _awaitingEcho = false;
                SetFeedback("no answer from the robot", now);
            }
        }

        private void SetCap(Renderer cap, TMP_Text label, Color color, float labelAlpha)
        {
            if (cap != null)
            {
                _block ??= new MaterialPropertyBlock();
                cap.GetPropertyBlock(_block);
                _block.SetColor("_BaseColor", color);
                _block.SetColor("_Color", color);
                cap.SetPropertyBlock(_block);
            }
            if (label != null) label.alpha = labelAlpha;
        }

        private void PulseRescan(float now)
        {
            if (!_view.RescanOffered || rescanCap == null) return;
            float k = 0.5f + 0.5f * Mathf.Sin(now * 5f);
            SetCap(rescanCap, rescanLabel, Color.Lerp(Ready, Changed, k), 1f);
        }

        /// <summary>Shows the notice from <paramref name="now"/> for <see cref="ToastSeconds"/>.</summary>
        public void ShowToast(string line, float now)
        {
            if (toastText != null) toastText.text = line;
            _toastStart = now;
            UpdateToast(now);
        }

        private void UpdateToast(float now)
        {
            if (toast == null) return;
            float t = now - _toastStart;
            bool on = t >= 0f && t < ToastSeconds;
            if (toast.gameObject.activeSelf != on) toast.gameObject.SetActive(on);
            if (!on) return;
            float alpha = Mathf.Clamp01(Mathf.Min(t / 0.25f, (ToastSeconds - t) / 0.5f));
            if (toastText != null) toastText.alpha = alpha;
            if (toastBacking != null)
            {
                _block ??= new MaterialPropertyBlock();
                toastBacking.GetPropertyBlock(_block);
                Color c = _toastBackColor;
                c.a *= alpha;
                _block.SetColor("_BaseColor", c);
                _block.SetColor("_Color", c);
                toastBacking.SetPropertyBlock(_block);
            }
        }
    }
}
