using System;
using Teleop.Bridge;
using TMPro;
using Unity.XR.CoreUtils;
using UnityEngine;
using UnityEngine.XR.Hands;

// C# 9: block-scoped namespace only, like the rest of unity/.
namespace Teleop.XR
{
    /// <summary>
    /// The scene card beside the SCAN switch (docs/adr/0040 amendment 3, docs/recon-scan-delivery.md): one headline saying
    /// what the scene scan is doing, a detail line, warnings and a progress bar, with two buttons beside it: RESCAN (asks the
    /// PC for a Femto-only re-scan, which moves nothing) and AUTO (automatic re-scans on or off, as RobotHost holds it). A
    /// brief notice ("Scene updated · 12 s ago", "Re-scan started: you asked") sits just above the card.
    /// <para>What it shows comes from the <see cref="ReconSceneBridge"/> (the scan drawn, loading, a refused file, joint and
    /// calibration warnings) and, when one is set, its <see cref="ReconSceneBridge.Link"/> (the pipeline's state). Without a
    /// link the buttons are dark and the card says only what the local file says, and that it is file only.</para>
    /// <para>One headline at a time, most urgent first: hands off (the arm sweeps on its own), link lost, receiving or a
    /// failed download, loading, a re-scan starting, scanning, building, failed, scene changed, close the app for a full
    /// scan, an earlier run's scene held hidden, scan needed, then the scan's age. Text is refreshed four times a second.</para>
    /// <para>It decides three things for the rest of the app, all from the link's fresh status:
    /// <list type="bullet">
    /// <item><b>Hands off</b> (PLAN D1): while a fresh status has ArmMoves (and for up to <see cref="HoldAfterLostSeconds"/>
    /// after the link is lost mid-sweep) the operator bridge sends no arm commands
    /// (<see cref="JetRoverOperatorBridge.HoldForScan"/>).</item>
    /// <item><b>When a new scan swaps in</b> (U9): not while the operator's hand is busy (driving within the last second, or a
    /// fingertip within 15 cm of a bench control), <see cref="ReconSceneBridge.DeferSwap"/>; the loader swaps anyway after
    /// 20 s.</item>
    /// <item><b>An earlier run's scan loads hidden</b> (PLAN D4): the robot restarted, so it may be stale. It is shown once
    /// the change detector is watching and reports no change, or when the operator taps SCAN.</item>
    /// </list></para>
    /// </summary>
    public sealed partial class ReconScenePanel : MonoBehaviour
    {
        [SerializeField] private ReconSceneBridge scan;
        [SerializeField] private XROrigin origin;
        [Tooltip("The arm's operator bridge: held (no arm commands) while the scan pipeline sweeps the arm; its clutch says when the hand is driving.")]
        [SerializeField] private JetRoverOperatorBridge operatorBridge;
        [Tooltip("Bench controls: a fingertip within 15 cm of one means the hand is busy, so a new scan waits before it swaps in.")]
        [SerializeField] private Transform[] handNear = Array.Empty<Transform>();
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
        public static readonly Color Normal = new Color(0.88f, 0.85f, 1f);
        public static readonly Color Busy = new Color(0.74f, 0.64f, 1f);
        public static readonly Color Amber = new Color(1f, 0.72f, 0.3f);
        public static readonly Color Changed = new Color(1f, 0.84f, 0.2f);
        public static readonly Color Failed = new Color(1f, 0.45f, 0.38f);
        public static readonly Color Ready = new Color(0.86f, 0.82f, 1f);
        public static readonly Color Dim = new Color(0.6f, 0.58f, 0.68f);

        /// <summary>A button that cannot be pressed now: grey, so it stands off the near-black plinth.</summary>
        public static readonly Color CapDisabled = new Color(0.32f, 0.32f, 0.36f);

        /// <summary>A switch that is off (AUTO off, SCAN hidden).</summary>
        public static readonly Color CapOff = new Color(0.22f, 0.18f, 0.32f);

        /// <summary>How long the notice stays, its last half second fading.</summary>
        public const float ToastSeconds = 4f;

        /// <summary>How long a button's answer stays on the card.</summary>
        public const float FeedbackSeconds = 3f;

        /// <summary>After "accepted", how long RESCAN waits for the pipeline to report Busy before saying it did not start.</summary>
        public const float StartTimeoutSeconds = 30f;

        /// <summary>Warnings show in full for this long after a scan swaps in (or they change), then collapse to a count.</summary>
        public const float WarningsFullSeconds = 10f;

        /// <summary>A sweep's hands-off hold outlasts a lost link by this much (the arm may still be moving). Beside a copy the robot's own sweep is held by the same rule, ReconScanState.ArmMaySweep.</summary>
        public const float HoldAfterLostSeconds = 30f;

        /// <summary>The hand is busy within this long after driving the arm, or with a fingertip this close to a control.</summary>
        public const float DriveBusySeconds = 1f, NearControlMetres = 0.15f;

        /// <summary>The video pause a Femto-only re-scan costs, said before it starts (the pipeline's ETA once it runs).</summary>
        public const string RescanVideoPause = "~20 s";

        private const float RefreshSeconds = 0.25f;

        private const string AmberHex = "#FFB84D", DimRun = "<alpha=#99>", DimEnd = "<alpha=#FF>"; // TMP has no </alpha>: an alpha run ends by setting it back

        // The card's stacking, in its own metres: the headline's line, the gap between blocks, the margin under the last.
        private const float HeadlineLine = 0.027f, BlockGap = 0.006f, BottomMargin = 0.010f, BarHeight = 0.010f;

        /// <summary>The card's face never grows past this; the text is kept within it (one detail line when there are warnings).</summary>
        public const float MaxHeight = 0.19f;

        private string _laidDetail, _laidWarnings;
        private int _laidDetailLines;
        private bool _laidBar;

        private FingertipPress _rescanPress, _autoPress;
        private MaterialPropertyBlock _block;
        private float _nextRefresh;
        private View _view;
        private int _seenSwaps;
        private float _toastStart = float.NegativeInfinity;
        private readonly Color _toastBackColor = new Color(0.05f, 0.035f, 0.09f, 0.85f);
        private string _autoLabelShown;

        // A button's answer: the line, and until when it shows.
        private string _feedback = "";
        private float _feedbackUntil;

        // Each button's request (uN5): the sequence it went out under (0 none), or, while the side channel holds another
        // request, queued until a time (NaN none). Answers are matched by sequence, so an AUTO answer is never read as a
        // RESCAN one; a request the robot never echoes ends when the side channel reports that sequence timed out.
        private uint _rescanSeq, _autoSeq;
        private float _rescanQueuedUntil = float.NaN, _autoQueuedUntil = float.NaN;
        private float _rescanSentAt, _autoSentAt;
        private bool _autoWant;

        // After "accepted": waiting for the pipeline to start (Busy), until this time; NaN when not waiting.
        private float _startingUntil = float.NaN;
        private float _operatorAskedAt = float.NegativeInfinity;
        private ReconLinkState _lastFreshState;

        // Warnings: the full text and until when it shows in full.
        private string _warningsSeen = "";
        private float _warningsFullUntil;

        // Hands off.
        private bool _lastArmMoves;
        private float _lastArmMovesTime = float.NegativeInfinity;
        private bool _holding;

        // The hand.
        private XRHandSubsystem _hands;
        private float _lastDriveTime = float.NegativeInfinity;

        // An earlier run's scan: the id held hidden, and the last id decided (hidden or shown), so each is decided once.
        private string _earlierHiddenId;
        private string _earlierDecidedId;

        /// <summary>What the card shows, worked out from the scan, the link and the panel's own state.</summary>
        public struct View
        {
            public string Headline;
            public Color HeadlineColor;
            public string Detail;
            public string Warnings;
            /// <summary>Warnings in full (more than a count): the detail is then kept to one line.</summary>
            public bool WarningsFull;
            /// <summary>0 to 1, NaN for no bar.</summary>
            public float Progress;
            public bool RescanEnabled;
            /// <summary>RESCAN is what the card asks for (the scene changed): its cap pulses.</summary>
            public bool RescanOffered;
            public bool AutoOn;
            public bool AutoEnabled;
        }

        /// <summary>The panel's own state that the card depends on (the rest is the scan's and the link's).</summary>
        public struct Context
        {
            /// <summary>A link is set (it may never have connected).</summary>
            public bool Linked;
            /// <summary>The operator's re-scan was accepted and the pipeline has not yet reported Busy.</summary>
            public bool RescanStarting;
            /// <summary>The arm sweeps on its own: hands off.</summary>
            public bool HandsOff;
            /// <summary>The scan drawn is an earlier run's, held hidden.</summary>
            public bool EarlierRunHidden;
            /// <summary>Warnings in full, not collapsed to a count.</summary>
            public bool WarningsFull;
            /// <summary>An AUTO request is out (or queued) and the robot has not answered it yet.</summary>
            public bool AutoPending;
            /// <summary>The live scan looks at the table (the watching of ReconLinkFlags is the re-scan's own).</summary>
            public bool LiveScanWatching;
        }

        private void Awake()
        {
            if (scan == null) return;
            scan.HideScanOnSwap = HideOnSwap;
            MakeWorldParts();
        }

        /// <summary>The twin of the simulated scan and its label (the editor preview calls it: Awake does not run there).</summary>
        public ScanWorldTwin MakeWorldParts()
        {
            // Made here, not in the scene: it needs only this card's two references (docs/adr/0041).
            _world = scan.gameObject.AddComponent<ScanWorldTwin>();
            _world.Bind(scan, operatorBridge);
            MakeWorldLabel();
            return _world;
        }

        // --- "SIMULATION" (docs/adr/0041 decision 2) -------------------------------------------------------------------------

        // Where SIMULATION stands, from the card's place (this object): over the bench's far edge, right of the card and the console's
        // figures. The height is for a display raised behind the bench: seated, both signs lie between its camera's picture and its
        // status lines; standing, they lie under those lines. Lower, the arm would stand before SIMULATION, which must stay in sight.
        // It faces the operator's default eye, as the card and the notice do.
        private static readonly Vector3 SignPlace = new Vector3(0.52f, -0.06f, 0.275f), DefaultEye = new Vector3(0.27f, 0.4412f, -0.76f);
        private const float LastLookAbove = 0.045f; // the last look's place over SIMULATION
        private ScanWorldTwin _world;
        private GameObject _worldLabel;
        private TMP_Text _worldLabelText;
        private string _worldShown = "";

        private static void PlaceSign(Transform sign, float above)
        {
            Quaternion facing = Quaternion.LookRotation(SignPlace - DefaultEye, Vector3.up);
            sign.localPosition = SignPlace + facing * new Vector3(0f, above, 0f);
            sign.localRotation = facing;
        }

        /// <summary>A second pill like the notice's, right of the console. No button hides it, nor does hiding the scan: the simulation goes on.</summary>
        private void MakeWorldLabel()
        {
            if (toast == null) return;
            _worldLabel = Instantiate(toast.gameObject, toast.parent);
            _worldLabel.name = "SimulationLabel";
            PlaceSign(_worldLabel.transform, 0f);
            _worldLabelText = _worldLabel.GetComponentInChildren<TMP_Text>(true);
            _worldLabel.SetActive(false);
            MakeLastLookLabel();
            for (int i = 0; i < _takenUp.Length; i++)
            {
                _takenUp[i] = Instantiate(toast.gameObject, toast.parent).transform;
                _takenUp[i].name = "TakenUpLabel";
                _takenUp[i].localScale = toast.localScale * TakenUpScale;
                TMP_Text word = _takenUp[i].GetComponentInChildren<TMP_Text>(true);
                if (word != null)
                {
                    word.text = ScanWorldTwin.FaintWord;
                    word.color = new Color(1f, 0.75f, 0.25f);
                }

                _takenUp[i].gameObject.SetActive(false);
            }

            MakeMaybeNewLabels();
        }

        // --- how old the last look at the real table is (docs/adr/0041 section 12) -------------------------------------------

        private const float LastLookWidth = 0.48f; // wide enough for the longest words
        private const float LastLookTextMargin = 0.012f, LastLookFontMax = 0.15f; // metres; TMP's size: the age keeps one size while it counts
        private static readonly Color[] LastLookColours = { Color.white, new Color(1f, 0.75f, 0.25f), new Color(1f, 0.31f, 0.31f) }; // by LastLookColourIndex
        private GameObject _lastLook;
        private TMP_Text _lastLookText;
        private string _lastLookShown = "";
        private int _lastLookColour = -1;

        /// <summary>A third pill, above SIMULATION and wider. No button hides it either.</summary>
        private void MakeLastLookLabel()
        {
            _lastLook = Instantiate(toast.gameObject, toast.parent);
            _lastLook.name = "LastLookLabel";
            PlaceSign(_lastLook.transform, LastLookAbove);
            Transform backing = _lastLook.transform.Find("Backing");
            if (backing != null) backing.localScale = new Vector3(LastLookWidth, backing.localScale.y, backing.localScale.z);
            _lastLookText = _lastLook.GetComponentInChildren<TMP_Text>(true);
            if (_lastLookText != null)
            {
                _lastLookText.rectTransform.sizeDelta = new Vector2(LastLookWidth - LastLookTextMargin, _lastLookText.rectTransform.sizeDelta.y);
                _lastLookText.fontSizeMax = LastLookFontMax;
            }

            _lastLook.SetActive(false);
        }

        /// <summary>Shows how old the last look is; returns the label's text (the editor preview calls it as Update does).</summary>
        public TMP_Text UpdateLastLook()
        {
            if (_world == null || _lastLook == null || (_world.LastLookText == _lastLookShown && _world.LastLookColourIndex == _lastLookColour)) return _lastLookText;
            _lastLookShown = _world.LastLookText;
            _lastLookColour = _world.LastLookColourIndex;
            if (_lastLookText != null)
            {
                _lastLookText.text = _lastLookShown;
                _lastLookText.color = LastLookColours[_lastLookColour];
            }

            _lastLook.SetActive(_lastLookShown.Length > 0);
            return _lastLookText;
        }

        private const float TakenUpScale = 0.6f, TakenUpAbove = 0.03f; // of the notice's size; metres over the thing
        private readonly Transform[] _takenUp = new Transform[ScanWorldTwin.MostFaintNamed];

        /// <summary>The words over things: just taken off the real table, or perhaps new. Turned to <paramref name="eye"/> (the editor preview calls it as Update does).</summary>
        public void UpdateTakenUp(Vector3 eye)
        {
            UpdateMaybeNew(eye);
            for (int i = 0; i < _takenUp.Length; i++)
            {
                if (_takenUp[i] == null) continue;
                bool on = _world != null && i < _world.FaintCount;
                if (_takenUp[i].gameObject.activeSelf != on) _takenUp[i].gameObject.SetActive(on);
                if (!on) continue;
                Vector3 at = _world.FaintAt(i) + new Vector3(0f, TakenUpAbove, 0f);
                _takenUp[i].SetPositionAndRotation(at, Quaternion.LookRotation(at - eye, Vector3.up));
            }
        }

        /// <summary>Shows what the twin says; returns the label's text (the editor preview calls it as Update does).</summary>
        public TMP_Text UpdateWorldLabel()
        {
            if (_world == null || _worldLabel == null || _world.LabelText == _worldShown) return _worldLabelText;
            _worldShown = _world.LabelText;
            FitWorldLabel(_world.SaysBeside);
            if (_worldLabelText != null)
            {
                _worldLabelText.text = _worldShown;
                _worldLabelText.color = _world.Stopped ? new Color(1f, 0.31f, 0.31f) : new Color(1f, 0.75f, 0.25f);
            }

            _worldLabel.SetActive(_worldShown.Length > 0);
            return _worldLabelText;
        }

        private void Update()
        {
            if (scan == null) return;
            // The network link lives on the operator bridge (made in its Awake); the editor preview sets its own.
            if (scan.Link == null && operatorBridge != null && operatorBridge.ReconLink != null) scan.Link = operatorBridge.ReconLink;
            float now = Time.unscaledTime;
            HandlePresses(now);
            UpdateHand(now);
            if (now >= _nextRefresh || scan.SwapCount != _seenSwaps)
            {
                _nextRefresh = now + RefreshSeconds;
                Refresh(now, DateTimeOffset.UtcNow.ToUnixTimeMilliseconds());
            }
            PulseRescan(now);
            UpdateToast(now);
            UpdateWorldLabel();
            UpdateLastLook();
            if (origin != null && origin.Camera != null) UpdateTakenUp(origin.Camera.transform.position);
        }

        /// <summary>Reads the scan and the link and redraws the card (the editor preview calls it with a chosen time).</summary>
        public void Refresh(float now, long nowUtcMs)
        {
            if (scan == null) return;
            ReconLinkStatus status = scan.Link?.Status ?? ReconLinkStatus.Disconnected;
            bool fresh = scan.Link != null && status.Connected;
            bool swapped = scan.SwapCount != _seenSwaps;
            if (swapped)
            {
                _seenSwaps = scan.SwapCount;
                _warningsFullUntil = now + WarningsFullSeconds;
            }
            UpdateFeedback(status, now);
            UpdateHold(status, fresh, now);
            UpdateEarlierRun(status, fresh, now);
            UpdateStarts(status, fresh, now);
            // After the earlier-run decision: a scan held hidden is not announced.
            if (swapped && scan.HasScan && !IsEarlierRunHidden())
                ShowToast((_seenSwaps == 1 ? "Scene loaded" : "Scene updated") + " · " + AgoShort(nowUtcMs - scan.CapturedUtcUnixMs), now);

            var context = new Context
            {
                Linked = scan.Link != null,
                RescanStarting = !float.IsNaN(_startingUntil),
                HandsOff = _holding,
                EarlierRunHidden = IsEarlierRunHidden(),
                AutoPending = _autoSeq != 0 || !float.IsNaN(_autoQueuedUntil),
                LiveScanWatching = _world != null && _world.LastLookText.StartsWith("LAST LOOK", StringComparison.Ordinal), // not while it starts, nor stopped
            };
            string fullWarnings = Warnings(scan, status, true, out _);
            if (fullWarnings != _warningsSeen)
            {
                if (fullWarnings.Length > 0) _warningsFullUntil = now + WarningsFullSeconds;
                _warningsSeen = fullWarnings;
            }
            // Held hidden, the card's point is "SCAN shows it": the warnings stay a count so that line is never cut (D4).
            context.WarningsFull = now < _warningsFullUntil && !context.EarlierRunHidden;

            _view = Describe(scan, context, status, nowUtcMs);
            if (now < _feedbackUntil && _feedback.Length > 0) _view.Detail = _feedback + (_view.Detail.Length > 0 ? "\n" + _view.Detail : "");

            scan.SetChangedParts(fresh && status.State == ReconLinkState.SceneChanged && ShowsOffered(scan, status) ? status.ChangedPartIndices : null);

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
            SetCap(rescanCap, rescanLabel, _view.RescanEnabled ? Ready : CapDisabled, _view.RescanEnabled ? 1f : 0.6f);
            SetCap(autoCap, autoLabel, !_view.AutoEnabled ? CapDisabled : _view.AutoOn ? Violet : CapOff, _view.AutoEnabled ? 1f : 0.6f);
            string autoText = context.AutoPending ? "AUTO: …" : _view.AutoOn ? "AUTO: ON" : "AUTO: OFF";
            if (autoLabel != null && autoText != _autoLabelShown)
            {
                _autoLabelShown = autoText;
                autoLabel.text = autoText;
            }
            UpdateToast(now);
        }

        /// <summary>
        /// Stacks the detail and warnings under the headline, the bar under them, and fits the card's face to what is shown, so
        /// the card is as small as its text and nothing overlaps whatever wraps. With warnings in full the detail keeps one
        /// line, so the card stays within <see cref="MaxHeight"/>. Only when the text or the bar changed.
        /// </summary>
        private void Layout()
        {
            if (headline == null || detail == null || warnings == null) return;
            bool bar = progress != null && progress.gameObject.activeSelf;
            int lines = _view.WarningsFull && _view.Warnings.Length > 0 ? 1 : 99999;
            if (detail.text == _laidDetail && warnings.text == _laidWarnings && bar == _laidBar && lines == _laidDetailLines) return;
            _laidDetail = detail.text;
            _laidWarnings = warnings.text;
            _laidBar = bar;
            _laidDetailLines = lines;
            detail.maxVisibleLines = lines;

            float width = detail.rectTransform.rect.width;
            float y = headline.rectTransform.localPosition.y - HeadlineLine;
            y = Stack(detail, y, width, lines == 1);
            y = Stack(warnings, y, width, false);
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

        private static float Stack(TMP_Text text, float top, float width, bool oneLine)
        {
            Vector3 p = text.rectTransform.localPosition;
            text.rectTransform.localPosition = new Vector3(p.x, top, p.z);
            if (string.IsNullOrEmpty(text.text)) return top;
            float height = oneLine ? text.GetPreferredValues("Ag", width, 0f).y : text.GetPreferredValues(text.text, width, 0f).y;
            return top - height - BlockGap;
        }

        private static void Fit(Transform face, float height)
        {
            if (face == null) return;
            Vector3 p = face.localPosition, s = face.localScale;
            face.localPosition = new Vector3(p.x, -height / 2f, p.z);
            face.localScale = new Vector3(s.x, height, s.z);
        }

        /// <summary>
        /// RESCAN may be pressed (PLAN D5): a fresh status, the PC's pipeline listening, a session calibration ready (a
        /// Femto-only re-scan needs one), and the pipeline at rest: Idle, Delivered, SceneChanged or Failed.
        /// </summary>
        public static bool RescanAllowed(in ReconLinkStatus s) =>
            s.Connected && s.Has(ReconLinkFlags.PipelineListening) && s.Has(ReconLinkFlags.CalibrationReady)
            && (s.State == ReconLinkState.Idle || s.State == ReconLinkState.Delivered || s.State == ReconLinkState.SceneChanged || s.State == ReconLinkState.Failed);

        /// <summary>
        /// The scan drawn is the one the robot offers, so the status's changed-part indices are its parts (uN2): matched by
        /// scan id. Another scan (still loading the offer, or an older file) shows the change in words and highlights nothing.
        /// </summary>
        public static bool ShowsOffered(ReconSceneBridge scan, in ReconLinkStatus s) =>
            scan != null && scan.HasScan && !string.IsNullOrEmpty(s.OfferedScanId) && scan.ScanId == s.OfferedScanId;

        /// <summary>The card for this scan, panel state and link status; pure, so the preview can show every state.</summary>
        public static View Describe(ReconSceneBridge scan, in Context c, in ReconLinkStatus s, long nowUtcMs)
        {
            var v = new View { Progress = float.NaN, Warnings = Warnings(scan, s, c.WarningsFull, out bool full), WarningsFull = full };
            bool connected = c.Linked && s.Connected;
            bool lost = c.Linked && !s.Connected && s.State != ReconLinkState.None;
            v.AutoOn = connected && s.Has(ReconLinkFlags.AutoRescan);
            v.AutoEnabled = connected;
            v.RescanEnabled = connected && RescanAllowed(s) && !c.RescanStarting && !c.HandsOff;
            string text = s.Text ?? "";
            string keep = scan.HasScan ? "the scene shown stays until the new one is ready" : "";
            // The command on a line of its own, in white, so it reads at a glance (vN5).
            const string howToScan = "close this app, then on the PC run (the arm sweeps):\n<color=#FFFFFF><nobr><b>just recon-scan</b></nobr></color>";
            string note = !c.Linked || (!connected && !lost) ? "file only · no scan link to the PC"
                : !connected || s.Has(ReconLinkFlags.Watching) || !Settled(s.State) ? ""
                : c.LiveScanWatching ? "the live scan is watching" : "not watching for changes";

            if (c.HandsOff)
            {
                v.Headline = "HANDS OFF · ARM SWEEPING";
                v.HeadlineColor = Amber;
                v.Detail = Lines("Arm moving on its own (scene scan)",
                    lost ? "link lost: holding until the sweep is surely over" : Step(s) + TimeLeft(s));
                v.Progress = connected ? OverallProgress(s) : float.NaN;
            }
            else if (lost)
            {
                v.Headline = "LINK LOST";
                v.HeadlineColor = Amber;
                v.Detail = Lines(!float.IsNaN(s.FetchProgress) ? "the download is paused"
                        : s.Busy ? "the build may still be running" : "reconnecting to the robot",
                    scan.HasScan ? "the scene shown stays" : "");
            }
            else if (connected && s.FetchFailed)
            {
                v.Headline = "SCAN NOT RECEIVED";
                v.HeadlineColor = Amber;
                // Gave up after ReconScanNetLink.MaxFetchFailures tries: only a new offer restarts it.
                v.Detail = Lines(s.FetchGaveUp ? "run <nobr><b>just recon-deliver</b></nobr> on the PC" : "the download failed · retrying shortly",
                    scan.HasScan ? "the scene shown stays" : "");
                v.Progress = s.FetchGaveUp || float.IsNaN(s.FetchProgress) ? float.NaN : s.FetchProgress;
            }
            else if (connected && !float.IsNaN(s.FetchProgress))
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
                v.Detail = scan.HasScan ? "the new scene fades in when your hand is free" : "";
            }
            else if (c.RescanStarting && !s.Busy)
            {
                v.Headline = "STARTING RE-SCAN…";
                v.HeadlineColor = Busy;
                v.Detail = Lines("waiting for the PC to begin", "the video pauses " + RescanVideoPause + " · the arm stays still");
            }
            else if (connected && s.State == ReconLinkState.Scanning)
            {
                v.Headline = "SCANNING" + TimeHeadline(s);
                v.HeadlineColor = Busy;
                string video = s.Has(ReconLinkFlags.VideoInterrupted) ? "robot camera paused while the cameras record" : "the cameras record";
                v.Detail = Lines(Step(s) + video, text);
                v.Progress = OverallProgress(s);
            }
            else if (connected && s.Busy)
            {
                v.Headline = "BUILDING SCENE" + TimeHeadline(s);
                v.HeadlineColor = Busy;
                string stage = s.State switch
                {
                    ReconLinkState.Copying => "copying the recordings",
                    ReconLinkState.Calibrating => "checking the calibration",
                    ReconLinkState.Building => "fitting the scene",
                    _ => "sending it to the robot",
                };
                v.Detail = Lines(Step(s) + (text.Length > 0 ? stage + ": " + text : stage), keep);
                v.Progress = OverallProgress(s);
            }
            else if (connected && s.State == ReconLinkState.Failed)
            {
                v.Headline = "SCAN FAILED";
                v.HeadlineColor = Failed;
                string reason = ReconLinkStatus.ReasonText(s.Reason);
                v.Detail = Lines(text.Length > 0 && reason.Length > 0 ? reason + ": " + text : reason + text,
                    scan.HasScan ? "the scene shown is the previous scan" : "",
                    v.RescanEnabled ? "tap RESCAN to try again" : "");
            }
            else if (connected && s.State == ReconLinkState.SceneChanged)
            {
                v.Headline = "SCENE CHANGED";
                v.HeadlineColor = Changed;
                string named = ShowsOffered(scan, s) ? scan.DescribeParts(s.ChangedPartIndices, 4) : "";
                string what = named.Length > 0
                    ? "changed: " + named + "\n" + DimRun + "yellow = changed since the scan" + DimEnd
                    : text.Length > 0 ? text : "the cameras see something the scan does not";
                string action = s.Reason == ReconLinkReason.AutoRescanSoon && !float.IsNaN(s.EtaSeconds)
                    ? $"auto re-scan in {Mathf.Max(0, Mathf.CeilToInt(s.EtaSeconds))} s (video pauses {RescanVideoPause})\n<nobr>tap AUTO to turn auto re-scan off</nobr>"
                    : s.Has(ReconLinkFlags.AutoRescan) ? "auto re-scan starts when the arm rests"
                    : v.RescanEnabled ? "tap RESCAN to re-scan (the arm stays still)"
                    : s.Has(ReconLinkFlags.CalibrationReady) ? "re-scan from the PC" : howToScan;
                v.Detail = Lines(what, action);
                v.RescanOffered = v.RescanEnabled;
            }
            else if (connected && s.State == ReconLinkState.ScanNeeded && s.Reason == ReconLinkReason.CloseHeadsetApp)
            {
                v.Headline = "CLOSE THIS APP TO SCAN";
                v.HeadlineColor = Amber;
                v.Detail = Lines("the PC's full scan sweeps the arm and starts once this app is closed",
                    DimRun + "it waits up to 3 min · keep the arm's workspace clear" + DimEnd);
            }
            else if (c.EarlierRunHidden && scan.HasScan && !scan.Visible)
            {
                v.Headline = "SCENE HIDDEN";
                v.HeadlineColor = Dim;
                // The first line stands alone: with the warnings in full the detail keeps only it.
                v.Detail = Lines("from before the robot restarted",
                    $"recorded {ReconSceneBridge.Duration(nowUtcMs - scan.CapturedUtcUnixMs)} ago · SCAN shows it" + (v.RescanEnabled ? " · RESCAN for a new one" : ""));
            }
            else if (!scan.HasScan)
            {
                bool newPlace = connected && s.State == ReconLinkState.ScanNeeded;
                v.Headline = newPlace ? "NEW PLACE · SCAN NEEDED" : "NO SCENE SCAN";
                v.HeadlineColor = Amber;
                v.Detail = scan.Status.Length > 0 ? "the scan file was refused (below)" : howToScan;
            }
            else if (connected && s.State == ReconLinkState.ScanNeeded)
            {
                v.Headline = "NEW PLACE · SCAN NEEDED";
                v.HeadlineColor = Amber;
                v.Detail = Lines(s.Reason == ReconLinkReason.NoSessionCalibration ? "no calibration for this session yet" : "the scene shown is from somewhere else",
                    howToScan);
            }
            else
            {
                v.Headline = scan.Visible ? "SCENE" : "SCENE HIDDEN";
                v.HeadlineColor = scan.Visible ? Normal : Dim;
                string age = "recorded " + AgoShort(nowUtcMs - scan.CapturedUtcUnixMs) + " " + DimRun + "<nobr>· " + scan.ScanId + "</nobr>" + DimEnd;
                v.Detail = scan.Visible ? age : Lines(age, "tap SCAN to show it");
            }
            if (note.Length > 0) v.Detail = Lines(v.Detail, DimRun + note + DimEnd);
            return v;
        }

        /// <summary>
        /// The calibration, joint offsets and a refused file, one line each: amber with "▲" only for what changes what to
        /// trust (an offset of a centimetre or more, a failed calibration check, a refused file), plain otherwise. Collapsed
        /// to a count when <paramref name="full"/> is false.
        /// </summary>
        private static string Warnings(ReconSceneBridge scan, in ReconLinkStatus s, bool full, out bool shownFull)
        {
            string calibration = scan.CalibrationWarning;
            if (calibration.Length == 0 && s.Connected && s.Has(ReconLinkFlags.Warning) && s.Busy) calibration = "a camera calibration check failed: the new scan may sit a few mm off";
            int count = 0, amber = 0;
            var lines = "";
            Add(ref lines, calibration, true, ref count, ref amber);
            Add(ref lines, scan.OffsetWarning, scan.OffsetAmber, ref count, ref amber);
            Add(ref lines, scan.Status.Length > 0 ? "scan file refused: " + scan.Status : "", true, ref count, ref amber);
            shownFull = full && count > 0;
            if (count == 0 || full) return lines;
            string n = count == 1 ? "1 warning" : count + " warnings";
            return amber > 0 ? $"<color={AmberHex}>▲ {n}</color>" : DimRun + n + DimEnd;
        }

        /// <summary>A state with a scene to watch: not watching is worth a line only then, not while a scan runs.</summary>
        private static bool Settled(ReconLinkState state) =>
            state == ReconLinkState.Idle || state == ReconLinkState.Delivered || state == ReconLinkState.SceneChanged;

        private static void Add(ref string lines, string warning, bool isAmber, ref int count, ref int amber)
        {
            if (string.IsNullOrEmpty(warning)) return;
            count++;
            if (isAmber) amber++;
            string line = isAmber ? $"<color={AmberHex}>▲</color> {warning}" : "· " + warning; // the bullet amber, the words in the body colour (V6)
            lines = lines.Length > 0 ? lines + "\n" + line : line;
        }

        /// <summary>The pipeline's stage, 1 to 5, or 0 when none runs.</summary>
        private static int StepIndex(in ReconLinkStatus s) => s.State switch
        {
            ReconLinkState.Scanning => 1,
            ReconLinkState.Copying => 2,
            ReconLinkState.Calibrating => 3,
            ReconLinkState.Building => 4,
            ReconLinkState.Delivering => 5,
            _ => 0,
        };

        /// <summary>"step 2 of 5 · " for the pipeline's five stages, "" otherwise.</summary>
        private static string Step(in ReconLinkStatus s)
        {
            int step = StepIndex(s);
            return step > 0 ? $"step {step} of 5 · " : "";
        }

        /// <summary>One time in the headline (U5): " · ~0:15 left" when the ETA is known, else " · 0:35 so far".</summary>
        private static string TimeHeadline(in ReconLinkStatus s) =>
            !float.IsNaN(s.EtaSeconds) ? " · ~" + Clock(s.EtaSeconds) + " left"
            : !float.IsNaN(s.ElapsedSeconds) ? " · " + Clock(s.ElapsedSeconds) + " so far" : "";

        private static string TimeLeft(in ReconLinkStatus s) =>
            !float.IsNaN(s.EtaSeconds) ? "~" + Clock(s.EtaSeconds) + " left"
            : !float.IsNaN(s.ElapsedSeconds) ? Clock(s.ElapsedSeconds) + " so far" : "";

        /// <summary>
        /// One bar over the whole run (U5): each of the five stages a fifth, filled within the current one from its elapsed
        /// and ETA (the protocol's times are the stage's), from the stage's start when they are unknown. NaN outside a run.
        /// </summary>
        public static float OverallProgress(in ReconLinkStatus s)
        {
            int step = StepIndex(s);
            if (step == 0) return float.NaN;
            float within = 0f;
            if (!float.IsNaN(s.ElapsedSeconds) && !float.IsNaN(s.EtaSeconds) && s.ElapsedSeconds + s.EtaSeconds > 0f)
                within = Mathf.Clamp01(s.ElapsedSeconds / (s.ElapsedSeconds + s.EtaSeconds));
            return (step - 1 + within) / 5f;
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

        // ---- what the panel decides ----

        /// <summary>Hands off while a fresh status says the arm sweeps, and for a while after the link drops mid-sweep.</summary>
        private void UpdateHold(in ReconLinkStatus s, bool fresh, float now)
        {
            if (fresh)
            {
                _lastArmMoves = s.Has(ReconLinkFlags.ArmMoves);
                if (_lastArmMoves) _lastArmMovesTime = now;
            }
            bool hold = fresh ? _lastArmMoves : _lastArmMoves && scan.Link != null && now - _lastArmMovesTime < HoldAfterLostSeconds;
            _holding = hold;
            if (operatorBridge != null && operatorBridge.HoldForScan != hold) operatorBridge.HoldForScan = hold;
        }

        private bool IsEarlierRunHidden() =>
            _earlierHiddenId != null && scan != null && scan.HasScan && !scan.Visible && _earlierHiddenId == scan.ScanId;

        /// <summary>The loader asks, as a scan swaps in, whether to hold it hidden: an earlier run's scan is (PLAN D4).</summary>
        private bool HideOnSwap(string scanId)
        {
            ReconLinkStatus s = scan.Link?.Status ?? ReconLinkStatus.Disconnected;
            if (!s.Connected || !s.Has(ReconLinkFlags.OfferFromEarlierRun) || scanId != s.OfferedScanId || scanId == _earlierDecidedId) return false;
            _earlierDecidedId = scanId;
            if (NoChangeSeen(s, true)) return false; // the change detector already vouches for it
            _earlierHiddenId = scanId;
            return true;
        }

        /// <summary>
        /// The change detector watched this scan and reports no change, so an earlier run's scan still matches the scene
        /// (PLAN D4). RobotHost sets Watching only while the detector's scan is the offered one (watch.json's sha equals the
        /// offer's), so Watching at rest (Idle or Delivered) with no SceneChanged means "watched, no change, for this scan".
        /// Never in ScanNeeded, a scan running, Failed or SceneChanged.
        /// </summary>
        private static bool NoChangeSeen(in ReconLinkStatus s, bool fresh) =>
            fresh && s.Has(ReconLinkFlags.Watching) && (s.State == ReconLinkState.Idle || s.State == ReconLinkState.Delivered);

        private void UpdateEarlierRun(in ReconLinkStatus s, bool fresh, float now)
        {
            if (!scan.HasScan) return;
            string id = scan.ScanId;
            // Loaded before the link was fresh, then told it is an earlier run's: hide it once.
            if (fresh && s.Has(ReconLinkFlags.OfferFromEarlierRun) && id == s.OfferedScanId && id != _earlierDecidedId)
            {
                _earlierDecidedId = id;
                if (!NoChangeSeen(s, fresh))
                {
                    _earlierHiddenId = id;
                    if (scan.Visible) scan.Visible = false;
                }
            }
            if (_earlierHiddenId == null) return;
            if (_earlierHiddenId != id || scan.Visible)
            {
                _earlierHiddenId = null; // a newer scan, or the operator showed it
                return;
            }
            if (NoChangeSeen(s, fresh))
            {
                _earlierHiddenId = null;
                scan.Visible = true;
                ShowToast("Earlier scene shown · no change seen", now);
            }
        }

        /// <summary>A re-scan starting: ends the wait after "accepted", and names who started it (U3).</summary>
        private void UpdateStarts(in ReconLinkStatus s, bool fresh, float now)
        {
            if (!float.IsNaN(_startingUntil))
            {
                if (fresh && s.Busy) _startingUntil = float.NaN;
                else if (now >= _startingUntil)
                {
                    _startingUntil = float.NaN;
                    SetFeedback("the re-scan did not start: try again, or check the PC", now, 8f);
                }
            }
            if (!fresh) return;
            if (s.State == ReconLinkState.Scanning && _lastFreshState != ReconLinkState.Scanning && _lastFreshState != ReconLinkState.None)
            {
                string who = now - _operatorAskedAt < 60f ? "Re-scan started: you asked"
                    : s.Has(ReconLinkFlags.AutoTriggered) ? "Auto re-scan started: the scene changed"
                    : "Scan started from the PC";
                ShowToast(who, now);
                // A scan runs: an earlier press's "no answer" or "did not start" no longer holds.
                _rescanSeq = 0;
                _rescanQueuedUntil = float.NaN;
                _feedback = "";
            }
            _lastFreshState = s.State;
        }

        /// <summary>The hand is busy (driving within the last second, or near a control): a new scan waits to swap in.</summary>
        private void UpdateHand(float now)
        {
            if (operatorBridge != null && operatorBridge.Clutch != null && operatorBridge.Clutch.IsEngaged) _lastDriveTime = now;
            bool busy = now - _lastDriveTime < DriveBusySeconds || FingertipNearControl();
            if (scan.DeferSwap != busy) scan.DeferSwap = busy;
        }

        private bool FingertipNearControl()
        {
            if (origin == null || handNear == null || handNear.Length == 0) return false;
            if (_hands == null || !_hands.running) _hands = FingertipPress.FindHands();
            if (_hands == null) return false;
            Transform space = origin.TrackablesParent != null ? origin.TrackablesParent : origin.transform;
            return Near(_hands.leftHand, space) || Near(_hands.rightHand, space);
        }

        private bool Near(XRHand hand, Transform space)
        {
            if (!hand.isTracked || !hand.GetJoint(XRHandJointID.IndexTip).TryGetPose(out Pose tip)) return false;
            Vector3 world = space.TransformPoint(tip.position);
            float limit = NearControlMetres * NearControlMetres;
            foreach (Transform t in handNear)
                if (t != null && (t.position - world).sqrMagnitude < limit) return true;
            return false;
        }

        // ---- the buttons ----

        private void HandlePresses(float now)
        {
            IReconScanLink link = scan.Link;
            _rescanPress ??= new FingertipPress(0.022f, 0.012f, 0.05f, 0.6f);
            _autoPress ??= new FingertipPress(0.022f, 0.012f, 0.05f, 0.6f);
            if (rescanCap != null && _rescanPress.Update(rescanCap, origin))
            {
                if (_view.RescanEnabled && link != null) PressRescan(link, now);
                else
                {
                    ReconLinkStatus s = link?.Status ?? ReconLinkStatus.Disconnected;
                    SetFeedback(link == null || !s.Connected ? "RESCAN needs the robot's scan link"
                        : _holding ? "the arm is sweeping: wait for the scan to finish"
                        : !float.IsNaN(_startingUntil) ? "the re-scan is starting"
                        : s.Busy ? "a scan is already running"
                        : !s.Has(ReconLinkFlags.CalibrationReady) || s.State == ReconLinkState.ScanNeeded ? "a full scan from the PC comes first"
                        : "the PC's scan pipeline is not listening", now);
                }
                _nextRefresh = 0f;
            }
            if (autoCap != null && _autoPress.Update(autoCap, origin))
            {
                if (_view.AutoEnabled && link != null)
                {
                    PressAuto(link, !_view.AutoOn, now);
                }
                else SetFeedback("AUTO needs the robot's scan link", now);
                _nextRefresh = 0f;
            }
        }

        private void PressRescan(IReconScanLink link, float now)
        {
            _operatorAskedAt = now; // a late Accepted is still the operator's, not "started from the PC" (uN6)
            _rescanSeq = 0;
            _rescanQueuedUntil = now + FeedbackSeconds;
            SendQueued(link, now);
            SetFeedback("re-scan asked for…", now, 30f);
        }

        /// <summary>AUTO pressed, wanting <paramref name="want"/> (the editor preview calls it; the fingertip press does the same).</summary>
        public void PressAuto(bool want, float now)
        {
            if (scan != null && scan.Link != null) PressAuto(scan.Link, want, now);
        }

        private void PressAuto(IReconScanLink link, bool want, float now)
        {
            _autoWant = want;
            _autoSeq = 0;
            _autoQueuedUntil = now + FeedbackSeconds;
            SendQueued(link, now);
            SetFeedback(want ? "auto re-scan on: waiting for the robot…" : "auto re-scan off: waiting for the robot…", now, 30f);
        }

        /// <summary>
        /// Sends a queued press: the side channel takes one request at a time and none before the first status, so a press
        /// it refuses waits here (each refresh) for up to <see cref="FeedbackSeconds"/>. RESCAN goes first; AUTO waits for it.
        /// </summary>
        private void SendQueued(IReconScanLink link, float now)
        {
            if (!float.IsNaN(_rescanQueuedUntil))
            {
                uint seq = link.RequestRescan();
                if (seq != 0)
                {
                    _rescanSeq = seq;
                    _rescanSentAt = now;
                    _rescanQueuedUntil = float.NaN;
                }
                else if (now >= _rescanQueuedUntil)
                {
                    _rescanQueuedUntil = float.NaN;
                    SetFeedback("the robot is not taking requests: try again, or re-scan from the PC", now, 6f);
                }
            }
            if (!float.IsNaN(_autoQueuedUntil) && float.IsNaN(_rescanQueuedUntil))
            {
                uint seq = link.RequestAutoRescan(_autoWant);
                if (seq != 0)
                {
                    _autoSeq = seq;
                    _autoSentAt = now;
                    _autoQueuedUntil = float.NaN;
                }
                else if (now >= _autoQueuedUntil)
                {
                    _autoQueuedUntil = float.NaN;
                    SetFeedback("AUTO: the robot is not taking requests: try again", now, 6f);
                }
            }
        }

        /// <summary>The operator's re-scan was accepted: the card says STARTING RE-SCAN until the pipeline reports Busy (the preview calls it).</summary>
        public void MarkRescanAccepted(float now)
        {
            _operatorAskedAt = now;
            _startingUntil = now + StartTimeoutSeconds;
        }

        /// <summary>Puts a button's answer on the card for <see cref="FeedbackSeconds"/> (or <paramref name="seconds"/>).</summary>
        public void SetFeedback(string line, float now, float seconds = FeedbackSeconds)
        {
            _feedback = line ?? "";
            _feedbackUntil = now + seconds;
        }

        /// <summary>A request out longer than this has surely been answered or lost; the side channel's time-out comes first.</summary>
        private const float RequestGiveUpSeconds = 10f;

        private void UpdateFeedback(in ReconLinkStatus s, float now)
        {
            IReconScanLink link = scan.Link;
            if (link == null)
            {
                _rescanSeq = _autoSeq = 0;
                _rescanQueuedUntil = _autoQueuedUntil = float.NaN;
                return;
            }
            SendQueued(link, now);
            uint timedOut = link.ReconRequestTimedOut;

            if (_rescanSeq != 0)
            {
                if (s.Connected && s.LastSequence == _rescanSeq && s.LastOutcome != ReconRequestOutcome.None)
                {
                    _rescanSeq = 0;
                    if (s.LastOutcome == ReconRequestOutcome.Accepted)
                    {
                        MarkRescanAccepted(now);
                        SetFeedback("re-scan accepted", now);
                    }
                    else
                    {
                        SetFeedback(s.LastOutcome switch
                        {
                            ReconRequestOutcome.Busy => "busy: a scan is already running",
                            ReconRequestOutcome.Unavailable => s.Has(ReconLinkFlags.CalibrationReady)
                                ? "the PC's scan pipeline is not listening" : "a full scan from the PC comes first",
                            _ => "re-scan refused",
                        }, now);
                    }
                }
                else if (timedOut == _rescanSeq || now - _rescanSentAt > RequestGiveUpSeconds)
                {
                    _rescanSeq = 0;
                    SetFeedback("no answer from the robot: try again, or re-scan from the PC", now, 6f);
                }
            }

            if (_autoSeq != 0)
            {
                if (s.Connected && s.LastSequence == _autoSeq && s.LastOutcome != ReconRequestOutcome.None)
                {
                    _autoSeq = 0;
                    SetFeedback(s.LastOutcome != ReconRequestOutcome.Accepted ? "AUTO refused by the robot"
                        : s.Has(ReconLinkFlags.AutoRescan) ? "auto re-scan on: after a change, once the arm rests" : "auto re-scan off", now);
                }
                else if (timedOut == _autoSeq || now - _autoSentAt > RequestGiveUpSeconds)
                {
                    _autoSeq = 0;
                    SetFeedback("AUTO: no answer from the robot · try again", now, 6f);
                }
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

        /// <summary>RESCAN offered: its cap pulses once a second between its ready lavender and the change yellow.</summary>
        private void PulseRescan(float now)
        {
            if (!_view.RescanOffered || rescanCap == null) return;
            float k = 0.5f + 0.5f * Mathf.Sin(now * 2f * Mathf.PI);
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
