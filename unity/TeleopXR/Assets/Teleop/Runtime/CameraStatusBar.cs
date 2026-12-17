using System.Diagnostics;
using Teleop.Bridge;
using TMPro;
using UnityEngine;

// C# 9: block-scoped namespace only, like the rest of unity/.
namespace Teleop.XR
{
    /// <summary>
    /// The status strip under the lab's camera display: is the feed live, how fast is it arriving,
    /// what does a decode cost, and is the robot connected.
    ///
    /// <para><b>Display only.</b> It reads <see cref="CameraFeedBridge"/>'s public counters and
    /// <see cref="JetRoverOperatorBridge.Status"/> four times a second and writes text and two lamp
    /// colours. It never touches the stream or the robot.</para>
    ///
    /// <para><b>The numbers are counts, not metrics.</b></para>
    /// <list type="bullet">
    /// <item>fps is frames shown over the last whole second or more.</item>
    /// <item>decode is <c>LastDecodeMilliseconds</c>, the <c>LoadImage</c> time.</item>
    /// </list>
    /// <para>No smoothing coefficient, nothing recorded. Camera latency belongs to Bridge's
    /// <c>camera_*</c> metrics (docs/metrics.md §9), not to a display. It reads only Bridge types:
    /// this assembly never references Core (unity/CLAUDE.md).</para>
    ///
    /// <para>Timing uses <see cref="Stopwatch"/>, never <c>Time.time</c> (unity/CLAUDE.md). After
    /// <c>Start</c> nothing allocates: TMP's numeric <c>SetText</c> overloads are allocation-free in
    /// players, and the fixed strings are set only when the state changes.</para>
    ///
    /// <para><b>Scene scans.</b> While the scan pipeline says the robot's video is down for a scan
    /// (<see cref="ReconLinkFlags.VideoInterrupted"/> in a fresh status from <see cref="recon"/>'s link),
    /// the strip says PAUSED instead of NO SIGNAL or FROZEN, and <see cref="pausedNotice"/>, over the
    /// screen, says why and for how long: "Paused for a scene scan · back in ~0:20". Before an automatic
    /// re-scan (SceneChanged with AutoRescanSoon) the same notice counts it down: "Auto re-scan in 5 s ·
    /// video pauses ~20 s".</para>
    /// </summary>
    public sealed class CameraStatusBar : MonoBehaviour
    {
        private static readonly int BaseColorId = Shader.PropertyToID("_BaseColor");
        private static readonly int ColorId = Shader.PropertyToID("_Color");

        [SerializeField] private CameraFeedBridge feed;
        [SerializeField] private OperatorBridgeBase robot;
        [SerializeField] private Renderer screen;
        [SerializeField] private TMP_Text feedLabel;
        [SerializeField] private TMP_Text numbersLabel;
        [SerializeField] private TMP_Text linkLabel;
        [SerializeField] private Renderer liveDot;
        [Tooltip("The scene scan's loader, whose link says when the video pauses for a scan; optional.")]
        [SerializeField] private ReconSceneBridge recon;
        [Tooltip("Over the screen: why the video is paused, shown only then.")]
        [SerializeField] private TMP_Text pausedNotice;

        [SerializeField] private Color liveColor = new Color(1f, 0.18f, 0.2f);
        [SerializeField] private Color idleColor = new Color(0.3f, 0.32f, 0.36f);

        private const double RefreshSeconds = 0.25;
        private const double FrozenAfterSeconds = 1.0;

        private MaterialPropertyBlock _block;
        private long _nextRefresh;
        private long _windowStartTicks;
        private long _windowStartFrames;
        private long _lastFrames;
        private long _lastNewFrameTicks;
        private float _fps;
        private int _feedState = -1;
        private int _linkState = -1;
        private bool _dotOn;

        private void Start()
        {
            if (feed == null) feed = FindAnyObjectByType<CameraFeedBridge>();
            if (robot == null) robot = FindAnyObjectByType<OperatorBridgeBase>();
            if (robot == null)
            {
                UnityEngine.Debug.LogWarning("CameraStatusBar: no robot bridge in the scene; status strip disabled.", this);
                enabled = false;
                return;
            }

            // No camera (the FR3 Duo's, simulated, has none yet): the strip says so and still shows the robot link.

            _block = new MaterialPropertyBlock();
            long now = Stopwatch.GetTimestamp();
            _windowStartTicks = now;
            _lastNewFrameTicks = now;
        }

        /// <summary>
        /// Shows the notice over the screen while the scan pipeline has the camera, with its time left, and hides it otherwise;
        /// true while paused. <see cref="Update"/> calls it, and so does the editor's preview, where Update does not run.
        /// </summary>
        public bool RefreshScanPause()
        {
            ReconLinkStatus scan = recon != null && recon.Link != null ? recon.Link.Status : default;
            bool paused = scan.Connected && scan.Has(ReconLinkFlags.VideoInterrupted);
            // An automatic re-scan counting down (D2): said where the video is about to stop, not only on the scene card.
            bool soon = !paused && scan.Connected && scan.State == ReconLinkState.SceneChanged
                && scan.Reason == ReconLinkReason.AutoRescanSoon && !float.IsNaN(scan.EtaSeconds);
            if (pausedNotice != null)
            {
                bool show = paused || soon;
                if (pausedNotice.gameObject.activeSelf != show) pausedNotice.gameObject.SetActive(show);
                if (soon)
                {
                    pausedNotice.SetText("Auto re-scan in {0:0} s\n<size=70%>video pauses " + ReconScenePanel.RescanVideoPause + "</size>", Mathf.Max(0, Mathf.CeilToInt(scan.EtaSeconds)));
                }
                else if (paused)
                {
                    float eta = scan.EtaSeconds;
                    if (float.IsNaN(eta) || eta <= 0f)
                    {
                        pausedNotice.SetText("Paused for a scene scan\n<size=70%>back shortly</size>");
                    }
                    else
                    {
                        int seconds = Mathf.CeilToInt(eta);
                        // TMP's numeric format is decimals, not padding: the seconds' two digits go in apart.
                        pausedNotice.SetText("Paused for a scene scan\n<size=70%>back in ~{0:0}:{1:0}{2:0}</size>", seconds / 60, seconds % 60 / 10, seconds % 10);
                    }
                }
            }
            return paused;
        }

        private void Update()
        {
            long now = Stopwatch.GetTimestamp();
            if (now < _nextRefresh)
            {
                return;
            }

            _nextRefresh = now + (long)(RefreshSeconds * Stopwatch.Frequency);

            long frames = feed != null ? feed.FramesShown : 0;
            if (frames != _lastFrames)
            {
                _lastFrames = frames;
                _lastNewFrameTicks = now;
            }

            double windowSeconds = (now - _windowStartTicks) / (double)Stopwatch.Frequency;
            if (windowSeconds >= 1.0)
            {
                _fps = (float)((frames - _windowStartFrames) / windowSeconds);
                _windowStartFrames = frames;
                _windowStartTicks = now;
            }

            // The scan pipeline took the camera (docs/recon-scan-delivery.md): say so, not NO SIGNAL.
            bool paused = RefreshScanPause();

            // 0 no signal yet, 1 live, 2 frozen (frames came, then stopped), 3 feed component off,
            // 4 no camera, 5 paused for a scene scan.
            int feedState = paused ? 5
                : feed == null ? 4
                : !feed.isActiveAndEnabled ? 3
                : frames == 0 ? 0
                : (now - _lastNewFrameTicks) / (double)Stopwatch.Frequency > FrozenAfterSeconds ? 2
                : 1;

            if (feedState != _feedState)
            {
                _feedState = feedState;
                if (feedLabel != null)
                {
                    feedLabel.text = feedState == 1 ? "LIVE  ·  " + feed.FeedName
                        : feedState == 2 ? "FROZEN  ·  no new frames"
                        : feedState == 3 ? "FEED OFF"
                        : feedState == 4 ? "NO CAMERA  ·  the simulated robot has none"
                        : feedState == 5 ? "PAUSED  ·  scene scan"
                        : "NO SIGNAL  ·  waiting for " + (feed != null ? feed.FeedName : "the robot camera");
                }
            }

            if (numbersLabel != null)
            {
                Texture texture = screen != null ? screen.sharedMaterial.mainTexture : null;
                int width = feedState == 0 || texture == null ? 0 : texture.width;
                int height = feedState == 0 || texture == null ? 0 : texture.height;
                numbersLabel.SetText("{0:0} fps   decode {1:1} ms   {2:0}x{3:0}",
                    feedState == 1 ? _fps : 0f, feed != null ? (float)feed.LastDecodeMilliseconds : 0f, width, height);
            }

            OperatorBridgeBase.ConnectionStatus status = robot.Status;
            int linkState = (int)status;
            if (linkState != _linkState && linkLabel != null)
            {
                _linkState = linkState;
                linkLabel.text = status == OperatorBridgeBase.ConnectionStatus.Connected ? "ROBOT CONNECTED"
                    : status == OperatorBridgeBase.ConnectionStatus.Stale ? "ROBOT CONNECTION LOST"
                    : "ROBOT NOT CONNECTED";
            }

            // The LIVE dot blinks while frames arrive, like a recording light, and is grey otherwise.
            _dotOn = feedState == 1 && !_dotOn;
            if (liveDot != null)
            {
                Color color = feedState == 1 ? (_dotOn ? liveColor : liveColor * 0.35f) : idleColor;
                liveDot.GetPropertyBlock(_block);
                _block.SetColor(BaseColorId, color);
                _block.SetColor(ColorId, color);
                liveDot.SetPropertyBlock(_block);
            }
        }
    }
}
