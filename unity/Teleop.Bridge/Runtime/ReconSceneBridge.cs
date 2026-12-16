using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Threading.Tasks;
using Teleop.Core.Reconstruction;
using UnityEngine;
using Debug = UnityEngine.Debug;

// C# 9: block-scoped namespace only, like the rest of unity/.
namespace Teleop.Bridge
{
    /// <summary>
    /// Draws the scene scan the PC pushed to the app (docs/adr/0040 amendment 3, item 6; the file is docs/recon-scan-format.md).
    /// <para><b>The file</b> is <c>Application.persistentDataPath/recon/current.tscan</c> (<c>just push-galaxy-scene</c> writes
    /// it beside the file and renames it in, so a half-written file is never seen). It is checked about once a second; a file
    /// whose size or time changed is read and decoded by Core's <see cref="ReconScanDecoder"/> on a worker thread, with the
    /// points converted there too. The meshes and textures are then uploaded on the main thread, one part a frame, under a
    /// hidden root that replaces the old scan only when it is complete. A file Core refuses leaves the old scan drawn and
    /// says why in <see cref="Status"/>; it is not retried until it changes again.</para>
    /// <para><b>Where.</b> This transform sits at the robot's root frame: the arm's base anchor, where the editor setup puts
    /// the world twin (<c>SerialChainWorldTwin</c>) too. Parts are its children, in the file's base frame converted by
    /// <see cref="CoordConversion"/> (see <see cref="ReconSceneMeshes"/> for axes, winding and the violet tag).</para>
    /// <para><b>Shown</b> when <see cref="Visible"/> and a scan is loaded; while shown, <see cref="hideWhileShown"/> (the lab
    /// bench's top) is hidden so the scanned table is not drawn inside the modelled one. Only renderers: whatever sits on
    /// the bench, its buttons included, stays where it is and keeps working.</para>
    /// <para><b>Joint offsets.</b> A scan is placed with its own joint calibration, the arm with the app's profile; when they
    /// differ by more than <see cref="ReconScanJointCheck.DefaultToleranceDegrees"/> the arm is drawn centimetres off the
    /// scan, and <see cref="OffsetWarning"/> says by how much.</para>
    /// </summary>
    public sealed class ReconSceneBridge : MonoBehaviour
    {
        public const string FolderName = "recon";
        public const string FileName = "current.tscan";

        [Tooltip("URP Unlit with culling off: every part's material is a copy of it (the editor setup makes it).")]
        [SerializeField] private Material unlitTemplate;
        [Tooltip("Hidden while a scan is shown: the modelled bench's top, which the scanned table replaces. Renderers only.")]
        [SerializeField] private Renderer[] hideWhileShown = new Renderer[0];
        [SerializeField] private bool visibleAtStart = true;
        [Tooltip("How often the file's size and time are checked, in seconds.")]
        [SerializeField, Min(0.2f)] private float pollSeconds = 1f;

        private sealed class Prepared
        {
            public ReconScan Scan;
            public ReconPreparedPart[] Parts;
            public double ReadMs, DecodeMs;
            public long FileBytes;
        }

        private string _path;
        private float _nextPoll;
        private (long Length, DateTime Time) _seen;
        private Task<Prepared> _pending;
        private Prepared _building;
        private int _buildIndex;
        private Transform _buildRoot;
        private readonly List<ReconBuiltPart> _buildParts = new List<ReconBuiltPart>();
        private double _buildMs;

        private Transform _root;
        private readonly List<ReconBuiltPart> _parts = new List<ReconBuiltPart>();
        private bool[] _hiddenWasEnabled = new bool[0];
        private bool _benchHidden;
        private bool _visible;

        /// <summary>The scan drawn now, or null.</summary>
        public ReconScan Scan { get; private set; }

        public bool HasScan => Scan != null;

        /// <summary>The operator's toggle. The scan is drawn when this is on and one is loaded.</summary>
        public bool Visible
        {
            get => _visible;
            set
            {
                _visible = value;
                ApplyVisibility();
            }
        }

        /// <summary>Empty when all is well; otherwise what went wrong with the last file (the scan drawn stays).</summary>
        public string Status { get; private set; } = "";

        public bool Loading => _pending != null || _building != null;

        /// <summary>The joint check against the app's profile, for <see cref="Scan"/>.</summary>
        public ReconScanJointCheck JointCheck { get; private set; }

        /// <summary>Empty, or a short line saying which joint differs from the app's profile and by how much.</summary>
        public string OffsetWarning { get; private set; } = "";

        public int TriangleCount { get; private set; }
        public long TextureBytes { get; private set; }

        /// <summary>When the scan was built, from the file; 0 without a scan.</summary>
        public long BuiltUtcUnixMs => Scan?.BuiltUtcUnixMs ?? 0;

        /// <summary>When the scene was recorded (the newest camera frame the scan used), from the file; 0 without a scan.</summary>
        public long CapturedUtcUnixMs => Scan?.CapturedUtcUnixMs ?? 0;

        /// <summary>The build is named beside the capture only when it came this long after it.</summary>
        public const long BuildLagShownMs = 10 * 60 * 1000;

        /// <summary>"12-03-v6: scene recorded 2 h 10 min ago" (", built 40 min later" when the build lagged over 10 min), or "no scan".</summary>
        public string AgeText => Scan == null ? "no scan" : AgeLine(Scan, DateTimeOffset.UtcNow.ToUnixTimeMilliseconds());

        /// <summary>The age line for <paramref name="scan"/> at <paramref name="nowUtcMs"/>: counted from the capture, not the build.</summary>
        public static string AgeLine(ReconScan scan, long nowUtcMs)
        {
            string line = $"{scan.ScanId}: scene recorded {Ago(nowUtcMs - scan.CapturedUtcUnixMs)}";
            long lag = scan.BuiltUtcUnixMs - scan.CapturedUtcUnixMs;
            return lag > BuildLagShownMs ? $"{line}, built {Duration(lag)} later" : line;
        }

        public static string Ago(long ms)
        {
            if (ms < -60000) return "later than this headset's clock (clock?)";
            if (ms < 60000) return "just now";
            return Duration(ms) + " ago";
        }

        public static string Duration(long ms)
        {
            long min = ms / 60000;
            if (min < 1) return "under a minute";
            if (min < 60) return $"{min} min";
            if (min < 48 * 60) return $"{min / 60} h {min % 60:00} min";
            return $"{min / (24 * 60)} days";
        }

        private void Awake()
        {
            _visible = visibleAtStart;
            _path = Path.Combine(Application.persistentDataPath, FolderName, FileName);
        }

        private void OnDisable() => ShowBench(true);

        private void OnEnable() => ApplyVisibility();

        private void OnDestroy()
        {
            ShowBench(true);
            DropBuild();
            foreach (ReconBuiltPart p in _parts) ReconSceneMeshes.Release(p);
            _parts.Clear();
            if (_root != null) ReconSceneMeshes.Free(_root.gameObject);
        }

        private void Update()
        {
            if (_pending != null && _pending.IsCompleted)
            {
                Task<Prepared> done = _pending;
                _pending = null;
                if (done.IsFaulted || done.IsCanceled)
                {
                    Exception e = done.Exception?.GetBaseException();
                    Refused(e);
                }
                else
                {
                    StartBuild(done.Result);
                }
            }

            if (_building != null)
            {
                BuildNextPart();
                return; // one part a frame; polling waits for the build
            }

            if (_pending == null && Time.unscaledTime >= _nextPoll)
            {
                _nextPoll = Time.unscaledTime + pollSeconds;
                Poll();
            }
        }

        private void Poll()
        {
            var info = new FileInfo(_path);
            if (!info.Exists) return;
            (long, DateTime) stamp = (info.Length, info.LastWriteTimeUtc);
            if (stamp == _seen) return;
            _seen = stamp;
            string path = _path;
            _pending = Task.Run(() => ReadAndPrepare(path));
        }

        /// <summary>Worker thread: the file's bytes, Core's decode, and the parts converted to Unity's axes.</summary>
        private static Prepared ReadAndPrepare(string path)
        {
            var watch = Stopwatch.StartNew();
            byte[] data = File.ReadAllBytes(path);
            double readMs = watch.Elapsed.TotalMilliseconds;
            Prepared p = Prepare(data);
            p.ReadMs = readMs;
            p.DecodeMs = watch.Elapsed.TotalMilliseconds - readMs;
            return p;
        }

        private static Prepared Prepare(byte[] data)
        {
            ReconScan scan = ReconScanDecoder.Decode(data);
            var parts = new List<ReconPreparedPart>();
            foreach (ReconScanPart part in scan.Parts)
            {
                // An optional part is an assumption (an assumed floor or backdrop): never drawn (the format's rule).
                if (!part.Optional) parts.Add(ReconSceneMeshes.Prepare(part));
            }
            return new Prepared { Scan = scan, Parts = parts.ToArray(), FileBytes = data.Length };
        }

        /// <summary>
        /// Decodes and draws <paramref name="data"/> now, on the calling thread, replacing any scan. For the editor preview
        /// (edit mode, where Update does not run). Throws <see cref="ReconScanFormatException"/> for a refused file.
        /// </summary>
        public void LoadNow(byte[] data)
        {
            DropBuild();
            var watch = Stopwatch.StartNew();
            Prepared prepared = Prepare(data);
            prepared.DecodeMs = watch.Elapsed.TotalMilliseconds;
            StartBuild(prepared);
            while (_building != null) BuildNextPart();
            if (Status.Length > 0) throw new ReconScanFormatException(Status);
        }

        private void StartBuild(Prepared prepared)
        {
            if (unlitTemplate == null)
            {
                Refused(new InvalidOperationException("ReconSceneBridge has no unlit template material"));
                return;
            }

            _building = prepared;
            _buildIndex = 0;
            _buildMs = 0;
            _buildParts.Clear();
            var go = new GameObject("scan " + prepared.Scan.ScanId);
            go.SetActive(false);
            _buildRoot = go.transform;
            _buildRoot.SetParent(transform, false);
        }

        private void BuildNextPart()
        {
            var watch = Stopwatch.StartNew();
            try
            {
                if (_buildIndex < _building.Parts.Length)
                {
                    ReconPreparedPart part = _building.Parts[_buildIndex++];
                    _buildParts.Add(ReconSceneMeshes.Build(part, _buildRoot, unlitTemplate));
                    if (part.FacingAgreement < 0.9f)
                        Debug.LogWarning($"[recon] {part.Source.Name}: only {part.FacingAgreement:P0} of its triangles face along their normals (winding?)");
                    _buildMs += watch.Elapsed.TotalMilliseconds;
                    return;
                }
            }
            catch (Exception e)
            {
                DropBuild();
                Refused(e);
                return;
            }

            Swap();
        }

        /// <summary>The finished build replaces the scan drawn.</summary>
        private void Swap()
        {
            Prepared p = _building;
            foreach (ReconBuiltPart old in _parts) ReconSceneMeshes.Release(old);
            _parts.Clear();
            if (_root != null) ReconSceneMeshes.Free(_root.gameObject);

            _root = _buildRoot;
            _parts.AddRange(_buildParts);
            _buildParts.Clear();
            _buildRoot = null;
            _building = null;
            Scan = p.Scan;
            Status = "";

            int triangles = 0;
            long bytes = 0;
            foreach (ReconBuiltPart b in _parts)
            {
                triangles += b.Triangles;
                bytes += b.TextureBytes;
            }
            TriangleCount = triangles;
            TextureBytes = bytes;
            CheckJoints();
            ApplyVisibility();
            string environment = Scan.Environment.Length > 0 ? $" ({Scan.Environment})" : "";
            long now = DateTimeOffset.UtcNow.ToUnixTimeMilliseconds();
            Debug.Log($"[recon] scan '{Scan.ScanId}'{environment}: scene recorded {Ago(now - Scan.CapturedUtcUnixMs)}, built {Ago(now - Scan.BuiltUtcUnixMs)}: " +
                      $"{_parts.Count} of {Scan.Parts.Count} parts drawn, {triangles} triangles, {bytes / (1024.0 * 1024.0):F1} MiB of textures; " +
                      $"read {p.ReadMs:F0} ms, decode {p.DecodeMs:F0} ms, upload {_buildMs:F0} ms over {_parts.Count} frames; " +
                      (OffsetWarning.Length > 0 ? "WARNING " + OffsetWarning : "joint offsets agree with the app's profile"));
        }

        private void DropBuild()
        {
            foreach (ReconBuiltPart b in _buildParts) ReconSceneMeshes.Release(b);
            _buildParts.Clear();
            if (_buildRoot != null) ReconSceneMeshes.Free(_buildRoot.gameObject);
            _buildRoot = null;
            _building = null;
        }

        private void Refused(Exception e)
        {
            string why = e == null ? "unknown error" : e is ReconScanFormatException || e is FormatException ? e.Message : $"{e.GetType().Name}: {e.Message}";
            Status = Scan == null ? $"scan refused: {why}" : $"new scan refused, still drawing '{Scan.ScanId}': {why}";
            Debug.LogError($"[recon] {_path}: {Status}");
        }

        /// <summary>Item 6's check: the scan's joint zeros against the profile the app draws the arm with.</summary>
        private void CheckJoints()
        {
            RobotArmProfileData profile = ConfigLoader.Load("jetrover_arm_profile", "jetrover_arm_profile.json", new RobotArmProfileData());
            int n = profile.Joints.Length;
            var ids = new int[n];
            var zeros = new float[n];
            for (int i = 0; i < n; i++)
            {
                ids[i] = profile.Joints[i].MotorId;
                zeros[i] = profile.Joints[i].ZeroOffsetRadians * Mathf.Rad2Deg;
            }

            ReconScanJointCheck check = ReconScanJointCheck.Compare(Scan, ids, zeros);
            JointCheck = check;
            if (!check.ShouldWarn)
            {
                OffsetWarning = "";
                return;
            }

            string worst = check.WorstMotorId < 0 ? "" : $"{check.WorstRole} {check.WorstDifferenceDegrees:+0.0;-0.0} deg";
            string others = check.JointsOver > 1 ? $" (+{check.JointsOver - 1} more)" : "";
            string missing = check.JointsMissing > 0 ? $", {check.JointsMissing} unknown joint(s)" : "";
            OffsetWarning = $"joint offsets differ: {worst}{others}{missing}";
        }

        private void ApplyVisibility()
        {
            // Not isActiveAndEnabled: the editor preview (LoadNow in edit mode) never enables the component's callbacks.
            bool shown = _visible && Scan != null && enabled && gameObject.activeInHierarchy;
            if (_root != null) _root.gameObject.SetActive(shown);
            ShowBench(!shown);
        }

        private void ShowBench(bool show)
        {
            if (show == !_benchHidden) return;
            if (!show)
            {
                _hiddenWasEnabled = new bool[hideWhileShown.Length];
                for (int i = 0; i < hideWhileShown.Length; i++)
                {
                    if (hideWhileShown[i] == null) continue;
                    _hiddenWasEnabled[i] = hideWhileShown[i].enabled;
                    hideWhileShown[i].enabled = false;
                }
            }
            else
            {
                for (int i = 0; i < hideWhileShown.Length && i < _hiddenWasEnabled.Length; i++)
                {
                    if (hideWhileShown[i] != null) hideWhileShown[i].enabled = _hiddenWasEnabled[i];
                }
            }
            _benchHidden = !show;
        }
    }
}
