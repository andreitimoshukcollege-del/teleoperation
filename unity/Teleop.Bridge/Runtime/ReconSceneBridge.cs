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
    /// the bench stays and keeps working.</para>
    /// <para><b>Lifted controls.</b> The scanned table is not exactly the modelled bench: it can stand a few millimetres
    /// above it and would half bury the bench's controls (their flat labels first). While a scan is shown, each of
    /// <see cref="liftWhileShown"/> (a button or slider with its labels, as one transform) is raised to stand on the scanned
    /// surface under it: the 90th percentile of the heights of the scan's upward-facing vertices inside its footprint, plus
    /// <see cref="LiftClearanceMetres"/>, at most <see cref="MaxLiftMetres"/>, never lowered. The heights are found on the
    /// worker thread with the decode. The scan itself is never moved or clipped: its placement is the calibration's.</para>
    /// <para><b>Crossfade.</b> A new scan never pops in: for <see cref="FadeSeconds"/> the old and the new are drawn together
    /// through complementary screen-space dithers (the shader's RECON_DISSOLVE), each pixel showing one of them, the new
    /// one's share rising linearly. A first scan fades in over the bench, which is hidden when the fade ends.
    /// <see cref="SwapCount"/> and <see cref="LastSwapTime"/> let the app announce it.</para>
    /// <para><b>Calibration.</b> A scan built past a failed calibration check (its manifest's <c>calibration.failed_checks</c>)
    /// says so in <see cref="CalibrationWarning"/>.</para>
    /// <para><b>Pipeline.</b> <see cref="Link"/>, when something sets it, is the network side (docs/recon-scan-delivery.md):
    /// the pipeline's state and the operator's requests, for the app's panel. The loader itself never needs it: a fetched
    /// scan arrives as the same file.</para>
    /// <para><b>Joint offsets.</b> A scan is placed with its own joint calibration, the arm with the app's profile; when they
    /// differ by more than <see cref="ReconScanJointCheck.DefaultToleranceDegrees"/> the arm is drawn centimetres off the
    /// scan, and <see cref="OffsetWarning"/> says by how much.</para>
    /// </summary>
    public sealed class ReconSceneBridge : MonoBehaviour
    {
        public const string FolderName = "recon";
        public const string FileName = "current.tscan";

        [Tooltip("The scan's material (shader Teleop/ReconScene, culling off): every part's material is a copy of it (the editor setup makes it).")]
        [SerializeField] private Material unlitTemplate;
        [Tooltip("Hidden while a scan is shown: the modelled bench's top, which the scanned table replaces. Renderers only.")]
        [SerializeField] private Renderer[] hideWhileShown = new Renderer[0];
        [Tooltip("Raised onto the scanned surface while a scan is shown: the bench's buttons and sliders, each with its labels.")]
        [SerializeField] private Transform[] liftWhileShown = new Transform[0];
        [SerializeField] private bool visibleAtStart = true;
        [Tooltip("How often the file's size and time are checked, in seconds.")]
        [SerializeField, Min(0.2f)] private float pollSeconds = 1f;

        /// <summary>A lifted control stands this far above the scanned surface under it.</summary>
        public const float LiftClearanceMetres = 0.003f;

        /// <summary>No control is raised more than this: above it the scan has something real where the control stands.</summary>
        public const float MaxLiftMetres = 0.04f;

        /// <summary>Only vertices whose normal is at least this close to straight up count as a surface a control stands on.</summary>
        private const float UpFacingMinimum = 0.7f;

        /// <summary>Where the scan's vertices are looked for under each lifted control, in world coordinates.</summary>
        private struct LiftQuery
        {
            public Matrix4x4 RootToWorld;
            public Rect[] Footprints; // world x and z, the control's renderers' bounds grown by 5 mm
        }

        private sealed class Prepared
        {
            public ReconScan Scan;
            public ReconPreparedPart[] Parts;
            public float[] SurfaceY; // per lifted control: the scanned surface's world height under it, NaN for none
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
        private Vector3[] _liftHome; // each lifted control's world position before any lift
        private float[] _lift = new float[0];

        // The crossfade: the scan fading out (null for a first scan), and how far the new one is in, 0 to 1.
        private Transform _fadeRoot;
        private readonly List<ReconBuiltPart> _fadeParts = new List<ReconBuiltPart>();
        private bool _fading;
        private bool _fadeOverBench;
        private float _fade = 1f;
        private readonly HashSet<string> _changed = new HashSet<string>(StringComparer.Ordinal);

        /// <summary>How long a new scan takes to replace the old one on screen.</summary>
        public const float FadeSeconds = 0.5f;

        /// <summary>The pipeline's side (status and requests), or null: the app then shows only what the local file says.</summary>
        public IReconScanLink Link { get; set; }

        /// <summary>How many scans have been swapped in since start; the app announces each.</summary>
        public int SwapCount { get; private set; }

        /// <summary><c>Time.unscaledTime</c> of the last swap.</summary>
        public float LastSwapTime { get; private set; }

        /// <summary>The crossfade's progress, 0 to 1; 1 when none is running.</summary>
        public float FadeProgress => _fading ? _fade : 1f;

        /// <summary>Empty, or a short line saying the scan was built past a failed calibration check.</summary>
        public string CalibrationWarning { get; private set; } = "";

        /// <summary>The scan drawn now, or null.</summary>
        public ReconScan Scan { get; private set; }

        public bool HasScan => Scan != null;

        /// <summary>The scan's id, "" without one (for the app, which does not reference Core).</summary>
        public string ScanId => Scan?.ScanId ?? "";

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

        /// <summary>How far each of <see cref="liftWhileShown"/> is raised while this scan is shown, in metres.</summary>
        public IReadOnlyList<float> Lifts => _lift;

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

        private void OnDisable()
        {
            ShowBench(true);
            PlaceLifted(false);
        }

        private void OnEnable() => ApplyVisibility();

        private void OnDestroy()
        {
            ShowBench(true);
            PlaceLifted(false);
            DropBuild();
            DropFadeOut();
            foreach (ReconBuiltPart p in _parts) ReconSceneMeshes.Release(p);
            _parts.Clear();
            if (_root != null) ReconSceneMeshes.Free(_root.gameObject);
        }

        private void Update()
        {
            if (_fading) SetFade(_fade + Time.unscaledDeltaTime / FadeSeconds);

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
            LiftQuery query = MakeLiftQuery();
            _pending = Task.Run(() => ReadAndPrepare(path, query));
        }

        /// <summary>Worker thread: the file's bytes, Core's decode, and the parts converted to Unity's axes.</summary>
        private static Prepared ReadAndPrepare(string path, LiftQuery query)
        {
            var watch = Stopwatch.StartNew();
            byte[] data = File.ReadAllBytes(path);
            double readMs = watch.Elapsed.TotalMilliseconds;
            Prepared p = Prepare(data, query);
            p.ReadMs = readMs;
            p.DecodeMs = watch.Elapsed.TotalMilliseconds - readMs;
            return p;
        }

        private static Prepared Prepare(byte[] data, LiftQuery query)
        {
            ReconScan scan = ReconScanDecoder.Decode(data);
            var parts = new List<ReconPreparedPart>();
            foreach (ReconScanPart part in scan.Parts)
            {
                // An optional part is an assumption (an assumed floor or backdrop): never drawn (the format's rule).
                if (!part.Optional) parts.Add(ReconSceneMeshes.Prepare(part));
            }
            ReconPreparedPart[] array = parts.ToArray();
            return new Prepared { Scan = scan, Parts = array, SurfaceY = SurfaceHeights(array, query), FileBytes = data.Length };
        }

        /// <summary>Main thread: each lifted control's footprint, from its renderers, and this root's placement.</summary>
        private LiftQuery MakeLiftQuery()
        {
            var footprints = new Rect[liftWhileShown.Length];
            for (int i = 0; i < liftWhileShown.Length; i++)
            {
                Transform t = liftWhileShown[i];
                Rect r = Rect.zero;
                bool any = false;
                if (t != null)
                {
                    foreach (Renderer renderer in t.GetComponentsInChildren<Renderer>(true))
                    {
                        Bounds b = renderer.bounds;
                        var xz = Rect.MinMaxRect(b.min.x, b.min.z, b.max.x, b.max.z);
                        r = any ? Rect.MinMaxRect(Mathf.Min(r.xMin, xz.xMin), Mathf.Min(r.yMin, xz.yMin), Mathf.Max(r.xMax, xz.xMax), Mathf.Max(r.yMax, xz.yMax)) : xz;
                        any = true;
                    }
                }
                // An empty rect matches nothing: a missing control is never lifted.
                footprints[i] = any ? Rect.MinMaxRect(r.xMin - 0.005f, r.yMin - 0.005f, r.xMax + 0.005f, r.yMax + 0.005f) : new Rect(0f, 0f, -1f, -1f);
            }
            return new LiftQuery { RootToWorld = transform.localToWorldMatrix, Footprints = footprints };
        }

        /// <summary>Worker thread: per footprint, the 90th percentile world height of the scan's upward-facing vertices in it.</summary>
        private static float[] SurfaceHeights(ReconPreparedPart[] parts, LiftQuery query)
        {
            Rect[] footprints = query.Footprints ?? new Rect[0];
            var heights = new List<float>[footprints.Length];
            for (int i = 0; i < footprints.Length; i++) heights[i] = new List<float>();
            Matrix4x4 m = query.RootToWorld;
            foreach (ReconPreparedPart part in parts)
            {
                for (int v = 0; v < part.Vertices.Length; v++)
                {
                    Vector3 n = m.MultiplyVector(part.Normals[v]);
                    float length = n.magnitude;
                    if (length <= 0f || n.y < UpFacingMinimum * length) continue;
                    Vector3 p = m.MultiplyPoint3x4(part.Vertices[v]);
                    for (int i = 0; i < footprints.Length; i++)
                    {
                        Rect f = footprints[i];
                        if (p.x >= f.xMin && p.x <= f.xMax && p.z >= f.yMin && p.z <= f.yMax) heights[i].Add(p.y);
                    }
                }
            }

            var surface = new float[footprints.Length];
            for (int i = 0; i < footprints.Length; i++)
            {
                List<float> h = heights[i];
                if (h.Count == 0)
                {
                    surface[i] = float.NaN;
                    continue;
                }
                h.Sort();
                surface[i] = h[Mathf.Min(h.Count - 1, (int)(0.9f * h.Count))];
            }
            return surface;
        }

        /// <summary>
        /// Decodes and draws <paramref name="data"/> now, on the calling thread, replacing any scan. For the editor preview
        /// (edit mode, where Update does not run). Throws <see cref="ReconScanFormatException"/> for a refused file.
        /// </summary>
        public void LoadNow(byte[] data) => LoadNow(data, false);

        /// <summary>
        /// As <see cref="LoadNow(byte[])"/>; with <paramref name="crossfade"/> the swap starts a crossfade and holds it at its
        /// start, for the preview to set with <see cref="SetFade"/> (edit mode runs no Update).
        /// </summary>
        public void LoadNow(byte[] data, bool crossfade)
        {
            _instantSwap = !crossfade;
            DropBuild();
            var watch = Stopwatch.StartNew();
            Prepared prepared = Prepare(data, MakeLiftQuery());
            prepared.DecodeMs = watch.Elapsed.TotalMilliseconds;
            StartBuild(prepared);
            while (_building != null) BuildNextPart();
            _instantSwap = false;
            if (Status.Length > 0) throw new ReconScanFormatException(Status);
        }

        private bool _instantSwap;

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
            DropFadeOut();
            bool wasShown = _root != null && _root.gameObject.activeSelf;
            if (wasShown && !_instantSwap)
            {
                // The old scan fades out under the new one.
                _fadeRoot = _root;
                _fadeParts.AddRange(_parts);
            }
            else
            {
                foreach (ReconBuiltPart old in _parts) ReconSceneMeshes.Release(old);
                if (_root != null) ReconSceneMeshes.Free(_root.gameObject);
            }
            _parts.Clear();

            _root = _buildRoot;
            _parts.AddRange(_buildParts);
            _buildParts.Clear();
            _buildRoot = null;
            _building = null;
            Scan = p.Scan;
            Status = "";
            CalibrationWarning = CalibrationLine(Scan.ManifestJson);
            SwapCount++;
            LastSwapTime = Time.unscaledTime;
            foreach (ReconBuiltPart b in _parts) b.Material.SetFloat("_Highlight", _changed.Contains(b.Object.name) ? 1f : 0f);
            _fading = !_instantSwap;
            _fadeOverBench = _fading && _fadeRoot == null && !_benchHidden;
            SetFade(_instantSwap ? 1f : 0f);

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
            PlaceLifted(false);
            SetLifts(p.SurfaceY);
            ApplyVisibility();
            string environment = Scan.Environment.Length > 0 ? $" ({Scan.Environment})" : "";
            long now = DateTimeOffset.UtcNow.ToUnixTimeMilliseconds();
            int lifted = 0;
            float highest = 0f;
            foreach (float lift in _lift)
            {
                if (lift > 0f) lifted++;
                highest = Mathf.Max(highest, lift);
            }
            Debug.Log($"[recon] scan '{Scan.ScanId}'{environment}: scene recorded {Ago(now - Scan.CapturedUtcUnixMs)}, built {Ago(now - Scan.BuiltUtcUnixMs)}: " +
                      $"{_parts.Count} of {Scan.Parts.Count} parts drawn, {triangles} triangles, {bytes / (1024.0 * 1024.0):F1} MiB of textures; " +
                      $"{lifted} of {_lift.Length} bench controls raised onto the scanned surface, by up to {highest * 1000f:F0} mm; " +
                      $"read {p.ReadMs:F0} ms, decode {p.DecodeMs:F0} ms, upload {_buildMs:F0} ms over {_parts.Count} frames; " +
                      (OffsetWarning.Length > 0 ? "WARNING " + OffsetWarning : "joint offsets agree with the app's profile") +
                      (CalibrationWarning.Length > 0 ? "; WARNING " + CalibrationWarning : ""));
        }

        /// <summary>
        /// The crossfade at <paramref name="t"/> (0 old scan only, 1 new scan only); at 1 it ends: the old scan is freed and
        /// the new one drawn without the dither. Update drives it; the editor preview sets it directly.
        /// </summary>
        public void SetFade(float t)
        {
            _fade = Mathf.Clamp01(t);
            bool done = _fade >= 1f;
            foreach (ReconBuiltPart b in _parts) SetDissolve(b.Material, done ? 1f : _fade, 0f, !done);
            foreach (ReconBuiltPart b in _fadeParts) SetDissolve(b.Material, 1f - _fade, 1f, !done);
            if (!done) return;
            _fading = false;
            DropFadeOut();
            if (_fadeOverBench)
            {
                _fadeOverBench = false;
                ApplyVisibility();
            }
        }

        private static void SetDissolve(Material m, float shown, float side, bool on)
        {
            m.SetFloat("_Dissolve", shown);
            m.SetFloat("_DissolveSide", side);
            if (on) m.EnableKeyword("RECON_DISSOLVE");
            else m.DisableKeyword("RECON_DISSOLVE");
        }

        private void DropFadeOut()
        {
            foreach (ReconBuiltPart b in _fadeParts) ReconSceneMeshes.Release(b);
            _fadeParts.Clear();
            if (_fadeRoot != null) ReconSceneMeshes.Free(_fadeRoot.gameObject);
            _fadeRoot = null;
        }

        /// <summary>
        /// Pulses the named parts in the "changed" yellow (the change detector's parts); empty or null clears them. Kept for
        /// scans swapped in later, until changed again.
        /// </summary>
        public void SetChangedParts(IReadOnlyList<string> names)
        {
            bool same = names == null ? _changed.Count == 0 : names.Count == _changed.Count;
            if (same && names != null)
            {
                foreach (string n in names) same &= _changed.Contains(n);
            }
            if (same) return;
            _changed.Clear();
            if (names != null) foreach (string n in names) _changed.Add(n);
            foreach (ReconBuiltPart b in _parts) b.Material.SetFloat("_Highlight", _changed.Contains(b.Object.name) ? 1f : 0f);
        }

        /// <summary>Whether the scan drawn has a part of this name.</summary>
        public bool HasPart(string name)
        {
            foreach (ReconBuiltPart b in _parts) if (b.Object.name == name) return true;
            return false;
        }

        [Serializable] private sealed class ManifestJsonView { public CalibrationJsonView calibration; }
        [Serializable] private sealed class CalibrationJsonView { public FailedCheckJsonView[] failed_checks; }
        [Serializable] private sealed class FailedCheckJsonView
        {
            public string camera;
            public string check;
            public string unit;
            public float threshold;
            public float value;
        }

        /// <summary>
        /// "calibration: wrist handeye rot 3.9° > 1.5° (+3)" from the manifest's <c>calibration.failed_checks</c>: the worst
        /// by value over limit, and how many more failed; "" when it has none or does not parse. One line on the scene card.
        /// </summary>
        public static string CalibrationLine(string manifestJson)
        {
            if (string.IsNullOrEmpty(manifestJson)) return "";
            ManifestJsonView m;
            try
            {
                m = JsonUtility.FromJson<ManifestJsonView>(manifestJson);
            }
            catch (Exception)
            {
                return "";
            }
            FailedCheckJsonView[] failed = m?.calibration?.failed_checks;
            if (failed == null || failed.Length == 0) return "";
            FailedCheckJsonView worst = null;
            float worstRatio = float.NegativeInfinity;
            foreach (FailedCheckJsonView f in failed)
            {
                if (f == null) continue;
                float ratio = f.threshold > 0f ? f.value / f.threshold : f.value;
                if (ratio > worstRatio)
                {
                    worstRatio = ratio;
                    worst = f;
                }
            }
            if (worst == null) return $"calibration: {failed.Length} check(s) failed";
            string check = (worst.check ?? "").Replace('_', ' ');
            string unit = worst.unit ?? "";
            if (unit.Length > 0 && check.EndsWith(" " + unit, StringComparison.Ordinal)) check = check.Substring(0, check.Length - unit.Length - 1);
            string camera = worst.camera ?? "";
            if (camera.Length > 0 && !check.StartsWith(camera, StringComparison.Ordinal)) check = camera + " " + check;
            string u = unit == "deg" ? "\u00b0" : unit.Length > 0 ? " " + unit : "";
            string more = failed.Length > 1 ? $" (+{failed.Length - 1})" : "";
            return string.Format(System.Globalization.CultureInfo.InvariantCulture, "calibration: {0} {1:0.0}{2} > {3:0.#}{2}{4}",
                check, worst.value, u, worst.threshold, more);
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
            if (_fadeRoot != null) _fadeRoot.gameObject.SetActive(shown);
            ShowBench(!shown || _fadeOverBench);
            PlaceLifted(shown);
        }

        /// <summary>The lifts for a new scan, from the surface heights the worker found (homes are the unlifted places).</summary>
        private void SetLifts(float[] surfaceY)
        {
            RecordHomes();
            _lift = new float[liftWhileShown.Length];
            for (int i = 0; i < _lift.Length; i++)
            {
                if (liftWhileShown[i] == null || surfaceY == null || i >= surfaceY.Length || float.IsNaN(surfaceY[i])) continue;
                _lift[i] = Mathf.Clamp(surfaceY[i] + LiftClearanceMetres - _liftHome[i].y, 0f, MaxLiftMetres);
            }
        }

        private void RecordHomes()
        {
            if (_liftHome != null && _liftHome.Length == liftWhileShown.Length) return;
            _liftHome = new Vector3[liftWhileShown.Length];
            for (int i = 0; i < liftWhileShown.Length; i++)
            {
                if (liftWhileShown[i] != null) _liftHome[i] = liftWhileShown[i].position;
            }
        }

        /// <summary>Each lifted control at its home, raised by its lift when <paramref name="lifted"/>.</summary>
        private void PlaceLifted(bool lifted)
        {
            if (_liftHome == null) return; // nothing has been moved yet
            for (int i = 0; i < liftWhileShown.Length && i < _liftHome.Length; i++)
            {
                Transform t = liftWhileShown[i];
                if (t == null) continue;
                float lift = lifted && i < _lift.Length ? _lift[i] : 0f;
                t.position = _liftHome[i] + new Vector3(0f, lift, 0f);
            }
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
