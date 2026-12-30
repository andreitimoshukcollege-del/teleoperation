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
    /// <para><b>The room.</b> A scan's room (part kinds <c>backdrop</c> and <c>floor</c>, which the file marks optional, and
    /// <c>surroundings</c> and <c>rig</c> when it has them; <see cref="ReconPartMeta.IsRoom"/>) is drawn around the bench as
    /// context while <see cref="RoomVisible"/> is on (the default, <see cref="roomAtStart"/>): never clipped to the bench,
    /// seen texels in colour and invented ones greyed and dimmed (<see cref="ReconSceneMeshes"/>). It stays in the robot's
    /// frame like the rest of the scan, so what stands on the scanned floor still stands on it; the floor is only moved down
    /// if it would be above <see cref="roomFloorY"/> (<see cref="ReconSceneMeshes.KeepBelow"/>). While a backdrop is drawn,
    /// <see cref="hideWithRoom"/> (the virtual lab's walls, ceiling, sign and decor) is hidden, and while a floor is drawn so
    /// is <see cref="floorWithRoom"/> (the lab's floor). Like the bench top, the lab stays during a first scan's fade and goes
    /// when it ends. Turning <see cref="RoomVisible"/> off brings the virtual lab back and keeps the bench's scan.</para>
    /// <para><b>Lifted controls.</b> The scanned table is not exactly the modelled bench: it can stand a few millimetres
    /// above it and would half bury the bench's controls (their flat labels first). While a scan is shown, each of
    /// <see cref="liftWhileShown"/> (a button or slider with its labels, as one transform) is raised to stand on the scanned
    /// surface under it: the 90th percentile of the heights of the scan's upward-facing vertices inside its footprint, plus
    /// <see cref="LiftClearanceMetres"/>, at most <see cref="MaxLiftMetres"/>, never lowered. The heights are found on the
    /// worker thread with the decode. The scan itself is never moved: its placement is the calibration's (a room floor above
    /// the app's floor would be the one exception).</para>
    /// <para><b>Keep-out.</b> Nothing of the scan may hide what the operator reads (round-1 review V1), and the keep-out may
    /// not hide a real object either (round-2 review N4). While the scan is shown, the shader draws it only inside the bench
    /// volume (<see cref="clipMin"/>..<see cref="clipMax"/>, world). The room is outside that clip: it is drawn faint wherever
    /// the eye sees it in front of the bench volume (except at table height, up to 3 cm over the bench top), dropped anywhere
    /// in front of a protected box or a control's box, and nothing of it but the floor is drawn within
    /// <see cref="ReconSceneMeshes.RoomHeadClear"/> of the eye (ReconScene.shader). In front of each of <see cref="protectWhileShown"/> (the
    /// camera screens, the scene card, the toast: an oriented box around its active renderers, recomputed every frame because
    /// a screen can be moved) the scan is drawn faint, about a third of it, so the words stay readable and an object there
    /// keeps its silhouette. The lifted controls, merged into at most <see cref="MaxProtectBoxes"/> minus those boxes and each
    /// starting just above its controls' base so the scanned bench in front of them stays, drop only the scan inside them or
    /// within 3 cm in front: the lumps that would bury a label (a ghost, anywhere in front of a control). A ghost (a part the scan mostly invented) is drawn no higher
    /// than <see cref="ghostCeiling"/> and only as a rim inside <see cref="ghostRimMin"/>..<see cref="ghostRimMax"/> (the
    /// right console's footprint, world x and z) and wherever the eye sees it in front of that footprint (its ray reaching
    /// <see cref="ghostRimFloor"/> inside it): a ghost beside the console but taller than it would otherwise cover it. The shader globals are listed in ReconScene.shader.</para>
    /// <para><b>Crossfade.</b> A new scan never pops in: for <see cref="FadeSeconds"/> the old and the new are drawn together
    /// through complementary screen-space dithers (the shader's RECON_DISSOLVE), each pixel showing one of them, the new
    /// one's share rising on an eased curve. A first scan fades in over the bench, which is hidden when the fade ends.
    /// While <see cref="DeferSwap"/> is set (the operator's hand is busy) a finished build waits, at most
    /// <see cref="MaxSwapDeferSeconds"/>. <see cref="SwapCount"/> and <see cref="LastSwapTime"/> let the app announce it.</para>
    /// <para><b>Calibration.</b> A scan built past a failed calibration check (its manifest's <c>calibration.failed_checks</c>)
    /// says so in plain words in <see cref="CalibrationWarning"/>, the figures in <see cref="CalibrationDetail"/> (the log's).</para>
    /// <para><b>Pipeline.</b> <see cref="Link"/>, when something sets it, is the network side (docs/recon-scan-delivery.md):
    /// the pipeline's state and the operator's requests, for the app's panel. The loader itself never needs it: a fetched
    /// scan arrives as the same file.</para>
    /// <para><b>Joint offsets.</b> A scan is placed with its own joint calibration, the arm with the app's profile; when they
    /// differ by more than <see cref="ReconScanJointCheck.DefaultToleranceDegrees"/> the arm is drawn off the scan, and
    /// <see cref="OffsetWarning"/> says by about how much at the hand, in plain words (<see cref="OffsetAmber"/> when it is
    /// a centimetre or more). A scan whose table gives a joint's profile zero as exactly 0 is read as having used the app's
    /// zero: 12-15-new4 was written that way and would otherwise read 44 degrees off instead of 7.</para>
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
        [Tooltip("Nothing of the scan is drawn in front of these (each an oriented box around its active renderers): the camera screen, the scene card, the toast.")]
        [SerializeField] private Transform[] protectWhileShown = new Transform[0];
        [Tooltip("Draw the scan only inside the bench volume below (world coordinates).")]
        [SerializeField] private bool clipToBench = true;
        [SerializeField] private Vector3 clipMin = new Vector3(-0.86f, 0.88f, 0.1f);
        [SerializeField] private Vector3 clipMax = new Vector3(0.84f, 1.4f, 0.9f);
        [Tooltip("A ghost part (its colour mostly invented) is drawn no higher than this (world y; 0 for no ceiling).")]
        [SerializeField] private float ghostCeiling;
        [Tooltip("Inside this footprint (world x, z) a ghost is drawn only as its rim: the right console, so it never stands as a wall over it.")]
        [SerializeField] private Vector2 ghostRimMin = new Vector2(1e4f, 1e4f);
        [SerializeField] private Vector2 ghostRimMax = new Vector2(-1e4f, -1e4f);
        [Tooltip("The footprint's floor (world y, the bench top): a ghost the eye sees in front of the footprint, down to this height, is only a rim too. Below -1000 for none.")]
        [SerializeField] private float ghostRimFloor = -1e4f;
        [SerializeField] private bool visibleAtStart = true;
        [Tooltip("Draw the scan's room (backdrop, floor, surroundings, camera rig) whenever the scan is shown, until the operator turns it off.")]
        [SerializeField] private bool roomAtStart = true;
        [Tooltip("Hidden while the scan's backdrop is drawn: the virtual lab's walls, ceiling, sign and decor. Renderers only.")]
        [SerializeField] private Renderer[] hideWithRoom = new Renderer[0];
        [Tooltip("Hidden while the scan's floor is drawn: the virtual lab's floor. Renderers only.")]
        [SerializeField] private Renderer[] floorWithRoom = new Renderer[0];
        [Tooltip("The scan's floor is never drawn above this (world y): just under the app's floor, where the operator stands.")]
        [SerializeField] private float roomFloorY = -0.002f;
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
            public Vector3 WorldDownInRoot; // one metre of world down, in the root's frame
            public float FloorY; // the room's floor is never drawn above this (world y)
            public Rect[] Footprints; // world x and z, the control's renderers' bounds grown by 5 mm
        }

        private sealed class Prepared
        {
            public ReconScan Scan;
            public byte[] Sha256; // the file's: a simulation names the scan it runs by it (docs/adr/0041)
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
        private bool[] _labWasEnabled = new bool[0], _labFloorWasEnabled = new bool[0];
        private bool _labHidden, _labFloorHidden;
        private bool _visible;
        private bool _roomVisible = true;
        private Vector3[] _liftHome; // each lifted control's world position before any lift
        private float[] _lift = new float[0];

        // The crossfade: the scan fading out (null for a first scan), and how far the new one is in, 0 to 1.
        private Transform _fadeRoot;
        private readonly List<ReconBuiltPart> _fadeParts = new List<ReconBuiltPart>();
        private bool _fading;
        private bool _fadeOverBench;
        private float _fade = 1f;
        private readonly HashSet<int> _pulsing = new HashSet<int>(); // file indices of the parts the simulation has just corrected
        private readonly HashSet<int> _changed = new HashSet<int>(); // file indices of the parts the change detector names

        /// <summary>How long a new scan takes to replace the old one on screen.</summary>
        public const float FadeSeconds = 0.7f;

        /// <summary>A finished build waits for <see cref="DeferSwap"/> to clear at most this long, then swaps anyway.</summary>
        public const float MaxSwapDeferSeconds = 20f;

        /// <summary>
        /// The shader's protected boxes (ReconScene.shader's arrays): three soft ones, the rest for the lifted controls. 16
        /// since round 4: with 12, a scan that lifts many controls to different heights (12-15-r4a: 14 of 34) forced merges
        /// across them, and one merged box dropped a test cube 6 cm in front of RECORD (35 %). Each box costs every scan
        /// fragment a ray-box test: the editor stand-in for the scan's render cost rose from 0.25 to 0.47 ms (12-15-nc15b).
        /// </summary>
        public const int MaxProtectBoxes = 16;

        /// <summary>A protected box is grown by this on every side.</summary>
        public const float ProtectMarginMetres = 0.01f;

        /// <summary>Lifted controls whose bases differ by more than this are never merged into one protected box.</summary>
        private const float ProtectBaseTolerance = 0.005f;

        private static readonly int ClipOnId = Shader.PropertyToID("_ReconClipOn");
        private static readonly int ClipMinId = Shader.PropertyToID("_ReconClipMin");
        private static readonly int ClipMaxId = Shader.PropertyToID("_ReconClipMax");
        private static readonly int ProtectCountId = Shader.PropertyToID("_ReconProtectCount");
        private static readonly int ProtectSoftCountId = Shader.PropertyToID("_ReconProtectSoftCount");
        private static readonly int GhostCeilingId = Shader.PropertyToID("_ReconGhostCeiling");
        private static readonly int GhostRimBoxId = Shader.PropertyToID("_ReconGhostRimBox");
        private static readonly int GhostRimFloorId = Shader.PropertyToID("_ReconGhostRimFloor");
        private static readonly int ProtectRow0Id = Shader.PropertyToID("_ReconProtectRow0");
        private static readonly int ProtectRow1Id = Shader.PropertyToID("_ReconProtectRow1");
        private static readonly int ProtectRow2Id = Shader.PropertyToID("_ReconProtectRow2");
        private readonly Vector4[] _row0 = new Vector4[MaxProtectBoxes];
        private readonly Vector4[] _row1 = new Vector4[MaxProtectBoxes];
        private readonly Vector4[] _row2 = new Vector4[MaxProtectBoxes];
        private Renderer[][] _protectRenderers;
        private Bounds[] _controlBoxes = new Bounds[0]; // the lifted controls' merged boxes, world, for the lifts in force
        private bool _controlBoxesShown;

        private float _buildDoneTime = -1f;

        /// <summary>
        /// Set by the app while the operator's hand is busy (driving, or at a control): a finished build then waits, so the
        /// scene and the controls' heights never change under the hand; at most <see cref="MaxSwapDeferSeconds"/>.
        /// </summary>
        public bool DeferSwap { get; set; }

        /// <summary>A finished build is waiting for <see cref="DeferSwap"/> to clear.</summary>
        public bool SwapWaiting => _building != null && _buildDoneTime >= 0f;

        /// <summary>
        /// Asked at each swap with the new scan's id: true loads it hidden (<see cref="Visible"/> off). The app hides a scan
        /// left on the robot by an earlier run until the change detector has looked at it (PLAN D4).
        /// </summary>
        public Predicate<string> HideScanOnSwap { get; set; }

        /// <summary>The pipeline's side (status and requests), or null: the app then shows only what the local file says.</summary>
        public IReconScanLink Link { get; set; }

        /// <summary>How many scans have been swapped in since start; the app announces each.</summary>
        public int SwapCount { get; private set; }

        /// <summary>The sha256 of the file the drawn scan came from; null before the first.</summary>
        internal byte[] ScanSha256 { get; private set; }

        /// <summary>The drawn scan's parts, for <see cref="ScanWorldTwin"/>; another list of parts after each swap (<see cref="SwapCount"/>).</summary>
        internal IReadOnlyList<ReconBuiltPart> BuiltParts => _parts;

        /// <summary>What the drawn scan's parts hang under, and their material's template: the things the live scan adds hang there too.</summary>
        internal Transform PartsRoot => _root;
        internal Material PartTemplate => unlitTemplate;

        /// <summary><c>Time.unscaledTime</c> of the last swap.</summary>
        public float LastSwapTime { get; private set; }

        /// <summary>The crossfade's progress, 0 to 1; 1 when none is running.</summary>
        public float FadeProgress => _fading ? _fade : 1f;

        /// <summary>Empty, or a plain line saying the scan was built past a failed calibration check.</summary>
        public string CalibrationWarning { get; private set; } = "";

        /// <summary>The failed check's figures ("calibration: wrist handeye rot 3.9° > 1.5° (+3)"), for the log; empty with none.</summary>
        public string CalibrationDetail { get; private set; } = "";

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

        /// <summary>
        /// The operator's room switch: the scan's room is drawn (and the virtual lab's shell hidden) when this
        /// and <see cref="Visible"/> are on. Off brings the virtual lab back; the bench's scan stays.
        /// </summary>
        public bool RoomVisible
        {
            get => _roomVisible;
            set
            {
                _roomVisible = value;
                ApplyVisibility();
            }
        }

        /// <summary>The scan drawn has a room part (<see cref="ReconPartMeta.IsRoom"/>).</summary>
        public bool HasRoom
        {
            get
            {
                foreach (ReconBuiltPart p in _parts)
                    if (p.Room) return true;
                return false;
            }
        }

        /// <summary>The room is on screen: the scan shown, the room switch on and the scan has one.</summary>
        public bool RoomShown => _root != null && _root.gameObject.activeSelf && _roomVisible && HasRoom;

        /// <summary>Empty when all is well; otherwise what went wrong with the last file (the scan drawn stays).</summary>
        public string Status { get; private set; } = "";

        public bool Loading => _pending != null || _building != null;

        /// <summary>The joint check against the app's profile, for <see cref="Scan"/>.</summary>
        public ReconScanJointCheck JointCheck { get; private set; }

        /// <summary>Empty, or a plain line saying how far off the arm may look and which joint's calibration differs.</summary>
        public string OffsetWarning { get; private set; } = "";

        /// <summary><see cref="OffsetWarning"/> changes what to trust: the arm may look a centimetre or more off.</summary>
        public bool OffsetAmber { get; private set; }

        /// <summary>The joint figures behind <see cref="OffsetWarning"/>, for the log; empty with none.</summary>
        public string OffsetDetail { get; private set; } = "";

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
            _roomVisible = roomAtStart;
            _path = Path.Combine(Application.persistentDataPath, FolderName, FileName);
        }

        private void OnDisable()
        {
            ShowBench(true);
            ShowLab(true, true);
            PlaceLifted(false);
        }

        private void OnEnable() => ApplyVisibility();

        private void OnDestroy()
        {
            ShowBench(true);
            ShowLab(true, true);
            PlaceLifted(false);
            DropBuild();
            DropFadeOut();
            foreach (ReconBuiltPart p in _parts) ReconSceneMeshes.Release(p);
            _parts.Clear();
            if (_root != null) ReconSceneMeshes.Free(_root.gameObject);
        }

        private void LateUpdate() => UpdateKeepOut();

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
            Dictionary<string, string> kinds = ReconPartMeta.Kinds(scan.ManifestJson);
            var parts = new List<ReconPreparedPart>();
            for (int i = 0; i < scan.Parts.Count; i++)
            {
                // An optional part is an assumption: never drawn (the format's rule), except the room, which is drawn as context
                // and marks what it invented texel by texel.
                string kind = ReconPartMeta.KindOf(scan.Parts[i].Name, kinds);
                if (scan.Parts[i].Optional && !ReconPartMeta.IsRoom(kind)) continue;
                ReconPreparedPart prepared = ReconSceneMeshes.Prepare(scan.Parts[i], kind);
                prepared.FileIndex = i;
                if (kind == ReconPartMeta.Floor) ReconSceneMeshes.KeepBelow(prepared, query.RootToWorld, query.WorldDownInRoot, query.FloorY);
                parts.Add(prepared);
            }
            ReconPreparedPart[] array = parts.ToArray();
            byte[] sha256;
            using (var sha = System.Security.Cryptography.SHA256.Create()) sha256 = sha.ComputeHash(data);
            return new Prepared { Scan = scan, Sha256 = sha256, Parts = array, SurfaceY = SurfaceHeights(array, query), FileBytes = data.Length };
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
            return new LiftQuery { RootToWorld = transform.localToWorldMatrix, WorldDownInRoot = transform.InverseTransformPoint(transform.position - Vector3.up) - transform.InverseTransformPoint(transform.position), FloorY = roomFloorY, Footprints = footprints };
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
                if (part.Room) continue; // controls stand on the table, never on the room's floor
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
            _loadingNow = true;
            DropBuild();
            var watch = Stopwatch.StartNew();
            Prepared prepared = Prepare(data, MakeLiftQuery());
            prepared.DecodeMs = watch.Elapsed.TotalMilliseconds;
            StartBuild(prepared);
            while (_building != null) BuildNextPart();
            _instantSwap = false;
            _loadingNow = false;
            if (Status.Length > 0) throw new ReconScanFormatException(Status);
        }

        private bool _instantSwap;
        private bool _loadingNow;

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

            if (!_loadingNow && !_instantSwap && DeferSwap && _visible)
            {
                if (_buildDoneTime < 0f) _buildDoneTime = Time.unscaledTime;
                if (Time.unscaledTime - _buildDoneTime < MaxSwapDeferSeconds) return;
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
            _buildDoneTime = -1f;
            Scan = p.Scan;
            ScanSha256 = p.Sha256;
            Status = "";
            CalibrationDetail = CalibrationLine(Scan.ManifestJson);
            CalibrationWarning = CalibrationDetail.Length == 0 ? "" : "the scan may sit a few mm off (a camera calibration check failed)";
            SwapCount++;
            _pulsing.Clear();
            LastSwapTime = Time.unscaledTime;
            ApplyHighlight();
            if (HideScanOnSwap != null && HideScanOnSwap(Scan.ScanId)) _visible = false;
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
                      (OffsetDetail.Length > 0 ? "WARNING " + OffsetDetail + " (" + OffsetWarning + ")" : "joint offsets agree with the app's profile") +
                      (CalibrationDetail.Length > 0 ? "; WARNING " + CalibrationDetail : ""));
        }


        /// <summary>
        /// The crossfade at <paramref name="t"/> (0 old scan only, 1 new scan only); at 1 it ends: the old scan is freed and
        /// the new one drawn without the dither. Update drives it; the editor preview sets it directly.
        /// </summary>
        public void SetFade(float t)
        {
            _fade = Mathf.Clamp01(t);
            bool done = _fade >= 1f;
            float eased = _fade * _fade * (3f - 2f * _fade);
            foreach (ReconBuiltPart b in _parts)
            {
                SetDissolve(b.Material, done ? 1f : eased, 0f, !done);
                if (b.EdgeMaterial != null) SetDissolve(b.EdgeMaterial, done ? 1f : eased, 0f, !done);
            }
            foreach (ReconBuiltPart b in _fadeParts)
            {
                SetDissolve(b.Material, 1f - eased, 1f, !done);
                if (b.EdgeMaterial != null) SetDissolve(b.EdgeMaterial, 1f - eased, 1f, !done);
            }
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
        /// Pulses the parts at these file indices in the "changed" yellow (the change detector's parts, PLAN D6; at most
        /// four are used); empty or null clears them. Indices the scan drawn does not have are ignored. Kept for scans
        /// swapped in later, until changed again.
        /// </summary>
        public void SetChangedParts(IReadOnlyList<int> fileIndices)
        {
            int n = fileIndices == null ? 0 : Mathf.Min(fileIndices.Count, 4);
            bool same = n == _changed.Count;
            for (int i = 0; same && i < n; i++) same = _changed.Contains(fileIndices[i]);
            if (same) return;
            _changed.Clear();
            for (int i = 0; i < n; i++) _changed.Add(fileIndices[i]);
            ApplyHighlight();
        }

        /// <summary>Whether the simulation has just corrected a part (<see cref="ScanWorldTwin"/>): it pulses as a changed one does.</summary>
        internal void SetPulsing(int fileIndex, bool on)
        {
            if (on ? _pulsing.Add(fileIndex) : _pulsing.Remove(fileIndex)) ApplyHighlight();
        }

        private void ApplyHighlight()
        {
            foreach (ReconBuiltPart b in _parts)
            {
                float on = _changed.Contains(b.FileIndex) || _pulsing.Contains(b.FileIndex) ? 1f : 0f;
                b.Material.SetFloat("_Highlight", on);
                if (b.EdgeMaterial != null) b.EdgeMaterial.SetFloat("_Highlight", on);
            }
        }

        /// <summary>How many of the changed parts the scan drawn has (and so are highlighted).</summary>
        public int HighlightedCount
        {
            get
            {
                int count = 0;
                foreach (ReconBuiltPart b in _parts) if (_changed.Contains(b.FileIndex)) count++;
                return count;
            }
        }

        /// <summary>Whether the scan drawn has a part of this name.</summary>
        public bool HasPart(string name)
        {
            foreach (ReconBuiltPart b in _parts) if (b.Object.name == name) return true;
            return false;
        }

        /// <summary>
        /// The parts at these file indices in the operator's words, at most <paramref name="max"/>: "teal case (left of the
        /// arm), parcel (beyond the arm)", each name as the scan labels it ('_' as a space, kept on one line with TMP's
        /// &lt;nobr&gt;). The label loses its parenthesis; the side is the part's middle against
        /// the arm's base, seen from the operator's seat (looking along +z). Parts the scan drawn does not have are left out;
        /// "" for none.
        /// </summary>
        public string DescribeParts(IReadOnlyList<int> fileIndices, int max)
        {
            if (fileIndices == null || Scan == null) return "";
            var words = new System.Text.StringBuilder();
            int used = 0;
            for (int i = 0; i < fileIndices.Count && used < max; i++)
            {
                ReconBuiltPart b = null;
                foreach (ReconBuiltPart q in _parts) if (q.FileIndex == fileIndices[i]) b = q;
                if (b == null) continue;
                string label = Scan.Parts[b.FileIndex].Label;
                int cut = label.IndexOf(" (", StringComparison.Ordinal);
                if (cut > 0) label = label.Substring(0, cut);
                if (label.Length == 0) label = b.Object.name;
                label = label.Replace('_', ' ');
                Vector3 world = transform.TransformPoint(b.Centre) - transform.position;
                string side = world.x < -0.12f ? "left of the arm" : world.x > 0.12f ? "right of the arm" : world.z < 0f ? "in front of the arm" : "beyond the arm";
                if (used > 0) words.Append(", ");
                words.Append("<nobr>").Append(label).Append("</nobr> (").Append(side).Append(')');
                used++;
            }
            return words.ToString();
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

            JointCheck = ReconScanJointCheck.Compare(Scan, ids, zeros);

            // Per joint, as Core's check but reading a profile zero of exactly 0 as the app's own (see the class summary),
            // and weighed by how far that joint's error moves the hand.
            string worstRole = "";
            float worstDegrees = 0f, worstMetres = 0f;
            int over = 0;
            foreach (ReconScanJoint joint in Scan.Joints)
            {
                int k = Array.IndexOf(ids, joint.MotorId);
                if (k < 0) continue;
                float profileZero = joint.ProfileZeroDegrees == 0f ? zeros[k] : joint.ProfileZeroDegrees;
                float difference = profileZero - joint.OffsetDegrees - zeros[k];
                if (Math.Abs(difference) <= ReconScanJointCheck.DefaultToleranceDegrees) continue;
                over++;
                float metres = Math.Abs(difference) / Mathf.Rad2Deg * LeverMetres(joint.Role);
                if (metres > worstMetres || worstRole.Length == 0)
                {
                    worstRole = joint.Role;
                    worstDegrees = difference;
                    worstMetres = metres;
                }
            }
            if (over == 0)
            {
                OffsetWarning = OffsetDetail = "";
                OffsetAmber = false;
                return;
            }
            string others = over > 1 ? $" (+{over - 1} more)" : "";
            OffsetDetail = $"joint offsets differ: {worstRole} {worstDegrees:+0.0;-0.0} deg{others}";
            string distance = worstMetres < 0.01f ? "under 1 cm" : $"~{Math.Round(worstMetres * 100f):0} cm";
            OffsetWarning = $"the arm may look {distance} off the scene ({JointWord(worstRole)} calibration differs by {Math.Abs(worstDegrees):0.#}\u00b0)";
            OffsetAmber = worstMetres >= 0.01f;
        }

        /// <summary>About how far the hand moves per radian of this joint's error (the JetRover's links), in metres.</summary>
        private static float LeverMetres(string role) => role switch
        {
            "base_yaw" => 0.25f,
            "proximal" => 0.25f,
            "distal" => 0.15f,
            "wrist" => 0.07f,
            "roll" => 0.02f,
            _ => 0f,
        };

        /// <summary>A joint role in the operator's words.</summary>
        private static string JointWord(string role) => role switch
        {
            "base_yaw" => "turntable",
            "proximal" => "shoulder",
            "distal" => "elbow",
            "wrist" => "wrist",
            "roll" => "wrist roll",
            "gripper" => "gripper",
            _ => role,
        };

        private void ApplyVisibility()
        {
            // Not isActiveAndEnabled: the editor preview (LoadNow in edit mode) never enables the component's callbacks.
            bool shown = _visible && Scan != null && enabled && gameObject.activeInHierarchy;
            if (_root != null) _root.gameObject.SetActive(shown);
            if (_fadeRoot != null) _fadeRoot.gameObject.SetActive(shown);
            ShowBench(!shown || _fadeOverBench);
            bool backdrop = false, floor = false;
            foreach (ReconBuiltPart p in _parts)
            {
                if (!p.Room) continue;
                if (p.Object != null) p.Object.SetActive(_roomVisible);
                backdrop |= p.Kind == ReconPartMeta.Backdrop;
                floor |= p.Kind == ReconPartMeta.Floor;
            }
            foreach (ReconBuiltPart p in _fadeParts)
            {
                if (p.Room && p.Object != null) p.Object.SetActive(_roomVisible);
            }
            bool room = shown && _roomVisible && !_fadeOverBench;
            ShowLab(!(room && backdrop), !(room && floor));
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
            _controlBoxesShown = false;
        }

        /// <summary>
        /// The shader's keep-out globals for this frame (see the class summary): the bench clip, the protected boxes of
        /// <see cref="protectWhileShown"/> from their active renderers, and the lifted controls' merged boxes. Nothing is
        /// protected while no scan is shown. LateUpdate calls it; the editor preview calls it before each shot.
        /// </summary>
        public void UpdateKeepOut()
        {
            bool shown = _root != null && _root.gameObject.activeSelf;
            Shader.SetGlobalFloat(ClipOnId, shown && clipToBench ? 1f : 0f);
            Shader.SetGlobalVector(ClipMinId, new Vector4(clipMin.x, clipMin.y, clipMin.z, 0f));
            Shader.SetGlobalVector(ClipMaxId, new Vector4(clipMax.x, clipMax.y, clipMax.z, 0f));
            Shader.SetGlobalFloat(GhostCeilingId, ghostCeiling);
            Shader.SetGlobalVector(GhostRimBoxId, new Vector4(ghostRimMin.x, ghostRimMin.y, ghostRimMax.x, ghostRimMax.y));
            Shader.SetGlobalFloat(GhostRimFloorId, ghostRimFloor);
            int count = 0, soft = 0;
            if (shown)
            {
                if (_protectRenderers == null || _protectRenderers.Length != protectWhileShown.Length)
                {
                    _protectRenderers = new Renderer[protectWhileShown.Length][];
                    for (int i = 0; i < protectWhileShown.Length; i++)
                        _protectRenderers[i] = protectWhileShown[i] == null ? new Renderer[0] : protectWhileShown[i].GetComponentsInChildren<Renderer>(true);
                }
                for (int i = 0; i < protectWhileShown.Length && count < MaxProtectBoxes; i++)
                {
                    if (OrientedBox(protectWhileShown[i], _protectRenderers[i], count)) count++;
                }
                soft = count; // the screens, the card and the toast: drawn faint in front of, not dropped
                if (!_controlBoxesShown) MergeControlBoxes(MaxProtectBoxes - count);
                foreach (Bounds box in _controlBoxes)
                {
                    if (count >= MaxProtectBoxes) break;
                    Vector3 c = box.center, h = box.extents;
                    _row0[count] = new Vector4(1f / h.x, 0f, 0f, -c.x / h.x);
                    _row1[count] = new Vector4(0f, 1f / h.y, 0f, -c.y / h.y);
                    _row2[count] = new Vector4(0f, 0f, 1f / h.z, -c.z / h.z);
                    count++;
                }
            }
            // Always the full arrays: the first upload fixes a global array's size for the session.
            Shader.SetGlobalVectorArray(ProtectRow0Id, _row0);
            Shader.SetGlobalVectorArray(ProtectRow1Id, _row1);
            Shader.SetGlobalVectorArray(ProtectRow2Id, _row2);
            Shader.SetGlobalFloat(ProtectCountId, count);
            Shader.SetGlobalFloat(ProtectSoftCountId, soft);
            _protectCount = count;
            _protectSoftCount = soft;
        }

        /// <summary>The protected boxes in force, as world-to-unit-cube rows (for the preview's check); <see cref="UpdateKeepOut"/> first.</summary>
        public int ProtectedBoxes(Vector4[] row0, Vector4[] row1, Vector4[] row2)
        {
            Array.Copy(_row0, row0, MaxProtectBoxes);
            Array.Copy(_row1, row1, MaxProtectBoxes);
            Array.Copy(_row2, row2, MaxProtectBoxes);
            return _protectCount;
        }

        private int _protectCount, _protectSoftCount;

        /// <summary>How many of <see cref="ProtectedBoxes"/>' boxes come first and are soft (the scan drawn faint in front of them).</summary>
        public int SoftProtectedBoxes => _protectSoftCount;

        /// <summary>Slot <paramref name="slot"/>: the box around <paramref name="renderers"/>' active ones in <paramref name="root"/>'s rotation.</summary>
        private bool OrientedBox(Transform root, Renderer[] renderers, int slot)
        {
            if (root == null || !root.gameObject.activeInHierarchy) return false;
            Quaternion toLocal = Quaternion.Inverse(root.rotation);
            Vector3 origin = root.position;
            bool any = false;
            Vector3 lo = Vector3.zero, hi = Vector3.zero;
            foreach (Renderer r in renderers)
            {
                if (r == null || !r.enabled || !r.gameObject.activeInHierarchy) continue;
                Bounds b = r.localBounds;
                Vector3 bmin = b.min, bmax = b.max;
                Matrix4x4 m = r.transform.localToWorldMatrix;
                for (int corner = 0; corner < 8; corner++)
                {
                    var p = new Vector3((corner & 1) == 0 ? bmin.x : bmax.x, (corner & 2) == 0 ? bmin.y : bmax.y, (corner & 4) == 0 ? bmin.z : bmax.z);
                    Vector3 local = toLocal * (m.MultiplyPoint3x4(p) - origin);
                    lo = any ? Vector3.Min(lo, local) : local;
                    hi = any ? Vector3.Max(hi, local) : local;
                    any = true;
                }
            }
            if (!any) return false;
            Vector3 centre = (lo + hi) * 0.5f;
            Vector3 half = (hi - lo) * 0.5f + new Vector3(ProtectMarginMetres, ProtectMarginMetres, ProtectMarginMetres);
            // world -> unit cube: scale(1/half) * translate(-centre) * rotate(toLocal) * translate(-origin)
            Matrix4x4 w = Matrix4x4.Scale(new Vector3(1f / half.x, 1f / half.y, 1f / half.z))
                          * Matrix4x4.Translate(centre * -1f)
                          * Matrix4x4.Rotate(toLocal)
                          * Matrix4x4.Translate(origin * -1f);
            _row0[slot] = w.GetRow(0);
            _row1[slot] = w.GetRow(1);
            _row2[slot] = w.GetRow(2);
            return true;
        }

        /// <summary>
        /// The lifted controls' boxes (world, axis-aligned), each from its renderers with its bottom just above the control's
        /// lifted base, merged two at a time (least added volume, never across bases more than 5 mm apart unless no other
        /// pair is left) until at most <paramref name="budget"/> remain.
        /// </summary>
        private void MergeControlBoxes(int budget)
        {
            var boxes = new List<Bounds>();
            var bases = new List<float>();
            for (int i = 0; i < liftWhileShown.Length; i++)
            {
                Transform t = liftWhileShown[i];
                if (t == null || !t.gameObject.activeInHierarchy) continue;
                bool any = false;
                Vector3 lo = Vector3.zero, hi = Vector3.zero;
                foreach (Renderer r in t.GetComponentsInChildren<Renderer>(false))
                {
                    if (!r.enabled) continue;
                    Bounds b = r.bounds;
                    lo = any ? Vector3.Min(lo, b.min) : b.min;
                    hi = any ? Vector3.Max(hi, b.max) : b.max;
                    any = true;
                }
                if (!any) continue;
                float bottom = t.position.y + LiftClearanceMetres;
                lo = new Vector3(lo.x - 0.005f, Mathf.Max(lo.y, bottom), lo.z - 0.005f);
                hi = new Vector3(hi.x + 0.005f, Mathf.Max(hi.y + 0.01f, bottom + 0.01f), hi.z + 0.005f);
                var box = new Bounds();
                box.SetMinMax(lo, hi);
                boxes.Add(box);
                bases.Add(bottom);
            }
            while (boxes.Count > Mathf.Max(budget, 0) && boxes.Count > 1)
            {
                int bestA = -1, bestB = -1;
                float best = float.PositiveInfinity;
                for (int pass = 0; pass < 2 && bestA < 0; pass++)
                {
                    for (int a = 0; a < boxes.Count; a++)
                    {
                        for (int b = a + 1; b < boxes.Count; b++)
                        {
                            if (pass == 0 && Math.Abs(bases[a] - bases[b]) > ProtectBaseTolerance) continue;
                            Bounds u = boxes[a];
                            u.Encapsulate(boxes[b]);
                            float added = Volume(u) - Volume(boxes[a]) - Volume(boxes[b]);
                            if (added < best)
                            {
                                best = added;
                                bestA = a;
                                bestB = b;
                            }
                        }
                    }
                }
                Bounds merged = boxes[bestA];
                merged.Encapsulate(boxes[bestB]);
                float mergedBase = Mathf.Max(bases[bestA], bases[bestB]);
                merged.SetMinMax(new Vector3(merged.min.x, Mathf.Max(merged.min.y, mergedBase), merged.min.z), merged.max);
                boxes[bestA] = merged;
                bases[bestA] = mergedBase;
                boxes.RemoveAt(bestB);
                bases.RemoveAt(bestB);
            }
            if (budget <= 0) boxes.Clear();
            _controlBoxes = boxes.ToArray();
            _controlBoxesShown = true;
        }

        private static float Volume(Bounds b) => b.size.x * b.size.y * b.size.z;

        private void ShowBench(bool show) => SetShown(hideWhileShown, ref _hiddenWasEnabled, ref _benchHidden, show);

        /// <summary>The virtual lab's shell (<see cref="hideWithRoom"/>) and its floor (<see cref="floorWithRoom"/>) shown or hidden.</summary>
        private void ShowLab(bool shell, bool floor)
        {
            SetShown(hideWithRoom, ref _labWasEnabled, ref _labHidden, shell);
            SetShown(floorWithRoom, ref _labFloorWasEnabled, ref _labFloorHidden, floor);
        }

        /// <summary>Hides <paramref name="set"/>'s renderers, remembering which were enabled, or puts them back as they were.</summary>
        private static void SetShown(Renderer[] set, ref bool[] wasEnabled, ref bool hidden, bool show)
        {
            if (show == !hidden) return;
            if (!show)
            {
                wasEnabled = new bool[set.Length];
                for (int i = 0; i < set.Length; i++)
                {
                    if (set[i] == null) continue;
                    wasEnabled[i] = set[i].enabled;
                    set[i].enabled = false;
                }
            }
            else
            {
                for (int i = 0; i < set.Length && i < wasEnabled.Length; i++)
                {
                    if (set[i] != null) set[i].enabled = wasEnabled[i];
                }
            }
            hidden = !show;
        }
    }
}
