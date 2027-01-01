using System;
using System.Collections.Generic;
using Teleop.Core.Contracts;
using Teleop.Core.Metrics;
using Teleop.Core.Reconciliation;
using Teleop.Core.Reconstruction;
using Teleop.Core.Types;
using Teleop.RobotArm.Types;
using Teleop.RobotArm.Wire;

// C# 9: block-scoped namespace only, like the rest of Teleop.RobotArm.
namespace Teleop.RobotArm.World
{
    /// <summary>Whether the scan the headset draws is the world a simulation runs (docs/adr/0041 decision 2).</summary>
    public enum ScanWorldMode
    {
        /// <summary>No: RobotHost runs another world, or none, or no scan is loaded. Every part stands as scanned.</summary>
        None = 0,

        /// <summary>Yes, and its world frames arrive.</summary>
        Running = 1,

        /// <summary>Yes, but no world frame has come for <see cref="ScanWorldPoses.StoppedAfterSeconds"/>: the things keep their last place.</summary>
        Stopped = 2,
    }

    /// <summary>
    /// Where one part of the scan stands now, in <c>base_link</c>: a scanned vertex v is at R v + (X, Y, Z), with R the unit
    /// quaternion. The identity for a part that stands as scanned.
    /// </summary>
    public readonly struct ScanPartPlace
    {
        public readonly bool Moved, Hidden;
        public readonly float X, Y, Z, Qw, Qx, Qy, Qz;

        public ScanPartPlace(bool moved, bool hidden, float x, float y, float z, float qw, float qx, float qy, float qz)
        {
            Moved = moved;
            Hidden = hidden;
            X = x;
            Y = y;
            Z = z;
            Qw = qw;
            Qx = qx;
            Qy = qy;
            Qz = qz;
        }

        public static ScanPartPlace AsScanned => new ScanPartPlace(false, false, 0, 0, 0, 1, 0, 0, 0);
    }

    /// <summary>
    /// Which part of the loaded scan stands where, from the world the headset hears about (docs/adr/0041 decisions 1 and 2).
    /// A part's id in the world frames is its place in the scan file's table, from 0, plus 1. A thing's pose is its own frame's:
    /// the origin is the middle of the part's bounding box in the file, the axes are <c>base_link</c>'s, so a scanned vertex v
    /// is now at R (v - middle) + p. That counts only while RobotHost's status names this very file by its sha256; otherwise,
    /// and for a part no frame has named, a part stands as scanned.
    /// <para><b>A corrected thing</b> (<see cref="WorldState.ApplyCorrections"/>) must not jump: its picture goes to the new place in
    /// <see cref="EaseSeconds"/>, through one <see cref="TimeBudgetedBlendReconciler"/> for each thing. The reconciler hears of a
    /// thing only at a correction, so all ordinary motion passes untouched, also on top of an ease. The simulation's own body is at the
    /// new place at once. A thing in the hand isn't eased, nor is a RESET. Each correction makes its thing pulse
    /// (<see cref="PulsesSince"/>), a mark that changes nothing aside.</para>
    /// <para><b>A thing taken up</b> (<see cref="TakenUp"/>) is hidden like any parked one, so no hand takes it, but its last place is
    /// kept for a faint picture (<see cref="ScanTakenUp"/>). A RESET takes nothing up and doesn't end such a picture.</para>
    /// <para><b>An extra part</b> (<see cref="SetExtra"/>, ids from <see cref="ExtraPartsCodec.MinId"/>) is a thing the live scan has
    /// added, from a file of its own. It follows the same rules, but it is hidden until a frame says where it stands.</para>
    /// <para><b>An outlined one</b> (<see cref="MaybeNew"/>) is not in the simulation, because it may be a known thing that is missing:
    /// its shape stands as in its file, no frame speaks of it and no hand can take it. Once the thing is in the simulation after all,
    /// the outline stays until both the solid shape and the first frame are here.</para>
    /// <para>No clock of its own; allocates only for a new scan or extra part (<see cref="SetScan"/>, <see cref="SetExtra"/> and the
    /// first <see cref="Update"/> after them), and when the world names a part for the first time (<see cref="Drag"/>).</para>
    /// </summary>
    public sealed class ScanWorldPoses
    {
        /// <summary>Without a world frame for this long the simulation is called stopped. A starting value (they come 50 a second).</summary>
        public const double StoppedAfterSeconds = 0.5;

        /// <summary>
        /// A part further than this from its scanned place, m, or turned by more than <see cref="MovedDegrees"/>, has moved. The
        /// limits within which an untouched thing counts as standing still (docs/adr/0041): two overlapping boxes creep by 0.7 mm.
        /// </summary>
        public const double MovedMetres = 0.002;

        public const double MovedDegrees = 1.0;

        /// <summary>How long a corrected thing's picture takes to its new place. A starting value (docs/adr/0041 decision 2).</summary>
        public const double EaseSeconds = 0.3;

        /// <summary>A correction smaller than both is shown as it is.</summary>
        public const double EaseFromMetres = 0.001, EaseFromDegrees = 0.5;

        /// <summary>How long a corrected thing pulses. A starting value: three of the shader's pulses.</summary>
        public const double PulseSeconds = 3.0;

        /// <summary>After RobotHost's answer to a RESET the things jump for this long: the frames come after the answer, by the playout's delay.</summary>
        public const double ResetSeconds = 0.5;

        // The kinds of 0x94 that matter here.
        private const byte KindPlace = 0, KindTakeAway = 1, KindMark = 5;

        // |vector part| of a unit quaternion = sin(half the angle).
        private static readonly double MovedHalfSine = Math.Sin(MovedDegrees * Math.PI / 360.0);

        /// <summary>What the app's label says: that the simulation has stopped before anything else, then why it refused something (<see cref="EditRefusalNotice"/>).
        /// <paramref name="besideRobot"/>: the same commands move the real robot too.</summary>
        public static string LabelText(ScanWorldMode mode, string refusal, bool besideRobot = false) =>
            mode == ScanWorldMode.Stopped ? "SIMULATION STOPPED" : mode != ScanWorldMode.Running ? "" : refusal.Length > 0 ? refusal
            : besideRobot ? "REAL ROBOT + SIMULATION" : "SIMULATION";

        /// <summary>The scan file's names of its table: inside the workspace box, and past it (docs/recon-scan-format.md). Never a thing.</summary>
        private const string Support = "support", SupportExtension = "support_extension";

        private IReadOnlyList<ReconScanPart> _parts = Array.Empty<ReconScanPart>();
        private bool[] _carried = Array.Empty<bool>();
        private bool _carriedChanged;
        private readonly byte[] _sha = new byte[WorldCodec.Sha256Bytes];
        private double[] _middles = Array.Empty<double>();
        private ScanPartPlace[] _places = Array.Empty<ScanPartPlace>();
        private Thing[] _things = Array.Empty<Thing>();
        private readonly Extra?[] _extras = new Extra?[ExtraPartsCodec.MaxId - ExtraPartsCodec.MinId + 1];
        private FixedClock? _clock;
        private long _jumpUntil = long.MinValue;
        private bool _hasScan;
        private long _seenPoses, _lastPoseTicks;

        public ScanWorldMode Mode { get; private set; }

        /// <summary>The scan drawn is the simulation's world, running or stopped.</summary>
        public bool Active => Mode != ScanWorldMode.None;

        /// <summary>
        /// Taking the scan's things by hand (docs/adr/0041 decision 5): the parts the world's frames have named, over the scan's own
        /// table. Null while the scan is no simulation and before its first frame. Another one when the frames name another part,
        /// never while one is held.
        /// </summary>
        public PointerDrag? Drag { get; private set; }

        /// <summary>The scan's parts, all of its table, drawn or not.</summary>
        public int PartCount => _places.Length;

        /// <summary>The middle of part <paramref name="index"/>'s box as scanned, in the arm's base frame.</summary>
        public System.Numerics.Vector3 MiddleOf(int index) =>
            new System.Numerics.Vector3((float)_middles[3 * index], (float)_middles[3 * index + 1], (float)_middles[3 * index + 2]);

        /// <summary>Takes the scan now drawn, and its file's sha256; its parts stand as scanned until the next <see cref="Update"/>.</summary>
        public void SetScan(IReadOnlyList<ReconScanPart> parts, ReadOnlySpan<byte> fileSha256)
        {
            if (parts == null) throw new ArgumentNullException(nameof(parts));
            if (fileSha256.Length != WorldCodec.Sha256Bytes) throw new ArgumentException("a 32-byte sha256", nameof(fileSha256));
            fileSha256.CopyTo(_sha);
            _middles = new double[parts.Count * 3];
            _places = new ScanPartPlace[parts.Count];
            _things = new Thing[parts.Count];
            for (int i = 0; i < _things.Length; i++) _things[i] = new Thing();
            Array.Clear(_extras, 0, _extras.Length); // another scan's
            _jumpUntil = long.MinValue;
            for (int i = 0; i < parts.Count; i++)
            {
                System.Numerics.Vector3 a = parts[i].BoundsMin, b = parts[i].BoundsMax;
                _middles[3 * i] = ((double)a.X + b.X) / 2;
                _middles[3 * i + 1] = ((double)a.Y + b.Y) / 2;
                _middles[3 * i + 2] = ((double)a.Z + b.Z) / 2;
            }

            _parts = parts;
            _carried = new bool[parts.Count];
            _hasScan = true;
            StandAsScanned();
        }

        /// <summary>What is written over an outlined thing: it was not there at the scan, or it is one of the missing ones.</summary>
        public const string MaybeNewWord = "new?";

        /// <summary>RobotHost names at most this many outlined things at once.</summary>
        public const int MostMaybeNew = 8;

        /// <summary>Whether extra part <paramref name="id"/> is only an outline, as of the last <see cref="Update"/>; <see cref="ExtraPlace"/> says where.</summary>
        public bool MaybeNew(byte id) => FindExtra(id) is Extra extra && extra.Outlined;

        /// <summary>An added thing whose next shape does not come within this time follows the frames again with the one it has.</summary>
        public const double HoldSeconds = 10;

        /// <summary>
        /// Takes the shape of extra part <paramref name="id"/>, or another one for it (the finished part after the rough hull: the thing
        /// keeps its place and its ease). It stands hidden until the next <see cref="Update"/>. False when no scan is loaded, or the id is
        /// not an extra part's or is one of the scan's own, and while an outline waits for its thing's first frame: ask again then. With <paramref name="key"/>, its file's (<see cref="ExtraPart.Key"/>): once RobotHost names another
        /// one, whose middle its frames then speak of, this shape stays where it is until the other is here (<see cref="HoldSeconds"/> at most).
        /// </summary>
        public bool SetExtra(byte id, ReconScanPart part, ulong? key = null)
        {
            if (part == null) throw new ArgumentNullException(nameof(part));
            if (!_hasScan || id < ExtraPartsCodec.MinId || id > ExtraPartsCodec.MaxId || id <= _places.Length) return false;
            ref Extra? extra = ref _extras[id - ExtraPartsCodec.MinId];
            if (extra == null) extra = new Extra();
            else if (extra.Outlined && extra.AwaitsFrame) return false;
            extra.Part = part;
            extra.Key = key;
            extra.HeldSince = null;
            _carriedChanged |= extra.Shown;
            return true;
        }

        /// <summary>Where extra part <paramref name="id"/> stands, as of the last <see cref="Update"/>; hidden when there is none.</summary>
        public ScanPartPlace ExtraPlace(byte id) => FindExtra(id) is Extra extra ? extra.Place : HiddenPlace;

        /// <summary>Whether part <paramref name="index"/> pulses as of the last <see cref="Update"/>, and since when.</summary>
        public bool PulsesSince(int index, out long since) => _things[index].Pulses(out since);

        /// <summary><see cref="PulsesSince"/> for extra part <paramref name="id"/>.</summary>
        public bool ExtraPulsesSince(byte id, out long since)
        {
            since = 0;
            return FindExtra(id) is Extra extra && extra.Thing.Pulses(out since);
        }

        /// <summary>
        /// Whether part <paramref name="index"/> was taken off the real table a moment ago, as of the last <see cref="Update"/>, and where
        /// it is still drawn faintly. <see cref="this[int]"/> says hidden meanwhile.
        /// </summary>
        public bool TakenUp(int index, out ScanPartPlace place)
        {
            ScanTakenUp taken = _things[index].TakenUp;
            place = taken.Showing ? Place(index, taken.LastPlace) : HiddenPlace;
            return taken.Showing;
        }

        /// <summary><see cref="TakenUp"/> for extra part <paramref name="id"/>.</summary>
        public bool ExtraTakenUp(byte id, out ScanPartPlace place)
        {
            place = HiddenPlace;
            if (!(FindExtra(id) is Extra extra) || !extra.Thing.TakenUp.Showing) return false;
            place = Place(extra.Part, extra.Thing.TakenUp.LastPlace);
            return true;
        }

        private Extra? FindExtra(int id) => id < ExtraPartsCodec.MinId || id > ExtraPartsCodec.MaxId ? null : _extras[id - ExtraPartsCodec.MinId];

        private static ScanPartPlace HiddenPlace => new ScanPartPlace(false, true, 0, 0, 0, 1, 0, 0, 0);

        /// <summary>
        /// Works out every part's place at <paramref name="now"/> (<paramref name="ticksPerSecond"/> of the caller's clock).
        /// <paramref name="heldId"/> is the thing in the operator's hand (0: none), <paramref name="resetting"/> whether a RESET waits
        /// for its answer: neither is eased.
        /// </summary>
        public ScanWorldMode Update(WorldState? world, long now, long ticksPerSecond, byte heldId = 0, bool resetting = false)
        {
            if (!_hasScan || world == null || !world.RunsScene(_sha))
            {
                if (Mode != ScanWorldMode.None) StandAsScanned();
                return Mode;
            }

            // The half second counts from the moment the world fits, too: a simulation that never sends a frame is stopped.
            if (Mode == ScanWorldMode.None || world.PosesApplied != _seenPoses)
            {
                _seenPoses = world.PosesApplied;
                _lastPoseTicks = now;
            }

            Mode = now - _lastPoseTicks > StoppedAfterSeconds * ticksPerSecond ? ScanWorldMode.Stopped : ScanWorldMode.Running;
            if (_clock == null || _clock.TicksPerSecond != ticksPerSecond) _clock = new FixedClock(ticksPerSecond);
            if (resetting) _jumpUntil = now + (long)(ResetSeconds * ticksPerSecond);
            bool jump = now < _jumpUntil;
            for (int i = 0; i < _extras.Length; i++)
            {
                if (!(_extras[i] is Extra extra)) continue;
                byte id = (byte)(ExtraPartsCodec.MinId + i);
                bool there = world.TryGetExtra(id, out ExtraPart told) && told.Present;
                bool same = !extra.Key.HasValue || told.Key == extra.Key;
                if (told.Maybe ? same || extra.Outlined : there && extra.Outlined && !same)
                {
                    extra.Outlined = true;
                    extra.AwaitsFrame = there && !world.TryGet(id, out _, out _);
                    extra.Place = ScanPartPlace.AsScanned;
                    if (extra.Shown) _carriedChanged = true;
                    extra.Shown = false;
                    continue;
                }

                extra.Outlined = false;
                bool shown = extra.Thing.Step(world, id, now, _clock, jump || id == heldId, true, there, out ObjectPose at);
                bool other = shown && extra.Shown && !at.Parked && extra.Key.HasValue && told.Key != extra.Key;
                if (!other) extra.HeldSince = null;
                else if (extra.HeldSince == null) extra.HeldSince = now;
                if (!(extra.HeldSince is long since) || now - since > HoldSeconds * ticksPerSecond) extra.Place = shown ? Place(extra.Part, at) : HiddenPlace;
                if (shown == extra.Shown) continue;
                extra.Shown = shown;
                _carriedChanged = true;
            }

            for (int i = 0; i < _places.Length && i < byte.MaxValue; i++)
            {
                byte id = (byte)(i + 1);
                bool carried = _things[i].Step(world, id, now, _clock, jump || id == heldId, false, true, out ObjectPose pose);
                _places[i] = carried ? Place(i, pose) : ScanPartPlace.AsScanned;
                if (carried == _carried[i]) continue;
                _carried[i] = carried;
                _carriedChanged = true;
            }

            if (_carriedChanged && (Drag == null || !Drag.IsDragging)) MakeDrag();
            return Mode;
        }

        /// <summary>Where the part at <paramref name="index"/> would stand with the middle of its box at <paramref name="pose"/>: the copy in the hand.</summary>
        public ScanPartPlace PlaceAt(int index, in RigidTransform pose) => Place(index, ObjectPose.Of(0, 0, pose));

        /// <summary><see cref="PlaceAt"/> by the thing's id, extra parts included.</summary>
        public ScanPartPlace PlaceOf(byte id, in RigidTransform pose) =>
            FindExtra(id) is Extra extra ? Place(extra.Part, ObjectPose.Of(0, 0, pose)) : PlaceAt(id - 1, pose);

        private void MakeDrag()
        {
            _carriedChanged = false;
            var things = new List<ScannedThing>();
            double xMin = double.PositiveInfinity, xMax = double.NegativeInfinity, yMin = double.PositiveInfinity, yMax = double.NegativeInfinity;
            for (int i = 0; i < _parts.Count; i++)
            {
                ReconScanPart part = _parts[i];
                System.Numerics.Vector3 a = part.BoundsMin, b = part.BoundsMax;
                if (part.Name == Support || part.Name == SupportExtension)
                {
                    xMin = Math.Min(xMin, a.X);
                    xMax = Math.Max(xMax, b.X);
                    yMin = Math.Min(yMin, a.Y);
                    yMax = Math.Max(yMax, b.Y);
                }
                else if (_carried[i] && things.Count < WorldScene.MaxObjects) // RobotHost runs no scan with more
                {
                    // The mass is the simulation's business; a scene's object must have one.
                    things.Add(new ScannedThing((byte)(i + 1), part.Name, _middles[3 * i], _middles[3 * i + 1], _middles[3 * i + 2],
                        (double)b.X - a.X, (double)b.Y - a.Y, (double)b.Z - a.Z, 1.0));
                }
            }

            for (int i = 0; i < _extras.Length && things.Count < WorldScene.MaxObjects; i++)
            {
                if (!(_extras[i] is Extra extra) || !extra.Shown) continue;
                System.Numerics.Vector3 a = extra.Part.BoundsMin, b = extra.Part.BoundsMax;
                things.Add(new ScannedThing((byte)(ExtraPartsCodec.MinId + i), extra.Part.Name, ((double)a.X + b.X) / 2, ((double)a.Y + b.Y) / 2,
                    ((double)a.Z + b.Z) / 2, (double)b.X - a.X, (double)b.Y - a.Y, (double)b.Z - a.Z, 1.0));
            }

            Drag = things.Count > 0 && xMin <= xMax && yMin <= yMax
                ? new PointerDrag(WorldScene.OfScan("scan", "", things.ToArray()), xMin, xMax, yMin, yMax)
                : null; // nothing to take, or no table to put it on
        }

        /// <summary>Where the part at <paramref name="index"/> of the file's table stands, as of the last <see cref="Update"/>.</summary>
        public ScanPartPlace this[int index] => _places[index];

        private void StandAsScanned()
        {
            Mode = ScanWorldMode.None;
            Drag = null;
            Array.Clear(_carried, 0, _carried.Length);
            _carriedChanged = false;
            for (int i = 0; i < _places.Length; i++)
            {
                _places[i] = ScanPartPlace.AsScanned;
                _things[i].Forget();
                _things[i].TakenUp.Forget();
            }

            foreach (Extra? extra in _extras) extra?.Hide();
        }

        private ScanPartPlace Place(int index, in ObjectPose p) => Place(_middles[3 * index], _middles[3 * index + 1], _middles[3 * index + 2], p);

        private static ScanPartPlace Place(ReconScanPart part, in ObjectPose p)
        {
            System.Numerics.Vector3 a = part.BoundsMin, b = part.BoundsMax;
            return Place(((double)a.X + b.X) / 2, ((double)a.Y + b.Y) / 2, ((double)a.Z + b.Z) / 2, p);
        }

        private static ScanPartPlace Place(double mx, double my, double mz, in ObjectPose p)
        {
            double w = p.Qw, x = p.Qx, y = p.Qy, z = p.Qz;
            double norm = Math.Sqrt(w * w + x * x + y * y + z * z);
            if (!(norm > 1e-6)) return ScanPartPlace.AsScanned; // no turn at all is not a pose
            w /= norm;
            x /= norm;
            y /= norm;
            z /= norm;
            double dx = p.X - mx, dy = p.Y - my, dz = p.Z - mz;
            bool moved = dx * dx + dy * dy + dz * dz > MovedMetres * MovedMetres || x * x + y * y + z * z > MovedHalfSine * MovedHalfSine;

            // R (v - m) + p = R v + (p - R m), with R m = m + 2 w (u x m) + 2 u x (u x m).
            double cx = y * mz - z * my, cy = z * mx - x * mz, cz = x * my - y * mx;
            double rx = mx + 2 * (w * cx + y * cz - z * cy), ry = my + 2 * (w * cy + z * cx - x * cz), rz = mz + 2 * (w * cz + x * cy - y * cx);
            return new ScanPartPlace(moved, p.Parked, (float)(p.X - rx), (float)(p.Y - ry), (float)(p.Z - rz), (float)w, (float)x, (float)y, (float)z);
        }

        /// <summary>The reconciler asks its clock only how long a second is.</summary>
        private sealed class FixedClock : ITimeAuthority
        {
            public FixedClock(long ticksPerSecond) => TicksPerSecond = ticksPerSecond;
            public long TicksPerSecond { get; }
            public long NowTicks => 0;
        }

        private sealed class Extra
        {
            public ReconScanPart Part = null!;
            public ScanPartPlace Place = HiddenPlace;
            public ulong? Key;
            public long? HeldSince; // RobotHost speaks of another file's shape since then
            public readonly Thing Thing = new Thing();
            public bool Shown;
            public bool Outlined, AwaitsFrame;

            public void Hide()
            {
                Outlined = AwaitsFrame = false;
                Place = HiddenPlace;
                Shown = false;
                Thing.Forget();
                Thing.TakenUp.Forget();
            }
        }

        /// <summary>One thing's picture: what was last shown, the ease it is in, and the corrections it has taken.</summary>
        private sealed class Thing
        {
            private IReconciler<Pose>? _ease;
            private FixedClock? _clock;
            private bool _shown, _easing, _pulsing, _parked;
            private Pose _last;
            private uint _lastSnapshot;
            private long _lastTicks, _since;
            private int _taken;

            public readonly ScanTakenUp TakenUp = new ScanTakenUp();

            public void Forget() => _shown = _easing = _pulsing = false;

            public bool Pulses(out long since)
            {
                since = _since;
                return _pulsing;
            }

            /// <summary>The pose to show; false when there is none. <paramref name="jump"/>: nothing is eased now.</summary>
            public bool Step(WorldState world, byte id, long now, FixedClock clock, bool jump, bool extra, bool there, out ObjectPose show)
            {
                if (_clock != clock)
                {
                    _clock = clock;
                    _easing = false;
                    _ease = new TimeBudgetedBlendReconciler(new ReconcilerConfig((float)EaseFromMetres, (float)(EaseFromDegrees * Math.PI / 180.0),
                        (long)(EaseSeconds * clock.TicksPerSecond), 1000f, 1000f, 1), new NullMetricSink(), clock); // no speed limit: always EaseSeconds
                }

                if (!world.TryGet(id, out show, out _) || !there)
                {
                    // An added thing that RobotHost no longer has was taken up, unless it went with a RESET.
                    if (extra && _shown && !_parked && !jump) TakenUp.TakenAway(now);
                    TakenUp.OutOfSight(now, clock.TicksPerSecond);
                    Forget();
                    return false;
                }

                uint snapshot = world.SnapshotOf(id);
                int heard = world.Corrections(id);
                var target = new Pose(new System.Numerics.Vector3(show.X, show.Y, show.Z), new System.Numerics.Quaternion(show.Qx, show.Qy, show.Qz, show.Qw));
                if (jump) _easing = _pulsing = false;
                if (!_shown || heard < _taken)
                {
                    // Seen for the first time: its older corrections are no news, but a thing the live scan has added is itself one.
                    _taken = heard;
                    if (extra && heard > 0 && !jump) StartPulse(now);
                }

                if (heard - _taken > WorldState.CorrectionsKept) _taken = heard - WorldState.CorrectionsKept;
                bool corrected = false;
                while (_taken < heard)
                {
                    world.GetCorrection(id, _taken, out byte kind, out uint from);
                    if (!Reached(snapshot, from)) break; // its frame still waits out the playout
                    _taken++;
                    if (kind == KindTakeAway) TakenUp.TakenAway(now);
                    if (jump || kind == KindMark) continue;
                    StartPulse(now);
                    // Shown from that frame on already (the message came late): the jump is over, and easing now would be a second one.
                    corrected |= kind == KindPlace && !Reached(_lastSnapshot, from);
                }

                if (corrected && !_parked && !show.Parked)
                {
                    if (!_easing)
                    {
                        _ease!.Reset();
                        _ease.Reconcile(_last, Math.Min(_lastTicks, now - 1));
                        _easing = true;
                    }

                    _ease!.Observe(new Stamped<Pose>(now, target), _last, default);
                }

                if (_easing)
                {
                    Pose eased = _ease!.Reconcile(target, now);
                    _easing = !_ease.IsConverged || eased.Position != target.Position || eased.Rotation != target.Rotation;
                    show = new ObjectPose(show.Id, show.Flags, eased.Position.X, eased.Position.Y, eased.Position.Z,
                        eased.Rotation.W, eased.Rotation.X, eased.Rotation.Y, eased.Rotation.Z);
                    target = eased;
                }

                if (_pulsing && now - _since > PulseSeconds * clock.TicksPerSecond) _pulsing = false;
                if (show.Parked) TakenUp.OutOfSight(now, clock.TicksPerSecond);
                else TakenUp.InSight(show, now, clock.TicksPerSecond);
                _shown = true;
                _parked = show.Parked;
                _last = target;
                _lastSnapshot = snapshot;
                _lastTicks = now;
                return true;
            }

            private void StartPulse(long now)
            {
                _pulsing = true;
                _since = now;
            }

            // The frames' numbers wrap around.
            private static bool Reached(uint snapshot, uint from) => (int)(snapshot - from) >= 0;
        }
    }
}
