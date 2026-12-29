using System;
using System.Collections.Generic;
using Teleop.Core.Reconstruction;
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
    /// and for a part no frame has named, a part stands as scanned. No clock of its own; allocates only in <see cref="SetScan"/>
    /// and when the world names a part for the first time (<see cref="Drag"/>).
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

        // |vector part| of a unit quaternion = sin(half the angle).
        private static readonly double MovedHalfSine = Math.Sin(MovedDegrees * Math.PI / 360.0);

        /// <summary>What the app's label says: that the simulation has stopped before anything else, then why it refused something (<see cref="EditRefusalNotice"/>).</summary>
        public static string LabelText(ScanWorldMode mode, string refusal) =>
            mode == ScanWorldMode.Stopped ? "SIMULATION STOPPED" : mode != ScanWorldMode.Running ? "" : refusal.Length > 0 ? refusal : "SIMULATION";

        /// <summary>The scan file's names of its table: inside the workspace box, and past it (docs/recon-scan-format.md). Never a thing.</summary>
        private const string Support = "support", SupportExtension = "support_extension";

        private IReadOnlyList<ReconScanPart> _parts = Array.Empty<ReconScanPart>();
        private bool[] _carried = Array.Empty<bool>();
        private bool _carriedChanged;
        private readonly byte[] _sha = new byte[WorldCodec.Sha256Bytes];
        private double[] _middles = Array.Empty<double>();
        private ScanPartPlace[] _places = Array.Empty<ScanPartPlace>();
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

        /// <summary>Takes the scan now drawn, and its file's sha256; its parts stand as scanned until the next <see cref="Update"/>.</summary>
        public void SetScan(IReadOnlyList<ReconScanPart> parts, ReadOnlySpan<byte> fileSha256)
        {
            if (parts == null) throw new ArgumentNullException(nameof(parts));
            if (fileSha256.Length != WorldCodec.Sha256Bytes) throw new ArgumentException("a 32-byte sha256", nameof(fileSha256));
            fileSha256.CopyTo(_sha);
            _middles = new double[parts.Count * 3];
            _places = new ScanPartPlace[parts.Count];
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

        /// <summary>Works out every part's place at <paramref name="now"/> (<paramref name="ticksPerSecond"/> of the caller's clock).</summary>
        public ScanWorldMode Update(WorldState? world, long now, long ticksPerSecond)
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
            for (int i = 0; i < _places.Length && i < byte.MaxValue; i++)
            {
                bool carried = world.TryGet((byte)(i + 1), out ObjectPose pose, out _);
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
            for (int i = 0; i < _places.Length; i++) _places[i] = ScanPartPlace.AsScanned;
        }

        private ScanPartPlace Place(int index, in ObjectPose p)
        {
            double w = p.Qw, x = p.Qx, y = p.Qy, z = p.Qz;
            double norm = Math.Sqrt(w * w + x * x + y * y + z * z);
            if (!(norm > 1e-6)) return ScanPartPlace.AsScanned; // no turn at all is not a pose
            w /= norm;
            x /= norm;
            y /= norm;
            z /= norm;
            double mx = _middles[3 * index], my = _middles[3 * index + 1], mz = _middles[3 * index + 2];
            double dx = p.X - mx, dy = p.Y - my, dz = p.Z - mz;
            bool moved = dx * dx + dy * dy + dz * dz > MovedMetres * MovedMetres || x * x + y * y + z * z > MovedHalfSine * MovedHalfSine;

            // R (v - m) + p = R v + (p - R m), with R m = m + 2 w (u x m) + 2 u x (u x m).
            double cx = y * mz - z * my, cy = z * mx - x * mz, cz = x * my - y * mx;
            double rx = mx + 2 * (w * cx + y * cz - z * cy), ry = my + 2 * (w * cy + z * cx - x * cz), rz = mz + 2 * (w * cz + x * cy - y * cx);
            return new ScanPartPlace(moved, p.Parked, (float)(p.X - rx), (float)(p.Y - ry), (float)(p.Z - rz), (float)w, (float)x, (float)y, (float)z);
        }
    }
}
