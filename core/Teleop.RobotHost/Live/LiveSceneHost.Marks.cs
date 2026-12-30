#nullable enable
using System;
using System.Numerics;
using Teleop.Core.Correction;
using Teleop.Core.Types;
using Teleop.RobotArm.Wire;

namespace Teleop.RobotHost.Live
{
    /// <summary>
    /// The corrector's marks on their way to the headset (<see cref="LastLookMarksCodec"/>): the corrector says once that a thing is far from
    /// its real one, and here the mark is kept, with the newest reports' place, until it ends: the thing was corrected, taken away or put
    /// back with the table, or it stands where the real one is. While the real one isn't seen the mark isn't told.
    /// </summary>
    public sealed partial class LiveSceneHost
    {
        /// <summary>
        /// So long near the real one ends a mark: a little later than in the corrector, which marks a thing again only after it ended the
        /// mark itself.
        /// </summary>
        public const double MarkEndsSeconds = AtRestSceneCorrector.GoneSeconds + 0.5;

        // Where a thing fits in more than one way the reports may change between them: only a real move changes the told place.
        private const float SameMarkMetres = 0.005f;

        private struct Marked
        {
            public bool On;

            /// <summary>Whose reports say where the real one is: the thing itself, or the new thing that could be it.</summary>
            public byte Source;

            public Pose Real, Copy;

            /// <summary>Pictures' times.</summary>
            public long Seen, Far;
        }

        private readonly Marked[] _marks = new Marked[LastLookCodec.MaxThings];
        private readonly LastLookMark[] _markTold = new LastLookMark[LastLookMarksCodec.MaxMarks];
        private readonly byte[] _marksDatagram = new byte[LastLookMarksCodec.HeaderBytes + LastLookMarksCodec.EntryBytes * LastLookMarksCodec.MaxMarks];
        private ReportedThing[] _newestThings = Array.Empty<ReportedThing>();

        private void OnMark(in SceneCorrection c)
        {
            int i = _watch.SlotOf(c.Id);
            if (i < 0 || i >= _marks.Length) return;
            byte source = c.Id;
            if (c.Reason == SceneCorrectionReason.SeenNew)
            {
                float nearest = SameMarkMetres;
                foreach (ref readonly ReportedThing thing in _newestThings.AsSpan())
                {
                    if (thing.State != ReportedThingState.New || Vector3.Distance(thing.Pose.Position, c.Pose.Position) > nearest) continue;
                    (nearest, source) = (Vector3.Distance(thing.Pose.Position, c.Pose.Position), thing.Id);
                }
            }

            ref Marked m = ref _marks[i];
            (m.On, m.Source, m.Real, m.Seen, m.Far) = (true, source, c.Pose, _newestPicture, _newestPicture);
        }

        private void EndMark(int slot)
        {
            if (slot >= 0 && slot < _marks.Length) _marks[slot].On = false;
        }

        private void EndMarks()
        {
            for (int i = 0; i < _marks.Length; i++) _marks[i].On = false;
        }

        private void SeeMarked(long picture, ReadOnlySpan<ReportedThing> things)
        {
            if (picture < _newestPicture) return;
            for (int i = 0; i < _marks.Length; i++)
            {
                ref Marked m = ref _marks[i];
                if (!m.On) continue;
                foreach (ref readonly ReportedThing thing in things)
                {
                    if (thing.Id != m.Source || thing.State is not (ReportedThingState.There or ReportedThingState.Moved or ReportedThingState.New)) continue;
                    m.Seen = picture;
                    if (Vector3.Distance(thing.Pose.Position, m.Real.Position) > SameMarkMetres
                        || (thing.OtherCount == 0 && thing.FreeAxis == default && CopyWatch.Angle(thing.Pose.Rotation, m.Real.Rotation) > MovedRadians)) m.Real = thing.Pose;
                    if (Vector3.Distance(m.Real.Position, m.Copy.Position) > AtRestSceneCorrector.MarkMetres) m.Far = picture;
                    else if (picture - m.Far >= MarkEndsSeconds * _tps) m.On = false;
                }
            }
        }

        private void SendMarks(uint number, Action<byte[], int> send)
        {
            int count = 0;
            for (int i = 0; i < _marks.Length && count < _markTold.Length; i++)
            {
                ref Marked m = ref _marks[i];
                if (!m.On || _newestPicture - m.Seen >= UnknownSeconds * _tps) continue;
                byte id = _watch.IdAt(i);
                // The reports speak of another point of an added thing than the world state does.
                Vector3 at = m.Real.Position;
                if (_added.TryGetValue(id, out Added? thing)) at += Vector3.Transform(thing.Offset, m.Real.Rotation);
                _markTold[count++] = new LastLookMark(id, new Pose(at, m.Real.Rotation));
            }

            if (LastLookMarksCodec.TryEncode(number, _markTold.AsSpan(0, count), _marksDatagram, out int n)) send(_marksDatagram, n);
        }
    }
}
