using System;
using Teleop.Core.Contracts;
using Teleop.Core.Types;

// C# 9: block-scoped namespace only. File-scoped namespaces (namespace X;) are C# 10
// and will not compile in Unity 2022.3.
namespace Teleop.Core.Correction
{
    /// <summary>
    /// Registry key <c>snap</c>: every report is believed at once, with <see cref="ReportedThing.Pose"/> as it is. The baseline
    /// that shows what goes wrong (docs/adr/0041 section 9), so it must not be made cleverer.
    ///
    /// <b>It breaks clauses 1 and 2 of <see cref="ISceneCorrector"/> on purpose:</b> a late picture drags a thing back to where
    /// it was before the operator moved it, and a touched or held thing is placed all the same. One report of <c>Gone</c> takes
    /// a thing away. Clause 3 holds because <c>Hidden</c> and <c>Unsure</c> bring no pose that could be believed. Clauses 4 to 6
    /// hold. Every decision is a batch of its own, in the order of the things' numbers; stacks are not kept together.
    /// </summary>
    public sealed class SnapSceneCorrector : ISceneCorrector
    {
        /// <summary>Nearer than this in place and turn the copy already stands at the reported pose: nothing to set.</summary>
        private const float SamePlaceMetres = 0.0001f;

        private const float SameTurnRadians = 0.001f;

        private readonly int _maxThings;

        // All by the thing's number.
        private readonly bool[] _known = new bool[CorrectionMath.IdCount];
        private readonly bool[] _present = new bool[CorrectionMath.IdCount];
        private readonly Pose[] _copyPose = new Pose[CorrectionMath.IdCount];
        private readonly bool[] _hasPending = new bool[CorrectionMath.IdCount];
        private readonly SceneCorrection[] _pending = new SceneCorrection[CorrectionMath.IdCount];
        private readonly bool[] _open = new bool[CorrectionMath.IdCount];
        private readonly int[] _openBatch = new int[CorrectionMath.IdCount];

        private int _knownCount;
        private long _lastReport;

        /// <summary>Runs on over a <see cref="Reset"/>, so an outcome that comes late can't be taken for a newer one.</summary>
        private int _nextBatch;

        public SnapSceneCorrector(SceneCorrectorConfig config)
        {
            CorrectionMath.CheckConfig(config);
            _maxThings = config.MaxThings;
            _lastReport = long.MinValue;
        }

        public void ObserveCopy(long sensedTicks, ReadOnlySpan<CopyThing> things)
        {
            for (int i = 0; i < things.Length; i++)
            {
                byte id = things[i].Id;
                if (id == 0)
                {
                    continue;
                }

                Learn(id);
                _present[id] = things[i].Present;
                _copyPose[id] = things[i].Pose;
            }
        }

        public void ObserveReport(in SceneReport report, ReadOnlySpan<ReportedThing> things, ReadOnlySpan<Pose> otherPoses,
            ReadOnlySpan<byte> couldBe)
        {
            if (report.Number <= _lastReport)
            {
                return;
            }

            _lastReport = report.Number;
            for (int i = 0; i < things.Length; i++)
            {
                byte id = things[i].Id;
                if (id == 0)
                {
                    continue;
                }

                // The newest report is the only one that counts, also when it takes back what the one before said.
                _hasPending[id] = false;
                Pose pose = things[i].Pose;
                switch (things[i].State)
                {
                    case ReportedThingState.There:
                    case ReportedThingState.Moved:
                        if (_known[id])
                        {
                            Want(id, pose, report.Number);
                        }

                        break;
                    case ReportedThingState.New:
                        if (_known[id])
                        {
                            Want(id, pose, report.Number);
                        }
                        else if (_knownCount < _maxThings)
                        {
                            SetPending(id, SceneCorrectionKind.Add, SceneCorrectionReason.SeenNew, report.Number, pose);
                        }

                        break;
                    case ReportedThingState.Gone:
                        if (_known[id] && _present[id])
                        {
                            SetPending(id, SceneCorrectionKind.TakeAway, SceneCorrectionReason.SeenGone, report.Number, _copyPose[id]);
                        }

                        break;
                    default:
                        break; // Hidden and Unsure bring no pose
                }
            }
        }

        public bool TryDecide(long nowTicks, Span<SceneCorrection> output, out int count)
        {
            count = 0;
            for (int id = 1; id < CorrectionMath.IdCount && count < output.Length; id++)
            {
                if (!_hasPending[id] || _open[id])
                {
                    continue;
                }

                SceneCorrection wanted = _pending[id];
                _hasPending[id] = false;
                _open[id] = true;
                _openBatch[id] = _nextBatch;
                output[count++] = new SceneCorrection(wanted.Id, wanted.Kind, wanted.Reason, _nextBatch, wanted.ReportNumber,
                    wanted.Pose);
                _nextBatch++;
            }

            return count > 0;
        }

        public void ObserveOutcome(in SceneCorrection correction, CorrectionOutcome outcome, long nowTicks)
        {
            byte id = correction.Id;
            if (!_open[id] || _openBatch[id] != correction.Batch)
            {
                return;
            }

            _open[id] = false;
            if (outcome != CorrectionOutcome.Applied)
            {
                return;
            }

            // The next state of the copy says the same; until it comes, a report must not ask for this again.
            if (correction.Kind == SceneCorrectionKind.TakeAway)
            {
                _present[id] = false;
                return;
            }

            Learn(id);
            _present[id] = true;
            _copyPose[id] = correction.Pose;
        }

        public void ObserveArmMoved(long nowTicks)
        {
        }

        public void ObserveShape(byte id, long nowTicks)
        {
        }

        public void Reset(long nowTicks)
        {
            Array.Clear(_known, 0, _known.Length);
            Array.Clear(_present, 0, _present.Length);
            Array.Clear(_hasPending, 0, _hasPending.Length);
            Array.Clear(_open, 0, _open.Length);
            _knownCount = 0;
            _lastReport = long.MinValue;
        }

        private void Learn(byte id)
        {
            if (!_known[id])
            {
                _known[id] = true;
                _knownCount++;
            }
        }

        private void Want(byte id, in Pose pose, long reportNumber)
        {
            if (!_present[id])
            {
                SetPending(id, SceneCorrectionKind.BringBack, SceneCorrectionReason.SeenAgain, reportNumber, pose);
            }
            else if (PoseMath.PositionErrorMeters(_copyPose[id], pose) > SamePlaceMetres ||
                PoseMath.OrientationErrorRadians(_copyPose[id], pose) > SameTurnRadians)
            {
                SetPending(id, SceneCorrectionKind.Place, SceneCorrectionReason.SeenElsewhere, reportNumber, pose);
            }
        }

        private void SetPending(byte id, SceneCorrectionKind kind, SceneCorrectionReason reason, long reportNumber, in Pose pose)
        {
            _hasPending[id] = true;
            _pending[id] = new SceneCorrection(id, kind, reason, 0, reportNumber, pose);
        }
    }
}
