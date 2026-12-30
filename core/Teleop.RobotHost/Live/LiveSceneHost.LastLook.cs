#nullable enable
using System;
using System.Numerics;
using Teleop.Core.Types;
using Teleop.RobotArm.Wire;

namespace Teleop.RobotHost.Live
{
    /// <summary>
    /// The headset is told how old the last look at the real table is and which things' real place isn't known (docs/adr/0041 section 12,
    /// <see cref="LastLookCodec"/>): <see cref="LooksPerSecond"/> times a second, and at once when anything but the age changes.
    /// </summary>
    public sealed partial class LiveSceneHost
    {
        /// <summary>Without a report for so long the live scan counts as stopped; at once when its connection closes.</summary>
        public const double StoppedSeconds = 5;

        /// <summary>A real thing that was only hidden or unsure for so long isn't known to be where it was.</summary>
        public const double UnknownSeconds = 2;

        public const int LooksPerSecond = 5;

        // A thing further than this from its last known real place was moved in practice: what the simulation seats by (up to 8 mm) is less.
        private const float MovedMetres = 0.015f;
        private const float MovedRadians = 5f * MathF.PI / 180f;

        private readonly long[] _seenAt = NoTimes(), _unknownAt = NoTimes();
        private readonly Pose[] _real = new Pose[LastLookCodec.MaxThings];
        private readonly bool[] _hasReal = new bool[LastLookCodec.MaxThings], _movedInPractice = new bool[LastLookCodec.MaxThings];
        private readonly LastLookThing[] _look = new LastLookThing[LastLookCodec.MaxThings], _lookSent = new LastLookThing[LastLookCodec.MaxThings];
        private readonly byte[] _lookDatagram = new byte[JointDatagram.MaxBytes];
        private long _firstReport = long.MinValue, _lastReport = long.MinValue, _newestPicture = long.MinValue, _lookSentAt = long.MinValue;
        private int _lookSentCount;
        private bool _person, _personSent;
        private LiveScanStage _stageSent;
        private uint _lookNumber;

        public void OnTick(long now, Action<byte[], int>? send)
        {
            if (send == null)
            {
                _lookSentAt = long.MinValue; // who subscribes next is told at once
                return;
            }

            LiveScanStage stage = _reports.Closed || (_lastReport != long.MinValue && now - _lastReport > StoppedSeconds * _tps) ? LiveScanStage.Stopped
                : _lastReport == long.MinValue ? LiveScanStage.Starting : LiveScanStage.Looking;
            int count = Math.Min(_watch.Count, LastLookCodec.MaxThings);
            for (int i = 0; i < count; i++) _look[i] = new LastLookThing(_watch.IdAt(i), IsKnown(i), _movedInPractice[i]);
            bool changed = _lookSentAt == long.MinValue || stage != _stageSent || _person != _personSent || count != _lookSentCount
                || !_look.AsSpan(0, count).SequenceEqual(_lookSent.AsSpan(0, count));
            if (!changed && now - _lookSentAt < _tps / LooksPerSecond) return;

            uint age = _newestPicture == long.MinValue ? 0 : (uint)Math.Clamp((now - _newestPicture) * 1000.0 / _tps, 0, uint.MaxValue);
            if (!LastLookCodec.TryEncode(stage, _person, ++_lookNumber, age, _look.AsSpan(0, count), _lookDatagram, out int n)) return;
            _look.AsSpan(0, count).CopyTo(_lookSent);
            (_lookSentAt, _stageSent, _personSent, _lookSentCount) = (now, stage, _person, count);
            send(_lookDatagram, n);
            SendMarks(_lookNumber, send);
        }

        /// <summary>By the reports' own times: when they stop, nothing turns unknown for that.</summary>
        private bool IsKnown(int slot)
        {
            if (_unknownAt[slot] == long.MinValue || _unknownAt[slot] <= _seenAt[slot]) return true;
            return _lastReport - Math.Max(_seenAt[slot], _firstReport) < UnknownSeconds * _tps;
        }

        private void HeardReport(long picture, long arrived, bool person, ReadOnlySpan<ReportedThing> things)
        {
            if (_firstReport == long.MinValue) _firstReport = arrived;
            _lastReport = Math.Max(_lastReport, arrived);
            _newestPicture = Math.Max(_newestPicture, picture);
            _person = person;
            SeeMarked(picture, things);
            foreach (ref readonly ReportedThing thing in things)
            {
                int i = _watch.SlotOf(thing.Id);
                if (i < 0 || i >= LastLookCodec.MaxThings) continue;
                if (thing.State is ReportedThingState.Hidden or ReportedThingState.Unsure) _unknownAt[i] = arrived;
                else _seenAt[i] = arrived;
            }
        }

        /// <summary>Which things stand elsewhere than the real one was last known to: a hand or the arm moved them in practice.</summary>
        private void SeeCopy(ReadOnlySpan<CopyThing> copy)
        {
            foreach (ref readonly CopyThing thing in copy)
            {
                int i = _watch.SlotOf(thing.Id);
                if (i < 0 || i >= LastLookCodec.MaxThings) continue;
                _marks[i].Copy = thing.Pose;
                _marks[i].On &= thing.Present;
                if (!thing.Present) continue;
                if (!_hasReal[i]) (_hasReal[i], _real[i]) = (true, thing.Pose);
                _movedInPractice[i] = Vector3.Distance(thing.Pose.Position, _real[i].Position) > MovedMetres
                    || CopyWatch.Angle(thing.Pose.Rotation, _real[i].Rotation) > MovedRadians;
            }
        }

        /// <summary>The simulation carried out a correction: that is where the live scan says the real thing is.</summary>
        private void RealPlaceIs(int slot, in SceneCorrection c)
        {
            if (slot >= LastLookCodec.MaxThings || c.Reason == SceneCorrectionReason.KeptAlong) return;
            if (c.Kind is SceneCorrectionKind.Place or SceneCorrectionKind.BringBack or SceneCorrectionKind.Add) (_hasReal[slot], _real[slot]) = (true, c.Pose);
        }

        private static long[] NoTimes()
        {
            var times = new long[LastLookCodec.MaxThings];
            Array.Fill(times, long.MinValue);
            return times;
        }
    }
}
