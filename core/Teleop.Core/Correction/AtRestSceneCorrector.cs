using System;
using System.Numerics;
using Teleop.Core.Contracts;
using Teleop.Core.Types;

// C# 9: block-scoped namespace only. File-scoped namespaces (namespace X;) are C# 10
// and will not compile in Unity 2022.3.
namespace Teleop.Core.Correction
{
    /// <summary>
    /// Registry key <c>at-rest</c>: a thing is corrected only while it lies still in both worlds, after two reports in a row
    /// that agree (docs/adr/0041 sections 10 and 11). A report is a measurement, not the truth, so a later settled answer
    /// always replaces an earlier one.
    ///
    /// <b>What it does with a thing of the copy.</b>
    /// <list type="bullet">
    /// <item>Free and at rest: placed where two reports in a row see it, if that is outside the dead zone. What stands on it
    /// and has no settled report of its own goes along, all in one batch, from the bottom up.</item>
    /// <item>Touched or moving: left alone; marked after <see cref="MarkAfterSeconds"/> of a large difference.</item>
    /// <item>Held: let go of when the real one is seen lying still at the place the copy lifted it from, or as low as that;
    /// placed later, by the first rule.</item>
    /// <item>Gone for long enough: taken away, once nothing stands on it any more. Seen again: brought back.</item>
    /// <item>New: added after <see cref="NewUnclaimedSeconds"/> in which it could be no known thing that is missing.</item>
    /// <item>Added, and no longer in the reports at all: the live scan took it back, so it is taken away.</item>
    /// <item>Changed by a person, with <see cref="OwnChanges.KeepUntilRealMoves"/>: its reports are compared with its home, the
    /// last known place of the real one, and not with the copy. It is left alone while they agree with that, and never let go of.
    /// </item>
    /// </list>
    ///
    /// <b>Assumptions.</b> The turn that can't be seen of a round thing is about an axis through the origin of its own frame.
    /// The copy's first resting pose of a thing is where the scan found it, so <c>There</c> says nothing new about a thing that
    /// still stands there. The errors of two reports are taken as independent.
    ///
    /// The late-picture rule is checked when deciding, not when hearing: a change in the copy also makes the reports worthless
    /// that were heard before it. Every change counts, also the corrector's own corrections.
    /// </summary>
    public sealed class AtRestSceneCorrector : ISceneCorrector
    {
        // ---- The numbers to tune. All starting values of docs/adr/0041 unless said otherwise. ----

        /// <summary>The dead zone is this many standard deviations, but never less than the two floors.</summary>
        public const float DeadZoneSigmas = 3f;

        public const float DeadZoneMetres = 0.003f;
        public const float DeadZoneRadians = 2f * Degree;

        /// <summary>
        /// A thing that a report has placed is placed again for a small difference (below this many dead zones) only when this
        /// many reports in a row lie outside. Else the noise of the reports alone moves it every few seconds. Not from the ADR.
        /// </summary>
        public const float SmallDifferenceDeadZones = 3f;

        public const int ReportsForASmallDifference = 5;

        /// <summary>The shortest time between two corrections of one thing, and before a refused one is tried again.</summary>
        public const double BetweenCorrectionsSeconds = 0.5;

        /// <summary>A reported tilt smaller than this is an error of the report: the thing stands on the same face.</summary>
        public const float KeepTiltRadians = 6f * Degree;

        /// <summary>How many metres one radian of turn weighs when the nearest of several poses is looked for. Not from the ADR:
        /// half the size of a usual thing.</summary>
        public const float MetresPerRadian = 0.05f;

        /// <summary>A difference above this for <see cref="MarkAfterSeconds"/> is shown to the operator.</summary>
        public const float MarkMetres = 0.020f;

        public const double MarkAfterSeconds = 2.0;

        public const int GoneReports = 3;
        public const double GoneSeconds = 1.0;

        /// <summary>How long a new thing waits for things that the operator moved and that weren't seen since.</summary>
        public const double NewWaitSeconds = 3.0;

        /// <summary>
        /// A new thing is added when for this long no report said it could be a known one that is missing, and at least one in
        /// <see cref="NewSeenOneIn"/> of the reports of that time showed it. Rather late than a thing nobody put there. Not
        /// from the ADR.
        /// </summary>
        public const double NewUnclaimedSeconds = 3.0;

        public const int NewSeenOneIn = 2;

        /// <summary>
        /// A placed thing may come to rest this far from the pose it was given (up to 2.6 mm and 2.6 degrees were measured on
        /// a scanned top). Up to here later reports are compared with the given pose, not with the resting place: else the
        /// same answer corrects it again and again. Not from the ADR.
        /// </summary>
        public const float SettledMetres = 0.004f;

        public const float SettledRadians = 4f * Degree;

        /// <summary>A held thing counts as lifted when it is this far from where it was grasped. Not from the ADR.</summary>
        public const float LiftedMetres = 0.020f;

        /// <summary>The real one still lies when it is at most this much higher than at the grasp. Not from the ADR.</summary>
        public const float StillLowMetres = 0.010f;

        /// <summary>The copy's thing has moved when it is this far from where it last rested; less is the physics' own
        /// trembling. Not from the ADR.</summary>
        public const float CopyMovedMetres = 0.001f;

        public const float CopyMovedRadians = 0.5f * Degree;

        /// <summary>A thing that begins to move this near to one that a person moves, or moved this shortly before, was knocked on
        /// by it. Without shapes, so rather wide: a thing wrongly left alone waits for RESET, one wrongly set back undoes what a
        /// person did. Also how near a change must be to free a refused place. Not from the ADR.</summary>
        public const float KnockMetres = 0.40f;

        public const double KnockSeconds = 1.0;

        /// <summary>A thing refused as busy is asked again after <see cref="BetweenCorrectionsSeconds"/>, then after twice that,
        /// and so on, up to this many doublings. Not from the ADR.</summary>
        public const int MaxBusyDoublings = 4;

        /// <summary>Poses kept of one report of one thing: its own and the first of the others.</summary>
        public const int MaxPoses = 8;

        // ---------------------------------------------------------------------------------------------

        private const float Degree = (float)(Math.PI / 180.0);
        private const int Ids = CorrectionMath.IdCount;
        private const long None = long.MinValue;

        /// <summary>What the reports say about one thing.</summary>
        private enum Answer : byte
        {
            /// <summary>Nothing settled.</summary>
            Nothing,

            /// <summary>It stands where the copy has it.</summary>
            Same,

            /// <summary>A person changed the copy's, and the real one hasn't moved.</summary>
            Kept,

            /// <summary>It stands elsewhere, and that may be tried.</summary>
            Elsewhere,

            /// <summary>Every pose that was reported has been refused.</summary>
            Refused,
        }

        private readonly int _maxThings;
        private readonly Vector3 _up;
        private readonly bool _keepOwn;
        private readonly long _knockTicks;
        private readonly long _guardTicks, _betweenTicks, _markTicks, _goneTicks, _newWaitTicks, _newUnclaimedTicks, _claimedWaitTicks;

        // The copy, by the thing's number.
        private readonly bool[] _known = new bool[Ids];
        private readonly bool[] _present = new bool[Ids];
        private readonly bool[] _touched = new bool[Ids];
        private readonly bool[] _held = new bool[Ids];
        private readonly bool[] _atRest = new bool[Ids];
        private readonly byte[] _standsOn = new byte[Ids];
        private readonly Pose[] _pose = new Pose[Ids];       // the last one while it was there: a parked body's place says nothing
        private readonly Pose[] _restPose = new Pose[Ids];   // where it last rested, to notice slow motion
        private readonly Pose[] _scanPose = new Pose[Ids];   // where the scan found it
        private readonly bool[] _scanFixed = new bool[Ids];
        private readonly Pose[] _graspPose = new Pose[Ids];
        private readonly long[] _awaySince = new long[Ids];  // held, and away from where it was grasped
        private readonly long[] _higherSince = new long[Ids]; // held, and higher than where it was grasped
        private readonly long[] _lastChange = new long[Ids];
        private readonly bool[] _settling = new bool[Ids];   // changed, and not yet at rest since
        private readonly bool[] _movedUnseen = new bool[Ids]; // the operator moved it, and no report has seen it since

        // A person's changes, and the homes: the last known places of the real things. The homes outlive a Reset.
        private readonly long[] _personMoved = new long[Ids]; // its last movement with the arm or a hand behind it
        private readonly long[] _movedAt = new long[Ids];     // its last movement in the copy, whatever did it
        private readonly bool[] _own = new bool[Ids];         // it stands elsewhere than its home because of a person
        private readonly bool[] _movedSinceGiven = new bool[Ids]; // a person moved it since the open decision was given
        private readonly Pose[] _home = new Pose[Ids];
        private readonly bool[] _homeAway = new bool[Ids];
        private readonly bool[] _homeByReport = new bool[Ids];
        private readonly bool[] _homeCounts = new bool[Ids];  // and that report saw the thing itself
        private readonly float[] _homeErrorMetres = new float[Ids];
        private readonly float[] _homeErrorRadians = new float[Ids];
        private readonly bool[] _afterReset = new bool[Ids];  // its first state after a Reset is still to come
        private readonly bool[] _overtaken = new bool[Ids];   // a decision about it was open then: that state says what became of it

        // The last two reports of a thing with a pose, by number * 2 + side; the poses by (number * 2 + side) * MaxPoses.
        private readonly int[] _side = new int[Ids];
        private readonly long[] _heard = new long[Ids * 2];
        private readonly long[] _picture = new long[Ids * 2];
        private readonly bool[] _moving = new bool[Ids * 2];
        private readonly float[] _errorMetres = new float[Ids * 2];
        private readonly float[] _errorRadians = new float[Ids * 2];
        private readonly Vector3[] _freeAxis = new Vector3[Ids * 2];
        private readonly int[] _poseCount = new int[Ids * 2];
        private readonly Pose[] _poses = new Pose[Ids * 2 * MaxPoses];
        private readonly ReportedThingState[] _state = new ReportedThingState[Ids];

        private readonly int[] _goneCount = new int[Ids];
        private readonly long[] _goneFirst = new long[Ids];
        private readonly long[] _goneLast = new long[Ids];
        private readonly long[] _differsSince = new long[Ids];
        private readonly Pose[] _seenPose = new Pose[Ids];
        private readonly long[] _newSince = new long[Ids];
        private readonly byte[] _newCouldBe = new byte[Ids]; // the first missing thing that it could be and that is still shown
        private readonly long[] _freeSince = new long[Ids];  // the picture since which it could be no missing thing
        private readonly long[] _freeReport = new long[Ids]; // that picture's report
        private readonly long[] _freeSeen = new long[Ids];   // the reports since then that showed it
        private readonly long[] _stillSince = new long[Ids]; // the picture since which a new thing lies still, whatever it could be
        private readonly long[] _stillReport = new long[Ids];
        private readonly long[] _stillSeen = new long[Ids];
        private readonly long[] _listed = new long[Ids];     // the last report that named it, in whatever state
        private readonly bool[] _added = new bool[Ids];      // a correction made it
        private readonly int[] _absentCount = new int[Ids];  // of such a one: reports in a row that don't name it
        private readonly long[] _absentFirst = new long[Ids];
        private readonly long[] _absentLast = new long[Ids];

        // Decisions.
        private readonly bool[] _open = new bool[Ids];
        private readonly int[] _batch = new int[Ids];
        private readonly SceneCorrection[] _given = new SceneCorrection[Ids];
        private readonly long[] _lastCorrection = new long[Ids];
        private readonly float[] _setErrorMetres = new float[Ids]; // the error of the report that the copy's pose came from
        private readonly float[] _setErrorRadians = new float[Ids];
        private readonly bool[] _setByReport = new bool[Ids];      // and nobody has touched it since
        private readonly bool[] _setPoseCounts = new bool[Ids];    // and that report saw the thing itself
        private readonly Pose[] _setPose = new Pose[Ids];          // the pose it was given then
        private readonly int[] _outside = new int[Ids];            // reports in a row that see it outside the dead zone
        private readonly bool[] _marked = new bool[Ids];
        private readonly Pose[] _markPose = new Pose[Ids];
        private readonly byte[] _markSource = new byte[Ids];       // whose place the mark shows: its own, or a new thing's
        private readonly byte[] _givenMarkSource = new byte[Ids];
        private readonly long[] _nearSince = new long[Ids];        // seen where the copy has it
        private readonly long[] _retryAfter = new long[Ids];       // not before this time, and not before a later report
        private readonly long[] _retryReport = new long[Ids];
        private readonly Pose[] _refused = new Pose[Ids * MaxPoses];
        private readonly int[] _refusedCount = new int[Ids];
        private readonly int[] _refusedStates = new int[Ids];     // what the reports said that were refused, one bit each
        private readonly bool[] _mayBeFree = new bool[Ids];       // something near it has changed since
        private readonly long[] _refusedTicks = new long[Ids];
        private readonly long[] _refusedReport = new long[Ids];
        private readonly bool[] _failed = new bool[Ids];          // taking away or letting go failed: nothing until there is news
        private readonly bool[] _armInTheWay = new bool[Ids];     // refused because of the arm, which hasn't gone since
        private readonly int[] _busyTimes = new int[Ids];
        private readonly Pose[] _changedFrom = new Pose[Ids];     // where it rested before its present change

        // Work space of TryDecide.
        private readonly Answer[] _answer = new Answer[Ids];
        private readonly Pose[] _target = new Pose[Ids];
        private readonly bool[] _tried = new bool[Ids];
        private readonly byte[] _batchIds = new byte[Ids];
        private readonly bool[] _inBatch = new bool[Ids];
        private readonly Pose[] _batchPose = new Pose[Ids];
        private readonly SceneCorrectionReason[] _batchReason = new SceneCorrectionReason[Ids];

        private int _knownCount;
        private bool _copySeen;
        private long _lastCopyTicks;
        private long _lastReport;
        private long _lastPicture;
        private long _reportCount;
        private bool _person;
        private long _resetTicks;

        /// <summary>Runs on over a <see cref="Reset"/>, so an outcome that comes late can't be taken for a newer one.</summary>
        private int _nextBatch;

        public AtRestSceneCorrector(SceneCorrectorConfig config)
        {
            CorrectionMath.CheckConfig(config);
            _maxThings = config.MaxThings;
            _up = Vector3.Normalize(config.Up);
            _keepOwn = config.OwnChanges == OwnChanges.KeepUntilRealMoves;
            double perSecond = config.TicksPerSecond;
            _guardTicks = (long)Math.Ceiling((config.CommandDelaySeconds + config.MarginSeconds) * perSecond);
            _betweenTicks = (long)Math.Ceiling(BetweenCorrectionsSeconds * perSecond);
            _markTicks = (long)Math.Ceiling(MarkAfterSeconds * perSecond);
            _goneTicks = (long)Math.Ceiling(GoneSeconds * perSecond);
            _newWaitTicks = (long)Math.Ceiling(NewWaitSeconds * perSecond);
            _newUnclaimedTicks = (long)Math.Ceiling(NewUnclaimedSeconds * perSecond);
            _claimedWaitTicks = double.IsPositiveInfinity(config.ClaimedNewWaitSeconds)
                ? long.MaxValue
                : (long)Math.Ceiling(config.ClaimedNewWaitSeconds * perSecond);
            _knockTicks = (long)Math.Ceiling(KnockSeconds * perSecond);
            Clear();
            ForgetHomes();
        }

        public void ObserveCopy(long sensedTicks, ReadOnlySpan<CopyThing> things)
        {
            if (sensedTicks <= _lastCopyTicks)
            {
                return;
            }

            _lastCopyTicks = sensedTicks;
            _copySeen = true;

            // First, so that what is knocked on finds it whatever their order: what the arm or a hand itself moves.
            for (int i = 0; i < things.Length; i++)
            {
                byte id = things[i].Id;
                if (id != 0 && _known[id] && !_afterReset[id] && things[i].Present && (things[i].Touched || things[i].Held) &&
                    (HasMoved(things[i]) || IsRecent(_movedAt[id], sensedTicks)))
                {
                    MovedByPerson(id, sensedTicks);
                }
            }

            for (int i = 0; i < things.Length; i++)
            {
                if (things[i].Id != 0)
                {
                    ObserveCopyThing(sensedTicks, things[i]);
                }
            }
        }

        public void ObserveReport(in SceneReport report, ReadOnlySpan<ReportedThing> things, ReadOnlySpan<Pose> otherPoses,
            ReadOnlySpan<byte> couldBe)
        {
            // The same pictures a second time are no second look.
            if (report.Number <= _lastReport || report.PictureTicks <= _lastPicture)
            {
                return;
            }

            _lastReport = report.Number;
            _lastPicture = report.PictureTicks;
            _reportCount++;
            _person = report.Person;
            if (_person)
            {
                ForgetSeries();
                return;
            }

            for (int i = 0; i < things.Length; i++)
            {
                if (things[i].Id != 0)
                {
                    _listed[things[i].Id] = _reportCount;
                    HearThing(report.PictureTicks, things[i], otherPoses);
                }
            }

            // After all are heard: whether a missing thing was seen in this same report must not depend on the order.
            for (int i = 0; i < things.Length; i++)
            {
                byte id = things[i].Id;
                if (id != 0 && things[i].State == ReportedThingState.New && !_known[id])
                {
                    _newCouldBe[id] = FirstStillShown(things[i], couldBe);
                    if (_heard[Current(id)] == _reportCount)
                    {
                        Count(id, CouldBeMissing(things[i], couldBe), report.PictureTicks, _freeSince, _freeReport, _freeSeen);
                        Count(id, things[i].Moving, report.PictureTicks, _stillSince, _stillReport, _stillSeen);
                    }
                }
            }

            CountAbsent(report.PictureTicks);
        }

        public bool TryDecide(long nowTicks, Span<SceneCorrection> output, out int count)
        {
            count = 0;
            if (!_copySeen || _person || _reportCount == 0)
            {
                return false;
            }

            for (int id = 1; id < Ids; id++)
            {
                _tried[id] = false;
                _answer[id] = Answer.Nothing;
                if (_heard[Current(id)] == _reportCount && !_held[id])
                {
                    RefreshRefused(id, nowTicks);
                    _answer[id] = Ask(id, out _target[id]);
                }
            }

            DecideLetGo(nowTicks, output, ref count);
            DecideTakeAway(nowTicks, output, ref count);
            DecidePlaces(nowTicks, output, ref count);
            DecideMarks(nowTicks, output, ref count);
            return count > 0;
        }

        public void ObserveOutcome(in SceneCorrection correction, CorrectionOutcome outcome, long nowTicks)
        {
            byte id = correction.Id;
            if (!_open[id] || _batch[id] != correction.Batch)
            {
                return;
            }

            _open[id] = false;
            if (outcome == CorrectionOutcome.Applied)
            {
                Applied(id, nowTicks);
                return;
            }

            if (outcome == CorrectionOutcome.PlaceTaken || outcome == CorrectionOutcome.NothingUnder ||
                outcome == CorrectionOutcome.WouldFall || outcome == CorrectionOutcome.Failed)
            {
                // All or none: with one of them the whole batch was refused, whatever the others are told.
                for (int other = 1; other < Ids; other++)
                {
                    if (_batch[other] == correction.Batch)
                    {
                        RememberRefused(other, nowTicks);
                    }
                }

                return;
            }

            _armInTheWay[id] = outcome == CorrectionOutcome.ArmThere;
            int doublings = outcome == CorrectionOutcome.Busy ? Math.Min(_busyTimes[id]++, MaxBusyDoublings) : 0;
            _retryAfter[id] = nowTicks + (_betweenTicks << doublings);
            _retryReport[id] = _lastReport;
        }

        public void ObserveArmMoved(long nowTicks) => Array.Clear(_armInTheWay, 0, Ids);

        public void ObserveShape(byte id, long nowTicks)
        {
            _refusedCount[id] = 0;
            _failed[id] = false;
        }

        public void Reset(long nowTicks)
        {
            for (int id = 1; id < Ids; id++)
            {
                _overtaken[id] = (_overtaken[id] && _afterReset[id]) || (_open[id] && _given[id].Kind != SceneCorrectionKind.Mark &&
                    _given[id].Kind != SceneCorrectionKind.LetGo);
            }

            int known = _knownCount;
            Clear();
            _knownCount = known;
            _lastCopyTicks = nowTicks;
            _resetTicks = nowTicks;
            for (int id = 1; id < Ids; id++)
            {
                if (!_known[id])
                {
                    continue;
                }

                _afterReset[id] = true;
                _present[id] = !_homeAway[id];
                _pose[id] = _restPose[id] = _graspPose[id] = _changedFrom[id] = _setPose[id] = _home[id];
                _setByReport[id] = _homeByReport[id];
                _setPoseCounts[id] = _homeCounts[id];
                _setErrorMetres[id] = _homeErrorMetres[id];
                _setErrorRadians[id] = _homeErrorRadians[id];
                _lastChange[id] = nowTicks;
                _settling[id] = true;
            }
        }

        // ---- The copy ----

        private void ObserveCopyThing(long ticks, in CopyThing thing)
        {
            byte id = thing.Id;
            if (!_known[id])
            {
                Learn(id);
                _present[id] = thing.Present;
                _pose[id] = _restPose[id] = _scanPose[id] = _graspPose[id] = _changedFrom[id] = _home[id] = thing.Pose;
                _homeAway[id] = !thing.Present;
                _added[id] = _overtaken[id]; // added just before a Reset, and its answer was not heard
                _overtaken[id] = false;
                _scanFixed[id] = _added[id];
                _lastChange[id] = ticks;
                _settling[id] = true;
            }

            if (_afterReset[id])
            {
                // It stands at its home, but seated by the simulation: that is no movement.
                _afterReset[id] = false;
                _present[id] = thing.Present;
                _pose[id] = _restPose[id] = _graspPose[id] = _changedFrom[id] = thing.Pose;
                if (_overtaken[id])
                {
                    _overtaken[id] = false;
                    _homeAway[id] = !thing.Present;
                    if (thing.Present && Differs(thing.Pose, _home[id], SettledMetres, SettledRadians))
                    {
                        _home[id] = _setPose[id] = thing.Pose;
                    }
                }
            }

            bool changed = thing.Present != _present[id];
            _present[id] = thing.Present;
            if (thing.Present)
            {
                bool wasBusy = _touched[id] || _held[id];
                bool busy = thing.Touched || thing.Held;
                bool moved = HasMoved(thing);
                bool byOperator;
                if (busy)
                {
                    // Its last change is the beginning of the touch, or of the lift; not every step on the way.
                    byOperator = thing.Held != _held[id] || !wasBusy;
                    _setByReport[id] = false;
                    _setPoseCounts[id] = false;
                    _setErrorMetres[id] = 0f;
                    _setErrorRadians[id] = 0f;
                }
                else
                {
                    byOperator = wasBusy || moved || !thing.AtRest;
                }

                if (thing.Held)
                {
                    ObserveHeld(id, ticks, thing.Pose, !_held[id]);
                }

                if (moved)
                {
                    if (!busy && (IsRecent(_personMoved[id], ticks) || IsKnockedOn(id, thing.Pose, ticks)))
                    {
                        MovedByPerson(id, ticks);
                    }

                    _movedAt[id] = ticks;
                    if (!_settling[id])
                    {
                        _changedFrom[id] = _restPose[id];
                    }

                    _restPose[id] = thing.Pose;
                }

                if (byOperator)
                {
                    changed = true;
                    _movedUnseen[id] = true;
                }

                _pose[id] = thing.Pose;
                if (!_scanFixed[id])
                {
                    _scanPose[id] = _home[id] = thing.Pose;
                    _scanFixed[id] = thing.AtRest || busy;
                }

                if (_own[id] && !busy && thing.AtRest && !Differs(thing.Pose, _home[id], DeadZoneMetres, DeadZoneRadians))
                {
                    _own[id] = false; // it is back at home: nothing is left of the change
                }

                if (!busy && wasBusy)
                {
                    _armInTheWay[id] = false;
                }
            }

            _touched[id] = thing.Present && thing.Touched;
            _held[id] = thing.Present && thing.Held;
            _atRest[id] = thing.AtRest;
            _standsOn[id] = thing.StandsOn;
            if (changed)
            {
                Changed(id, ticks);
            }

            if (_settling[id] && !_touched[id] && !_held[id] && (_atRest[id] || !_present[id]))
            {
                _settling[id] = false;
                MayBeFreeNear(id);
                _changedFrom[id] = _pose[id];
            }
        }

        private bool HasMoved(in CopyThing thing) => Differs(thing.Pose, _restPose[thing.Id], CopyMovedMetres, CopyMovedRadians);

        private bool IsRecent(long moment, long ticks) => moment != None && ticks - moment <= _knockTicks;

        /// <summary>Something near it is moved by a person, or was a moment ago.</summary>
        private bool IsKnockedOn(int id, in Pose pose, long ticks)
        {
            for (int other = 1; other < Ids; other++)
            {
                if (other != id && IsRecent(_personMoved[other], ticks) &&
                    (Vector3.Distance(_pose[other].Position, pose.Position) <= KnockMetres ||
                     Vector3.Distance(_changedFrom[other].Position, pose.Position) <= KnockMetres))
                {
                    return true;
                }
            }

            return false;
        }

        private void MovedByPerson(int id, long ticks)
        {
            _personMoved[id] = ticks;
            _movedSinceGiven[id] = true;
            if (_keepOwn && !_own[id])
            {
                _own[id] = true;
                _outside[id] = 0;
                _differsSince[id] = None;
            }
        }

        /// <summary>This thing has come to rest, or was taken away: what was refused near where it is or was may work now.</summary>
        private void MayBeFreeNear(int changed)
        {
            for (int id = 1; id < Ids; id++)
            {
                for (int i = 0; i < _refusedCount[id] && !_mayBeFree[id]; i++)
                {
                    Vector3 place = _refused[id * MaxPoses + i].Position;
                    _mayBeFree[id] = Vector3.Distance(_pose[changed].Position, place) <= KnockMetres ||
                        Vector3.Distance(_changedFrom[changed].Position, place) <= KnockMetres;
                }

                _failed[id] &= id == changed || !_known[id] || Vector3.Distance(_pose[changed].Position, _pose[id].Position) > KnockMetres;
            }
        }

        private void ObserveHeld(byte id, long ticks, in Pose pose, bool begins)
        {
            if (begins)
            {
                _graspPose[id] = pose;
                _awaySince[id] = None;
                _higherSince[id] = None;
                return;
            }

            Vector3 way = pose.Position - _graspPose[id].Position;
            _awaySince[id] = Since(_awaySince[id], way.Length() > LiftedMetres, ticks);
            _higherSince[id] = Since(_higherSince[id], Vector3.Dot(way, _up) > LiftedMetres, ticks);
        }

        private void Changed(int id, long ticks)
        {
            _lastChange[id] = ticks;
            _settling[id] = true;
            _failed[id] = false;
            _goneCount[id] = 0;
            _absentCount[id] = 0;
            _outside[id] = 0;
            _differsSince[id] = None;
        }

        private void Learn(byte id)
        {
            if (!_known[id])
            {
                _known[id] = true;
                _knownCount++;
            }
        }

        // ---- The reports ----

        private void HearThing(long pictureTicks, in ReportedThing thing, ReadOnlySpan<Pose> otherPoses)
        {
            byte id = thing.Id;
            int current = Current(id);
            if (_heard[current] == _reportCount)
            {
                return; // the same thing twice in one report
            }

            ReportedThingState state = thing.State;
            bool hasPose = state == ReportedThingState.There || state == ReportedThingState.Moved || state == ReportedThingState.New;
            if (hasPose && !(IsUsable(thing.Pose) && thing.ErrorMetres >= 0f && thing.ErrorRadians >= 0f))
            {
                state = ReportedThingState.Unsure;
                hasPose = false;
            }

            _failed[id] &= state == _state[id];
            _state[id] = state;
            bool counts = Counts(id, pictureTicks);
            if (state == ReportedThingState.Gone && counts)
            {
                if (_goneCount[id] == 0)
                {
                    _goneFirst[id] = pictureTicks;
                }

                _goneCount[id]++;
                _goneLast[id] = pictureTicks;
            }
            else if (state != ReportedThingState.Hidden)
            {
                _goneCount[id] = 0;
            }

            if (!hasPose || (!_known[id] && state != ReportedThingState.New))
            {
                return;
            }

            _side[id] ^= 1;
            current = Current(id);
            _heard[current] = _reportCount;
            _picture[current] = pictureTicks;
            _moving[current] = thing.Moving;
            _errorMetres[current] = thing.ErrorMetres;
            _errorRadians[current] = thing.ErrorRadians;
            float axisLength = thing.FreeAxis.Length();
            _freeAxis[current] = axisLength > 0.5f && !float.IsInfinity(axisLength) ? thing.FreeAxis / axisLength : Vector3.Zero;
            int first = current * MaxPoses;
            int poses = 0;
            _poses[first + poses++] = Unit(thing.Pose);
            for (int i = 0; i < thing.OtherCount && poses < MaxPoses; i++)
            {
                int at = thing.OtherStart + i;
                if (at >= 0 && at < otherPoses.Length && IsUsable(otherPoses[at]))
                {
                    _poses[first + poses++] = Unit(otherPoses[at]);
                }
            }

            _poseCount[current] = poses;
            if (!_known[id])
            {
                if (_newSince[id] == None)
                {
                    _newSince[id] = pictureTicks;
                }

                return;
            }

            if (!counts)
            {
                return;
            }

            _movedUnseen[id] = false;
            if (_present[id] && !_held[id])
            {
                Pose own = _own[id] ? _home[id] : OwnPose(id);
                _seenPose[id] = Nearest(id, own);
                bool far = !(_own[id] ? IsHomeWhereScanned(id) : IsWhereScanned(id)) &&
                    Vector3.Distance(_seenPose[id].Position, own.Position) > MarkMetres;
                _differsSince[id] = Since(_differsSince[id], far, pictureTicks);
                _nearSince[id] = Since(_nearSince[id], !far, pictureTicks);
                _marked[id] &= far || pictureTicks - _nearSince[id] < _goneTicks;
                int before = _heard[current ^ 1] == _reportCount - 1 ? _outside[id] : 0;
                _outside[id] = (_own[id] ? DiffersFromHome(id, _seenPose[id], 1f) : DiffersFromCopy(id, _seenPose[id], 1f)) ? before + 1 : 0;
            }
        }

        /// <summary>The live scan drops a new thing from its list when it was none; one that is only hidden stays on it.</summary>
        private void CountAbsent(long pictureTicks)
        {
            for (int id = 1; id < Ids; id++)
            {
                if (!_added[id] || !_present[id])
                {
                    continue;
                }

                if (_listed[id] == _reportCount)
                {
                    _absentCount[id] = 0;
                }
                else if (Counts(id, pictureTicks))
                {
                    if (_absentCount[id] == 0)
                    {
                        _absentFirst[id] = pictureTicks;
                    }

                    _absentCount[id]++;
                    _absentLast[id] = pictureTicks;
                }
            }
        }

        /// <summary>One of the known things that a new one could be has no place in this report, whether the copy shows it or
        /// not: what was taken away may be this.</summary>
        private bool CouldBeMissing(in ReportedThing thing, ReadOnlySpan<byte> couldBe)
        {
            for (int i = 0; i < thing.CouldBeCount; i++)
            {
                int at = thing.CouldBeStart + i;
                if (at >= 0 && at < couldBe.Length && _known[couldBe[at]] && _heard[Current(couldBe[at])] != _reportCount)
                {
                    return true;
                }
            }

            return false;
        }

        /// <summary>Since when, and in how many reports, a new thing has been seen without <paramref name="broken"/>.</summary>
        private void Count(int id, bool broken, long pictureTicks, long[] since, long[] report, long[] seen)
        {
            if (broken)
            {
                since[id] = None;
                return;
            }

            seen[id]++;
            if (since[id] == None || !SeenOften(id, report, seen))
            {
                since[id] = pictureTicks;
                report[id] = _reportCount;
                seen[id] = 1;
            }
        }

        private bool SeenOften(int id, long[] report, long[] seen) => seen[id] * NewSeenOneIn >= _reportCount - report[id] + 1;

        /// <summary>The first missing thing that a new one could be and that the copy still shows; 0 = none.</summary>
        private byte FirstStillShown(in ReportedThing thing, ReadOnlySpan<byte> couldBe)
        {
            for (int i = 0; i < thing.CouldBeCount; i++)
            {
                int at = thing.CouldBeStart + i;
                if (at < 0 || at >= couldBe.Length)
                {
                    continue;
                }

                byte id = couldBe[at];
                if (_known[id] && _present[id] && _heard[Current(id)] != _reportCount)
                {
                    return id;
                }
            }

            return 0;
        }

        private void ForgetSeries()
        {
            for (int id = 1; id < Ids; id++)
            {
                _goneCount[id] = 0;
                _absentCount[id] = 0;
                _differsSince[id] = None;
                _newSince[id] = None;
            }
        }

        /// <summary>The late-picture rule.</summary>
        private bool Counts(int id, long pictureTicks)
        {
            long since = _known[id] ? _lastChange[id] : _resetTicks;
            return since == None || pictureTicks > since + _guardTicks;
        }

        // ---- What the reports say ----

        /// <summary>What the last two reports together say about a thing that nobody holds.</summary>
        private Answer Ask(int id, out Pose target)
        {
            int current = Current(id);
            int before = current ^ 1;
            target = default;
            if (!InARow(id) || !Counts(id, _picture[current]) || !Counts(id, _picture[before]))
            {
                return Answer.Nothing;
            }

            bool shown = _known[id] && _present[id];
            bool kept = shown && _own[id];
            if (kept && IsHomeWhereScanned(id))
            {
                return Answer.Kept;
            }

            if (shown && !kept && IsWhereScanned(id))
            {
                return Answer.Same;
            }

            Pose own = kept ? _home[id] : _known[id] ? OwnPose(id) : _poses[current * MaxPoses];
            int done = 0;
            for (int n = 0; n < _poseCount[current]; n++)
            {
                int at = NearestNotDone(current, own, done, out Pose pose);
                done |= 1 << at;
                if (kept && !DiffersFromHome(id, pose, 1f))
                {
                    return Answer.Kept;
                }

                // Of a kept one also when the copy's happens to stand there: only a correction moves its home.
                if (shown && !kept && !DiffersFromCopy(id, pose, 1f))
                {
                    return Answer.Same;
                }

                if (IsRefused(id, pose))
                {
                    continue;
                }

                if (shown && (kept || _setByReport[id]) && _outside[id] < ReportsForASmallDifference &&
                    !(kept ? DiffersFromHome(id, pose, SmallDifferenceDeadZones) : DiffersFromCopy(id, pose, SmallDifferenceDeadZones)))
                {
                    return Answer.Nothing;
                }

                // Only the nearest one that may be tried is asked about: if the report before didn't have it, wait.
                target = pose;
                return AgreesWith(before, current, own, pose) ? Answer.Elsewhere : Answer.Nothing;
            }

            return Answer.Refused;
        }

        /// <summary>What a report is compared with: the pose a report gave the thing, while it still lies about there and
        /// nobody has touched it; else where it lies.</summary>
        private Pose OwnPose(int id) =>
            _setPoseCounts[id] && !Differs(_pose[id], _setPose[id], SettledMetres, SettledRadians) ? _setPose[id] : _pose[id];

        private bool DiffersFromCopy(int id, in Pose pose, float deadZones)
        {
            int current = Current(id);
            return Differs(pose, OwnPose(id), deadZones * DeadZone(_errorMetres[current], _setErrorMetres[id], DeadZoneMetres),
                deadZones * DeadZone(_errorRadians[current], _setErrorRadians[id], DeadZoneRadians));
        }

        private bool DiffersFromHome(int id, in Pose pose, float deadZones)
        {
            int current = Current(id);
            return Differs(pose, _home[id], deadZones * DeadZone(_errorMetres[current], _homeErrorMetres[id], DeadZoneMetres),
                deadZones * DeadZone(_errorRadians[current], _homeErrorRadians[id], DeadZoneRadians));
        }

        /// <summary>The last two reports both had a pose, one directly after the other, and the thing lay still in both.</summary>
        private bool InARow(int id)
        {
            int current = Current(id);
            int before = current ^ 1;
            return _heard[current] == _reportCount && _heard[before] == _reportCount - 1 && !_moving[current] && !_moving[before];
        }

        private bool AgreesWith(int report, int otherReport, in Pose own, in Pose pose)
        {
            float metres = DeadZone(_errorMetres[report], _errorMetres[otherReport], DeadZoneMetres);
            float radians = DeadZone(_errorRadians[report], _errorRadians[otherReport], DeadZoneRadians);
            for (int i = 0; i < _poseCount[report]; i++)
            {
                if (!Differs(CorrectionMath.AsSeenFrom(own, _poses[report * MaxPoses + i], _freeAxis[report], _up, KeepTiltRadians),
                    pose, metres, radians))
                {
                    return true;
                }
            }

            return false;
        }

        private Pose Nearest(int id, in Pose own)
        {
            NearestNotDone(Current(id), own, 0, out Pose pose);
            return pose;
        }

        private int NearestNotDone(int report, in Pose own, int done, out Pose nearest)
        {
            int best = 0;
            float bestDistance = float.PositiveInfinity;
            nearest = own;
            for (int i = 0; i < _poseCount[report]; i++)
            {
                if ((done & (1 << i)) != 0)
                {
                    continue;
                }

                Pose pose = CorrectionMath.AsSeenFrom(own, _poses[report * MaxPoses + i], _freeAxis[report], _up, KeepTiltRadians);
                float distance = PoseMath.PositionErrorMeters(own, pose) + MetresPerRadian * PoseMath.OrientationErrorRadians(own, pose);
                if (distance < bestDistance)
                {
                    best = i;
                    bestDistance = distance;
                    nearest = pose;
                }
            }

            return best;
        }

        /// <summary>The report says "where the scan found it", and there it still stands in the copy.</summary>
        private bool IsWhereScanned(int id) =>
            _state[id] == ReportedThingState.There && !Differs(_pose[id], _scanPose[id], DeadZoneMetres, DeadZoneRadians);

        /// <summary>The report says "where the scan found it", and that is the last known place of the real one.</summary>
        private bool IsHomeWhereScanned(int id) =>
            _state[id] == ReportedThingState.There && !Differs(_home[id], _scanPose[id], DeadZoneMetres, DeadZoneRadians);

        /// <summary>Three sigma of a difference of two measured values, at least the floor.</summary>
        private static float DeadZone(float error, float otherError, float floor) =>
            Math.Max(DeadZoneSigmas * MathF.Sqrt(error * error + otherError * otherError), floor);

        // ---- Deciding ----

        private void DecideLetGo(long nowTicks, Span<SceneCorrection> output, ref int count)
        {
            // In practice the real one always stays behind: what the person holds is not taken out of the hand.
            for (int id = 1; id < Ids && count < output.Length && !_keepOwn; id++)
            {
                if (_known[id] && _held[id] && MayAsk(id, nowTicks) && GraspFailed(id))
                {
                    Give(id, SceneCorrectionKind.LetGo, SceneCorrectionReason.GraspFailed, _pose[id], output, ref count);
                    _nextBatch++;
                }
            }
        }

        private bool GraspFailed(int id)
        {
            int current = Current(id);
            int before = current ^ 1;
            if (!InARow(id))
            {
                return false;
            }

            Pose seen = Nearest(id, _graspPose[id]);
            if (!AgreesWith(before, current, _graspPose[id], seen) ||
                Vector3.Distance(seen.Position, _pose[id].Position) <= LiftedMetres)
            {
                return false;
            }

            long older = _picture[before];
            Vector3 way = seen.Position - _graspPose[id].Position;
            bool leftBehind = _awaySince[id] != None && older > _awaySince[id] + _guardTicks && way.Length() <= LiftedMetres;
            bool liesLow = _higherSince[id] != None && older > _higherSince[id] + _guardTicks &&
                Vector3.Dot(way, _up) <= StillLowMetres;
            return leftBehind || liesLow;
        }

        private void DecideTakeAway(long nowTicks, Span<SceneCorrection> output, ref int count)
        {
            for (int id = 1; id < Ids && count < output.Length; id++)
            {
                if (_known[id] && _present[id] && IsFree(id) &&
                    (IsLongEnough(_goneCount[id], _goneFirst[id], _goneLast[id]) ||
                     IsLongEnough(_absentCount[id], _absentFirst[id], _absentLast[id])) && MayAsk(id, nowTicks) && !SomethingStandsOn(id))
                {
                    Give(id, SceneCorrectionKind.TakeAway, SceneCorrectionReason.SeenGone, _pose[id], output, ref count);
                    _nextBatch++;
                }
            }
        }

        private bool IsLongEnough(int reports, long first, long last) => reports >= GoneReports && last - first >= _goneTicks;

        private bool SomethingStandsOn(int id)
        {
            for (int other = 1; other < Ids; other++)
            {
                if (_known[other] && _present[other] && !_held[other] && _standsOn[other] == id)
                {
                    return true;
                }
            }

            return false;
        }

        /// <summary>Batch after batch, the lowest first: what another one is to stand on is there before it.</summary>
        private void DecidePlaces(long nowTicks, Span<SceneCorrection> output, ref int count)
        {
            while (true)
            {
                int root = 0;
                float lowest = float.PositiveInfinity;
                for (int id = 1; id < Ids; id++)
                {
                    if (_answer[id] != Answer.Elsewhere || _tried[id] || _open[id])
                    {
                        continue;
                    }

                    float height = Vector3.Dot(_target[id].Position, _up);
                    if (root == 0 || height < lowest)
                    {
                        root = id;
                        lowest = height;
                    }
                }

                if (root == 0)
                {
                    return;
                }

                _tried[root] = true;
                if (_known[root] && _present[root] && GoesWithWhatIsBelow(root))
                {
                    continue;
                }

                int size = MakeBatch(root, nowTicks);
                if (size == 0 || size > output.Length - count)
                {
                    continue;
                }

                for (int i = 0; i < size; i++)
                {
                    int id = _batchIds[i];
                    SceneCorrectionKind kind = !_known[id] ? SceneCorrectionKind.Add
                        : !_present[id] ? SceneCorrectionKind.BringBack : SceneCorrectionKind.Place;
                    Give(id, kind, _batchReason[id], _batchPose[id], output, ref count);
                }

                _nextBatch++;
            }
        }

        /// <summary>Something below it is to be corrected as well: they make one batch, which begins there.</summary>
        private bool GoesWithWhatIsBelow(int id)
        {
            int below = _standsOn[id];
            for (int steps = 0; below != 0 && steps < Ids; steps++)
            {
                if (!_known[below] || !_present[below])
                {
                    return false;
                }

                if (_answer[below] == Answer.Elsewhere)
                {
                    return true;
                }

                if (_answer[below] == Answer.Same)
                {
                    return false; // it stays, so nothing comes from further down
                }

                below = _standsOn[below];
            }

            return false;
        }

        /// <summary>The thing and everything on it, from the bottom up. 0 = not now.</summary>
        private int MakeBatch(int root, long nowTicks)
        {
            Array.Clear(_inBatch, 0, Ids);
            if (!MayAsk(root, nowTicks))
            {
                return 0;
            }

            if (!_known[root])
            {
                if (_knownCount + OpenAdds() >= _maxThings || !(IsFreeForLong(root) || HasWaitedLong(root)) || WaitsForMoved(root))
                {
                    return 0;
                }

                return Put(root, 0, _target[root], SceneCorrectionReason.SeenNew);
            }

            if (!_present[root])
            {
                return Put(root, 0, _target[root], SceneCorrectionReason.SeenAgain);
            }

            if (!MayPlace(root, nowTicks))
            {
                return 0;
            }

            int size = Put(root, 0, _target[root], SceneCorrectionReason.SeenElsewhere);
            for (int i = 0; i < size; i++)
            {
                int below = _batchIds[i];
                for (int id = 1; id < Ids; id++)
                {
                    if (!_known[id] || !_present[id] || _held[id] || _inBatch[id] || _standsOn[id] != below ||
                        _answer[id] == Answer.Same)
                    {
                        continue;
                    }

                    if (!MayPlace(id, nowTicks) || !MayAsk(id, nowTicks))
                    {
                        return 0; // it can't be left behind, so what is below waits for it
                    }

                    size = _answer[id] == Answer.Elsewhere
                        ? Put(id, size, _target[id], SceneCorrectionReason.SeenElsewhere)
                        : Put(id, size, CorrectionMath.Along(_pose[below], _batchPose[below], _pose[id]),
                            _own[id] ? SceneCorrectionReason.KeptAlong : SceneCorrectionReason.CarriedAlong);
                }
            }

            return size;
        }

        private int Put(int id, int size, in Pose pose, SceneCorrectionReason reason)
        {
            _batchIds[size] = (byte)id;
            _inBatch[id] = true;
            _batchPose[id] = pose;
            _batchReason[id] = reason;
            return size + 1;
        }

        private int OpenAdds()
        {
            int adds = 0;
            for (int id = 1; id < Ids; id++)
            {
                if (_open[id] && _given[id].Kind == SceneCorrectionKind.Add)
                {
                    adds++;
                }
            }

            return adds;
        }

        private bool IsFreeForLong(int newId) =>
            _freeSince[newId] != None && _picture[Current(newId)] - _freeSince[newId] >= _newUnclaimedTicks && SeenOften(newId, _freeReport, _freeSeen);

        /// <summary>It lies there for so long that it is shown even though it could be a missing thing.</summary>
        private bool HasWaitedLong(int newId) =>
            _stillSince[newId] != None && _picture[Current(newId)] - _stillSince[newId] >= _claimedWaitTicks &&
            SeenOften(newId, _stillReport, _stillSeen);

        private bool WaitsForMoved(int newId)
        {
            if (_picture[Current(newId)] - _newSince[newId] >= _newWaitTicks)
            {
                return false;
            }

            for (int id = 1; id < Ids; id++)
            {
                if (_known[id] && _present[id] && _movedUnseen[id])
                {
                    return true;
                }
            }

            return false;
        }

        private void DecideMarks(long nowTicks, Span<SceneCorrection> output, ref int count)
        {
            for (int id = 1; id < Ids && count < output.Length; id++)
            {
                if (_known[id] && _present[id] && !_held[id] && _differsSince[id] != None &&
                    _heard[Current(id)] == _reportCount && _picture[Current(id)] - _differsSince[id] >= _markTicks)
                {
                    Mark(id, (byte)id, _seenPose[id], SceneCorrectionReason.DiffersForLong, nowTicks, output, ref count);
                }
            }

            for (int id = 1; id < Ids && count < output.Length; id++)
            {
                int missing = _newCouldBe[id];
                if (!_known[id] && missing != 0 && _answer[id] == Answer.Elsewhere && _present[missing] &&
                    Counts(missing, _picture[Current(id) ^ 1]))
                {
                    Mark(missing, (byte)id, _target[id], SceneCorrectionReason.SeenNew, nowTicks, output, ref count);
                }
            }
        }

        private void Mark(int id, byte source, in Pose pose, SceneCorrectionReason reason, long nowTicks, Span<SceneCorrection> output,
            ref int count)
        {
            if (!MayDecide(id, nowTicks))
            {
                return;
            }

            // One mark for one change: a second new thing that could be the same missing one doesn't take the mark over.
            if (_marked[id] && (Vector3.Distance(_markPose[id].Position, pose.Position) <= MarkMetres ||
                (_markSource[id] != source && IsStillSeen(_markSource[id]))))
            {
                return;
            }

            _givenMarkSource[id] = source;
            Give(id, SceneCorrectionKind.Mark, reason, pose, output, ref count);
            _nextBatch++;
        }

        /// <summary>A report of the last second gave the thing whose place a mark shows a pose.</summary>
        private bool IsStillSeen(int source)
        {
            long heard = _heard[Current(source)];
            return heard != None && _lastPicture - _picture[Current(source)] < _goneTicks;
        }

        private bool IsFree(int id) => !_touched[id] && !_held[id] && _atRest[id];

        private bool MayPlace(int id, long nowTicks) =>
            IsFree(id) && (_lastCorrection[id] == None || nowTicks - _lastCorrection[id] >= _betweenTicks);

        private bool MayDecide(int id, long nowTicks) =>
            !_open[id] && (_retryAfter[id] == None || (nowTicks >= _retryAfter[id] && _lastReport > _retryReport[id]));

        /// <summary>For what goes to the simulation; a mark doesn't wait for the arm.</summary>
        private bool MayAsk(int id, long nowTicks) => !_failed[id] && !_armInTheWay[id] && MayDecide(id, nowTicks);

        private void Give(int id, SceneCorrectionKind kind, SceneCorrectionReason reason, in Pose pose, Span<SceneCorrection> output,
            ref int count)
        {
            var correction = new SceneCorrection((byte)id, kind, reason, _nextBatch, _lastReport, pose);
            _open[id] = true;
            _batch[id] = _nextBatch;
            _given[id] = correction;
            _movedSinceGiven[id] = false;
            _retryAfter[id] = None;
            output[count++] = correction;
        }

        // ---- What became of it ----

        private void Applied(byte id, long nowTicks)
        {
            SceneCorrection given = _given[id];
            _busyTimes[id] = 0;
            if (_movedSinceGiven[id] && _present[id] && given.Kind == SceneCorrectionKind.Place)
            {
                // The person was faster: what the copy shows is theirs, the correction only tells where the real one is.
                SetHome(id, given);
                _lastCorrection[id] = nowTicks;
                _outside[id] = 0;
                return;
            }

            switch (given.Kind)
            {
                case SceneCorrectionKind.Mark:
                    _marked[id] = true;
                    _markPose[id] = given.Pose;
                    _markSource[id] = _givenMarkSource[id];
                    _nearSince[id] = None;
                    return;
                case SceneCorrectionKind.LetGo:
                    _lastCorrection[id] = nowTicks;
                    _retryAfter[id] = nowTicks + _betweenTicks; // the copy's next states may still say "held"
                    _retryReport[id] = _lastReport;
                    break;
                case SceneCorrectionKind.TakeAway:
                    _changedFrom[id] = _pose[id];
                    _present[id] = false;
                    _homeAway[id] = true;
                    _own[id] = false;
                    break;
                default:
                    if (!_known[id])
                    {
                        Learn(id);
                        _added[id] = true;
                        _scanPose[id] = given.Pose;
                        _scanFixed[id] = true;
                        _atRest[id] = true;
                    }

                    SetHome(id, given);
                    if (!_settling[id])
                    {
                        _changedFrom[id] = _present[id] ? _pose[id] : given.Pose;
                    }

                    _own[id] &= given.Reason == SceneCorrectionReason.KeptAlong;
                    _personMoved[id] = None;
                    _present[id] = true;
                    _pose[id] = given.Pose;
                    _restPose[id] = given.Pose;
                    _lastCorrection[id] = nowTicks;
                    _setErrorMetres[id] = _errorMetres[Current(id)];
                    _setErrorRadians[id] = _errorRadians[Current(id)];
                    _setByReport[id] = true;
                    _setPose[id] = given.Pose;
                    _setPoseCounts[id] = !IsCarried(given);
                    _movedUnseen[id] = false;
                    _marked[id] = false;
                    _newSince[id] = None;
                    break;
            }

            _refusedCount[id] = 0;
            _refusedStates[id] = 0;
            Changed(id, nowTicks);
        }

        /// <summary>A correction was carried out: there stands the real one. What a person changed and is only carried along with what
        /// it stands on keeps its home: the real one was not seen to move.</summary>
        private void SetHome(int id, in SceneCorrection given)
        {
            if (given.Reason == SceneCorrectionReason.KeptAlong)
            {
                return;
            }

            _home[id] = given.Pose;
            _homeAway[id] = false;
            _homeByReport[id] = true;
            _homeCounts[id] = !IsCarried(given);
            _homeErrorMetres[id] = _errorMetres[Current(id)];
            _homeErrorRadians[id] = _errorRadians[Current(id)];
        }

        private static bool IsCarried(in SceneCorrection given) =>
            given.Reason == SceneCorrectionReason.CarriedAlong || given.Reason == SceneCorrectionReason.KeptAlong;

        private void RememberRefused(int id, long nowTicks)
        {
            if (_given[id].Kind == SceneCorrectionKind.Mark || _given[id].Kind == SceneCorrectionKind.LetGo ||
                _given[id].Kind == SceneCorrectionKind.TakeAway || IsCarried(_given[id]))
            {
                _retryAfter[id] = nowTicks + _betweenTicks;
                _retryReport[id] = _lastReport;
                _failed[id] |= !IsCarried(_given[id]) && _given[id].Kind != SceneCorrectionKind.Mark;
                return;
            }

            _mayBeFree[id] = false;
            _refusedStates[id] |= 1 << (int)_state[id];
            _refusedTicks[id] = nowTicks;
            _refusedReport[id] = _lastReport;
            if (!IsRefused(id, _given[id].Pose))
            {
                // Full: the oldest makes room.
                int at = _refusedCount[id] < MaxPoses ? _refusedCount[id]++ : 0;
                _refused[id * MaxPoses + at] = _given[id].Pose;
            }
        }

        /// <summary>When something near has changed since, the place may be free now or have something under it; and a report that
        /// says something else of the thing than those refused is worth another question.</summary>
        private void RefreshRefused(int id, long nowTicks)
        {
            bool isNews = _mayBeFree[id] || (_refusedStates[id] & (1 << (int)_state[id])) == 0;
            if (_refusedCount[id] > 0 && isNews && _lastReport > _refusedReport[id] &&
                nowTicks - _refusedTicks[id] >= _betweenTicks)
            {
                _refusedCount[id] = 0;
            }
        }

        private bool IsRefused(int id, in Pose pose)
        {
            int current = Current(id);
            float metres = DeadZone(_errorMetres[current], _errorMetres[current], DeadZoneMetres);
            float radians = DeadZone(_errorRadians[current], _errorRadians[current], DeadZoneRadians);
            for (int i = 0; i < _refusedCount[id]; i++)
            {
                if (!Differs(_refused[id * MaxPoses + i], pose, metres, radians))
                {
                    return true;
                }
            }

            return false;
        }

        // ---- Small helpers ----

        private int Current(int id) => id * 2 + _side[id];

        private static long Since(long since, bool holds, long ticks) => !holds ? None : since == None ? ticks : since;

        private static bool Differs(in Pose a, in Pose b, float metres, float radians) =>
            PoseMath.PositionErrorMeters(a, b) > metres || PoseMath.OrientationErrorRadians(a, b) > radians;

        private static bool IsUsable(in Pose pose)
        {
            float sum = pose.Position.LengthSquared();
            float length = pose.Rotation.LengthSquared();
            return !float.IsNaN(sum) && !float.IsInfinity(sum) && length > 0.5f && length < 2f;
        }

        private static Pose Unit(in Pose pose) => new Pose(pose.Position, Quaternion.Normalize(pose.Rotation));

        private void Clear()
        {
            Array.Clear(_touched, 0, Ids);
            Array.Clear(_held, 0, Ids);
            Array.Clear(_atRest, 0, Ids);
            Array.Clear(_standsOn, 0, Ids);
            Array.Clear(_settling, 0, Ids);
            Array.Clear(_movedUnseen, 0, Ids);
            Array.Clear(_side, 0, Ids);
            Array.Clear(_state, 0, Ids);
            Array.Clear(_goneCount, 0, Ids);
            Array.Clear(_newCouldBe, 0, Ids);
            Array.Clear(_open, 0, Ids);
            Array.Clear(_setErrorMetres, 0, Ids);
            Array.Clear(_setErrorRadians, 0, Ids);
            Array.Clear(_marked, 0, Ids);
            Array.Clear(_setByReport, 0, Ids);
            Array.Clear(_setPoseCounts, 0, Ids);
            Array.Clear(_absentCount, 0, Ids);
            Array.Clear(_outside, 0, Ids);
            Array.Clear(_refusedCount, 0, Ids);
            Array.Clear(_refusedStates, 0, Ids);
            Array.Clear(_mayBeFree, 0, Ids);
            Array.Clear(_failed, 0, Ids);
            Array.Clear(_armInTheWay, 0, Ids);
            Array.Clear(_busyTimes, 0, Ids);
            Array.Clear(_own, 0, Ids);
            Array.Clear(_movedSinceGiven, 0, Ids);
            for (int id = 0; id < Ids; id++)
            {
                _personMoved[id] = None;
                _movedAt[id] = None;
                _awaySince[id] = None;
                _higherSince[id] = None;
                _lastChange[id] = None;
                _differsSince[id] = None;
                _nearSince[id] = None;
                _newSince[id] = None;
                _freeSince[id] = None;
                _stillSince[id] = None;
                _listed[id] = None;
                _lastCorrection[id] = None;
                _retryAfter[id] = None;
                _batch[id] = -1;
                _heard[id * 2] = None;
                _heard[id * 2 + 1] = None;
            }

            _copySeen = false;
            _lastCopyTicks = None;
            _lastReport = None;
            _lastPicture = None;
            _reportCount = 0;
            _person = false;
            _resetTicks = None;
        }

        /// <summary>What a <see cref="Reset"/> keeps: which things there are, where the scan found them, and their homes.</summary>
        private void ForgetHomes()
        {
            _knownCount = 0;
            Array.Clear(_known, 0, Ids);
            Array.Clear(_present, 0, Ids);
            Array.Clear(_scanFixed, 0, Ids);
            Array.Clear(_added, 0, Ids);
            Array.Clear(_homeAway, 0, Ids);
            Array.Clear(_homeByReport, 0, Ids);
            Array.Clear(_homeCounts, 0, Ids);
            Array.Clear(_homeErrorMetres, 0, Ids);
            Array.Clear(_homeErrorRadians, 0, Ids);
            Array.Clear(_afterReset, 0, Ids);
            Array.Clear(_overtaken, 0, Ids);
        }
    }
}
