using System.Numerics;
using Teleop.Core.Contracts;
using Teleop.Core.Registry;
using Teleop.Core.Types;

namespace Teleop.Core.Tests.Correction;

/// <summary>
/// A simulated table beside a real one, as a corrector sees them: a state of the copy every 20 ms, a report every 100 ms whose
/// pictures are 100 ms old. One tick is a millisecond. The host does what is decided, unless <see cref="Answer"/> refuses.
/// </summary>
internal sealed class TableRig
{
    public const long TicksPerSecond = 1000;
    public const long StateTicks = 20, ReportTicks = 100, PictureAge = 100;

    /// <summary>500 ms command delay and 200 ms margin.</summary>
    public const long Guard = 700;

    /// <summary>One thing in both worlds. The real one is what the reports show.</summary>
    internal sealed class Thing
    {
        public byte Id, StandsOn;
        public Pose Copy, Real, Home;
        public bool Present = true, Touched, Held, AtRest = true, InCopy = true, Listed = true;
        public ReportedThingState State = ReportedThingState.There;
        public float ErrorMetres = 0.001f, ErrorRadians = 0.01f;
        public Vector3 FreeAxis;
        public bool Moving;
        public Pose[] Others = [];
        public byte[] CouldBe = [];
    }

    public readonly ISceneCorrector Corrector;
    public readonly List<Thing> Things = [];
    public readonly List<(long At, SceneCorrection What)> Decisions = [];
    public Func<SceneCorrection, CorrectionOutcome> Answer = _ => CorrectionOutcome.Applied;

    /// <summary>Changes what a report says about a thing's pose, e.g. adds noise.</summary>
    public Func<Pose, Pose> See = p => p;

    /// <summary>Where a thing comes to rest that is set down at a pose.</summary>
    public Func<Pose, Pose> Settle = p => p;

    public bool Person;
    public bool Reports = true;
    public int OutputSize = 32;
    public long Now;
    private long _number;
    private readonly List<(long Picture, List<ReportedThing> Things, List<Pose> Others, List<byte> CouldBe, bool Person)> _onTheWay = [];

    /// <summary>The simulation takes its time: what is decided is carried out, and answered, only by <see cref="CarryOut"/>.</summary>
    public bool Slow;
    private readonly List<SceneCorrection> _open = [];

    public TableRig(string key = "at-rest", int maxThings = 40, OwnChanges own = OwnChanges.SetBackToReal,
        double claimedNewWait = double.PositiveInfinity) =>
        Corrector = Registries.SceneCorrectors[key](SceneCorrectorConfig.Default(TicksPerSecond, maxThings, own, claimedNewWait));

    /// <summary>With a corrector that has been used before.</summary>
    public TableRig(ISceneCorrector used) => Corrector = used;

    public static Pose At(float xMm, float yMm = 0, float zMm = 0, float yawDeg = 0) =>
        new(new Vector3(xMm, yMm, zMm) / 1000f, Quaternion.CreateFromAxisAngle(Vector3.UnitZ, yawDeg * MathF.PI / 180f));

    public Thing Add(byte id, Pose pose, byte standsOn = 0)
    {
        var thing = new Thing { Id = id, StandsOn = standsOn, Copy = pose, Real = pose, Home = pose };
        Things.Add(thing);
        return thing;
    }

    /// <summary>A new thing: on the real table only.</summary>
    public Thing AddNew(byte id, Pose pose, params byte[] couldBe)
    {
        Thing thing = Add(id, pose);
        thing.InCopy = false;
        thing.State = ReportedThingState.New;
        thing.CouldBe = couldBe;
        return thing;
    }

    public TableRig Run(long ms)
    {
        for (long end = Now + ms; Now < end;)
        {
            Now += StateTicks;
            if (Now % ReportTicks == 0)
            {
                if (Reports)
                {
                    _onTheWay.Add(Picture());
                }

                if (_onTheWay.Count > 0 && _onTheWay[0].Picture <= Now - PictureAge)
                {
                    var r = _onTheWay[0];
                    _onTheWay.RemoveAt(0);
                    Corrector.ObserveReport(new SceneReport(++_number, r.Picture, Now, r.Person), r.Things.ToArray(),
                        r.Others.ToArray(), r.CouldBe.ToArray());
                }
            }

            State();
            Decide();
        }

        return this;
    }

    public void State() => Corrector.ObserveCopy(Now, Things.Where(t => t.InCopy)
        .Select(t => new CopyThing(t.Id, t.Copy, t.Present, t.Touched, t.Held, t.AtRest, t.StandsOn)).ToArray());

    private (long, List<ReportedThing>, List<Pose>, List<byte>, bool) Picture()
    {
        var things = new List<ReportedThing>();
        var others = new List<Pose>();
        var couldBe = new List<byte>();
        foreach (Thing t in Things.Where(t => t.Listed))
        {
            things.Add(new ReportedThing(t.Id, t.State, See(t.Real), t.ErrorMetres, t.ErrorRadians, t.FreeAxis, 1f, t.Moving,
                others.Count, t.Others.Length, couldBe.Count, t.CouldBe.Length));
            others.AddRange(t.Others);
            couldBe.AddRange(t.CouldBe);
        }

        return (Now, things, others, couldBe, Person);
    }

    private void Decide()
    {
        var output = new SceneCorrection[OutputSize];
        Assert.Equal(Corrector.TryDecide(Now, output, out int count), count > 0);
        for (int i = 0; i < count; i++)
        {
            Decisions.Add((Now, output[i]));
        }

        _open.AddRange(output.Take(count));
        if (!Slow)
        {
            CarryOut();
        }
    }

    /// <summary>The simulation carries out what is open. <paramref name="tell"/> false: the answer gets lost.</summary>
    public void CarryOut(bool tell = true)
    {
        foreach (SceneCorrection c in _open)
        {
            CorrectionOutcome outcome = Answer(c);
            if (outcome == CorrectionOutcome.Applied)
            {
                Carry(c);
            }

            if (tell)
            {
                Corrector.ObserveOutcome(c, outcome, Now);
            }
        }

        _open.Clear();
    }

    /// <summary>RESET, as the simulation does it: every thing that isn't away goes home, seated anew. What is open then never got there.</summary>
    public void Reset()
    {
        foreach (Thing t in Things)
        {
            t.Copy = Settle(t.Home);
            t.Touched = t.Held = false;
            t.AtRest = true;
        }

        _open.Clear();
        Corrector.Reset(Now);
    }

    private void Carry(in SceneCorrection c)
    {
        byte id = c.Id;
        Thing thing = Things.First(t => t.Id == id);
        switch (c.Kind)
        {
            case SceneCorrectionKind.Mark: break;
            case SceneCorrectionKind.TakeAway: thing.Present = false; break;
            case SceneCorrectionKind.LetGo: thing.Held = false; break;
            default:
                thing.Copy = Settle(c.Pose);
                thing.Present = true;
                thing.InCopy = true;
                if (c.Reason != SceneCorrectionReason.KeptAlong)
                {
                    thing.Home = c.Pose;
                }

                break;
        }
    }

    public SceneCorrection Only()
    {
        Assert.Single(Decisions);
        return Decisions[0].What;
    }

    public static void Near(Pose expected, Pose actual, float mm = 0.1f, float degrees = 0.1f)
    {
        Assert.True(PoseMath.PositionErrorMeters(expected, actual) * 1000f <= mm, $"{actual} is not at {expected}");
        Assert.True(PoseMath.OrientationErrorRadians(expected, actual) * 180f / MathF.PI <= degrees, $"{actual} is not turned as {expected}");
    }
}
