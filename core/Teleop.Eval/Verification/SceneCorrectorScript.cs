using System;
using System.Collections.Generic;
using System.Numerics;
using Teleop.Core.Contracts;
using Teleop.Core.Registry;
using Teleop.Core.Transport;
using Teleop.Core.Types;

namespace Teleop.Eval.Verification
{
    /// <summary>
    /// The script that <c>verify</c> runs every scene corrector through twice: a minute of a simulated table that is pushed,
    /// lifted and stacked, beside reports with noise, wrong answers, gaps and new things, and a host that refuses some of the
    /// decisions. It is made to reach every branch, not to look like a session, so no figure may be taken from it.
    /// </summary>
    internal static class SceneCorrectorScript
    {
        private const long TicksPerSecond = 1000;
        private const int Known = 12, Steps = 3000, StepTicks = 20, StepsPerReport = 5, PictureAge = 150, FailedGraspStep = 400;

        internal static List<(string Name, long Bits, long Ticks)> Run(string key, ulong seed)
        {
            var log = new List<(string, long, long)>();
            Run(key, seed, OwnChanges.SetBackToReal, log);
            Run(key, seed, OwnChanges.KeepUntilRealMoves, log);
            return log;
        }

        private static void Run(string key, ulong seed, OwnChanges own, List<(string, long, long)> log)
        {
            var rng = new SeededRng(seed);
            ISceneCorrector corrector = Registries.SceneCorrectors[key](SceneCorrectorConfig.Default(TicksPerSecond, 40, own));
            var copy = new CopyThing[Known + 1];
            var real = new Pose[Known + 1];
            var state = new ReportedThingState[Known + 1];
            for (int i = 0; i <= Known; i++)
            {
                real[i] = At(0.05f * i, 0.03f * (i % 3), 0f);
                byte id = i == Known ? (byte)200 : (byte)(i + 1);
                copy[i] = new CopyThing(id, real[i], true, false, false, true, (byte)(i % 4 == 3 && i < Known ? i : 0));
            }

            state[Known] = ReportedThingState.New;
            bool added = false;
            var seen = new ReportedThing[Known + 1];
            var others = new Pose[Known + 1];
            byte[] couldBe = { 2 };
            var output = new SceneCorrection[16];
            for (int step = 1; step <= Steps; step++)
            {
                long now = step * StepTicks;
                if (step == Steps / 2) corrector.Reset(now - 1);
                if (step % 10 == 0)
                {
                    int i = 1 + (int)(rng.NextUInt64() % (Known - 1));
                    CopyThing t = copy[i];
                    bool move = rng.NextDouble() < 0.3;
                    Pose pose = move ? At(0.6f * (float)rng.NextDouble(), 0.4f * (float)rng.NextDouble(), 2f * (float)rng.NextDouble()) : t.Pose;
                    copy[i] = new CopyThing(t.Id, pose, t.Present, rng.NextDouble() < 0.1, rng.NextDouble() < 0.1, rng.NextDouble() < 0.9, t.StandsOn);
                    int j = 1 + (int)(rng.NextUInt64() % (Known - 1));
                    state[j] = (ReportedThingState)(rng.NextUInt64() % 5);
                    real[j] = At(0.6f * (float)rng.NextDouble(), 0.4f * (float)rng.NextDouble(), 2f * (float)rng.NextDouble());
                }

                // The first thing: grasped and lifted in the copy once, while the real one stays where it is.
                if (step == FailedGraspStep || step == FailedGraspStep + 10)
                {
                    float height = step == FailedGraspStep ? 0f : 0.1f;
                    copy[0] = new CopyThing(1, new Pose(real[0].Position + new Vector3(0f, 0f, height), real[0].Rotation), true, false, true, true, 0);
                }

                if (step % StepsPerReport == 0 && rng.NextDouble() < 0.95)
                {
                    for (int i = 0; i <= Known; i++)
                    {
                        var noise = new Vector3((float)rng.NextDouble() - 0.5f, (float)rng.NextDouble() - 0.5f, (float)rng.NextDouble() - 0.5f);
                        var pose = new Pose(real[i].Position + noise * 0.004f, real[i].Rotation);
                        others[i] = new Pose(pose.Position, Quaternion.CreateFromAxisAngle(Vector3.UnitZ, MathF.PI) * pose.Rotation);
                        seen[i] = new ReportedThing(copy[i].Id, state[i], pose, 0.001f, 0.01f, i % 5 == 1 ? Vector3.UnitZ : Vector3.Zero, 1f,
                            rng.NextDouble() < 0.05, i, 1, 0, i == Known ? 1 : 0);
                    }

                    corrector.ObserveReport(new SceneReport(step, now - PictureAge, now, rng.NextDouble() < 0.02), seen, others, couldBe);
                }

                if (step % 97 == 0) corrector.ObserveArmMoved(now);
                if (step % 211 == 0) corrector.ObserveShape(200, now);
                corrector.ObserveCopy(now, new ReadOnlySpan<CopyThing>(copy, 0, added ? Known + 1 : Known));
                corrector.TryDecide(now, output, out int count);
                log.Add(("decisions", BitConverter.DoubleToInt64Bits(count), now));
                for (int k = 0; k < count; k++)
                {
                    SceneCorrection c = output[k];
                    log.Add(($"{c.Kind} {c.Reason} of {c.Id}, batch", BitConverter.DoubleToInt64Bits(c.Batch), now));
                    log.Add(("report", BitConverter.DoubleToInt64Bits(c.ReportNumber), now));
                    log.Add(("x", BitConverter.DoubleToInt64Bits(c.Pose.Position.X), now));
                    log.Add(("y", BitConverter.DoubleToInt64Bits(c.Pose.Position.Y), now));
                    log.Add(("z", BitConverter.DoubleToInt64Bits(c.Pose.Position.Z), now));
                    log.Add(("turn z", BitConverter.DoubleToInt64Bits(c.Pose.Rotation.Z), now));
                    log.Add(("turn w", BitConverter.DoubleToInt64Bits(c.Pose.Rotation.W), now));
                    var outcome = rng.NextDouble() < 0.7 ? CorrectionOutcome.Applied : (CorrectionOutcome)(1 + rng.NextUInt64() % 6);
                    corrector.ObserveOutcome(c, outcome, now);
                    if (outcome != CorrectionOutcome.Applied) continue;
                    int at = c.Id == 200 ? Known : c.Id - 1;
                    CopyThing t = copy[at];
                    bool places = c.Kind == SceneCorrectionKind.Place || c.Kind == SceneCorrectionKind.BringBack || c.Kind == SceneCorrectionKind.Add;
                    added |= c.Kind == SceneCorrectionKind.Add;
                    copy[at] = new CopyThing(t.Id, places ? c.Pose : t.Pose, places || (t.Present && c.Kind != SceneCorrectionKind.TakeAway), t.Touched,
                        t.Held && c.Kind != SceneCorrectionKind.LetGo, t.AtRest, t.StandsOn);
                }
            }
        }

        private static Pose At(float x, float y, float yaw) =>
            new Pose(new Vector3(x, y, 0f), Quaternion.CreateFromAxisAngle(Vector3.UnitZ, yaw));
    }
}
