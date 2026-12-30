using System;
using Teleop.Core.Contracts;
using Teleop.Core.Types;

// C# 9: block-scoped namespace only. File-scoped namespaces (namespace X;) are C# 10
// and will not compile in Unity 2022.3.
namespace Teleop.Core.Correction
{
    /// <summary>
    /// Registry key <c>none</c>: the simulated copy is never corrected. The baseline that shows how far the copy and the real
    /// table drift apart when nobody looks (docs/adr/0041 section 9).
    /// </summary>
    public sealed class NoneSceneCorrector : ISceneCorrector
    {
        public NoneSceneCorrector(SceneCorrectorConfig config)
        {
            CorrectionMath.CheckConfig(config);
        }

        public void ObserveCopy(long sensedTicks, ReadOnlySpan<CopyThing> things)
        {
        }

        public void ObserveReport(in SceneReport report, ReadOnlySpan<ReportedThing> things, ReadOnlySpan<Pose> otherPoses,
            ReadOnlySpan<byte> couldBe)
        {
        }

        public bool TryDecide(long nowTicks, Span<SceneCorrection> output, out int count)
        {
            count = 0;
            return false;
        }

        public void ObserveOutcome(in SceneCorrection correction, CorrectionOutcome outcome, long nowTicks)
        {
        }

        public void ObserveArmMoved(long nowTicks)
        {
        }

        public void ObserveShape(byte id, long nowTicks)
        {
        }

        public void Reset(long nowTicks)
        {
        }
    }
}
