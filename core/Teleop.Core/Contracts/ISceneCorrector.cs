using System;
using Teleop.Core.Types;

// C# 9: block-scoped namespace only. File-scoped namespaces (namespace X;) are C# 10
// and will not compile in Unity 2022.3.
namespace Teleop.Core.Contracts
{
    /// <summary>
    /// Decides when a report of the live scan changes the simulated copy, and how (docs/adr/0041 sections 9 to 11). The live
    /// scan only says what it measures, and it can be wrong; the simulation only says whether a thing can stand somewhere.
    /// The decision between the two is made here and nowhere else. Implementations live in <c>Correction/</c>.
    ///
    /// Contract every implementation owes its callers (<c>snap</c>, the baseline that shows what goes wrong, breaks 1 and 2
    /// on purpose and says so):
    /// <list type="number">
    /// <item><b>A late picture counts for nothing.</b> A report counts for a thing only if its picture was taken later than
    /// the copy's last change of this thing (moved, touched, held, let go) plus the command delay plus the margin. While a
    /// thing is touched or held, the change that counts is the beginning of the touch or of the lift.</item>
    /// <item><b>A touched or held thing is never placed.</b> It can be let go of, or marked.</item>
    /// <item><b>No report, no decision.</b> <c>Hidden</c> and <c>Unsure</c> change nothing.</item>
    /// <item>A report's number counts once; a report older than the last one is ignored.</item>
    /// <item>A thing has at most one open decision: the next one comes after <see cref="ObserveOutcome"/>. A refused one is not
    /// repeated unless a later report was heard in between.</item>
    /// <item><b>A person comes first.</b> What a person did to a thing after a decision about it was given stands: the outcome
    /// then only says where the real one is.</item>
    /// <item>Deterministic: the same calls give the same decisions, in the same order. No allocation after the constructor, no
    /// clock, no I/O, as everywhere in Core.</item>
    /// </list>
    /// All poses are in the robot's root frame, all times on the clock of the copy's host.
    /// </summary>
    public interface ISceneCorrector
    {
        /// <summary>
        /// The copy's things at one moment: every one that is known, those taken away included. Called for every state of the
        /// simulation, up to 50 times a second. When a thing changed last is found here, from the poses and flags.
        /// </summary>
        void ObserveCopy(long sensedTicks, ReadOnlySpan<CopyThing> things);

        /// <summary>One report of the live scan, about ten a second.</summary>
        /// <param name="report">Its number and its times.</param>
        /// <param name="things">Every thing of the scan and every new one, in any order.</param>
        /// <param name="otherPoses">The list that <see cref="ReportedThing.OtherStart"/> points into.</param>
        /// <param name="couldBe">The list that <see cref="ReportedThing.CouldBeStart"/> points into: numbers of things.</param>
        void ObserveReport(in SceneReport report, ReadOnlySpan<ReportedThing> things, ReadOnlySpan<Pose> otherPoses,
            ReadOnlySpan<byte> couldBe);

        /// <summary>
        /// What is to be done now. Called after every state of the simulation. False, and <paramref name="count"/> 0, when there
        /// is nothing to do. A batch is never split: one that doesn't fit into <paramref name="output"/> waits.
        /// </summary>
        bool TryDecide(long nowTicks, Span<SceneCorrection> output, out int count);

        /// <summary>What became of a decision. Called once for every one that <see cref="TryDecide"/> gave.</summary>
        void ObserveOutcome(in SceneCorrection correction, CorrectionOutcome outcome, long nowTicks);

        /// <summary>The arm stands noticeably elsewhere than before: what was refused with <see cref="CorrectionOutcome.ArmThere"/>
        /// may be free now.</summary>
        void ObserveArmMoved(long nowTicks);

        /// <summary>The shape of a thing has come, or a better one: what failed for want of it may work now.</summary>
        void ObserveShape(byte id, long nowTicks);

        /// <summary>
        /// The table was put back (RESET): every thing stands at its home, the last known place of the real one. That is its place
        /// in the scan until a correction was carried out, then the pose of the last one; what was taken away stays away. Forget
        /// every report and every decision, but not the homes. The moment of this call counts as the last change of every thing.
        /// </summary>
        void Reset(long nowTicks);
    }
}
