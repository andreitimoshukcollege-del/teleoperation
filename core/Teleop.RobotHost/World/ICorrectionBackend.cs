using System;
using Teleop.RobotArm.World;
using Teleop.RobotHost.ArmServer;

namespace Teleop.RobotHost.World
{
    /// <summary>
    /// A world backend that can put several things right in one step while the arm drives (docs/adr/0041 section 10): the Isaac
    /// bridge with a scan, over the arm-server wire (<see cref="ArmServerClient"/>). An older bridge, and one without a scan,
    /// never answers, so the caller needs a timeout of its own.
    /// </summary>
    public interface ICorrectionBackend
    {
        /// <summary>
        /// Asks for all of <paramref name="entries"/> (1 to <see cref="ArmServerWorld.MaxCorrections"/>, each thing once, from the
        /// bottom up) or none of them. Throws when there are none or too many, or one has a cause that is no correction's.
        /// </summary>
        void Correct(uint request, ReadOnlySpan<CorrectEntry> entries, long hostTicks);

        /// <summary>
        /// Asks for a thing the scan never had (docs/adr/0041 section 11), or, for an id it has, for the shape of a higher
        /// <paramref name="revision"/>. <paramref name="path"/>: a one-part scan file with its <c>physics</c> block on the machine
        /// both programs run on. Answered like a batch, with BadPart for a file it cannot use. False: nothing was sent (the path
        /// does not fit into the message).
        /// </summary>
        bool AddThing(uint request, byte revision, in ObjectPose pose, ReadOnlySpan<byte> sha256, string path, long hostTicks);

        /// <summary>
        /// The next answer, in the order they came. <paramref name="thing"/>: the entry that stopped the batch, 0 when it was done.
        /// <paramref name="stands"/>: where each thing of the batch stands now, corrected or not (the backend may have moved a pose
        /// by up to 3 mm along the table's normal). False too when <paramref name="stands"/> is too short; give it
        /// <see cref="ArmServerWorld.MaxCorrections"/>.
        /// </summary>
        bool TryTakeCorrected(out uint request, out PlaceOutcome outcome, out byte thing, Span<ObjectPose> stands, out int count);
    }
}
