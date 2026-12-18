using Teleop.CameraHost.V4l2;

namespace Teleop.CameraHost
{
    /// <summary>
    /// Where <see cref="ServeCommand"/>'s loop gets frames: a camera through V4L2 (<see cref="V4l2Capture"/>), or a Femto
    /// Bolt's colour from the resident Femto service's tap (<see cref="Femtod.FemtodTapCapture"/>, docs/adr/0014 amendment 8).
    /// The loop dequeues a frame, reads its bytes, hands it back, and treats a thrown exception as the source lost.
    /// </summary>
    internal interface IFrameSource : IDisposable
    {
        /// <summary>The size of the most recent frame (V4L2: the size the driver chose at open).</summary>
        uint Width { get; }

        uint Height { get; }

        /// <summary>
        /// Waits up to <paramref name="timeoutMilliseconds"/> for the next whole frame. False on timeout. The caller must
        /// <see cref="Requeue"/> a frame it got before asking for the next one. Throws when the source is lost.
        /// </summary>
        bool TryDequeue(int timeoutMilliseconds, out CapturedFrame frame);

        /// <summary>The frame's bytes, valid until <see cref="Requeue"/>.</summary>
        ReadOnlySpan<byte> FrameBytes(in CapturedFrame frame);

        void Requeue(in CapturedFrame frame);
    }
}
