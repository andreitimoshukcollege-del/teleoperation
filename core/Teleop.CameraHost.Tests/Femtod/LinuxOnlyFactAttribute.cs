namespace Teleop.CameraHost.Tests.Femtod
{
    /// <summary>
    /// The femtod tap and control sockets are Unix-domain sockets on the Jetson (docs/femtod-protocol.md §1), and the
    /// sender's <c>serve</c> is Linux only. These tests run where the gates run (Linux: the GPU machine and CI) and skip
    /// elsewhere, as RobotHost's Unix-socket tests do (<c>Teleop.RobotHost.Tests.Relay.LinuxOnlyFactAttribute</c>).
    /// </summary>
    public sealed class LinuxOnlyFactAttribute : FactAttribute
    {
        public LinuxOnlyFactAttribute()
        {
            if (!OperatingSystem.IsLinux())
            {
                Skip = "femtod's Unix-domain sockets and the serve loop are Linux only; these run on the Linux gates.";
            }
        }
    }
}
