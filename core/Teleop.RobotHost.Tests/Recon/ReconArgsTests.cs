namespace Teleop.RobotHost.Tests.Recon
{
    public sealed class ReconArgsTests
    {
        private static readonly string[] Base =
            { "--local-port", "6000", "--relay-socket", "/tmp/a.sock", "--local-relay-socket", "/tmp/b.sock", "--joint-local-port", "6002" };

        private static RobotHostArgs? Parse(out string? error, params string[] extra) => RobotHostArgs.TryParse(Base.Concat(extra).ToArray(), out error);

        [Fact]
        public void Recon_IsOff_UnlessAskedFor()
        {
            RobotHostArgs a = Parse(out _)!.Value;
            Assert.Null(a.ReconDir);
            Assert.Null(a.ReconPort);
            Assert.Null(a.JointObserverPort);
            Assert.Equal(16, a.ReconMaxMbps);
            Assert.Equal(2, a.ReconBusyMbps);
        }

        [Fact]
        public void EveryReconValue_IsAnArgument()
        {
            RobotHostArgs? a = Parse(out string? error, "--recon-dir", "/home/jetson/recon", "--recon-port", "6006", "--recon-max-mbps", "8",
                "--recon-busy-mbps", "1.5", "--joint-observer-port", "6010");
            Assert.Null(error);
            Assert.Equal("/home/jetson/recon", a!.Value.ReconDir);
            Assert.Equal(6006, a.Value.ReconPort);
            Assert.Equal(8, a.Value.ReconMaxMbps);
            Assert.Equal(1.5, a.Value.ReconBusyMbps);
            Assert.Equal(6010, a.Value.JointObserverPort);
        }

        [Theory]
        [InlineData("--recon-port", "6006")]
        [InlineData("--recon-max-mbps", "8")]
        [InlineData("--recon-busy-mbps", "1")]
        public void ThePortAndRates_NeedTheFolder(string flag, string value)
        {
            Assert.Null(Parse(out string? error, flag, value));
            Assert.Contains("--recon-dir", error);
        }

        [Fact]
        public void TheFolderAndTheObserver_NeedTheJointPort()
        {
            string[] noJoint = { "--local-port", "6000", "--relay-socket", "/tmp/a.sock", "--local-relay-socket", "/tmp/b.sock" };
            Assert.Null(RobotHostArgs.TryParse(noJoint.Concat(new[] { "--recon-dir", "/tmp/r" }).ToArray(), out string? e1));
            Assert.Contains("--joint-local-port", e1);
            Assert.Null(RobotHostArgs.TryParse(noJoint.Concat(new[] { "--joint-observer-port", "6010" }).ToArray(), out string? e2));
            Assert.Contains("--joint-local-port", e2);
        }

        [Theory]
        [InlineData("--recon-port", "0")]
        [InlineData("--recon-port", "70000")]
        [InlineData("--joint-observer-port", "0")]
        [InlineData("--recon-max-mbps", "0")]
        [InlineData("--recon-busy-mbps", "-1")]
        [InlineData("--recon-busy-mbps", "fast")]
        public void UnusableValues_AreRefused(string flag, string value)
        {
            Assert.Null(Parse(out string? error, "--recon-dir", "/tmp/r", flag, value));
            Assert.NotNull(error);
        }
    }
}
