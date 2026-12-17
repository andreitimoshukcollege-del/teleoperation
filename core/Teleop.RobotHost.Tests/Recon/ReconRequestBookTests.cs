using Teleop.RobotArm.Wire;
using Teleop.RobotHost.Recon;

namespace Teleop.RobotHost.Tests.Recon
{
    /// <summary>docs/recon-scan-delivery.md section 3: outcomes, the auto re-scan setting, and duplicates.</summary>
    public sealed class ReconRequestBookTests
    {
        private const ReconFlags Ready = ReconFlags.PipelineListening | ReconFlags.CalibrationReady;

        [Fact]
        public void Rescan_IsAccepted_OnlyWithAListeningPipelineAndASessionCalibration()
        {
            var book = new ReconRequestBook();
            Assert.Equal(ReconOutcome.Unavailable, book.Handle(ReconOp.Rescan, 1, 0, ReconState.Idle, out _, out string? log1));
            Assert.Null(log1);
            Assert.Equal(ReconOutcome.Unavailable, book.Handle(ReconOp.Rescan, 2, ReconFlags.PipelineListening, ReconState.Idle, out _, out _));
            Assert.Equal(ReconOutcome.Unavailable, book.Handle(ReconOp.Rescan, 3, ReconFlags.CalibrationReady, ReconState.Idle, out _, out _));
            Assert.Equal(ReconOutcome.Accepted, book.Handle(ReconOp.Rescan, 4, Ready, ReconState.SceneChanged, out bool fresh, out string? log4));
            Assert.True(fresh);
            Assert.Equal("rescan", log4);
            Assert.Equal(4u, book.LastSequence);
            Assert.Equal(ReconOutcome.Accepted, book.LastOutcome);
        }

        [Theory]
        [InlineData(ReconState.Scanning)]
        [InlineData(ReconState.Copying)]
        [InlineData(ReconState.Calibrating)]
        [InlineData(ReconState.Building)]
        [InlineData(ReconState.Delivering)]
        public void Rescan_WhileARunIsUnderWay_IsBusy(ReconState state)
        {
            var book = new ReconRequestBook();
            Assert.Equal(ReconOutcome.Busy, book.Handle(ReconOp.Rescan, 9, Ready, state, out _, out string? log));
            Assert.Null(log);
        }

        [Fact]
        public void AutoRescan_IsOffAtStart_AndEachRequestSetsIt()
        {
            var book = new ReconRequestBook();
            Assert.False(book.AutoRescan);
            Assert.Equal(ReconOutcome.Accepted, book.Handle(ReconOp.AutoRescanOn, 1, 0, ReconState.Idle, out _, out string? on));
            Assert.Equal("auto-on", on);
            Assert.True(book.AutoRescan);
            Assert.Equal(ReconOutcome.Accepted, book.Handle(ReconOp.AutoRescanOff, 2, 0, ReconState.Building, out _, out string? off));
            Assert.Equal("auto-off", off);
            Assert.False(book.AutoRescan);
        }

        [Fact]
        public void ARepeatedSequence_GetsItsFirstOutcome_AndIsNotLoggedAgain()
        {
            var book = new ReconRequestBook();
            Assert.Equal(ReconOutcome.Accepted, book.Handle(ReconOp.Rescan, 5, Ready, ReconState.Idle, out bool first, out _));
            Assert.True(first);
            // The run started, so a fresh request would be Busy; the re-send still gets Accepted, unlogged.
            Assert.Equal(ReconOutcome.Accepted, book.Handle(ReconOp.Rescan, 5, Ready, ReconState.Scanning, out bool again, out string? log));
            Assert.False(again);
            Assert.Null(log);
            Assert.Equal(ReconOutcome.Busy, book.Handle(ReconOp.Rescan, 6, Ready, ReconState.Scanning, out _, out _));
            // Answering 6 made it the echo; re-sending 5 makes 5 the echo again.
            book.Handle(ReconOp.Rescan, 5, Ready, ReconState.Scanning, out _, out _);
            Assert.Equal(5u, book.LastSequence);
            Assert.Equal(ReconOutcome.Accepted, book.LastOutcome);
        }

        [Fact]
        public void AnUnknownOp_IsRefused()
        {
            var book = new ReconRequestBook();
            Assert.Equal(ReconOutcome.Refused, book.Handle((ReconOp)9, 1, Ready, ReconState.Idle, out _, out string? log));
            Assert.Null(log);
        }
    }
}
