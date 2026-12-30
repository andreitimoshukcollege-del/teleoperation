using System;
using System.IO;
using Teleop.Eval.JointProbe;
using Teleop.RobotArm.Wire;
using Xunit;

namespace Teleop.Eval.Tests.JointProbe
{
    /// <summary>What a film of a run is drawn from: the very bytes RobotHost sent, with the time each came.</summary>
    public class ReceivedLogTests
    {
        [Fact]
        public void EveryMessageButTheJointStatesIsKeptWithItsTime()
        {
            var look = new byte[JointDatagram.MaxBytes];
            Assert.True(LastLookCodec.TryEncode(LiveScanStage.Looking, false, 7, 412, new[] { new LastLookThing(5, false, true) }, look, out int n));
            var to = new StringWriter();
            using (var log = new ReceivedLog(to, 10_000_000))
            {
                log.Datagram(look.AsSpan(0, n), 30);
                log.Datagram(new byte[] { JointStateCodec.Version, 1, 2 }, 31);
                log.Datagram(ReadOnlySpan<byte>.Empty, 32);
                log.Motion(true, 40);
                log.Motion(false, 50);
            }

            string[] lines = to.ToString().Split('\n', StringSplitOptions.RemoveEmptyEntries);
            Assert.Equal(new[] { "3000|rx|" + Convert.ToBase64String(look, 0, n), "4000|motion|1", "5000|motion|0" }, lines);
            Assert.True(LastLookCodec.TryDecode(Convert.FromBase64String(lines[0].Split('|')[2]), out LiveScanStage stage, out _, out uint number, out uint age, new LastLookThing[LastLookCodec.MaxThings], out int things));
            Assert.Equal((LiveScanStage.Looking, 7u, 412u, 1), (stage, number, age, things));
        }
    }
}
