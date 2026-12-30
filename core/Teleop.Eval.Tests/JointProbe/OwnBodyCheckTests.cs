using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Net;
using System.Net.Sockets;
using System.Text.Json;
using Teleop.Eval.BuildProfile;
using Teleop.Eval.JointProbe;
using Xunit;

namespace Teleop.Eval.Tests.JointProbe
{
    /// <summary>One test reads what the command prints, so nothing else may run beside it.</summary>
    [CollectionDefinition(nameof(OwnBodyCheckTests), DisableParallelization = true)]
    public class OwnBodyCheckCollection
    {
    }

    /// <summary>docs/adr/0041: scan-probe sends only a push that RobotHost's own collision check lets through whole.</summary>
    [Collection(nameof(OwnBodyCheckTests))]
    public class OwnBodyCheckTests
    {
        private static readonly int[] Motors = { 1, 2, 3, 4, 5, 10 };

        // Degrees: where the arm starts, a pose clear of the robot's body, and one with the forearm in it.
        private static readonly double[] Start = { 0, 90, -80, -115, 5, 0 }, Clear = { 60, 8, -40, -43, 0, 0 }, InTheBody = { 60, 33, -102, -6, 0, 0 };

        private static string ProfilePath
        {
            get
            {
                DirectoryInfo? dir = new DirectoryInfo(AppContext.BaseDirectory);
                while (dir != null && !File.Exists(Path.Combine(dir.FullName, "core", "RobotProfiles", "jetrover.json"))) dir = dir.Parent;
                return Path.Combine(dir!.FullName, "core", "RobotProfiles", "jetrover.json");
            }
        }

        private static double[][] Move(params double[][] stops) => Enumerable.Range(0, (stops.Length - 1) * 100 + 1).Select(k =>
        {
            int leg = Math.Min(k / 100, stops.Length - 2);
            return stops[leg].Zip(stops[leg + 1], (a, b) => (a + (b - a) * (k - leg * 100) / 100) * Math.PI / 180).ToArray();
        }).ToArray();

        [Fact]
        public void APushThroughTheRobotsBody_IsRefused_AndTheNextOneTaken()
        {
            var refused = new List<string>();
            int taken = OwnBodyCheck.First(RobotArmProfileJson.Load(ProfilePath), Motors,
                new[] { Move(Start, Clear, InTheBody, Clear), Move(Start, Clear) }, refused);
            Assert.Equal(1, taken);
            Assert.Contains("against Body.", Assert.Single(refused));
        }

        [Fact]
        public void NoPushLeft_FailsTheProbe()
        {
            string plan = Path.GetTempFileName(), scan = Path.GetTempFileName();
            using var nobody = new UdpClient(new IPEndPoint(IPAddress.Loopback, 0)); // takes the probe's packets and never answers
            string port = ((IPEndPoint)nobody.Client.LocalEndPoint!).Port.ToString();
            var output = new StringWriter();
            TextWriter old = Console.Out;
            try
            {
                object Through(double[] by) => new { target = 1, reset_at = 5, way = Move(Start, by), push = Move(by, Clear), back = Move(Clear, Start) };
                File.WriteAllText(plan, JsonSerializer.Serialize(new
                {
                    tick_s = 0.02, speed_scale = 1.0, motors = Motors, things = new[] { new { id = 1, name = "block", middle = new double[3], limit_mm = 0.1 } },
                    normal = new[] { 0.0, 0.0, 1.0 }, moves = new { id = 1, free = new[] { 0.3, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0 }, on = 0, rise_mm = 0.0 },
                    target = 1, reset_at = 5, way = Move(Start, InTheBody), push = Move(InTheBody, Clear), back = Move(Clear, Start),
                    others = new[] { Through(InTheBody) },
                }));
                Console.SetOut(output);
                Assert.Equal(1, ScanProbeCommand.Run(new[]
                {
                    "scan-probe", "--remote-host", "127.0.0.1", "--joint-port", port, "--scan-port", port, "--scan", scan, "--plan", plan, "--profile", ProfilePath,
                }));
            }
            finally
            {
                Console.SetOut(old);
                File.Delete(plan);
                File.Delete(scan);
            }

            Assert.Contains("refused 2 of 2 pushes; none is left", output.ToString());
            Assert.Contains(output.ToString().Split('\n'), l => l.Contains("no push that the robot's own check allows") && l.TrimEnd().EndsWith("FAIL"));
        }
    }
}
