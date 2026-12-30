#nullable enable
using System;
using System.Collections.Generic;
using System.Linq;
using Teleop.Core.Types;
using Teleop.RobotArm.Collision;
using Teleop.RobotArm.Types;
using Teleop.RobotArm.Wire;
using Teleop.RobotHost.Live;
using Teleop.RobotHost.Plant;
using Teleop.RobotHost.Tests.Plant;
using Xunit;

namespace Teleop.RobotHost.Tests.Live
{
    /// <summary>The follower on the plant that RobotHost runs.</summary>
    public class PlantFollowPortTests
    {
        private const long Tps = 1_000_000_000, Start = 100 * Tps;

        private static readonly RobotArmProfile Profile = GenericArmPlantConfig.Default.Profile;

        private static JointSample[] Samples(ArmPose pose) => ServoPathCollisionTests.Targets(pose)
            .Select(t => new JointSample(t.MotorId, t.Angle, true)).Append(new JointSample(10, 0.5f, true)).ToArray();

        private static ArmPose Turned(float yaw)
        {
            ArmPose home = Profile.Collision!.Home;
            return new ArmPose(home.BaseYaw + yaw, home.Proximal, home.Distal, home.Wrist, home.Roll);
        }

        [Fact]
        public void TheRobotsJointsReachTheRelay_AndAHeadsetsFirstCommandAfterThatIsTaken()
        {
            var relay = new FakeRelayClient();
            GenericArmPlant plant = ServoPathCollisionTests.PlantAt(Profile.Collision!.Home, relay);
            var log = new List<string>();
            RobotFollower follower = PlantFollowPort.Follow(Profile, new PlantFollowPort(plant, null, null, log.Add), Tps);

            follower.HeardRobot(Start, Samples(Turned(0.2f)));
            follower.Tick(Start + Tps / 2);
            Assert.Single(relay.SentCommands);
            Assert.Single(log, l => l.Contains("goes where the robot's arm is"));

            // The headset's clock is far behind this one's.
            follower.HeardHeadset(Start + Tps);
            Assert.Equal(JointCommandOutcome.Accepted, plant.CommandJointAngles(ServoPathCollisionTests.Targets(Turned(-0.1f)), captureTicks: 10));
            int sent = relay.SentCommands.Count;
            follower.HeardRobot(Start + Tps, Samples(Turned(0.3f)));
            follower.Tick(Start + Tps + Tps / 4);
            Assert.Equal(sent, relay.SentCommands.Count);
        }

        [Fact]
        public void ThePlaceThatTheCollisionCheckRefuses_IsNotSent_AndSaidOnce()
        {
            var relay = new FakeRelayClient();
            GenericArmPlant plant = ServoPathCollisionTests.PlantAt(Profile.Collision!.Home, relay);
            var log = new List<string>();
            RobotFollower follower = PlantFollowPort.Follow(Profile, new PlantFollowPort(plant, null, null, log.Add), Tps);
            var rng = new Random(20261230);
            ArmPose bad;
            do
            {
                float U(AngleRange r) => r.Min + (float)rng.NextDouble() * (r.Max - r.Min);
                ArmCollisionModel m = Profile.Collision!;
                bad = new ArmPose(U(m.BaseYaw), U(m.Proximal), U(m.Distal), U(m.Wrist), U(m.Roll));
            }
            while (ArmCollision.IsValid(Profile, Profile.Collision!, bad));

            follower.HeardRobot(Start, Samples(bad));
            for (int i = 1; i < 100; i++) follower.Tick(Start + i * Tps / 100);
            Assert.Empty(relay.SentCommands);
            Assert.Equal(1, plant.RefusedJointCommands);
            Assert.Single(log, l => l.Contains("cannot follow"));
        }
    }
}
