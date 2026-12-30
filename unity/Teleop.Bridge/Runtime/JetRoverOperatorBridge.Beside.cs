using System;
using System.Net;
using Teleop.Core.Contracts;
using Teleop.Core.Transport;
using Teleop.Core.Types;
using Teleop.RobotArm.Wire;
using Teleop.RobotArm.World;
using UnityEngine;

// C# 9: block-scoped namespace only, like the rest of unity/.
namespace Teleop.Bridge
{
    /// <summary>
    /// The second link, to a simulated copy of the robot (docs/adr/0041 section 8), opened only when the config names a <c>CopyHost</c>.
    /// <list type="bullet">
    /// <item><b>The copy's:</b> the scan and its fetches, the world's frames, the last look and its marks, RESET and moving things by hand.</item>
    /// <item><b>The robot's:</b> all else: the prediction, arm power and pause, RECORD, the training course, the console's network
    /// disturbances, discovery, the Cartesian stream.</item>
    /// </list>
    /// </summary>
    public sealed partial class JetRoverOperatorBridge
    {
        private UdpTransport _copyUdp;
        private JointLinkDisturbance _copyTransport;
        private JetRoverJointStateLink _copyLink;
        private IPAddress _copyHost;
        private string _copyRefused; // why the CopyHost given isn't used
        private JetRoverBeside _beside;
        private bool _robotSweeps;

        /// <summary>The simulated copy beside the robot; null when none is configured.</summary>
        public JetRoverBeside Beside => _beside;

        /// <summary>Opens the copy's link when one is configured; false leaves everything as without one.</summary>
        private bool OpenCopy(IPAddress robot, ClockSyncConfig sync, WorldState world)
        {
            if (string.IsNullOrWhiteSpace(_config.CopyHost)) return false;
            IPAddress.TryParse(_config.RemoteHost, out IPAddress configured);
            IPAddress.TryParse(_config.RobotTailscaleHost, out IPAddress overVpn);
            if (!JetRoverBeside.TryReadHost(_config.CopyHost, new[] { robot, configured, overVpn }, _config.JointRemotePort,
                out _copyHost, out int port, out _copyRefused))
            {
                Debug.LogError($"[beside] CopyHost '{_config.CopyHost}': {_copyRefused}");
                return false;
            }

            try
            {
                _copyUdp = new UdpTransport(0, new IPEndPoint(_copyHost, port), JointDatagram.MaxBytes, _clock); // any free local port
                _copyTransport = new JointLinkDisturbance(_copyUdp);
                if (!string.IsNullOrEmpty(_config.CopyNetworkProfileName)) DisturbCopy(_config.CopyNetworkProfileName);
                // Its arm is drawn as reported, so nothing is predicted for it.
                _copyLink = new JetRoverJointStateLink(_copyTransport, _clock, _profile, sync,
                    new[] { new JointPredictorPresetData { Label = "hold-last", Predictor = "hold-last" } }, "hold-last",
                    _config.MaxHorizonMs, _config.GripperFractionPerRadian, new byte[0], null, world)
                { PowerRequestsAllowed = _config.ConfirmHardwareMotion };
                Debug.Log($"[beside] a simulated copy at {_copyHost}, joint port {port}");
                return true;
            }
            catch (Exception e)
            {
                Debug.LogError($"[beside] the copy's link: {e.Message}");
                _copyUdp?.Dispose();
                _copyUdp = null;
                _copyLink = null;
                _copyRefused = JetRoverBeside.FailedText;
                return false;
            }
        }

        private void DisturbCopy(string name)
        {
            // Two sets: an impairment keeps state of its own, and up and down don't share it.
            if (!NetworkProfileCatalog.TryResolveImpairments(name, _clock.TicksPerSecond, out INetworkImpairment[] up, out string error) ||
                !NetworkProfileCatalog.TryResolveImpairments(name, _clock.TicksPerSecond, out INetworkImpairment[] down, out error))
            {
                throw new InvalidOperationException($"CopyNetworkProfileName '{name}': {error}");
            }

            ulong seed = unchecked((ulong)DateTime.UtcNow.Ticks) | 1UL;
            _copyTransport.Set(up, down, seed, name);
            Debug.Log($"[beside] disturbance on the copy's link: {name}, seed {seed}");
        }

        private void StartBeside()
        {
            _beside = new JetRoverBeside(_jointTransport, _jointStateLink, _copyTransport, _copyLink, _controls, _clock.TicksPerSecond);
            if (_motionModeSet) _beside.SetMotionMode(_motionMode, _clock.NowTicks);
        }

        /// <summary>One frame of the copy, after the robot's link; nothing it does keeps the robot's frame from going on.</summary>
        private void StepBeside(long now)
        {
            _beside.Step(now, _motionMode);
            try
            {
                _reconLink.Step(now);
                _controls.Update(now);
            }
            catch (Exception e)
            {
                _beside.Failed("its scan or world", e, now);
            }

            // HoldForScan follows the scan's status, the copy's here. The robot's own host may sweep its arm all the same.
            bool sweeps = _jointStateLink.Side.Scan.IsFresh(now, _clock.TicksPerSecond) && (_jointStateLink.Side.Scan.Status.Flags & ReconFlags.ArmMoves) != 0;
            if (_robotSweeps && !sweeps) _reseedAfterHold = true;
            _robotSweeps = sweeps;
        }
    }
}
