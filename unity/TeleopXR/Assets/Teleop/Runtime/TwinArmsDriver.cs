using Teleop.Bridge;
using TMPro;
using UnityEngine;

// C# 9: block-scoped namespace only, like the rest of unity/.
namespace Teleop.XR
{
    /// <summary>
    /// Drives the twin's predicted and last-measured arms from the joint-state downlink, and shows
    /// or hides each of the three arms (docs/adr/0018).
    /// <list type="bullet">
    /// <item><b>Predicted</b> (solid): the predictor's estimate of the robot's joints at this frame,
    /// applied in <c>Application.onBeforeRender</c>, the last hook before rendering
    /// (unity/CLAUDE.md).</item>
    /// <item><b>Measured</b> (faint): the newest frame as received, about one network trip
    /// old.</item>
    /// <item><b>Commanded</b> (ghost): the existing arm the clutch drives; this only shows or hides
    /// it.</item>
    /// </list>
    /// While the simulation runs the scan the headset draws, the solid arm is the measured one and the faint one is hidden
    /// (<see cref="JetRoverOperatorBridge.DrawReportedArm"/>, docs/adr/0041 decision 2).
    /// With a simulated copy beside the robot (<see cref="JetRoverBeside"/>, section 8): while both are together the solid arm is the copy's
    /// reported one and the faint one is the robot's; at any other time the solid arm is the robot's predicted one, alone.
    /// The predicted and measured arms stay hidden until the robot's first frame arrives. A thin
    /// adapter: every decision about the robot's motion is the Core predictor's.
    /// </summary>
    public sealed class TwinArmsDriver : MonoBehaviour, ITwinVisibility
    {
        [SerializeField] private JetRoverOperatorBridge bridge;
        [SerializeField] private JetRoverArmRig predictedRig;
        [SerializeField] private TwinGripper predictedGripper;
        [SerializeField] private JetRoverArmRig measuredRig;
        [SerializeField] private TwinGripper measuredGripper;
        [Tooltip("The commanded arm's visuals (its TwinVisual groups), shown or hidden as one.")]
        [SerializeField] private GameObject[] commandedVisuals = new GameObject[0];
        [Tooltip("Optional: one line about the robot state stream.")]
        [SerializeField] private TMP_Text statusLabel;
        [SerializeField] private bool showPredicted = true;
        [SerializeField] private bool showMeasured = true;
        [SerializeField] private bool showCommanded = true;

        private int _shownStatus = -1;

        public bool ShowPredicted { get => showPredicted; set => showPredicted = value; }
        public bool ShowMeasured { get => showMeasured; set => showMeasured = value; }

        public bool ShowCommanded
        {
            get => showCommanded;
            set
            {
                showCommanded = value;
                foreach (GameObject visual in commandedVisuals)
                {
                    if (visual != null) visual.SetActive(value);
                }
            }
        }

        private void OnEnable() => Application.onBeforeRender += HandleBeforeRender;
        private void OnDisable() => Application.onBeforeRender -= HandleBeforeRender;

        private void Start() => ShowCommanded = showCommanded;

        private void HandleBeforeRender()
        {
            JetRoverJointStateLink link = bridge != null ? bridge.JointState : null;
            Step(link, bridge != null ? bridge.Beside : null, bridge != null && bridge.DrawReportedArm, bridge != null ? bridge.NowTicks : 0);
            ShowStatus(link);
        }

        /// <summary>One frame's arms (the editor preview calls it with its own links; the app only before rendering).</summary>
        /// <param name="link">The robot's.</param>
        /// <param name="beside">The simulated copy beside it, or null.</param>
        /// <param name="reportedOnly">The robot is itself a simulation of the scan drawn: its reported arm, alone.</param>
        public void Step(JetRoverJointStateLink link, JetRoverBeside beside, bool reportedOnly, long now)
        {
            bool hasState = link != null && link.HasState;
            bool drawCopy = beside != null && beside.DrawCopy;
            bool predicted = false, measured = false;
            if (reportedOnly || drawCopy)
            {
                JetRoverJointStateLink solid = drawCopy ? beside.Copy : link;
                predicted = solid != null && solid.HasState && solid.TryGetMeasured(out JetRoverJointPose reportedPose) && Drive(predictedRig, predictedGripper, reportedPose);
            }
            else if (hasState && link.TryGetPredicted(now, out JetRoverJointPose predictedPose))
            {
                predicted = Drive(predictedRig, predictedGripper, predictedPose);
            }

            if ((beside != null ? beside.DrawFaintRobot : !reportedOnly) && hasState && link.TryGetMeasured(out JetRoverJointPose measuredPose))
            {
                measured = Drive(measuredRig, measuredGripper, measuredPose);
                // Unless the relay reads the wrist roll or the gripper back (just robot-feedback-ids), the
                // measured arm shows no gripper rather than the last command dressed as a reading.
                if (measuredGripper != null) measuredGripper.SetGripperVisible(measuredPose.RollSensed || measuredPose.GripperSensed);
            }

            SetVisible(predictedRig, showPredicted && predicted);
            SetVisible(measuredRig, showMeasured && measured);
        }

        private static bool Drive(JetRoverArmRig rig, TwinGripper gripper, in JetRoverJointPose pose)
        {
            if (rig == null)
            {
                return false;
            }

            rig.ApplyAngles(pose.BaseYaw, pose.Proximal, pose.Distal, pose.WristPitch, wasClamped: false);
            if (gripper != null) gripper.Show(pose.Gripper, pose.WristRoll);
            return true;
        }

        private static void SetVisible(JetRoverArmRig rig, bool visible)
        {
            if (rig != null && rig.gameObject.activeSelf != visible)
            {
                rig.gameObject.SetActive(visible);
            }
        }

        private void ShowStatus(JetRoverJointStateLink link)
        {
            if (statusLabel == null)
            {
                return;
            }

            // 0 no link, 1 no frames, 2 stale, 3 live (unsynced), 4 live, 5 the servo board has gone silent
            // (frames arrive, readings stop); the RTT changes the text too.
            int state;
            if (link == null) state = 0;
            else if (link.FramesReceived == 0) state = 1;
            else if (link.SecondsSinceLastFrame > 1f) state = 2;
            else if (link.BoardSilent) state = 5;
            else state = link.IsSynced ? 4 : 3;
            int rtt = link != null ? Mathf.RoundToInt(link.RoundTripMilliseconds) : 0;
            // The real network, live (docs/metrics.md §3): ping is the round trip, lag the one-way delay to the headset, then
            // the frames' jitter and loss over the last 5 s. Rounded so the line changes only when a figure does.
            int lag = link != null ? Mathf.RoundToInt(link.LagMilliseconds) : -1;
            int jitter = link != null ? Mathf.RoundToInt(link.JitterMilliseconds) : 0;
            int loss10 = link != null ? Mathf.RoundToInt(link.LossPercent * 10f) : 0;
            // A console disturbance (docs/adr/0023) is named on this line too, so nobody mistakes it for the real network.
            bool disturbed = bridge != null && bridge.JointDisturbance != null && bridge.JointDisturbance.IsActive;
            int key = (disturbed ? 100000 : 0) + state * 10000 + Mathf.Clamp(rtt, 0, 9999);
            key = unchecked(key * 31 + lag) * 31 + jitter;
            key = unchecked(key * 31 + loss10);
            if (key == _shownStatus)
            {
                return;
            }

            _shownStatus = key;
            switch (state)
            {
                case 0:
                case 1: statusLabel.SetText("NO ROBOT STATE  ·  RobotHost needs the joint-state stream (ADR 0018)"); break;
                case 2: statusLabel.SetText("ROBOT STATE STALE  ·  no frame for over a second"); break;
                case 3: statusLabel.SetText("robot state live  ·  syncing clocks…"); break;
                case 5: statusLabel.SetText("<color=#FF5050>SERVO BOARD NOT ANSWERING  ·  power-cycle the robot</color>"); break;
                default:
                    string lagText = lag >= 0 ? lag + " ms" : "–";
                    string line = $"live  ·  ping {rtt} ms  ·  lag {lagText}  ·  jitter {jitter} ms  ·  loss {loss10 / 10f:0.0}%";
                    statusLabel.SetText(disturbed ? line + "  ·  NETWORK DISTURBED" : line);
                    break;
            }
        }
    }
}
