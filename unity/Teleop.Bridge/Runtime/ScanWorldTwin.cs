using System.Collections.Generic;
using Teleop.RobotArm.World;
using UnityEngine;
using CoreQuat = System.Numerics.Quaternion;
using CoreVec = System.Numerics.Vector3;

// C# 9: block-scoped namespace only, like the rest of unity/.
namespace Teleop.Bridge
{
    /// <summary>
    /// The scanned table as a simulation (docs/adr/0041 decisions 1 and 2): while RobotHost runs the very file
    /// <see cref="ReconSceneBridge"/> draws, each of its parts stands where the world last heard puts it, written in
    /// <c>onBeforeRender</c> like the arm it is seen beside. Otherwise the scan stands as scanned. A part that is away from its
    /// scanned place gets <c>_PartMoved</c> = 1 on its own material: the shader then never cuts it, neither at the bench volume's
    /// edge nor in a control's box, where it is drawn faint. The rules are <see cref="ScanWorldPoses"/>'s; this is only the adapter.
    /// <para>The room (floor and backdrop) is never moved or hidden here. Nor are parts of a scan that is fading out.</para>
    /// </summary>
    public sealed class ScanWorldTwin : MonoBehaviour
    {
        private static readonly int PartMovedId = Shader.PropertyToID("_PartMoved");

        private ReconSceneBridge _scan;
        private OperatorBridgeBase _bridge;
        private int _swap;
        private bool _placed; // some part may stand elsewhere than scanned
        private bool[] _moved = new bool[0], _hidden = new bool[0];

        /// <summary>Whether the scan drawn is a simulation now, and whether its world frames still come.</summary>
        public ScanWorldMode Mode { get; private set; }

        /// <summary>What the app must show all the time; empty while the scan is no simulation.</summary>
        public string LabelText => Mode == ScanWorldMode.Running ? "SIMULATION" : Mode == ScanWorldMode.Stopped ? "SIMULATION STOPPED" : "";

        public bool Stopped => Mode == ScanWorldMode.Stopped;

        public void Bind(ReconSceneBridge scan, OperatorBridgeBase bridge)
        {
            _scan = scan;
            _bridge = bridge;
        }

        private void OnEnable() => Application.onBeforeRender += Pose;

        private void OnDisable() => Application.onBeforeRender -= Pose;

        private void Pose() => Step(_bridge != null ? _bridge.SideControls : null);

        /// <summary>One frame's work with what <paramref name="side"/> last heard (the editor preview calls it with its own; the app only through <see cref="Pose"/>).</summary>
        public void Step(OperatorSideControls side)
        {
            if (side == null || _scan == null || _scan.Scan == null) return;
            IReadOnlyList<ReconBuiltPart> parts = _scan.BuiltParts;
            if (_scan.SwapCount != _swap)
            {
                // New objects and new materials, all as scanned.
                _swap = _scan.SwapCount;
                side.ScanWorld.SetScan(_scan.Scan.Parts, _scan.ScanSha256);
                _moved = new bool[parts.Count];
                _hidden = new bool[parts.Count];
                _placed = false;
            }

            ScanWorldMode was = Mode;
            Mode = side.UpdateScanWorld();
            if (Mode != was) Debug.Log(Mode == ScanWorldMode.None ? "[world] the scan is no simulation now: as scanned" : $"[world] the scan is the simulation's world: {LabelText}");
            if (Mode == ScanWorldMode.None && !_placed) return;
            _placed = Mode != ScanWorldMode.None;
            for (int i = 0; i < parts.Count; i++)
            {
                ReconBuiltPart part = parts[i];
                if (part.Room || part.Object == null || part.FileIndex < 0) continue;
                ScanPartPlace place = side.ScanWorld[part.FileIndex];
                Transform t = part.Object.transform;
                t.localPosition = new CoreVec(place.X, place.Y, place.Z).ToUnity();
                t.localRotation = new CoreQuat(place.Qx, place.Qy, place.Qz, place.Qw).ToUnity();
                if (place.Hidden != _hidden[i])
                {
                    _hidden[i] = place.Hidden;
                    part.Object.SetActive(!place.Hidden);
                }

                if (place.Moved != _moved[i])
                {
                    _moved[i] = place.Moved;
                    float value = place.Moved ? 1f : 0f;
                    if (part.Material != null) part.Material.SetFloat(PartMovedId, value);
                    if (part.EdgeMaterial != null) part.EdgeMaterial.SetFloat(PartMovedId, value);
                }
            }
        }
    }
}
