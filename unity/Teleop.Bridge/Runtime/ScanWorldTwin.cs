using System.Collections.Generic;
using Teleop.RobotArm.World;
using UnityEngine;
using UnityEngine.Rendering;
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
    /// <para><b>The copy in the hand</b> (decision 5): while a pointer drags a thing, its own mesh and picture stand a second time where
    /// it would be put, faint as a moved part is in a control's box. One object and one material for whichever part is held, its
    /// mesh shared, not copied. The thing itself moves only when the world's frames say so.</para>
    /// <para>The room (floor and backdrop) is never moved or hidden here. Nor are parts of a scan that is fading out.</para>
    /// </summary>
    public sealed class ScanWorldTwin : MonoBehaviour
    {
        private static readonly int PartMovedId = Shader.PropertyToID("_PartMoved");

        private static readonly int DissolveId = Shader.PropertyToID("_Dissolve"), DissolveSideId = Shader.PropertyToID("_DissolveSide");

        /// <summary>The share of its pixels the copy in the hand keeps: the shader's ReconFaint.</summary>
        public const float CopyShare = 0.3f;

        private GameObject _copy;
        private MeshFilter _copyMesh;
        private Material _copyMaterial;
        private int _copyOf = -1; // the part shown in the hand, its place in the file's table; -1 none
        private ReconSceneBridge _scan;
        private OperatorBridgeBase _bridge;
        private int _swap;
        private string _refusal = "";
        private bool _placed; // some part may stand elsewhere than scanned
        private bool[] _moved = new bool[0], _hidden = new bool[0];

        /// <summary>Whether the scan drawn is a simulation now, and whether its world frames still come.</summary>
        public ScanWorldMode Mode { get; private set; }

        /// <summary>What the app must show all the time, a refused move or RESET for a few seconds included; empty while the scan is no simulation.</summary>
        public string LabelText => ScanWorldPoses.LabelText(Mode, _refusal);

        public bool Stopped => Mode == ScanWorldMode.Stopped;

        /// <summary>The copy in the hand while one is held, else null.</summary>
        public GameObject Copy => _copyOf >= 0 ? _copy : null;

        public void Bind(ReconSceneBridge scan, OperatorBridgeBase bridge)
        {
            _scan = scan;
            _bridge = bridge;
        }

        private void OnEnable() => Application.onBeforeRender += Pose;

        private void OnDisable()
        {
            Application.onBeforeRender -= Pose;
            HideCopy();
        }

        private void OnDestroy()
        {
            if (_copy != null) ReconSceneMeshes.Free(_copy);
            if (_copyMaterial != null) ReconSceneMeshes.Free(_copyMaterial);
        }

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
                HideCopy(); // its mesh and picture went with the old scan
            }

            ScanWorldMode was = Mode;
            Mode = side.UpdateScanWorld();
            _refusal = side.EditRefusal;
            if (Mode != was) Debug.Log(Mode == ScanWorldMode.None ? "[world] the scan is no simulation now: as scanned" : $"[world] the scan is the simulation's world: {LabelText}");
            StepCopy(side, parts);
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

        /// <summary>The copy where the held thing would be put; hidden when none of the scan's is held.</summary>
        private void StepCopy(OperatorSideControls side, IReadOnlyList<ReconBuiltPart> parts)
        {
            int held = side.InScanWorld && side.PointerDragging ? side.EditDraggedId - 1 : -1;
            if (held < 0)
            {
                HideCopy();
                return;
            }

            if (held != _copyOf && !ShowCopy(held, parts)) return;
            ScanPartPlace place = side.ScanWorld.PlaceAt(held, side.EditPreview);
            Transform t = _copy.transform;
            t.localPosition = new CoreVec(place.X, place.Y, place.Z).ToUnity();
            t.localRotation = new CoreQuat(place.Qx, place.Qy, place.Qz, place.Qw).ToUnity();
        }

        private bool ShowCopy(int fileIndex, IReadOnlyList<ReconBuiltPart> parts)
        {
            HideCopy();
            for (int i = 0; i < parts.Count; i++)
            {
                ReconBuiltPart part = parts[i];
                if (part.FileIndex != fileIndex || part.Room || part.Object == null || part.Material == null) continue;
                if (_copy == null)
                {
                    _copy = new GameObject("in the hand");
                    _copyMesh = _copy.AddComponent<MeshFilter>();
                    var renderer = _copy.AddComponent<MeshRenderer>();
                    if (_copyMaterial == null) _copyMaterial = new Material(part.Material) { name = "recon in the hand" };
                    renderer.sharedMaterial = _copyMaterial;
                    renderer.shadowCastingMode = ShadowCastingMode.Off;
                    renderer.receiveShadows = false;
                }

                _copy.transform.SetParent(part.Object.transform.parent, false);
                _copyMesh.sharedMesh = part.Mesh;
                _copyMaterial.CopyPropertiesFromMaterial(part.Material);
                _copyMaterial.EnableKeyword("RECON_DISSOLVE");
                _copyMaterial.SetFloat(DissolveId, CopyShare);
                _copyMaterial.SetFloat(DissolveSideId, 0f);
                _copyMaterial.SetFloat(PartMovedId, 1f); // never cut at the bench volume's edge
                _copy.SetActive(true);
                _copyOf = fileIndex;
                return true;
            }

            return false;
        }

        private void HideCopy()
        {
            if (_copyOf < 0) return;
            _copyOf = -1;
            if (_copy == null) return; // it hung under a scan that is gone
            _copy.SetActive(false);
            _copyMesh.sharedMesh = null;
            _copy.transform.SetParent(null, false);
        }
    }
}
