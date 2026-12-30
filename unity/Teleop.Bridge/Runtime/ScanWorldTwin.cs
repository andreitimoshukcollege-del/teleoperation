using System.Collections.Generic;
using Teleop.RobotArm.Wire;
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
    /// <para><b>Added things</b> (section 11): a part with a file of its own hangs under the same root and follows its id as the
    /// scan's parts do. It is drawn once its file is there and RobotHost says it is, exchanged when another file for its id has come, and
    /// gone with the scan. <b>A corrected thing</b> pulses yellow as the change detector's parts do.</para>
    /// <para>The room (floor and backdrop) is never moved or hidden here. Nor are parts of a scan that is fading out.</para>
    /// </summary>
    public sealed class ScanWorldTwin : MonoBehaviour
    {
        private static readonly int PartMovedId = Shader.PropertyToID("_PartMoved");

        private static readonly int DissolveId = Shader.PropertyToID("_Dissolve"), DissolveSideId = Shader.PropertyToID("_DissolveSide");

        /// <summary>The share of its pixels the copy in the hand keeps: the shader's ReconFaint.</summary>
        public const float CopyShare = 0.3f;

        private static readonly int HighlightId = Shader.PropertyToID("_Highlight");

        /// <summary>An added thing as it is drawn.</summary>
        private sealed class Added
        {
            public ScanExtraShape Shape;
            public ReconBuiltPart Built;
            public bool Hidden, Pulsing;
        }

        private readonly Added[] _added = new Added[ExtraPartsCodec.MaxId - ExtraPartsCodec.MinId + 1];
        private GameObject _copy;
        private MeshFilter _copyMesh;
        private Material _copyMaterial;
        private int _copyOf; // the id of the part shown in the hand; 0 none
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
        public GameObject Copy => _copyOf > 0 ? _copy : null;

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
            DropAdded();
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
                DropAdded();
                side.ExtraShapes?.Clear();
            }

            ScanWorldMode was = Mode;
            Mode = side.UpdateScanWorld();
            _refusal = side.EditRefusal;
            if (Mode != was) Debug.Log(Mode == ScanWorldMode.None ? "[world] the scan is no simulation now: as scanned" : $"[world] the scan is the simulation's world: {LabelText}");
            StepAdded(side, was);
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

                _scan.SetPulsing(part.FileIndex, side.ScanWorld.PulsesSince(part.FileIndex, out _));
                if (place.Moved != _moved[i])
                {
                    _moved[i] = place.Moved;
                    float value = place.Moved ? 1f : 0f;
                    if (part.Material != null) part.Material.SetFloat(PartMovedId, value);
                    if (part.EdgeMaterial != null) part.EdgeMaterial.SetFloat(PartMovedId, value);
                }
            }
        }

        /// <summary>The added thing <paramref name="id"/> as it is drawn now, else null (for the editor preview's checks).</summary>
        public GameObject AddedObject(byte id) => _added[id - ExtraPartsCodec.MinId]?.Built.Object;

        private void StepAdded(OperatorSideControls side, ScanWorldMode was)
        {
            ScanExtraShapes shapes = side.ExtraShapes;
            if (shapes == null) return;
            if (Mode == ScanWorldMode.None)
            {
                if (was == ScanWorldMode.None) return;
                DropAdded();
                shapes.Clear(); // another world's ids may mean other things
                return;
            }

            for (int i = 0; i < _added.Length; i++)
            {
                byte id = (byte)(ExtraPartsCodec.MinId + i);
                ScanExtraShape shape = shapes[id];
                if (shape == null) continue;
                // A thing not drawn yet starts only with the very file RobotHost names: one from another world may still lie here.
                if (_added[i] == null && !(side.TryGetExtra(id, out ExtraPart told) && told.Key == shape.Key)) continue;
                if (_added[i] == null || _added[i].Shape != shape)
                {
                    if (!side.ScanWorld.SetExtra(id, shape.Part)) continue;
                    if (_copyOf == id) HideCopy(); // it shows the shape that goes
                    ReconSceneMeshes.Release(_added[i]?.Built);
                    _added[i] = new Added { Shape = shape, Built = ReconSceneMeshes.Build(shape.Prepared, _scan.PartsRoot, _scan.PartTemplate) };
                    SetBoth(_added[i].Built, PartMovedId, 1f); // it was never scanned here: nothing cuts it
                    side.UpdateScanWorld(); // its place, for this very picture
                }

                Added added = _added[i];
                ScanPartPlace place = side.ScanWorld.ExtraPlace(id);
                Transform t = added.Built.Object.transform;
                t.localPosition = new CoreVec(place.X, place.Y, place.Z).ToUnity();
                t.localRotation = new CoreQuat(place.Qx, place.Qy, place.Qz, place.Qw).ToUnity();
                if (place.Hidden != added.Hidden)
                {
                    added.Hidden = place.Hidden;
                    added.Built.Object.SetActive(!place.Hidden);
                }

                bool pulsing = side.ScanWorld.ExtraPulsesSince(id, out _);
                if (pulsing == added.Pulsing) continue;
                added.Pulsing = pulsing;
                SetBoth(added.Built, HighlightId, pulsing ? 1f : 0f);
            }
        }

        private static void SetBoth(ReconBuiltPart part, int property, float value)
        {
            if (part.Material != null) part.Material.SetFloat(property, value);
            if (part.EdgeMaterial != null) part.EdgeMaterial.SetFloat(property, value);
        }

        private void DropAdded()
        {
            for (int i = 0; i < _added.Length; i++)
            {
                if (_added[i] == null) continue;
                if (_copyOf == ExtraPartsCodec.MinId + i) HideCopy();
                ReconSceneMeshes.Release(_added[i].Built);
                _added[i] = null;
            }
        }

        /// <summary>The copy where the held thing would be put; hidden when none of the scan's is held.</summary>
        private void StepCopy(OperatorSideControls side, IReadOnlyList<ReconBuiltPart> parts)
        {
            int held = side.InScanWorld && side.PointerDragging ? side.EditDraggedId : 0;
            if (held == 0)
            {
                HideCopy();
                return;
            }

            if (held != _copyOf && !ShowCopy(held, parts)) return;
            ScanPartPlace place = side.ScanWorld.PlaceOf((byte)held, side.EditPreview);
            Transform t = _copy.transform;
            t.localPosition = new CoreVec(place.X, place.Y, place.Z).ToUnity();
            t.localRotation = new CoreQuat(place.Qx, place.Qy, place.Qz, place.Qw).ToUnity();
        }

        private bool ShowCopy(int id, IReadOnlyList<ReconBuiltPart> parts)
        {
            HideCopy();
            ReconBuiltPart added = id >= ExtraPartsCodec.MinId && id <= ExtraPartsCodec.MaxId ? _added[id - ExtraPartsCodec.MinId]?.Built : null;
            for (int i = 0; i < parts.Count; i++)
            {
                ReconBuiltPart part = added ?? parts[i];
                if ((added == null && part.FileIndex != id - 1) || part.Room || part.Object == null || part.Material == null) continue;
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
                _copyMaterial.SetFloat(HighlightId, 0f); // the thing pulses, not where it would go
                _copyOf = id;
                return true;
            }

            return false;
        }

        private void HideCopy()
        {
            if (_copyOf == 0) return;
            _copyOf = 0;
            if (_copy == null) return; // it hung under a scan that is gone
            _copy.SetActive(false);
            _copyMesh.sharedMesh = null;
            _copy.transform.SetParent(null, false);
        }
    }
}
