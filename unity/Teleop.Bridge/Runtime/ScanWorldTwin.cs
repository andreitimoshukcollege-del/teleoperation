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
    /// <para><b>A thing taken off the real table</b> is out of the simulation at once and stays drawn at its last place for
    /// <see cref="ScanTakenUp.ShownSeconds"/>, as faint as the copy in the hand; the panel writes the word at it. Before the start,
    /// <see cref="ScanReachMarks"/> stand over the things the arm can reach.</para>
    /// <para><b>A thing whose real place isn't known now</b> (section 12) is drawn grey under dark stripes, but solid
    /// (<c>_PartGrey</c>): the live scan sees neither it nor its place. A thing in the hand, taken up or pulsing looks as it does without.</para>
    /// <para>The room (floor and backdrop) is never moved or hidden here. Nor are parts of a scan that is fading out.</para>
    /// </summary>
    public sealed class ScanWorldTwin : MonoBehaviour
    {
        private static readonly int PartMovedId = Shader.PropertyToID("_PartMoved");

        private static readonly int PartGreyId = Shader.PropertyToID("_PartGrey");

        private static readonly int DissolveId = Shader.PropertyToID("_Dissolve"), DissolveSideId = Shader.PropertyToID("_DissolveSide");

        /// <summary>The share of its pixels the copy in the hand keeps: the shader's ReconFaint.</summary>
        public const float CopyShare = 0.3f;

        private static readonly int HighlightId = Shader.PropertyToID("_Highlight");

        /// <summary>An added thing as it is drawn.</summary>
        private sealed class Added
        {
            public ScanExtraShape Shape;
            public ReconBuiltPart Built;
            public bool Hidden, Pulsing, Faint, Grey;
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
        private string _besideText;
        private bool _besideLost, _besideTogether, _still;
        private ScanRealPlaces _real; // made with the first outline

        /// <summary>Whether <see cref="LabelText"/> is what is to be said about the simulated copy beside the robot: longer words than the others.</summary>
        public bool SaysBeside => _besideText != null && (_still || _refusal.Length == 0);

        /// <summary>The outline of a thing at its real place, else null (for the editor preview's checks).</summary>
        public GameObject RealPlaceOf(byte id) => _real?.ObjectOf(id);

        private bool _placed; // some part may stand elsewhere than scanned
        private bool[] _moved = new bool[0], _hidden = new bool[0], _faint = new bool[0], _grey = new bool[0];
        private readonly Vector3[] _faintAt = new Vector3[MostFaintNamed];
        private readonly Vector3[] _maybeNewAt = new Vector3[MostMaybeNewNamed];
        private readonly ScanReachMarks _reach = new ScanReachMarks();

        /// <summary>Whether the scan drawn is a simulation now, and whether its world frames still come.</summary>
        public ScanWorldMode Mode { get; private set; }

        /// <summary>What the app must show all the time, a refused move or RESET for a few seconds included; empty while the scan is no simulation.</summary>
        public string LabelText => SaysBeside ? _besideText :
            Mode == ScanWorldMode.Running && _refusal.Length == 0 && _reach.Text.Length > 0 ? _reach.Text : ScanWorldPoses.LabelText(Mode, _refusal, _besideTogether);

        /// <summary>The marks over the things in reach while any is shown, else null.</summary>
        public GameObject ReachMarks => _reach.Shown;

        /// <summary>The word at a faint thing (the panel does not know Teleop.RobotArm).</summary>
        public const string FaintWord = ScanTakenUp.Word;

        /// <summary>At most this many faint things get their word at the same time; the rest are only faint.</summary>
        public const int MostFaintNamed = 4;

        /// <summary>The faint things that get the word now, and <see cref="FaintAt"/> the middle of the top of each, in the scene.</summary>
        public int FaintCount { get; private set; }

        public Vector3 FaintAt(int i) => _faintAt[i];

        /// <summary>The word at a new thing that is only outlined, because it may be a known one that is missing.</summary>
        public const string MaybeNewWord = ScanWorldPoses.MaybeNewWord;

        /// <summary>At most this many of them get their word at the same time; RobotHost names no more.</summary>
        public const int MostMaybeNewNamed = ScanWorldPoses.MostMaybeNew;

        /// <summary>The outlined things drawn now, and <see cref="MaybeNewAt"/> the middle of the top of each, in the scene.</summary>
        public int MaybeNewCount { get; private set; }

        public Vector3 MaybeNewAt(int i) => _maybeNewAt[i];

        public bool Stopped => Mode == ScanWorldMode.Stopped || (_besideLost && SaysBeside);

        /// <summary>How old the last look at the real table is, or that the live scan stopped; empty without a live scan and while the scan is no simulation.</summary>
        public string LastLookText { get; private set; } = "";

        /// <summary>That label's colour: 0 white, 1 amber, 2 red (<see cref="LastLookColour"/>; the panel does not know Teleop.RobotArm).</summary>
        public int LastLookColourIndex { get; private set; }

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
            _reach.Forget();
            _real?.Free();
            if (_copy != null) ReconSceneMeshes.Free(_copy);
            if (_copyMaterial != null) ReconSceneMeshes.Free(_copyMaterial);
        }

        private void Pose() => Step(_bridge != null ? _bridge.SideControls : null);

        /// <summary>One frame's work with what <paramref name="side"/> last heard (the editor preview calls it with its own; the app only through <see cref="Pose"/>).</summary>
        public void Step(OperatorSideControls side)
        {
            FaintCount = MaybeNewCount = 0;
            (_besideText, _besideLost, _besideTogether) = side != null ? (side.BesideText, side.BesideLost, side.BesideTogether) : (null, false, false);
            if (side == null || _scan == null || _scan.Scan == null) return;
            IReadOnlyList<ReconBuiltPart> parts = _scan.BuiltParts;
            if (_scan.SwapCount != _swap)
            {
                // New objects and new materials, all as scanned.
                _swap = _scan.SwapCount;
                side.ScanWorld.SetScan(_scan.Scan.Parts, _scan.ScanSha256);
                _moved = new bool[parts.Count];
                _hidden = new bool[parts.Count];
                _faint = new bool[parts.Count];
                _grey = new bool[parts.Count];
                _reach.Forget();
                _placed = false;
                HideCopy(); // its mesh and picture went with the old scan
                _real?.Hide();
                DropAdded();
                side.ExtraShapes?.Clear();
            }

            ScanWorldMode was = Mode;
            Mode = side.UpdateScanWorld();
            _refusal = side.EditRefusal;
            LastLookText = Mode == ScanWorldMode.None ? "" : side.LastLook.Text;
            LastLookColourIndex = (int)side.LastLook.Colour;
            if (Mode != was) Debug.Log(Mode == ScanWorldMode.None ? "[world] the scan is no simulation now: as scanned" : $"[world] the scan is the simulation's world: {LabelText}");
            if (side.ThingsStill)
            {
                // The copy isn't beside the robot: every thing stays as it was last drawn, none glows on, and no outline stands beside it.
                _reach.Step(side, _scan); // these go with the arm's power, not with the copy
                if (_still) return;
                _still = true;
                HideCopy();
                _real?.Hide();
                for (int i = 0; i < parts.Count; i++) if (parts[i].FileIndex >= 0) _scan.SetPulsing(parts[i].FileIndex, false);
                return;
            }

            _still = false;
            StepAdded(side, was);
            StepCopy(side, parts);
            if (_real == null && side.RealPlaces.Length > 0) _real = new ScanRealPlaces();
            _real?.Step(side, this, parts);
            _reach.Step(side, _scan);
            if (Mode == ScanWorldMode.None && !_placed) return;
            _placed = Mode != ScanWorldMode.None;
            for (int i = 0; i < parts.Count; i++)
            {
                ReconBuiltPart part = parts[i];
                if (part.Room || part.Object == null || part.FileIndex < 0) continue;
                ScanPartPlace place = side.ScanWorld[part.FileIndex];
                bool faint = place.Hidden && side.ScanWorld.TakenUp(part.FileIndex, out place), hidden = place.Hidden;
                Transform t = part.Object.transform;
                t.localPosition = new CoreVec(place.X, place.Y, place.Z).ToUnity();
                t.localRotation = new CoreQuat(place.Qx, place.Qy, place.Qz, place.Qw).ToUnity();
                if (hidden != _hidden[i])
                {
                    _hidden[i] = hidden;
                    part.Object.SetActive(!hidden);
                }

                if (faint || _faint[i]) SetFaint(part, faint);
                _faint[i] = faint;
                bool pulsing = side.ScanWorld.PulsesSince(part.FileIndex, out _) && !faint;
                _scan.SetPulsing(part.FileIndex, pulsing);
                bool grey = !pulsing && !faint && IsGrey(side, (byte)(part.FileIndex + 1));
                if (grey != _grey[i])
                {
                    _grey[i] = grey;
                    SetBoth(part, PartGreyId, grey ? 1f : 0f);
                }

                bool moved = place.Moved || faint; // a faint one is cut nowhere either
                if (moved != _moved[i])
                {
                    _moved[i] = moved;
                    SetBoth(part, PartMovedId, moved ? 1f : 0f);
                }
            }
        }

        /// <summary>Whether the thing's real place isn't known now; never of the one in the hand.</summary>
        private bool IsGrey(OperatorSideControls side, byte id) =>
            Mode != ScanWorldMode.None && side.LastLook.IsGrey(id) && !(side.InScanWorld && side.PointerDragging && side.EditDraggedId == id);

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
                // An outline stays when the solid shape is here before the thing's first frame: the shape is taken then.
                bool other = _added[i] == null || _added[i].Shape != shape, taken = other && side.ScanWorld.SetExtra(id, shape.Part, shape.Key);
                if (_added[i] == null && !taken) continue;
                if (taken)
                {
                    if (_copyOf == id) HideCopy(); // it shows the shape that goes
                    ReconSceneMeshes.Release(_added[i]?.Built);
                    _added[i] = new Added { Shape = shape, Built = ReconSceneMeshes.Build(shape.Prepared, _scan.PartsRoot, _scan.PartTemplate) };
                    SetBoth(_added[i].Built, PartMovedId, 1f); // it was never scanned here: nothing cuts it
                    side.UpdateScanWorld(); // its place, for this very picture
                }

                Added added = _added[i];
                ScanPartPlace place = side.ScanWorld.ExtraPlace(id);
                bool faint = place.Hidden && side.ScanWorld.ExtraTakenUp(id, out place), hidden = place.Hidden;
                Transform t = added.Built.Object.transform;
                t.localPosition = new CoreVec(place.X, place.Y, place.Z).ToUnity();
                t.localRotation = new CoreQuat(place.Qx, place.Qy, place.Qz, place.Qw).ToUnity();
                if (hidden != added.Hidden)
                {
                    added.Hidden = hidden;
                    added.Built.Object.SetActive(!hidden);
                }

                if (faint || added.Faint) SetFaint(added.Built, faint);
                added.Faint = faint;
                bool pulsing = side.ScanWorld.ExtraPulsesSince(id, out _) && !faint;
                bool grey = !pulsing && !faint && IsGrey(side, id);
                if (grey != added.Grey)
                {
                    added.Grey = grey;
                    SetBoth(added.Built, PartGreyId, grey ? 1f : 0f);
                }

                if (pulsing != added.Pulsing)
                {
                    added.Pulsing = pulsing;
                    SetBoth(added.Built, HighlightId, pulsing ? 1f : 0f);
                }

                if (!side.ScanWorld.MaybeNew(id) || MaybeNewCount == MostMaybeNewNamed || !added.Built.Object.activeInHierarchy) continue;
                Bounds box = added.Built.Object.GetComponent<Renderer>().bounds;
                _maybeNewAt[MaybeNewCount++] = new Vector3(box.center.x, box.max.y, box.center.z);
            }
        }

        /// <summary>
        /// A thing no longer on the real table keeps the copy's share of its pixels, and its top is noted for the word. Said each
        /// frame while it lasts: the scan's crossfade uses the same switch and may end meanwhile.
        /// </summary>
        private void SetFaint(ReconBuiltPart part, bool faint)
        {
            SetKeyword(part.Material, faint);
            SetKeyword(part.EdgeMaterial, faint);
            SetBoth(part, DissolveId, faint ? CopyShare : 1f);
            SetBoth(part, DissolveSideId, 0f);
            if (!faint || FaintCount == MostFaintNamed || !part.Object.activeInHierarchy) return; // no word where the scan is hidden
            Bounds box = part.Object.GetComponent<Renderer>().bounds;
            _faintAt[FaintCount++] = new Vector3(box.center.x, box.max.y, box.center.z);
        }

        private static void SetKeyword(Material material, bool faint)
        {
            if (material == null) return;
            if (faint) material.EnableKeyword("RECON_DISSOLVE");
            else material.DisableKeyword("RECON_DISSOLVE");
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

        /// <summary>The thing <paramref name="id"/> as it is drawn, the scan's or an added one; null when there is none.</summary>
        internal ReconBuiltPart Drawn(int id, IReadOnlyList<ReconBuiltPart> parts)
        {
            if (id >= ExtraPartsCodec.MinId && id <= ExtraPartsCodec.MaxId) return _added[id - ExtraPartsCodec.MinId]?.Built;
            for (int i = 0; i < parts.Count; i++)
            {
                if (parts[i].FileIndex == id - 1 && !parts[i].Room && parts[i].Object != null) return parts[i];
            }

            return null;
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
                _copyMaterial.SetFloat(PartGreyId, 0f);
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
