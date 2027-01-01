using System;
using Teleop.Core.Contracts;
using Teleop.RobotArm.Operator;
using Teleop.RobotArm.Types;
using Teleop.RobotArm.Wire;
using Teleop.RobotArm.World;
using UnityEngine;
using CoreVec = System.Numerics.Vector3;

// C# 9: block-scoped namespace only, like the rest of unity/.
namespace Teleop.Bridge
{
    /// <summary>
    /// What any robot's operator bridge offers beside driving the arm (docs/adr/0034 decision 7): the world (NEW LAYOUT, the twin's
    /// objects, moves), pointing at objects to drag them (docs/adr/0031 amendment 5, Core's <see cref="PointerDrag"/>), and the
    /// RECORD button's scenario recording (docs/adr/0033). Plain C#, over Core's <see cref="JointPortSideChannels"/>: the FR3's and
    /// the JetRover's bridges each make one, and the scene's twin, buttons and pointer reach it through
    /// <see cref="OperatorBridgeBase.SideControls"/>, whichever robot it is.
    /// </summary>
    public sealed class OperatorSideControls
    {
        private readonly JointPortSideChannels _side;
        private readonly ITimeAuthority _clock;
        private readonly Func<Transform> _root;
        private readonly Func<bool> _motionOn;
        private readonly PointerDrag _pointer;
        private bool _hasPendingMove, _pendingMoveIsScans;
        private ObjectPose _pendingMove;
        private JointPortSideChannels _recordSide;
        private int _selectedScenario;
        private byte _selectedObject;

        /// <param name="root">The robot's base frame in the scene: the twin's root, where the world's poses are given.</param>
        /// <param name="motionOn">Whether the robot is on (the hands drive the arms): world edits and pointing wait for it to be off.</param>
        public OperatorSideControls(JointPortSideChannels side, ITimeAuthority clock, Func<Transform> root, Func<bool> motionOn)
        {
            _side = side ?? throw new ArgumentNullException(nameof(side));
            _clock = clock ?? throw new ArgumentNullException(nameof(clock));
            _root = root ?? throw new ArgumentNullException(nameof(root));
            _motionOn = motionOn ?? throw new ArgumentNullException(nameof(motionOn));
            _pointer = side.World != null ? new PointerDrag(side.World.Scene) : null;
        }

        /// <summary>Another way of dragging objects, the FR3's EDIT OBJECTS curl: while it is on, pointing drags nothing, and the twin shows its ghost.</summary>
        public Func<bool> OtherDragOn { get; set; } = () => false;
        public Func<(bool Dragging, byte Id, RigidTransform Preview)> OtherDrag { get; set; } = () => (false, 0, RigidTransform.Identity);

        // --- beside the robot (docs/adr/0041 section 8) ---------------------------------------------------------------------

        /// <summary>Whose RECORD it is: the robot's link while the world is its simulated copy's; else the same link as the world.</summary>
        public JointPortSideChannels RecordSide { get => _recordSide ?? _side; set => _recordSide = value; }

        /// <summary>What to say in place of SIMULATION (<see cref="BesideRobot.Text"/>); null: nothing.</summary>
        public string BesideText { get; set; }

        /// <summary>Whether <see cref="BesideText"/> is red, as SIMULATION STOPPED is: the simulation was lost, or the real arm stands elsewhere.</summary>
        public bool BesideLost { get; set; }

        /// <summary>The simulation is the copy beside the robot, and both are commanded.</summary>
        public bool BesideTogether { get; set; }

        /// <summary>The copy isn't drawn beside the robot now: the scan's things stay as they were last drawn, and nothing is moved by hand.</summary>
        public bool ThingsStill { get; set; }

        /// <summary>Things that are really far from where the simulation has them, each at its real pose in the arm's base frame, for <see cref="ScanRealPlaces"/>.</summary>
        public ReadOnlySpan<ObjectPose> RealPlaces => new ReadOnlySpan<ObjectPose>(_realPlaces, 0, _realPlaceCount);

        private ObjectPose[] _realPlaces; // made with the first one
        private int _realPlaceCount;

        /// <summary>Takes every outline away; whoever knows the marks calls it and adds those of this moment.</summary>
        public void ClearRealPlaces() => _realPlaceCount = 0;

        /// <summary>One mark: the thing <paramref name="id"/> is really at <paramref name="real"/>, in the frame of the world's poses.</summary>
        public void AddRealPlace(byte id, in RigidTransform real)
        {
            if (_realPlaces == null) _realPlaces = new ObjectPose[LastLookCodec.MaxThings];
            if (_realPlaceCount < _realPlaces.Length) _realPlaces[_realPlaceCount++] = ObjectPose.Of(id, 0, real);
        }

        /// <summary>The same for a pose as <see cref="LastLookNotice"/> has it.</summary>
        public void AddRealPlace(byte id, in Teleop.Core.Types.Pose real) => AddRealPlace(id, new RigidTransform(
            real.Position.X, real.Position.Y, real.Position.Z, real.Rotation.W, real.Rotation.X, real.Rotation.Y, real.Rotation.Z));

        // --- the world ------------------------------------------------------------------------------------------------

        public WorldState World => _side.World;
        public bool HasWorld => _side.World != null;
        public bool WorldSceneMismatch => _side.World != null && _side.World.SceneMismatch;
        private bool WorldRunning => _side.World != null && _side.World.HasStatus && _side.World.Status.Running && !_side.World.SceneMismatch;

        /// <summary>Whether NEW LAYOUT can be asked for now: a world is running, motion is off, and no edit is waiting.</summary>
        public bool CanRequestNewLayout => WorldRunning && !_motionOn() && !_side.WorldEditPending;

        public bool RequestNewLayout()
        {
            if (!CanRequestNewLayout) return false;
            bool sent = _side.RequestWorldEdit(WorldEditOp.NewLayout, default, _clock.NowTicks);
            if (sent) Debug.Log("[world] NEW LAYOUT requested");
            return sent;
        }

        /// <summary>A move to ask RobotHost for, once nothing else waits (the link re-sends it until echoed).</summary>
        public void QueueMove(in ObjectPose pose)
        {
            _pendingMove = pose;
            _hasPendingMove = true;
            _pendingMoveIsScans = InScanWorld;
        }

        public bool EditPending => _hasPendingMove || _side.WorldEditPending;

        /// <summary>RobotHost's answer to the last edit, in words; empty before any.</summary>
        public string LastEditOutcome
        {
            get
            {
                WorldState w = _side.World;
                if (w == null || !w.HasStatus || w.Status.EditSequence == 0) return "";
                switch (w.Status.EditOutcome)
                {
                    case 0: return "done";
                    case 1: return "refused: an arm is in the way";
                    case 2: return "refused: another object is there";
                    case 3: return "refused: off the table";
                    case 5: return "refused: that one is fixed";
                    case 6: return "refused: an arm is touching it";
                    case 7: return "refused: the robot is on";
                    case 9: return "no answer from the world";
                    default: return "refused";
                }
            }
        }

        /// <summary>Whether an object is being dragged (by a pointer, or the other way), and where it would go: the twin's ghost.</summary>
        public bool EditDragging => PointerDragging || OtherDrag().Dragging;
        public byte EditDraggedId => PointerDragging ? Pointer.DraggedId : OtherDrag().Id;
        public RigidTransform EditPreview => PointerDragging ? Pointer.Preview : OtherDrag().Preview;

        // --- the scan as the world (docs/adr/0041) --------------------------------------------------------------------------

        private uint _resetSequence;

        /// <summary>Which part of the drawn scan stands where while RobotHost runs that scan; <see cref="ScanWorldTwin"/> keeps it up to date.</summary>
        public ScanWorldPoses ScanWorld { get; } = new ScanWorldPoses();

        /// <summary>The shapes of the things the live scan has added; the link that fetches them sets it, null without one.</summary>
        public ScanExtraShapes ExtraShapes { get; set; }

        /// <summary>What RobotHost last said about the extra part <paramref name="id"/> (<see cref="ExtraPartsCodec"/>).</summary>
        public bool TryGetExtra(byte id, out ExtraPart part)
        {
            part = default;
            return _side.World != null && _side.World.TryGetExtra(id, out part);
        }

        /// <summary>The simulation runs the scan this headset draws (running or stopped).</summary>
        public bool InScanWorld => ScanWorld.Active;

        private readonly EditRefusalNotice _refusal = new EditRefusalNotice();

        /// <summary>Why the simulation did not do the last move or RESET, for the SIMULATION label; empty when there is nothing to say.</summary>
        public string EditRefusal => _refusal.Text;

        /// <summary>What the live scan last said of the real table: the label's words and which things are grey (docs/adr/0041 section 12).</summary>
        public LastLookNotice LastLook => _side.LastLook;

        /// <summary>Each frame before rendering: the scan's parts where the world last heard puts them.</summary>
        public ScanWorldMode UpdateScanWorld()
        {
            bool was = InScanWorld;
            byte held = was && PointerDragging ? EditDraggedId : (byte)0;
            ScanWorldMode mode = ScanWorld.Update(_side.World, _clock.NowTicks, _clock.TicksPerSecond, held, _side.ResetPending);
            if (InScanWorld && !was) _pointer?.Reset(); // whatever the bench's pointer held is gone
            if (!InScanWorld && _pendingMoveIsScans) _hasPendingMove = _pendingMoveIsScans = false; // its id means another thing now
            _side.LastLook.Update(_clock.NowTicks, _clock.TicksPerSecond);
            WorldStatus status = InScanWorld ? _side.World.Status : default;
            _refusal.Update(InScanWorld, _side.WorldEditOperation, _side.WorldEditSequence, status.EditSequence, status.EditOutcome,
                status.EditsAllowed, _side.WorldEditTimedOut, _clock.NowTicks, _clock.TicksPerSecond);
            return mode;
        }

        /// <summary>Whether the robot is on: the hands drive the arm.</summary>
        public bool MotionOn => _motionOn();

        /// <summary>The arm whose reach the simulated scan's things are judged by (<see cref="ScanReach"/>); null: no marks.</summary>
        public RobotArmProfile? ReachProfile { get; set; }

        /// <summary>Whether RESET can be asked for now: the scan is the running world and no edit is waiting. The robot may be on.</summary>
        public bool CanRequestReset => InScanWorld && !ThingsStill && _side.World.Status.Running && !_side.WorldEditPending;

        /// <summary>Asks for the real table as it is best known: every thing where the scan, or a later correction, has it. RobotHost may refuse (<see cref="ResetOutcome"/>).</summary>
        public bool RequestReset()
        {
            if (!CanRequestReset || !_side.RequestWorldEdit(WorldEditOp.ResetLayout, default, _clock.NowTicks)) return false;
            _resetSequence = _side.WorldEditSequence;
            Debug.Log("[world] RESET requested");
            return true;
        }

        /// <summary>What became of the last RESET, in words; empty before any, or once another edit has followed it.</summary>
        public string ResetOutcome
        {
            get
            {
                if (_resetSequence == 0 || _resetSequence != _side.WorldEditSequence) return "";
                if (_side.WorldEditPending) return "asking...";
                if (_side.WorldEditTimedOut == _resetSequence) return "no answer from RobotHost";
                return _side.World.Status.EditSequence == _resetSequence ? LastEditOutcome : "";
            }
        }

        // --- pointing --------------------------------------------------------------------------------------------------

        /// <summary>What the rays act on: the scan's things while the scan is the world (docs/adr/0041 decision 5), else the bench's objects.</summary>
        private PointerDrag Pointer => InScanWorld ? ScanWorld.Drag : _pointer;

        /// <summary>
        /// Whether a pointing ray may drag objects now: a running world with this headset's scene file, or the drawn scan as the
        /// world with its frames coming, and the robot off.
        /// </summary>
        public bool CanPointerDrag => Pointer != null && !ThingsStill && !_motionOn() && !OtherDragOn() &&
            (InScanWorld ? ScanWorld.Mode == ScanWorldMode.Running && _side.World.Status.Running : WorldRunning);

        public bool PointerDragging => Pointer != null && Pointer.IsDragging;

        /// <summary>How far along a world-space ray the first object it hits is (m); negative when none, or pointing cannot drag now.</summary>
        public float PointerHit(Vector3 origin, Vector3 direction)
        {
            if (!CanPointerDrag) return -1f;
            RootRay(origin, direction, out CoreVec o, out CoreVec d);
            return Pointer.Hit(o.X, o.Y, o.Z, d.X, d.Y, d.Z, _side.World, out double distance) >= 0 ? (float)distance : -1f;
        }

        /// <summary>One hand's ray this frame and whether it pinches; letting go of a dragged object asks RobotHost to put it there.</summary>
        public void UpdatePointer(int hand, bool tracked, bool pinched, Vector3 origin, Vector3 direction)
        {
            PointerDrag pointer = Pointer;
            if (pointer == null) return;
            bool can = CanPointerDrag;
            RootRay(origin, direction, out CoreVec o, out CoreVec d);
            bool was = pointer.IsDragging;
            pointer.Update(hand, tracked && can, pinched && can, o.X, o.Y, o.Z, d.X, d.Y, d.Z, _side.World);
            if (!was && pointer.IsDragging)
            {
                Debug.Log($"[world] pointer grabbed object {pointer.DraggedId}");
                if (!InScanWorld) _selectedObject = pointer.DraggedId; // SIZE - and SIZE + are the bench's: a scanned thing has no other size
            }

            if (pointer.TryTakeRequest(out ObjectPose move)) QueueMove(move);
        }

        // --- resizing (docs/adr/0034 amendment 6) -------------------------------------------------------------------------


        /// <summary>The object SIZE − and SIZE + act on: the last one a pointer (or EDIT OBJECTS) grabbed; 0 before any.</summary>
        public byte SelectedObject => _selectedObject;

        public string SelectedObjectName
        {
            get
            {
                if (_selectedObject == 0 || _side.World == null) return "";
                int i = _side.World.Scene.IndexOf(_selectedObject);
                return i >= 0 ? _side.World.Scene.Objects[i].Name : "";
            }
        }

        /// <summary>The selected object's size factor on the scene file's size, as RobotHost last reported it.</summary>
        public float SelectedScale => _selectedObject != 0 && _side.World != null ? _side.World.Scale(_selectedObject) : 1f;

        /// <summary>Whether the selected object is as large (<paramref name="up"/>) or as small as it may be.</summary>
        public bool SelectedAtLimit(bool up) =>
            up ? WorldScene.StepOf(SelectedScale) >= WorldScene.MaxResizeStep : WorldScene.StepOf(SelectedScale) <= WorldScene.MinResizeStep;

        /// <summary>Whether a resize can be asked for now: a running world (never a scan's), motion off, an object chosen, no edit waiting.</summary>
        public bool CanResize => !InScanWorld && WorldRunning && !_motionOn() && !EditPending && _selectedObject != 0;

        /// <summary>Asks RobotHost to grow (<paramref name="step"/> &gt; 0) or shrink the selected object by one of <see cref="WorldScene"/>'s resize steps.</summary>
        public bool RequestResize(int step)
        {
            if (!CanResize || step == 0) return false;
            int at = WorldScene.StepOf(SelectedScale), to = Math.Max(WorldScene.MinResizeStep, Math.Min(WorldScene.MaxResizeStep, at + Math.Sign(step)));
            if (to == at) return false;
            float next = (float)WorldScene.ScaleOfStep(to);
            bool sent = _side.RequestWorldEdit(WorldEditOp.Resize, new ObjectPose(_selectedObject, 0, next, 0, 0, 1, 0, 0, 0), _clock.NowTicks);
            if (sent) Debug.Log($"[world] resize {SelectedObjectName} to {next:0.##}x requested");
            return sent;
        }

        /// <summary>Each frame, after the link's tick: sends a queued move once nothing else waits.</summary>
        public void Update(long now)
        {
            var (otherDragging, otherId, _) = OtherDrag();
            if (otherDragging && otherId != 0) _selectedObject = otherId;
            if (_hasPendingMove && !_side.WorldEditPending && _side.RequestWorldEdit(WorldEditOp.Move, _pendingMove, now))
            {
                _hasPendingMove = false;
                Debug.Log($"[world] move {_pendingMove.Id} to ({_pendingMove.X:0.000}, {_pendingMove.Y:0.000}) requested");
            }
        }

        private void RootRay(Vector3 origin, Vector3 direction, out CoreVec o, out CoreVec d)
        {
            Transform root = _root();
            if (root == null)
            {
                o = origin.ToCore();
                d = CoreVec.Normalize(direction.ToCore());
                return;
            }

            o = root.InverseTransformPoint(origin).ToCore();
            CoreVec far = root.InverseTransformPoint(origin + direction).ToCore();
            d = CoreVec.Normalize(far - o);
        }

        // --- scenario recording ----------------------------------------------------------------------------------------

        public RecordingState Recording => RecordSide.Recording;

        /// <summary>Whether RobotHost records scenarios (it has answered with a status).</summary>
        public bool RecordingAvailable => RecordSide.Recording.HasStatus && RecordSide.Recording.Status.State != RecordState.Unavailable;

        public bool IsRecording => RecordingAvailable && RecordSide.Recording.Status.State == RecordState.Recording;
        public bool RecordPending => RecordSide.RecordRequestPending;
        public int ScenarioCount => RecordSide.Recording.Count;

        public int SelectedScenario
        {
            get
            {
                int n = RecordSide.Recording.Count;
                return n == 0 ? 0 : Math.Max(0, Math.Min(n - 1, _selectedScenario));
            }
        }

        public string SelectedScenarioName => RecordSide.Recording.Name(SelectedScenario);
        public string TakeScenarioName => RecordSide.Recording.Name(RecordSide.Recording.Status.Scenario);
        public int TakeNumber => RecordSide.Recording.Status.Take;
        public int TakeSeconds => (int)(RecordSide.Recording.Status.ElapsedMs / 1000);
        public int RecordingFreeGigabytes => RecordSide.Recording.Status.FreeGigabytes;

        public void StepScenario(int step)
        {
            int n = RecordSide.Recording.Count;
            if (n == 0 || IsRecording) return;
            _selectedScenario = ((SelectedScenario + step) % n + n) % n;
        }

        public bool ToggleRecording()
        {
            if (!RecordingAvailable || RecordPending) return false;
            bool stop = IsRecording;
            bool sent = RecordSide.RequestRecord(stop ? RecordOp.Stop : RecordOp.Start, SelectedScenario, _clock.NowTicks);
            if (sent) Debug.Log(stop ? "[record] STOP asked" : $"[record] RECORD '{SelectedScenarioName}' asked");
            return sent;
        }

        public bool DiscardLastTake()
        {
            if (!RecordingAvailable || RecordPending || IsRecording) return false;
            bool sent = RecordSide.RequestRecord(RecordOp.DiscardLast, SelectedScenario, _clock.NowTicks);
            if (sent) Debug.Log("[record] DISCARD LAST asked");
            return sent;
        }

        public string LastRecordOutcome
        {
            get
            {
                if (!RecordSide.Recording.HasStatus || RecordSide.Recording.Status.Sequence == 0) return "";
                switch (RecordSide.Recording.Status.Outcome)
                {
                    case RecordOutcome.Started: return "recording";
                    case RecordOutcome.Saved: return "take saved";
                    case RecordOutcome.Discarded: return "last take set aside";
                    case RecordOutcome.Busy: return "busy: try again";
                    case RecordOutcome.UnknownScenario: return "the list changed: pick again";
                    case RecordOutcome.LowDisk: return "the disk is nearly full";
                    case RecordOutcome.Failed: return "could not record: see RobotHost's log";
                    case RecordOutcome.NothingToDiscard: return "no take to set aside";
                    case RecordOutcome.StoppedByItself: return "the take stopped by itself";
                    default: return "";
                }
            }
        }
    }
}
