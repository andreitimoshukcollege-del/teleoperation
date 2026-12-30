using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Security.Cryptography;
using Teleop.Bridge;
using Teleop.Core.Contracts;
using Teleop.Core.Time;
using Teleop.Core.Types;
using Teleop.RobotArm.Operator;
using Teleop.RobotArm.Types;
using Teleop.RobotArm.Wire;
using Teleop.RobotArm.World;
using UnityEditor;
using UnityEngine;
using Object = UnityEngine.Object;

// C# 9: block-scoped namespace only, like the rest of unity/.
namespace Teleop.XR.Editor
{
    // The film of a simulated copy beside the robot (docs/adr/0041 section 8): the copy's session is the film's, the robot's is a second
    // one on the same seconds. Both are played into the app's two links; who is drawn solid, who faint and what is said is the app's.
    public static partial class XrReconSceneSetup
    {
        [Serializable]
        private sealed class FilmRobot
        {
            public FilmArm[] arm;
            public FilmThings[] frames;
            public FilmDatagram[] received;
        }

        /// <summary>One host of a recorded run, as the app's link meets it: what it sent, each at the time it came, and its arm's readings as joint states.</summary>
        private sealed class FilmHost : ITransport
        {
            private readonly RobotArmProfile _profile;
            private readonly long _zero, _tps;
            private readonly FilmArm[] _arm;
            private readonly Queue<(byte[] Bytes, long At)> _out = new Queue<(byte[], long)>();
            private readonly byte[] _buffer = new byte[JointDatagram.MaxBytes];
            private readonly bool _statesCame;
            private long _echo, _echoAt = long.MinValue;
            private int _next;

            /// <param name="received">With joint states among them those are played; without, they are made from the arm's readings.</param>
            public FilmHost(RobotArmProfile profile, FilmArm[] arm, FilmDatagram[] received, long zero, long ticksPerSecond)
            {
                (_profile, _arm, _zero, _tps) = (profile, arm, zero, ticksPerSecond);
                _statesCame = received != null && received.Any(r => Convert.FromBase64String(r.data)[0] == JointStateCodec.Version);
            }

            public int MaxPayloadBytes => JointDatagram.MaxBytes;

            public void Put(ReadOnlySpan<byte> datagram, long at) => _out.Enqueue((datagram.ToArray(), at));

            /// <summary>The arm's readings up to now, each at its own time.</summary>
            public void Readings(long now)
            {
                for (; _next < _arm.Length && At(_next) <= now; _next++)
                {
                    long at = At(_next);
                    if (_statesCame || at < _echoAt || _echoAt == long.MinValue) continue; // RobotHost, too, sends nobody anything before it was asked
                    float[] q = _arm[_next].q;
                    JointSample[] joints = _profile.Joints.Select(j => new JointSample(j.MotorId, ValueOf(j, q), true)).ToArray();
                    if (!JointStateCodec.TryEncode((uint)(_next + 1), at, at, _echo, _echoAt, _tps, joints, _buffer, out int bytes)) throw new InvalidOperationException("the joints could not be encoded");
                    Put(_buffer.AsSpan(0, bytes), at);
                }
            }

            public bool Send(ReadOnlySpan<byte> payload, long sendTicks)
            {
                if (JointStateCodec.TryDecodeSubscribe(payload, out long sent, out _)) (_echo, _echoAt) = (sent, sendTicks);
                return true; // the run is over: nothing else it is told changes it
            }

            public bool TryReceive(long nowTicks, Span<byte> destination, out int byteCount, out long arrivalTicks)
            {
                (byteCount, arrivalTicks) = (0, nowTicks);
                if (_out.Count == 0) return false;
                (byte[] next, long at) = _out.Dequeue();
                next.CopyTo(destination);
                (byteCount, arrivalTicks) = (next.Length, at);
                return true;
            }

            public void Reset() => _out.Clear();

            private long At(int i) => _zero + (long)Math.Round(_arm[i].t * _tps);

            private static float ValueOf(in JointHardwareSpec joint, float[] q)
            {
                switch (joint.Role)
                {
                    case JointRole.BaseYaw: return q[0];
                    case JointRole.Proximal: return q[1];
                    case JointRole.Distal: return q[2];
                    case JointRole.Wrist: return joint.WristIndex == 0 ? q[3] : 0f;
                    case JointRole.GripperRotate: return q[4];
                    case JointRole.GripperMain: return q[5];
                    default: return 0f;
                }
            }
        }

        /// <summary>The app's two links and its rules for them, on the film's clock.</summary>
        private sealed class FilmBeside
        {
            private readonly JetRoverJointStateLink _robot;
            private readonly FilmHost _robotHost;
            private readonly FilmDatagram[] _robotSent;
            private readonly TwinArmsDriver _driver;
            private readonly ManualClock _clock;
            private readonly long _zero;
            private readonly Func<bool> _motionOn;
            private bool _on;
            private int _came;

            public FilmBeside(ReconSceneBridge recon, Transform armBase, byte[] scanSha, FilmDocument film, ManualClock clock, Func<bool> motionOn)
            {
                (_clock, _zero, _motionOn, _robotSent) = (clock, film.zero, motionOn, film.robot.received ?? new FilmDatagram[0]);
                _driver = Object.FindAnyObjectByType<TwinArmsDriver>(FindObjectsInactive.Include);
                if (_driver == null) throw new InvalidOperationException("the scene has no TwinArmsDriver");
                var fields = new SerializedObject(_driver);
                Solid = fields.FindProperty("predictedRig")?.objectReferenceValue as JetRoverArmRig;
                Faint = fields.FindProperty("measuredRig")?.objectReferenceValue as JetRoverArmRig;
                if (Solid == null || Faint == null || !_driver.ShowPredicted || !_driver.ShowMeasured) throw new InvalidOperationException("the scene does not show the predicted and the measured arm");
                _driver.ShowCommanded = false; // the operator's own target arm: a recorded run has no hand
                MakeFaint(Faint);

                RobotArmProfile profile = RobotArmProfile.JetRoverMeasuredDefault;
                long tps = clock.TicksPerSecond;
                byte[] own = Resources.Load<TextAsset>(XrJetRoverWorldSetup.SceneResource).bytes;
                using var sha = SHA256.Create();
                byte[] scene = sha.ComputeHash(own);
                JetRoverJointStateLink Link(FilmHost host) => new JetRoverJointStateLink(host, clock, profile, new ClockSyncConfig(32, 0.2f, 2 * tps, 3.0, 3),
                    new[] { new JointPredictorPresetData { Label = "hold-last", Predictor = "hold-last" } }, "hold-last", 200, 0.4f, new byte[0], null,
                    new WorldState(XrJetRoverWorldSetup.LoadScene(), scene));
                _robotHost = new FilmHost(profile, film.robot.arm, _robotSent, _zero, tps);
                CopyHost = new FilmHost(profile, film.arm, film.received, _zero, tps);
                _robot = Link(_robotHost);
                JetRoverJointStateLink copy = Link(CopyHost);
                Controls = new OperatorSideControls(copy.Side, clock, () => armBase, motionOn) { ExtraShapes = new ScanExtraShapes() };
                Controls.ScanWorld.SetScan(recon.Scan.Parts, scanSha); // the twin does this when a scan comes; this one is drawn already
                Rules = new JetRoverBeside(_robotHost, _robot, CopyHost, copy, Controls, tps);
                Switch(motionOn());
            }

            public FilmHost CopyHost { get; }
            public OperatorSideControls Controls { get; }
            public JetRoverBeside Rules { get; }
            public JetRoverArmRig Solid { get; }
            public JetRoverArmRig Faint { get; }

            private JetRoverMotionMode Mode => _on ? JetRoverMotionMode.On : JetRoverMotionMode.Off;

            /// <summary>One frame of the app's bridge, once the copy's datagrams up to now are put into <see cref="CopyHost"/>.</summary>
            public void Step()
            {
                long now = _clock.NowTicks;
                if (_motionOn() != _on) Switch(!_on);
                for (; _came < _robotSent.Length && Ticks(_robotSent[_came].t) <= now; _came++)
                    _robotHost.Put(Convert.FromBase64String(_robotSent[_came].data), Ticks(_robotSent[_came].t));
                _robotHost.Readings(now);
                CopyHost.Readings(now);
                _robot.Tick(now);
                Rules.Step(now, Mode);
            }

            /// <summary>The twins' turn, before a picture.</summary>
            public void Draw() => _driver.Step(_robot, Rules, false, _clock.NowTicks);

            public long Ticks(double second) => _zero + (long)Math.Round(second * _clock.TicksPerSecond);

            /// <summary>The stage, the joints of the arms that are drawn, and the outlines at real places.</summary>
            public void Tell(FilmLabels line, ScanWorldTwin twin)
            {
                line.stage = Rules.Stage.ToString();
                JetRoverJointStateLink solid = Rules.DrawCopy ? Rules.Copy : _robot;
                if (Solid.gameObject.activeInHierarchy && Rules.DrawCopy && solid.TryGetMeasured(out JetRoverJointPose of)) line.solid = Joints(of);
                if (Solid.gameObject.activeInHierarchy && !Rules.DrawCopy && solid.TryGetPredicted(_clock.NowTicks, out of)) line.solid = Joints(of);
                if (Faint.gameObject.activeInHierarchy && _robot.TryGetMeasured(out of)) line.faint = Joints(of);
                for (int id = 1; id < 256; id++)
                {
                    GameObject outline = twin.RealPlaceOf((byte)id);
                    if (outline != null && outline.activeInHierarchy) AddPlace(line.outlines, id, outline.GetComponent<Renderer>());
                }
            }

            private void Switch(bool on)
            {
                _on = on;
                _robot.SetMotionMode(Mode, _clock.NowTicks);
                Rules.SetMotionMode(Mode, _clock.NowTicks);
            }

            private static float[] Joints(in JetRoverJointPose p) => new[] { p.BaseYaw, p.Proximal, p.Distal, p.WristPitch, p.WristRoll, p.Gripper };
        }

        /// <summary>A drawn part's id and the middle of its box in the arm's base frame (ROS axes, metres), read off what is drawn.</summary>
        private static void AddPlace(List<float> to, int id, Renderer drawn)
        {
            Transform t = drawn.transform;
            System.Numerics.Vector3 at = (t.localPosition + t.localRotation * drawn.GetComponent<MeshFilter>().sharedMesh.bounds.center).ToCore();
            to.AddRange(new[] { id, at.X, at.Y, at.Z });
        }

        /// <summary>The robot's own table, from the same eye: its own scan, its things and its arm as its session has them, and none of the app's words.</summary>
        private static void PlayFilmOfRobot(FilmDocument film, string scan, string dir, int fps)
        {
            var own = new FilmDocument
            {
                from = film.from, to = film.to, arm = film.robot.arm, frames = film.robot.frames,
                corrections = new FilmCorrection[0], added = new FilmAdded[0], received = new FilmDatagram[0], motion = new FilmMotion[0],
            };
            Directory.CreateDirectory(dir);
            byte[] data = File.ReadAllBytes(scan);
            (ReconSceneBridge recon, Transform armBase) = OpenForFilm(data);
            PlayFilm(recon, armBase, data, own, dir, fps, true);
        }
    }
}
