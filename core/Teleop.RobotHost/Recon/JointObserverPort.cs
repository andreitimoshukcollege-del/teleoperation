using System;
using System.Net;
using System.Net.Sockets;
using Teleop.Core.Types;
using Teleop.RobotArm.Wire;

namespace Teleop.RobotHost.Recon
{
    /// <summary>
    /// The observer's own UDP socket (docs/recon-scan-delivery.md section 5). Its own port because the joint port's socket replies to
    /// the sender of its newest datagram: a second client there would take the stream from the headset. Polled from RobotHost's loop,
    /// non-blocking; it never touches the joint port, the subscriber or automatic sessions.
    /// </summary>
    public sealed class JointObserverPort : IDisposable
    {
        private readonly Socket _socket;
        private readonly JointObserverSlot _slot;
        private readonly Action<string> _log;
        private readonly byte[] _receive = new byte[64];
        private readonly byte[] _send = new byte[JointDatagram.MaxBytes];
        private readonly byte[] _refuse = new byte[JointObserverCodec.RefuseBytes];
        private bool _loggedActive;

        public JointObserverPort(int port, long ticksPerSecond, Action<string>? log = null)
        {
            _slot = new JointObserverSlot(ticksPerSecond);
            _log = log ?? (_ => { });
            _socket = new Socket(AddressFamily.InterNetwork, SocketType.Dgram, ProtocolType.Udp) { Blocking = false };
            _socket.Bind(new IPEndPoint(IPAddress.Any, port));
        }

        public int Port => ((IPEndPoint)_socket.LocalEndPoint!).Port;
        public long FramesSent { get; private set; }

        /// <summary>The active observer's endpoint as text, or null.</summary>
        public string? Describe(long nowTicks) => _slot.IsActive(nowTicks) ? _slot.Observer!.ToString() : null;

        /// <summary>Takes keepalives, answers refusals, and sends the observer its frame when one is due.</summary>
        public void Poll(long nowTicks, Func<JointSample[], int> readJoints, long sensedTicks)
        {
            while (_socket.Poll(0, SelectMode.SelectRead))
            {
                EndPoint from = new IPEndPoint(IPAddress.Any, 0);
                int n;
                try
                {
                    n = _socket.ReceiveFrom(_receive, ref from);
                }
                catch (SocketException)
                {
                    break;
                }

                switch (_slot.Handle(_receive.AsSpan(0, n), from, nowTicks, out EndPoint? displaced))
                {
                    case ObserverKeepaliveResult.RefuseVersion:
                        Refuse(ObserverRefusal.UnknownVersion, from);
                        break;
                    case ObserverKeepaliveResult.Accepted:
                        if (displaced != null)
                        {
                            Refuse(ObserverRefusal.Displaced, displaced);
                            _log($"[observer] {from} displaced {displaced}");
                            _loggedActive = false;
                        }

                        if (!_loggedActive)
                        {
                            _log($"[observer] joint state to {from} at {_slot.RateHz} Hz");
                            _loggedActive = true;
                        }

                        break;
                }
            }

            if (_loggedActive && !_slot.IsActive(nowTicks))
            {
                _log("[observer] keepalive stopped");
                _loggedActive = false;
            }

            if (_slot.TryBuildFrame(nowTicks, readJoints, sensedTicks, _send, out int bytes))
            {
                try
                {
                    _socket.SendTo(_send, 0, bytes, SocketFlags.None, _slot.Observer!);
                    FramesSent++;
                }
                catch (SocketException)
                {
                }
            }
        }

        private void Refuse(ObserverRefusal reason, EndPoint to)
        {
            if (!JointObserverCodec.TryEncodeRefuse(reason, _refuse, out int bytes)) return;
            try
            {
                _socket.SendTo(_refuse, 0, bytes, SocketFlags.None, to);
            }
            catch (SocketException)
            {
            }
        }

        public void Dispose() => _socket.Dispose();
    }
}
