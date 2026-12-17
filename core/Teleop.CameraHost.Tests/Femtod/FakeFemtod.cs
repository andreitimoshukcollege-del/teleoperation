using System.Collections.Concurrent;
using System.Net.Sockets;
using System.Text;
using Teleop.CameraHost.Femtod;

namespace Teleop.CameraHost.Tests.Femtod
{
    /// <summary>
    /// A stand-in for femtod inside the test process (docs/femtod-protocol.md): a run directory with
    /// <c>tap-&lt;label&gt;.sock</c> and <c>control.sock</c>, each a real Unix-domain stream socket.
    /// </summary>
    internal sealed class FakeFemtod : IDisposable
    {
        private readonly List<Socket> _accepted = new List<Socket>();
        private Socket? _tap;
        private Socket? _control;
        private Thread? _tapThread;
        private Thread? _controlThread;
        private int _tapConnections;
        private int _statusRequests;

        public FakeFemtod(string label = "left")
        {
            Label = label;
            // Short, under /tmp: a Unix socket path must fit in 108 bytes.
            RunDir = Path.Combine(Path.GetTempPath(), "ftd-" + Guid.NewGuid().ToString("N").Substring(0, 10));
            Directory.CreateDirectory(RunDir);
        }

        public string Label { get; }

        public string RunDir { get; }

        public string TapPath => Path.Combine(RunDir, $"tap-{Label}.sock");

        public string ControlPath => Path.Combine(RunDir, "control.sock");

        public int TapConnections => Volatile.Read(ref _tapConnections);

        public int StatusRequests => Volatile.Read(ref _statusRequests);

        /// <summary>Requests the control socket received, in order.</summary>
        public ConcurrentQueue<string> Requests { get; } = new ConcurrentQueue<string>();

        /// <summary>Binds the tap and listens, accepting nothing yet (<see cref="AcceptTap"/> does).</summary>
        public void ListenTap()
        {
            _tap = Listen(TapPath);
        }

        /// <summary>Accepts one tap client (after <see cref="ListenTap"/>).</summary>
        public Socket AcceptTap()
        {
            Socket client = _tap!.Accept();
            Interlocked.Increment(ref _tapConnections);
            lock (_accepted)
            {
                _accepted.Add(client);
            }

            return client;
        }

        /// <summary>
        /// Serves the tap on a thread: every client gets <paramref name="onConnect"/> called with its socket and its
        /// connection number (1, 2, ...), then the socket stays open, silent, until the fake is disposed.
        /// </summary>
        public void ServeTap(Action<Socket, int> onConnect)
        {
            ListenTap();
            _tapThread = new Thread(() =>
            {
                while (true)
                {
                    Socket client;
                    try
                    {
                        client = AcceptTap();
                    }
                    catch (Exception)
                    {
                        return;
                    }

                    try
                    {
                        onConnect(client, TapConnections);
                    }
                    catch (Exception)
                    {
                        // The client went away; keep accepting.
                    }
                }
            }) { IsBackground = true, Name = "fake femtod tap" };
            _tapThread.Start();
        }

        /// <summary>
        /// Serves the control socket on a thread: each request line gets <paramref name="reply"/>'s line back, or the
        /// connection closed without a reply when it returns null.
        /// </summary>
        public void ServeControl(Func<string, string?> reply)
        {
            _control = Listen(ControlPath);
            Socket listener = _control;
            _controlThread = new Thread(() =>
            {
                while (true)
                {
                    Socket client;
                    try
                    {
                        client = listener.Accept();
                    }
                    catch (Exception)
                    {
                        return;
                    }

                    using (client)
                    {
                        try
                        {
                            var line = new List<byte>();
                            var one = new byte[1];
                            while (client.Receive(one) == 1 && one[0] != (byte)'\n')
                            {
                                line.Add(one[0]);
                            }

                            string request = Encoding.UTF8.GetString(line.ToArray());
                            Requests.Enqueue(request);
                            Interlocked.Increment(ref _statusRequests);
                            string? answer = reply(request);
                            if (answer != null)
                            {
                                client.Send(Encoding.UTF8.GetBytes(answer + "\n"));
                            }
                        }
                        catch (Exception)
                        {
                        }
                    }
                }
            }) { IsBackground = true, Name = "fake femtod control" };
            _controlThread.Start();
        }

        /// <summary>Stops answering on the control socket and removes it, as a stopped service's run directory does.</summary>
        public void StopControl()
        {
            _control?.Dispose();
            _control = null;
            _controlThread?.Join(2000);
            File.Delete(ControlPath);
        }

        /// <summary>A status line in the protocol's shape, with one camera in <paramref name="state"/>.</summary>
        public string StatusLine(string state) =>
            "{\"ok\":true,\"event\":\"status\",\"version\":\"femtod 1\",\"pid\":1234,\"uptime_s\":3.2," +
            "\"cameras\":[{\"label\":\"" + Label + "\",\"serial\":\"CL8K14101J3\",\"state\":\"" + state + "\",\"usb_port\":\"1.4.3\"," +
            "\"tap_clients\":1,\"tap_sent\":10,\"tap_dropped\":0}],\"job\":null,\"last_job\":null,\"disk_free_gb\":5.9}";

        /// <summary>One tap message: the header, <paramref name="extraHeader"/> bytes of later fields, then the payload.</summary>
        public static byte[] Message(ushort flags, ushort width, ushort height, uint seq, long captureNs, byte[] payload,
            int extraHeader = 0, uint magic = TapHeader.Magic, uint fourcc = TapHeader.FourccMjpeg)
        {
            var bytes = new byte[TapHeader.Size + extraHeader + payload.Length];
            new TapHeader((ushort)(TapHeader.Size + extraHeader), flags, width, height, seq, captureNs, payload.Length).Write(bytes);
            System.Buffers.Binary.BinaryPrimitives.WriteUInt32LittleEndian(bytes, magic);
            System.Buffers.Binary.BinaryPrimitives.WriteUInt32LittleEndian(bytes.AsSpan(28), fourcc);
            for (int i = 0; i < extraHeader; i++)
            {
                bytes[TapHeader.Size + i] = 0xEE;
            }

            payload.CopyTo(bytes, TapHeader.Size + extraHeader);
            return bytes;
        }

        /// <summary>The frame's bytes: byte i is (31 i + seed) mod 256, starting with JPEG's SOI marker.</summary>
        public static byte[] Jpeg(int length, int seed)
        {
            var bytes = new byte[length];
            for (int i = 0; i < length; i++)
            {
                bytes[i] = (byte)((31 * i + seed) & 0xFF);
            }

            bytes[0] = 0xFF;
            if (length > 1)
            {
                bytes[1] = 0xD8;
            }

            return bytes;
        }

        public void Dispose()
        {
            _tap?.Dispose();
            _control?.Dispose();
            lock (_accepted)
            {
                foreach (Socket s in _accepted)
                {
                    s.Dispose();
                }
            }

            _tapThread?.Join(2000);
            _controlThread?.Join(2000);
            foreach (string f in new[] { TapPath, ControlPath })
            {
                File.Delete(f);
            }

            try { Directory.Delete(RunDir); } catch (IOException) { }
        }

        private static Socket Listen(string path)
        {
            File.Delete(path);
            var s = new Socket(AddressFamily.Unix, SocketType.Stream, ProtocolType.Unspecified);
            s.Bind(new UnixDomainSocketEndPoint(path));
            s.Listen(16);
            return s;
        }
    }
}
