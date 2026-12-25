using System.Net.Sockets;
using System.Text;
using System.Text.Json;

namespace Teleop.CameraHost.Femtod
{
    /// <summary>What a sender needs from the service's <c>status</c> reply (docs/femtod-protocol.md §2).</summary>
    internal readonly struct FemtodStatus
    {
        public FemtodStatus(bool ok, string? version, string? cameraState, string cameras)
        {
            Ok = ok;
            Version = version;
            CameraState = cameraState;
            Cameras = cameras;
        }

        /// <summary>The reply's <c>ok</c>. Any reply at all is an answer, whatever this says (§1, step 2).</summary>
        public bool Ok { get; }

        public string? Version { get; }

        /// <summary>This sender's camera's <c>state</c> (opening, busy, missing, streaming), or null when the service has no such label.</summary>
        public string? CameraState { get; }

        /// <summary>Every camera the service lists, as <c>label=state</c>, for the log.</summary>
        public string Cameras { get; }
    }

    /// <summary>
    /// A minimal client for the service's control socket: one <c>status</c> line out, one JSON line back
    /// (docs/femtod-protocol.md §2). It reads only what the V4L2 fallback handshake (§1) and the log need. Called once
    /// every 2 s at most, and only while the tap is silent or the sender is on V4L2, so it may allocate.
    /// </summary>
    internal static class FemtodStatusClient
    {
        /// <summary>The longest reply read. A status line is a few KB.</summary>
        private const int MaxReplyBytes = 64 * 1024;

        /// <summary>
        /// Asks <c>status</c>. True when the service answered with a JSON object that has <c>ok</c>, in any state; false,
        /// with <paramref name="error"/> set, when the socket is missing, refuses, stays silent past
        /// <paramref name="timeoutMilliseconds"/>, or answers with something that is not a status reply.
        /// </summary>
        public static bool TryStatus(string controlPath, string label, int timeoutMilliseconds, out FemtodStatus status, out string error)
        {
            status = default;
            byte[] reply = new byte[MaxReplyBytes];
            int length = 0;
            try
            {
                using var socket = new Socket(AddressFamily.Unix, SocketType.Stream, ProtocolType.Unspecified);
                // Non-blocking from the start: a hung service whose backlog is full must not stall the sender's loop
                // (a Unix-domain connect then fails with EAGAIN instead of waiting).
                socket.Blocking = false;
                socket.Connect(new UnixDomainSocketEndPoint(controlPath));
                // Seven bytes always fit in an empty socket buffer.
                socket.Send(Encoding.ASCII.GetBytes("status\n"));
                long deadline = Environment.TickCount64 + timeoutMilliseconds;
                while (Array.IndexOf(reply, (byte)'\n', 0, length) < 0)
                {
                    long left = deadline - Environment.TickCount64;
                    if (left <= 0 || !socket.Poll((int)left * 1000, SelectMode.SelectRead))
                    {
                        error = $"no reply within {timeoutMilliseconds} ms";
                        return false;
                    }

                    if (length == reply.Length)
                    {
                        error = $"reply longer than {MaxReplyBytes} bytes without a newline";
                        return false;
                    }

                    int n = socket.Receive(reply, length, reply.Length - length, SocketFlags.None);
                    if (n == 0)
                    {
                        error = length == 0 ? "closed without a reply" : "closed in the middle of its reply";
                        return false;
                    }

                    length += n;
                }
            }
            catch (SocketException e)
            {
                error = e.SocketErrorCode switch
                {
                    SocketError.AddressNotAvailable => $"{controlPath} is missing",
                    SocketError.ConnectionRefused => $"nothing listens on {controlPath}",
                    SocketError.WouldBlock or SocketError.InProgress => $"{controlPath} is not accepting (its backlog is full)",
                    _ => $"{controlPath}: {e.Message}",
                };
                return false;
            }

            int end = Array.IndexOf(reply, (byte)'\n', 0, length);
            return TryParse(reply.AsSpan(0, end), label, out status, out error);
        }

        /// <summary>Parses one status line. Public to the tests, which feed it the protocol's example.</summary>
        public static bool TryParse(ReadOnlySpan<byte> line, string label, out FemtodStatus status, out string error)
        {
            status = default;
            try
            {
                using JsonDocument doc = JsonDocument.Parse(line.ToArray());
                JsonElement root = doc.RootElement;
                if (root.ValueKind != JsonValueKind.Object || !root.TryGetProperty("ok", out JsonElement ok) ||
                    (ok.ValueKind != JsonValueKind.True && ok.ValueKind != JsonValueKind.False))
                {
                    error = "the reply is not a status object (no \"ok\")";
                    return false;
                }

                string? version = root.TryGetProperty("version", out JsonElement v) && v.ValueKind == JsonValueKind.String ? v.GetString() : null;
                string? state = null;
                var cameras = new StringBuilder();
                if (root.TryGetProperty("cameras", out JsonElement list) && list.ValueKind == JsonValueKind.Array)
                {
                    foreach (JsonElement camera in list.EnumerateArray())
                    {
                        if (camera.ValueKind != JsonValueKind.Object)
                        {
                            continue;
                        }

                        string? name = camera.TryGetProperty("label", out JsonElement l) && l.ValueKind == JsonValueKind.String ? l.GetString() : null;
                        string? s = camera.TryGetProperty("state", out JsonElement st) && st.ValueKind == JsonValueKind.String ? st.GetString() : null;
                        cameras.Append(cameras.Length == 0 ? "" : ", ").Append(name ?? "?").Append('=').Append(s ?? "?");
                        if (name == label)
                        {
                            state = s ?? "unknown";
                        }
                    }
                }

                status = new FemtodStatus(ok.ValueKind == JsonValueKind.True, version, state, cameras.Length == 0 ? "none" : cameras.ToString());
                error = string.Empty;
                return true;
            }
            catch (JsonException e)
            {
                error = $"the reply is not JSON ({e.Message})";
                return false;
            }
        }
    }
}
