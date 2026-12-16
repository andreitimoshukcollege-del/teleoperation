using System;
using System.Net;
using System.Text;
using System.Threading;
using System.Threading.Tasks;
using Teleop.Core.Contracts;
using Teleop.RobotArm.Operator;
using Teleop.RobotArm.Wire;
using UnityEngine;

// C# 9: block-scoped namespace only, like the rest of unity/.
namespace Teleop.Bridge
{
    /// <summary>
    /// The scan pipeline over the network (docs/recon-scan-delivery.md sections 2 to 4): the <see cref="IReconScanLink"/> the app
    /// uses when it talks to RobotHost. It reads the 0x8F status the joint link's side channels keep
    /// (<see cref="JointPortSideChannels.Scan"/>), sends the operator's 0x90 requests through them, and fetches a scan RobotHost offers
    /// over the scan port the status names (<see cref="ReconScanFetch"/>), when its sha256 is not the one already in the app's folder.
    /// A verified scan is written with <see cref="ReconScanStore.Install"/> on a worker thread (tmp file, rename, sha256 sidecar);
    /// <see cref="ReconSceneBridge"/>'s own poll then loads it. Showing it is the app's policy (the panel, PLAN D4), not this class's.
    /// Call <see cref="Step"/> once a frame on the main thread.
    /// </summary>
    public sealed class ReconScanNetLink : IReconScanLink, IDisposable
    {
        /// <summary>A status older than this is stale: the link is lost (the wire sends one a second).</summary>
        public const double FreshSeconds = 3.0;

        /// <summary>After a failed fetch (stalled, gone, bad hash) or install, the next try waits this long, doubling each time up to <see cref="MaxRetrySeconds"/>.</summary>
        public const double RetrySeconds = 2.0;

        /// <summary>The longest wait between tries.</summary>
        public const double MaxRetrySeconds = 30.0;

        /// <summary>After this many failures in a row for one offer, no more tries until the offer changes (<see cref="ReconLinkStatus.FetchGaveUp"/>).</summary>
        public const int MaxFetchFailures = 5;

        private readonly JointPortSideChannels _side;
        private readonly ITimeAuthority _clock;
        private readonly IPAddress _robot;
        private readonly string _folder;
        private UdpTransport _scanUdp;
        private ReconScanFetch _fetch;
        private int _scanPort;

        // The scan in the app's folder, by its hex sha256 ("" none). Written by the worker threads, read on the main thread.
        private volatile string _currentHex;
        private volatile bool _currentKnown;
        private volatile bool _installing;

        private string _fetchHex = "";
        private long _retryAt = long.MinValue;
        private volatile bool _lastFailed;
        private volatile bool _installFailed; // set by the install's worker thread, taken by Step
        private int _failures;                // in a row, for _failedHex
        private string _failedHex = "";
        private int _seenRevision = -1;
        private string _offerHex = "";
        private string _offerId = "";
        private string _text = "";
        private int[] _parts = Array.Empty<int>();

        public ReconScanNetLink(JointPortSideChannels side, ITimeAuthority clock, IPAddress robot, string folder)
        {
            _side = side ?? throw new ArgumentNullException(nameof(side));
            _clock = clock ?? throw new ArgumentNullException(nameof(clock));
            _robot = robot ?? throw new ArgumentNullException(nameof(robot));
            _folder = folder ?? throw new ArgumentNullException(nameof(folder));
            _currentHex = "";
            // A scan pushed over USB has no sidecar yet: hashed once, off the main thread.
            Task.Run(() =>
            {
                try { _currentHex = ReconScanStore.CurrentSha256(_folder); }
                catch (Exception e) { Debug.LogWarning($"[recon] cannot read the app's scan folder {_folder}: {e.Message}"); }
                finally { _currentKnown = true; }
            });
        }

        /// <summary>The fetch's state, for logs and tests: Idle with none running.</summary>
        public ReconFetchState FetchState => _fetch?.State ?? ReconFetchState.Idle;

        public uint RequestRescan() => _side.RequestRescan(_clock.NowTicks) ? _side.ReconSequence : 0u;

        public uint RequestAutoRescan(bool on) => _side.RequestAutoRescan(on, _clock.NowTicks) ? _side.ReconSequence : 0u;

        public uint ReconSequence => _side.ReconSequence;

        public uint ReconRequestTimedOut => _side.ReconRequestTimedOut;

        /// <summary>Failed downloads (or installs) in a row of the scan offered; 0 after a success or a new offer.</summary>
        public int Failures => _failures;

        public ReconLinkStatus Status
        {
            get
            {
                ReconScanState scan = _side.Scan;
                if (!scan.HasStatus) return ReconLinkStatus.Disconnected;
                long now = _clock.NowTicks;
                ReconStatus w = scan.Status;
                float age = (float)((now - scan.LastArrivalTicks) / (double)_clock.TicksPerSecond);
                ReconLinkStatus s = ReconLinkStatus.Disconnected;
                s.Connected = scan.IsFresh(now, _clock.TicksPerSecond, FreshSeconds);
                s.State = (ReconLinkState)(byte)w.State;
                s.Flags = (ReconLinkFlags)(ushort)w.Flags;
                s.Reason = (byte)w.Reason;
                s.ElapsedSeconds = w.ElapsedSeconds == ReconStatus.Unknown ? float.NaN : w.ElapsedSeconds + age;
                s.EtaSeconds = w.EtaSeconds == ReconStatus.Unknown ? float.NaN : Math.Max(0f, w.EtaSeconds - age);
                s.LastOutcome = (ReconRequestOutcome)(byte)w.Outcome;
                s.LastSequence = w.Sequence;
                s.Text = _text;
                s.OfferedScanId = _offerId;
                s.OfferedBytes = w.ScanBytes;
                s.ChangedPartIndices = _parts;
                bool fetching = _fetch != null && _fetch.State == ReconFetchState.Fetching;
                s.FetchProgress = fetching ? (float)_fetch.Progress : _installing ? 1f : float.NaN;
                s.FetchFailed = _lastFailed && !fetching && !_installing;
                s.FetchGaveUp = s.FetchFailed && _failures >= MaxFetchFailures;
                return s;
            }
        }

        /// <summary>Takes a new status's strings and parts (allocates only when the status changed), and drives the fetch.</summary>
        public void Step(long now)
        {
            ReconScanState scan = _side.Scan;
            if (!scan.HasStatus) return;
            if (scan.Revision != _seenRevision)
            {
                _seenRevision = scan.Revision;
                ReconStatus w = scan.Status;
                _offerHex = w.HasOffer ? Hex(w.Sha256) : "";
                _offerId = w.ScanId;
                _text = w.Text;
                _parts = Parts(w.ChangedParts);
            }
            // A failure belongs to one offer: a new one, none, or the scan already installed clears it (round-2 review N3).
            if (_offerHex != _failedHex || _offerHex.Length == 0 || _offerHex == _currentHex) ClearFailures();
            if (_installFailed)
            {
                _installFailed = false;
                Failed(now, "cannot write it to the app's folder");
            }

            if (_fetch != null && _fetch.State == ReconFetchState.Fetching)
            {
                // A new offer replaces the one being fetched.
                if (_offerHex != _fetchHex) _fetch.Cancel();
                else _fetch.Step(now);
            }

            if (_fetch != null && _fetch.State == ReconFetchState.Complete)
            {
                Install(_fetch.Bytes.ToArray(), _fetchHex);
                _fetch.Cancel();
            }
            else if (_fetch != null && _fetch.State == ReconFetchState.Failed)
            {
                Failed(now, _fetch.Failure.ToString());
                _fetch.Cancel();
            }

            bool idle = _fetch == null || _fetch.State == ReconFetchState.Idle;
            if (idle && _currentKnown && !_installing && _offerHex.Length > 0 && _offerHex != _currentHex && now >= _retryAt
                && _failures < MaxFetchFailures && scan.IsFresh(now, _clock.TicksPerSecond, FreshSeconds) && scan.Status.ScanPort != 0)
            {
                EnsureTransport(scan.Status.ScanPort);
                _fetchHex = _offerHex;
                if (!_fetch.Start(scan.Status, now)) _retryAt = now + (long)(RetrySeconds * _clock.TicksPerSecond);
            }
        }

        /// <summary>One failed try for the offer being fetched: the next waits 2, 4, 8, 16, then 30 s; after <see cref="MaxFetchFailures"/> none.</summary>
        private void Failed(long now, string why)
        {
            if (_fetchHex != _failedHex)
            {
                _failedHex = _fetchHex;
                _failures = 0;
            }
            _failures++;
            _lastFailed = true;
            double wait = Math.Min(MaxRetrySeconds, RetrySeconds * Math.Pow(2, _failures - 1));
            _retryAt = now + (long)(wait * _clock.TicksPerSecond);
            string id = _fetchHex.Substring(0, Math.Min(12, _fetchHex.Length));
            if (_failures >= MaxFetchFailures)
                Debug.LogWarning($"[recon] scan {id} not received: {why}; {_failures} failures, no more tries until the PC offers another (just recon-deliver)");
            else
                Debug.LogWarning($"[recon] scan {id} not received: {why}; trying again in {wait:F0} s");
        }

        private void ClearFailures()
        {
            if (_failures == 0 && !_lastFailed) return;
            _failures = 0;
            _failedHex = _offerHex;
            _lastFailed = false;
            _retryAt = long.MinValue;
        }

        private void EnsureTransport(int port)
        {
            if (_scanUdp != null && port == _scanPort) return;
            _scanUdp?.Dispose();
            // An ephemeral local port: RobotHost answers each fetch to its source address.
            _scanUdp = new UdpTransport(0, new IPEndPoint(_robot, port), ReconChunkCodec.MaxDatagramBytes, _clock);
            _fetch = new ReconScanFetch(_scanUdp, _clock);
            _scanPort = port;
        }

        private void Install(byte[] data, string hex)
        {
            _installing = true;
            Task.Run(() =>
            {
                try
                {
                    ReconScanStore.Install(_folder, data, hex);
                    _currentHex = hex;
                    _lastFailed = false; // Step clears the count: the offer is now the scan installed
                    Debug.Log($"[recon] scan {hex.Substring(0, 12)} received ({data.Length} bytes) and written to {_folder}");
                }
                catch (Exception e)
                {
                    _installFailed = true;
                    Debug.LogWarning($"[recon] cannot write the received scan to {_folder}: {e.Message}");
                }
                finally
                {
                    Thread.MemoryBarrier();
                    _installing = false;
                }
            });
        }

        private static int[] Parts(ReadOnlySpan<byte> wire)
        {
            int n = 0;
            while (n < wire.Length && wire[n] != ReconStatus.NoPart) n++;
            if (n == 0) return Array.Empty<int>();
            var parts = new int[n];
            for (int i = 0; i < n; i++) parts[i] = wire[i];
            return parts;
        }

        private static string Hex(ReadOnlySpan<byte> bytes)
        {
            var sb = new StringBuilder(bytes.Length * 2);
            foreach (byte b in bytes) sb.Append(b.ToString("x2"));
            return sb.ToString();
        }

        public void Dispose()
        {
            _scanUdp?.Dispose();
            _scanUdp = null;
        }
    }
}
