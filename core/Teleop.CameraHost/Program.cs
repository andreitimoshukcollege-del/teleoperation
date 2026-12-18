namespace Teleop.CameraHost
{
    /// <summary>
    /// The robot-side camera sender of docs/adr/0014-camera-frame-downlink.md, plus the tools used to
    /// prove it:
    /// <list type="bullet">
    /// <item><c>serve</c>: stream the camera to whoever subscribes (Linux, on the Jetson).</item>
    /// <item><c>probe</c>: subscribe and report what arrives (any OS; the operator's machine).</item>
    /// <item><c>view</c>: subscribe and show the feed in a browser window (any OS; the operator's machine).</item>
    /// <item><c>timestamp-spike</c>: the ADR's first implementation step (Linux).</item>
    /// </list>
    /// </summary>
    internal static class Program
    {
        private const int WarmUp = 5;

        private const string Usage =
            "Usage:\n" +
            "  Teleop.CameraHost serve [--device auto|/dev/videoN|femtod:<label>] [--width 640] [--height 360] [--fps 30]\n" +
            "                          [--port 6003] [--subscriber-timeout 3] [--seconds 0]\n" +
            "                          [--record-control <file> [--record-min-free-gb 2] [--record-frames takes|all]]\n" +
            "                          [--femtod-run-dir /run/teleop-femtod] [--fallback-device <v4l2 node>]\n" +
            "                          [--fallback-timeout 10]\n" +
            "      Stream native MJPEG frames to the latest subscriber (docs/adr/0014). --seconds 0 runs\n" +
            "      until Ctrl+C or SIGTERM. With --record-control (the robot's recordings/.active), also\n" +
            "      record them into the session it names (docs/adr/0014 amendment 3): only into takes from the\n" +
            "      headset's RECORD button unless --record-frames all. femtod:<label> reads that Femto Bolt's\n" +
            "      colour from the Femto service's tap (docs/femtod-protocol.md, docs/adr/0014 amendment 8) and\n" +
            "      opens --fallback-device through V4L2 (at --width/--height/--fps) only while the service has not\n" +
            "      answered for --fallback-timeout seconds. Linux only.\n" +
            "  Teleop.CameraHost probe --host <robot ip> [--port 6003] [--local-port 6004] [--seconds 10]\n" +
            "                          [--max-fps 0] [--save <path.jpg>] [--save-dir <folder>]\n" +
            "      Subscribe, reassemble and report what arrives. Exit 0 if a frame arrived, else 1. --save keeps\n" +
            "      the last frame; --save-dir keeps every frame, named by its capture stamp, with frames.csv.\n" +
            "  Teleop.CameraHost view --host <robot ip> [--port 6003] [--local-port 6004] [--seconds 0]\n" +
            "                          [--max-fps 0] [--http-port 8090] [--no-open]\n" +
            "      Subscribe and show the feed live at http://localhost:<http-port>/, in a window it opens.\n" +
            "      --seconds 0 runs until Enter. Takes the feed from the headset while it runs.\n" +
            "      Exit 0 if a frame arrived, else 1.\n" +
            "  Teleop.CameraHost timestamp-spike [--device /dev/video0] [--width 640] [--height 360]\n" +
            "                          [--fps 30] [--frames 150]\n" +
            "      Check the driver's capture timestamps against Stopwatch. Linux only.\n" +
            "Exit codes: 0 success, 1 check failed, 2 usage or setup error.";

        private static int Main(string[] args)
        {
            string verb = args.Length > 0 ? args[0] : string.Empty;
            if (verb != "serve" && verb != "probe" && verb != "view" && verb != "timestamp-spike")
            {
                Console.Error.WriteLine(Usage);
                return 2;
            }

            if (verb != "probe" && verb != "view" && !OperatingSystem.IsLinux())
            {
                Console.Error.WriteLine($"error: {verb} needs V4L2, so Linux; run it on the Jetson.");
                return 2;
            }

            string device = "/dev/video0", host = string.Empty;
            string? save = null, saveDir = null, recordControl = null, fallbackDevice = null;
            string femtodRunDir = Femtod.FemtodOptions.DefaultRunDirectory;
            double fallbackTimeout = Femtod.FemtodFallbackPolicy.DefaultFallbackTimeoutSeconds;
            double recordMinFree = 2;
            string recordFrames = "takes";
            // 640x360, not 640x480: the DaBai's 4:3 modes are the middle of its 16:9 sensor (docs/adr/0014, 2026-10-25).
            uint width = 640, height = 360, fps = 30;
            int frames = 150, port = 6003, localPort = 6004, httpPort = 8090;
            bool open = true;
            double seconds = verb == "probe" ? 10 : 0, subscriberTimeout = 3;
            ushort maxFps = 0;

            for (int i = 1; i < args.Length; i++)
            {
                if (args[i] == "--no-open")
                {
                    open = false;
                    continue;
                }

                bool hasValue = i + 1 < args.Length;
                string value = hasValue ? args[i + 1] : string.Empty;
                bool ok = args[i] switch
                {
                    "--device" when hasValue => Set(ref device, value),
                    "--host" when hasValue => Set(ref host, value),
                    "--save" when hasValue => Set(ref save, value),
                    "--save-dir" when hasValue => Set(ref saveDir, value),
                    "--width" when hasValue => uint.TryParse(value, out width),
                    "--height" when hasValue => uint.TryParse(value, out height),
                    "--fps" when hasValue => uint.TryParse(value, out fps),
                    "--frames" when hasValue => int.TryParse(value, out frames),
                    "--port" when hasValue => int.TryParse(value, out port),
                    "--local-port" when hasValue => int.TryParse(value, out localPort),
                    "--http-port" when hasValue => int.TryParse(value, out httpPort),
                    "--seconds" when hasValue => double.TryParse(value, out seconds),
                    "--subscriber-timeout" when hasValue => double.TryParse(value, out subscriberTimeout),
                    "--max-fps" when hasValue => ushort.TryParse(value, out maxFps),
                    "--record-control" when hasValue => Set(ref recordControl, value),
                    "--record-frames" when hasValue && (value == "takes" || value == "all") => Set(ref recordFrames, value),
                    "--femtod-run-dir" when hasValue && value.Length > 0 => Set(ref femtodRunDir, value),
                    "--fallback-device" when hasValue && value.Length > 0 => Set(ref fallbackDevice, value),
                    "--fallback-timeout" when hasValue => double.TryParse(value, System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out fallbackTimeout),
                    "--record-min-free-gb" when hasValue => double.TryParse(value, System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out recordMinFree),
                    _ => false,
                };

                if (!ok)
                {
                    Console.Error.WriteLine($"error: unrecognised or invalid argument '{args[i]}'");
                    Console.Error.WriteLine(Usage);
                    return 2;
                }

                i++;
            }

            if (width == 0 || height == 0 || fps == 0 || port is <= 0 or > 65535 || localPort is <= 0 or > 65535 || httpPort is <= 0 or > 65535 ||
                seconds < 0 || subscriberTimeout <= 0)
            {
                Console.Error.WriteLine("error: sizes, fps, ports and the subscriber timeout must be positive; seconds must not be negative.");
                return 2;
            }

            switch (verb)
            {
                case "serve":
                    if (!(recordMinFree >= 0))
                    {
                        Console.Error.WriteLine("error: --record-min-free-gb must be zero or more.");
                        return 2;
                    }

                    Femtod.FemtodOptions? femtod = null;
                    if (device.StartsWith("femtod:", StringComparison.Ordinal))
                    {
                        string label = device.Substring("femtod:".Length);
                        if (!Femtod.FemtodOptions.IsValidLabel(label) || !(fallbackTimeout > 0))
                        {
                            Console.Error.WriteLine("error: --device femtod:<label> needs a label of letters, digits, '-' or '_', and a positive --fallback-timeout.");
                            return 2;
                        }

                        femtod = new Femtod.FemtodOptions(label, femtodRunDir, fallbackDevice, fallbackTimeout);
                    }
                    else if (fallbackDevice != null)
                    {
                        Console.Error.WriteLine("error: --fallback-device is for --device femtod:<label> only.");
                        return 2;
                    }

                    return ServeCommand.Run(device, width, height, fps, port, subscriberTimeout, seconds, recordControl, recordMinFree,
                        recordFrames == "takes", femtod);
                case "probe":
                    if (host.Length == 0 || seconds == 0)
                    {
                        Console.Error.WriteLine("error: probe needs --host and a positive --seconds.");
                        return 2;
                    }

                    return ProbeCommand.Run(host, port, localPort, seconds, maxFps, save, saveDir);
                case "view":
                    if (host.Length == 0)
                    {
                        Console.Error.WriteLine("error: view needs --host.");
                        return 2;
                    }

                    return ViewCommand.Run(host, port, localPort, seconds, maxFps, httpPort, open);
                default:
                    if (frames <= WarmUp)
                    {
                        Console.Error.WriteLine($"error: --frames must be more than {WarmUp}.");
                        return 2;
                    }

                    return TimestampSpike.Run(device, width, height, fps, frames);
            }
        }

        private static bool Set<T>(ref T target, T value)
        {
            target = value;
            return true;
        }
    }
}
