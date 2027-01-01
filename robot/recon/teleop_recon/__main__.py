"""python -m teleop_recon <command> ...

MERGE POINT with S0-build (recon-s0-build): both branches add commands here. Keep it a plain table of subcommands that
import their module lazily, so one command's dependencies never load for another. An entry names a module, whose
main(argv) gets the arguments after the command, or "module:function" for another function taking the same.
"""
import sys

COMMANDS = {
    "calibrate": ("teleop_recon.calib.cli", "the session's calibration: Femto poses checked/refitted, wrist checked"),
    "femto-board-check": ("teleop_recon.calib.board_check", "do both Femtos put a ChArUco board in the same place (1 deg, 10 mm)"),
    "build": ("teleop_recon.build_cli:build", "build a scan from recordings and a calibration"),
    "warm": ("teleop_recon.warm:main", "warm builds: a foreground server keeps the models loaded (serve|build|status|stop)"),
    "evaluate": ("teleop_recon.build_cli:evaluate", "score a scan against the recordings (gate figures and images)"),
    "twin-calib": ("teleop_recon.build_cli:twin_calib", "a calibration file from an Isaac twin take's own camera records"),
    "second": ("teleop_recon.second.run:main", "the second pass: a shape network builds what a finished scan itself doubts"),
    "physics": ("teleop_recon.physics:main", "add the physics blocks a simulation needs to a scan (a new file)"),
    "robot-link": ("teleop_recon.robot_link:main", "the robot's recon folder: status, deliver, requests, observer, fetch"),
    "watch": ("teleop_recon.watch_cli:main", "the scene watch: live, replay of recordings, headless evaluation"),
    "live": ("teleop_recon.live.run:main", "what stands where on a scanned table, with every pair of Femto pictures"),
}


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    if not argv or argv[0] in ("-h", "--help") or argv[0] not in COMMANDS:
        print(__doc__.splitlines()[0] + "\n\ncommands:")
        for k, (_, h) in COMMANDS.items():
            print(f"  {k:17s} {h}")
        return 0 if argv and argv[0] in ("-h", "--help") else 2
    import importlib
    module, _, function = COMMANDS[argv[0]][0].partition(":")
    return getattr(importlib.import_module(module), function or "main")(argv[1:])


if __name__ == "__main__":
    sys.exit(main())
