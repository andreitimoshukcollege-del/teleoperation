"""python -m teleop_recon <command> ...

MERGE POINT with S0-build (recon-s0-build): both branches add commands here. Keep it a plain table of subcommands that
import their module lazily, so one command's dependencies never load for another.
"""
import sys

COMMANDS = {
    "calibrate": ("teleop_recon.calib.cli", "the session's calibration: Femto poses checked/refitted, wrist checked"),
}


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    if not argv or argv[0] in ("-h", "--help") or argv[0] not in COMMANDS:
        print(__doc__.splitlines()[0] + "\n\ncommands:")
        for k, (_, h) in COMMANDS.items():
            print(f"  {k:12s} {h}")
        return 0 if argv and argv[0] in ("-h", "--help") else 2
    import importlib
    return importlib.import_module(COMMANDS[argv[0]][0]).main(argv[1:])


if __name__ == "__main__":
    sys.exit(main())
