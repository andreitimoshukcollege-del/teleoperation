# The GPU machine's account

This is the account `andrei@` on the lab's RTX 5090 box. It is reached over the lab VPN. The machine is on DHCP, so its
address moves; the justfile's `gpu_host` holds the current one.

Everything the recipes run there lives in this account, laid out as below since 2026-11-15. The recipes create what
they need. Nothing here is edited by hand, except a take list (`scenarios.txt`).

```
~/
├── isaacsim/                        the twin's software (a virtualenv breaks if moved: these stay put)
│   ├── venv/                        Isaac Sim (just isaac-setup); VERSION names the install
│   ├── lerobot-venv/                the LeRobot converter's environment (just lerobot-setup)
│   ├── robothost/                   RobotHost, as the Isaac hosts build it (robothost-1/: twin 1's, ADR 0037 amendment 7)
│   ├── scan-host/                   the running simulated scan (just isaac-scan-host): its scan, sockets and logs; robothost-scan/ is
│   │                                its RobotHost, scans/ the scans sent there, data/sessions/jetrover-isaac-scan its sessions
│   ├── work/                        the URDFs converted to USD
│   ├── backdrops/                   the Open Images backdrops (just isaac-backdrops-fetch; the scene files name this path)
│   ├── assets/hdri/polyhaven-indoor/ the HDRI rooms around the JetRover twin (ADR 0037; just isaac-environments-fetch; jetrover-bench names this path)
│   └── jetrover-uplink              the uplink impairment's control file (just isaac-uplink-*; twin 0's: twin 1 has jetrover-uplink-1)
├── data/                            everything recorded, and what is built from it: the working set; the archive is
│                                    on Explorer (docs/explorer-cluster.md "Data from the GPU machine")
│   ├── sessions/<robot>-<source>/   automatic sessions: jetrover-isaac (isaac-jetrover-host), fr3_duo-isaac (isaac-host);
│   │                                jetrover-isaac-twin1 (the JetRover's second twin, ADR 0037 amendment 7)
│   ├── takes/<robot>-<source>/      the RECORD button's takes, <scenario>/<UTC>-take<n>/, set-asides in _discarded/:
│   │                                jetrover-isaac and fr3_duo-isaac (the twins), jetrover-isaac-twin1 (the JetRover's
│   │                                second twin), jetrover-real (copied from the robot)
│   ├── lerobot/<robot>-<source>/    the LeRobot datasets (ADR 0036); jetrover-isaac-safety/ holds the safety batches;
│   │                                robot-hosts (the robot's address) and skipped.jsonl (takes not converted)
│   └── network/                     the public network datasets (ADR 0035 N2)
├── analysis/                        studies' outputs: render-quality/, motion/ (the human-teleop motion scorer),
│                                    simfit/ (just jetrover-sim-fit), render-check/; recon-runs/: the scene scan
│                                    pipeline's last 6 runs (just recon-scan, recon-rescan: their recordings, code,
│                                    calibration and scan; RECON_GPU_KEEP), outside data/ so the archive skips them
├── logs/
│   ├── isaac/                       the bridges', renderer's, RobotHost build's and Isaac setup's logs; twin 1's are
│   │                                suffixed -1 (jetrover-bridge-1.log, renderer-1.log, robothost-build-1.log), and a twin
│   │                                started with detach=true logs to jetrover-host[-1].log
│   ├── lerobot/                     the watcher's log and pid file, and its cron keeper's log
│   └── training/                    train-sim-<run>.log and the network datasets' fetch log, with their pid files
├── repos/                           checkouts the recipes keep, each at the commit it was last asked to run:
│                                    isaac (the Isaac hosts), lerobot (the watcher), safety (the safety batch's checker),
│                                    safety-check (isaac-safety-build-check, isaac-safety-rebuild), datasets, simfit,
│                                    lerobot-test
└── teleoperation/                   the trainer's checkout (just gpu-train): its trainer/.venv and trainer/runs/<run>/
```

**The data's home is the cluster since 2026-11-25:** `/projects/world-models/<user>/teleop-data` on Explorer, filled by
`just cluster-archive` (nightly with `just cluster-archive-schedule`, and at the end of each safety batch); `just cluster-prune`
frees space here. The labmate reads the archive there (group world-models).

The labmate's account reads parts of `data/` once `just isaac-share-scenarios` has run. It can list the home folder,
`data/` and `data/takes/` (an "enter only" entry there made `ls` fail, 2026-11-17); what is private keeps its own mode
(`.ssh`, `.config`, `.cache`, `.local` are 700):

- `data/takes/fr3_duo-isaac`, `data/takes/jetrover-isaac` and `data/takes/jetrover-isaac-twin1`: read, and edit their
  `scenarios.txt`;
- `data/takes/jetrover-real` and `data/lerobot`: read only.

What runs there now, how far along it is, and buttons to stop or pause it: `just gpu-ui` (robot/gpu).

## Two JetRover twins (ADR 0037 amendment 7)

Twin 1 runs beside twin 0 from the same checkout (`repos/isaac`), so both run one commit. Its ports are twin 0's plus 100,
its runtime files carry `-1` and its data folders `-twin1`:

| | Twin 0 | Twin 1 |
|---|---|---|
| RobotHost's ports: headset pose, reply, joint, discovery (UDP) | 6000, 6001, 6002, 6005 | 6100, 6101, 6102, 6105 |
| Camera feeds: wrist, third-left, third-right (UDP) | 6003, 6008, 6009 | 6103, 6108, 6109 |
| Relay and world sockets | `/tmp/teleop-jetrover-relay-andrei.sock`, `.world`, `.robothost` | `/tmp/teleop-jetrover-relay-andrei-1.sock`, ... |
| Renderer's tap socket | `/tmp/teleop-isaac-tap-andrei.sock` | `/tmp/teleop-isaac-tap-andrei-1.sock` |
| Sessions (and the record control file `.active`) | `data/sessions/jetrover-isaac` | `data/sessions/jetrover-isaac-twin1` |
| Takes | `data/takes/jetrover-isaac` | `data/takes/jetrover-isaac-twin1` |
| Uplink control | `isaacsim/jetrover-uplink` | `isaacsim/jetrover-uplink-1` |
| RobotHost build | `isaacsim/robothost` | `isaacsim/robothost-1` |
| Logs | `jetrover-bridge.log`, `renderer.log`, `robothost-build.log` | `jetrover-bridge-1.log`, `renderer-1.log`, `robothost-build-1.log` |
| Cores: bridge, renderer | 2-5, 8-23 | 26-29, 8-23 (shared) |

Each twin's processes are told apart by the record control file they all name (`--record-control .../.active`). The
headset, `isaac-relay` and the `isaac-uplink-*` recipes work with twin 0 only. Only twin 0 answers ADR 0022's discovery on
the usual port.

### Frame-rate options (twin-fps, 2026-11-25)

Two twins each recording hold about 22-27 fps, not 30 (`render` 30-37 ms against 18-22 ms alone, the GPU 68% busy). These
options are for finding out why and for fixing it. All are opt-in: without them every twin starts exactly as before. Set them
in the environment of `just isaac-jetrover-host` or `just isaac-twins-up`; they apply to each twin started then.

| Variable | What it does |
|---|---|
| `ISAAC_CPUS` | The cores. Empty or `shared` is the table above. `ccd` puts each twin on its own CCD (twin 0: bridge 2-5, renderer 0,1,6,7,16,17,22,23; twin 1: bridge 10-13, renderer 8,9,14,15,24,25,30,31), so no renderer shares a core with a bridge or with the other renderer. `<bridge>:<renderer> <bridge>:<renderer>` names them for twins 0 and 1. |
| `ISAAC_STAGGER=true` | Twin N's renderer gets `--phase N/2`: its frames start on the machine's monotonic clock's 30 fps grid, twin 1's half a frame after twin 0's, so they take turns on the GPU. |
| `ISAAC_RENDERER_ARGS` | More renderer options (`python -m teleop_isaac.renderer --help`): `--no-viewport-updates` (Kit's default 1280x720 viewport stops rendering; nothing reads it), `--kit-threads N` (Kit's worker threads; Isaac's default is 16 whatever the cores), `--gpu-lock /tmp/teleop-isaac-gpu.lock` (the renderers render one at a time), `--idle-every N` (render every Nth frame while nothing records or watches), `--fps 15`, `--samples-per-pixel 1`, `--rtx-setting /rtx/...=v`, `--kit-arg=--/app/...=v`, `--timing-log /tmp/twin-fps/` (each frame's times, `renderer.timing` and `renderer-1.timing` there). |
| `ISAAC_BRIDGE_ARGS` | More bridge options: `--kit-threads N`. |

`--fps`, `--samples-per-pixel` and the RTX settings change what is recorded (the `IV` and `RX` records carry the rate and the
samples; an `--rtx-setting` is in the renderer log only). The others change only when frames are made.

Reading it, without touching the twins: `ssh <gpu> 'python3 -I - cpu 10' < scripts/gpu/twin_fps.py` (each process's CPU and
run-queue wait per thread group), `... - gpu 10` (each process's share of the GPU), and, with `--timing-log` on both
renderers, `... - overlap <log0> <log1>` (how often the two rendered at once, and their phase).

Disk: about 10 GB an hour of a twin's recording (three or four cameras' colour, depth and masks). RobotHost stops a take
below 21 GB free, and the renderer stops recording below 20 GB.

## Moved on 2026-11-15

| Before | Now |
|---|---|
| `isaacsim/recordings` | `data/sessions/fr3_duo-isaac` |
| `isaacsim/jetrover-recordings` | `data/sessions/jetrover-isaac` |
| `isaacsim/scenarios` | `data/takes/fr3_duo-isaac` |
| `isaacsim/scenarios-jetrover` | `data/takes/jetrover-isaac` |
| `isaacsim/scenarios-real` | `data/takes/jetrover-real` |
| `isaacsim/lerobot` | `data/lerobot` (its logs: `logs/lerobot`) |
| `datasets/network` | `data/network` |
| `isaacsim/render-quality`, `motion-analyst`, `simfit` | `analysis/render-quality`, `motion`, `simfit` |
| `isaacsim/*.log` | `logs/isaac/` |
| `train-sim-*.log`, `network-datasets.log` and their pid files | `logs/training/` |
| `teleoperation-isaac`, `-lerobot`, `-safety`, `-datasets`, `-simfit`, `-lerobot-test` | `repos/isaac`, `lerobot`, `safety`, `datasets`, `simfit`, `lerobot-test` |

The LeRobot datasets' ledgers (`meta/teleop/takes.jsonl`) and `skipped.jsonl` name each take by its path. They were
rewritten to the new paths in the same move. The watcher matches a take by its path and its `files.sha256`, and would
otherwise have rebuilt every dataset.
