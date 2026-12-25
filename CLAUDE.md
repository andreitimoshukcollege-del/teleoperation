# Teleop Research Platform

VR teleoperation of a remote robot (Samsung Galaxy XR + Unity; the Meta Quest project is
parked). This is a **research platform, not a product.** The deliverable is measured, reproducible results about latency mitigation:
prediction, reconciliation, jitter buffering, autonomy arbitration, view synthesis.

The consequence that shapes every decision: **an algorithm that cannot be evaluated
headlessly does not count.** If a change can only be verified by putting on a headset, it is
either in the wrong folder or built the wrong way.

**Direction, not yet architecture.** The intended next step is prediction that understands the
*physical situation* rather than only the trajectory — world models and other physical-AI models
that can say the arm is about to reach a wall and will stop there, or that a mass now in the
gripper has changed how it accelerates. It is meant to combine with the latency work above, not
replace it: those axes decide when a sample is shown and how its correction is absorbed, while a
model of the world improves what is shown at all.

Treat this paragraph as intent and nothing more. **No real robot's environment is modelled today.**
The robot reports only its own body: the 57-byte wrist pose, and the joint-state stream
(ADR 0018). Its camera streams colour video to the headset (ADR 0014), but only for the operator's
eyes: nothing interprets the image, no depth is streamed, there is no contact signal, and `Plant/`
is kinematic by deliberate choice. **The one exception is simulated:** the FR3 Duo in Isaac Sim has
a world beside it (ADR 0031 amendments 2 and 4, ADR 0032): a work table and obstacles from a scene
file (`core/Scenes/`), placed by RobotHost from seeded layouts, colliding with the arms in Isaac
(movable ones fall and can be knocked over there),
drawn on the headset and recorded with each session. Isaac also renders four cameras of it (two
third-person, one on each wrist), shows the wrist cameras live on the lab's screens, and records every
camera's colour, depth and object masks with each session as training data (ADR 0032 amendment 3);
nothing on the headset interprets them. That is a source of
data with objects in it, not a model of them. No predictor sees an object, and the headset's IK and RobotHost's refusal check
ignore them on purpose. A predictor that reasons about the world, like `view synthesis` in the
sentence above, has no `Contracts/` interface, no folder and no ADR. Giving it any of those is an
architecture change under "Where new code goes", so the ADR comes first. Do not write code against
this paragraph.

## The one law

Dependencies point one direction. `Teleop.Core` sits at the bottom and depends on nothing.

```
analysis/ ──reads──> results/ <──writes── Teleop.Eval ───────┐
                                          Teleop.RobotHost ──┤
unity/TeleopVR ─┬──> unity/Teleop.Bridge ────────────────────┴──> Teleop.RobotArm ──> Teleop.Core
unity/TeleopXR ─┘                                                                       ^
                                          Teleop.CameraHost ────────────────────────────┘
                                                                          (Core depends on NOTHING)
```

Eval, RobotHost and Bridge also reference `Teleop.Core` directly. `Teleop.RobotArm` is a Unity
package too (`com.teleop.robotarm`, resolved by both Unity projects): `noEngineReferences`,
`netstandard2.1`, C# 9, like Core.

Core must never reference `UnityEngine` and must never know Unity exists. Unity supplies
capabilities to Core by **implementing interfaces that Core declares** (`IRobotPlant`,
`ITransport`, `IInferenceBackend`, `IMetricSink`) — never by Core importing Unity.

## Directories

| Path | Built by | Notes |
|---|---|---|
| `core/Teleop.Core/` | **both** `dotnet` and Unity | all algorithms; one copy, two compilers |
| `core/Teleop.Core.Tests/` | `dotnet` | xUnit; must stay green |
| `core/Teleop.Eval/` | `dotnet` | headless CLI: replay, sweep, compare |
| `unity/TeleopXR/` | Unity 6.6 | **the operator app.** Galaxy XR: hand tracking, URP (ADR 0016) |
| `unity/TeleopVR/` | Unity 2022.3 | Quest: **parked** since 2026-10-15. Kept, not developed or tested; its Bridge use must still compile. ADR 0001's measured baseline |
| `unity/Teleop.Bridge/` | both Unity projects | shared UPM package: the only Unity code that touches Core; real I/O |
| `core/Teleop.RobotArm/`, `core/Teleop.RobotHost/`, `core/Teleop.CameraHost/` | `dotnet` | arm kinematics and wire formats; what runs on the robot's Jetson |
| `robot/ros/` | colcon (ROS 2), on the Jetson | the servo board driver and relay (ADR 0019); independent of the builds above; `just deploy-ros` |
| `robot/isaac/` | Isaac Sim's Python, on the GPU machine | the FR3 Duo in Isaac Sim behind RobotHost (ADR 0031); its copies of the arm-server wire and the shaper are golden-pinned; `just isaac-host`, `just isaac-bridge-test` |
| `robot/lerobot/` | its own venv, on the GPU machine | headset takes into the lab's LeRobot v3 datasets (ADR 0036); reads sessions by `trainer/contract/SESSION_FORMAT.md`, imports nothing from `trainer/`; `just lerobot-watch-start` |
| `analysis/` | nothing | Python; reads `results/` |
| `trainer/` | its own Python env, on the GPU machine | the arm simulator and model training (ADR 0021); imports nothing from the repo, packed to one file by `just pack-trainer`; exports `.onnx` |
| `experiments/` | — | one YAML per experiment |
| `results/` | — | append-only; every run has a `manifest.json` |

`core/Teleop.Core/` is a local UPM package (`package.json` + `.asmdef`) *and* a .NET project
(`.csproj`) in the same folder. Each Unity project resolves it, and `unity/Teleop.Bridge`, via
relative `file:` paths in its `Packages/manifest.json`. Do not duplicate, copy, or vendor any of
them.

## Invariants — do not violate, do not "improve"

1. **No `UnityEngine` in Core.** Enforced by `noEngineReferences: true` and by CI.
2. **No wall-clock reads in Core.** Time arrives via injected `ITimeAuthority`. No
   `DateTime.Now`, no `Stopwatch` construction, no `Time.time`. This is what makes replay
   deterministic and latency figures trustworthy.
3. **No I/O in Core.** Core is a synchronous function of (observations, time). No sockets, no
   files, no threads. I/O belongs to the host.
4. **All randomness through an injected seeded RNG.** Never `new Random()`.
5. **Static registration only — no reflection.** IL2CPP is AOT: the stripper removes types
   nothing references directly, and there is no runtime codegen. Add entries to the tables in
   `Registry/Registries.cs` by hand. No `Activator.CreateInstance`, no `Expression.Compile`,
   no `Reflection.Emit`.
6. **Core targets `netstandard2.1` with `LangVersion 9.0`.** Both editors are C# 9: Unity
   2022.3 (TeleopVR) and Unity 6.6 (TeleopXR). Do not retarget to `net8.0` and do not raise `LangVersion`. Banned because
   they compile under `dotnet` and break the headset build while `dotnet test` stays green:
   file-scoped namespaces (`namespace X;` — use block-scoped), `global using`, collection
   expressions (`[1, 2]`), `required` members, primary constructors on classes.
7. **Zero NuGet dependencies in Core.** Need a library? Declare an interface in Core and
   implement it in `Teleop.Eval` (headless) and `Bridge/` (Unity).
8. **No allocations in the per-frame hot path.** There are allocation-assertion tests; keep
   them passing.
9. **New algorithm = new file + `Registries.cs` entry + unit test + benchmark row.** No
   exceptions. Use `/new-impl`.
10. **An unimplemented check must exit non-zero.** Never a stub that returns success. An
    always-passing gate manufactures confidence and is worse than no gate.

## Where new code goes

- New approach to an existing question → new file in the matching Core folder
  (`Prediction/`, `Reconciliation/`, `Buffering/`, `Transport/`, `Autonomy/`, `Plant/`) +
  registry entry + test. Nothing else changes.
- New question entirely → new interface in `Contracts/`, new folder, `Pipeline/` learns to
  wire it. This is an architecture change: write an ADR in `docs/adr/` first.
- Needs a `Transform`, `GameObject`, GPU, XR device, socket, or file → `unity/Teleop.Bridge/
  Runtime/` (shared by both Unity projects; must compile under both editors, see
  `unity/CLAUDE.md`). **Requires human review.**
- Reads a `metrics.csv` → `analysis/`, in Python.
- Is a number that will appear in a paper → it came from `results/` and it has a manifest.

## Verify your work

```bash
cd core
dotnet test                                        # unit + allocation tests
dotnet run --project Teleop.Eval -- verify         # replay the golden log, and every registry entry, twice; assert identical
dotnet run --project Teleop.Eval -- audit          # invariant check over the built assembly
```

`verify` and `audit` are the two that catch the failures unit tests miss. Run all three
before claiming a task is done. Never report success on the basis of a successful build alone.

**If you changed a Core signature, also run `just bridge-check`** (or `cd unity/BridgeCheck &&
dotnet build`). It compiles `unity/`'s `Bridge/` against Core headlessly, at Unity's own
`netstandard2.1`/C# 9 settings, and needs no Unity — so it runs on Linux too. This exists
because a Core interface change breaks `unity/` *silently*: nothing in `core/` references Bridge,
so all three gates above stay green while the editor no longer compiles. That happened twice on
2026-09-09 (ADR 0012 added a required `IPlayoutPolicy<Pose>` to `OperatorEndpoint`; both bridges
kept calling the old signature). It is **not** a substitute for opening the editor — it cannot see
serialization, scene wiring, or IL2CPP. See `unity/BridgeCheck/README.md`.

If [`just`](https://github.com/casey/just) is installed, the repo-root `justfile` wraps the
above plus `analysis/`'s test suite: `just core-check` runs all three `core/` gates,
`just bridge-check` compiles `Bridge/` against Core, `just test` runs `analysis/`'s pytest suite,
`just check` runs those three (`core-check`, `bridge-check`, `test`). It does not run the other
Python suites (`just trainer-test`, `just isaac-bridge-test`, `just lerobot-test`) or the Unity
checks below. For the two Unity projects (they need the Windows side, and the
project's editor closed): `just unity-check-vr` / `just unity-check-xr` open their scenes headless
and fail on missing scripts or broken wiring, and `just build-quest` / `just build-galaxy` build the
two APKs. `just --list` shows every
recipe (`sweep`, `report`, `analysis-setup`, `experiment-gui`, ...). This is a convenience wrapper,
not a new source of truth — the raw commands above and in `analysis/CLAUDE.md` still work
unchanged and are what CI/agents without `just` should fall back to.

## Testing the real robot

Always drive real hardware through a `just` recipe (`just move-arm`, `just clocksync-check`,
`just build-profile`, `just deploy-robothost`, ...), never by hand-typing the underlying
`dotnet run --project Teleop.Eval -- ...` invocation or raw SSH/scp/deploy commands — see root
`README.md`'s JetRover section for the current end-to-end procedure. If the operation you need
doesn't have a recipe yet and it's a real, reusable step (not a one-off diagnostic), add it to
the `justfile` as part of the same change instead of running it ad hoc — the next session (agent
or human) should not have to reinvent or reverse-engineer a deploy/test step that's already been
worked out once. `robot/README.md`'s incident log exists precisely because ad hoc hardware
commands got lost otherwise.

The robot is on DHCP and its address changes. **Never hard-code it:** the recipes look it up when
they run (`just robot-ip`, by its mDNS name `jetrover-sinrg.local`, then Tailscale), `JETROVER_HOST`
pins one, and `just unity-robot-host` / `just push-galaxy-config` hand the current address to the
Unity editors and the Galaxy headset. The headset also finds the robot itself at start
(docs/adr/0022: a discovery query through Tailscale, then mDNS; `just robot-discover`
runs the same lookup from the PC), so the pushed address is its fallback.

## How the main session works: delegate, brief, evaluate

**This section is for the main session and for `task-manager` agents.** Any other subagent reading it does its own task
itself and does not hand it on (`research-organizer` hands out research, as its own file says).

Work goes down through three levels, so that a big task is done in parts at the same time and not by one agent for hours
(the user, 2026-12-24):

| Level | Who | What it does |
|---|---|---|
| **Coordinator** | the main session, on Claude Opus 5.6 at max effort | works out what the user wants, hands each task out with a full brief, checks what comes back, tells the user |
| **Manager** | a `task-manager`, one for each big task, on Opus 5.6 at max effort | splits it into small parts, starts a worker for each (the independent ones at the same time), checks and joins the results |
| **Worker** | every other agent | does one small part itself |

**Big or small.** A task is big when it has three or more parts that can each be checked on its own, or when it would
keep one agent busy for more than about half an hour. A big task goes to a `task-manager`, never whole to one worker.
A small one goes straight to a worker. Two big tasks that don't depend on each other get a manager each, at the same
time. A manager keeps its progress in `~/work/<task>-progress.md`: read that when the user asks how far the work is.

The coordinator does work itself only when that is the coordination: a lookup or a check it needs to write a brief or
judge a result, answering a question it already knows, or a step so small that briefing it would cost more (one command,
one line). Everything substantive — implementing, debugging, investigating, running sweeps or batches, analysing,
writing docs — goes down a level.

**A manager runs at max effort** (the user, 2026-12-25): splitting, deciding and checking is where thinking pays.
**All other subagents run at medium effort**, on two models:

- **Claude Opus 5.6** (`model: "opus"`; `general-purpose`, which inherits the main model) for anything that needs
  judgment: design, implementation, debugging, reviewing, research, a judge's verdict.
- **Claude Sonnet 5.6** (`model: "sonnet"`) for well-specified or high-volume work: searches, running recipes and
  collecting their output, data wrangling, reading logs and takes, an edit already specified across many files.
- A repo agent in `.claude/agents/` comes first when its description fits; its file pins its model (Opus or Sonnet 5.6)
  and `effort: medium` (`task-manager`: max). Agents without a level of their own get medium from
  `CLAUDE_CODE_SUBAGENT_EFFORT` in `.claude/settings.json`, but only when the main session starts them: one that a manager
  starts takes the manager's max. So a manager gives `effort: "medium"` on every call.
- Pass a higher `effort` on a call only when the user asks for it, or when a task came back wrong for lack of depth.

**The brief.** A subagent knows only its prompt (and this file). Write it as for a capable colleague who has seen none
of the conversation, and give it everything it needs to finish without guessing. A manager's brief covers the whole task
and names the parts you already see; how to split it is the manager's decision. The six parts:

1. **The goal and why:** what the result is for and what done looks like.
2. **What is already settled:** the user's decisions, facts found so far, what was tried or ruled out and why, so it does
   not redo or re-argue them. Quote the user's words where they matter.
3. **Where:** the files, functions, ADRs and docs to read; the clone and branch to work in (`~/work/<task>`, per
   `docs/agent-operations.md`; never the user's C: checkout); machines and recipes involved.
4. **Constraints:** the invariants and rules that apply (Core's invariants, `results/` append-only, the hardware rules —
   it never moves the arm or deploys without the user's confirmation through the main session — the public repo and
   personal details), and what is out of scope or must not be touched.
5. **How to check it:** the exact gates, tests or recipes to run (see "Verify your work") and what counts as passing.
6. **What to report:** files and commits, commands run with their results verbatim, what was not done or is uncertain,
   stated plainly. No summary of success without the evidence.

**Evaluating the result.** A report is a claim, not a result. Before passing it on:

- read the diff and the commits (`git -C ~/work/<task> log/diff`), and the key files and outputs it names;
- check the gates' actual output, or rerun them; check that any number comes from `results/` with a manifest;
- check it did what was asked and only that: no unrelated edits, no invented metric, no stub that passes (invariant 10),
  nothing outside its scope;
- if it falls short, send it back with the specific problems (SendMessage to the same agent while it is under 400k
  tokens, otherwise a fresh agent with a handoff), or fix a small thing yourself and say so;
- tell the user what was verified and how, and what was not.

A manager does this for each of its workers and for the joined result; the main session does it for the manager's.

Independent pieces go out in parallel, in one message; never two agents editing the same files or clone at once. A
task that touches real hardware is briefed narrowly, never forked, never given to a manager (only the main session can
get the user's confirmation), and its output checked line by line.

## Boundaries for agents

- **Free rein:** `core/`, `analysis/`, `trainer/`, `experiments/`, `docs/`, `unity/`, `robot/`.
- **Never touch:** `results/` (append-only — write new directories, never edit old ones),
  `unity/TeleopVR/Library/`, `unity/TeleopXR/Library/`, `build/`, anything gitignored.
- `robot/ros/` is code like any other, but deploying it (`just deploy-ros`) restarts the servo
  driver, and `RelayProtocol.cs` and `relay_protocol.py` must change together (a golden file pins them: `just gen-relay-golden`). Nobody being at the
  robot does not by itself block commanding real hardware (moving the arm, restarting the servo
  driver), but double-check first: say what will move and how far, and get the user's confirmation
  that the arm's workspace is clear before sending it (see "Testing the real robot").
- **Changes under `unity/Teleop.Bridge/` want human review** — not because
  of where they are edited, but because that is where real I/O, XR devices and hardware live, and
  `just bridge-check` compiles against stubs so it cannot catch anything about scenes, prefabs or
  rendering. An IL2CPP build is the only real check.
- **Pull before starting, and before opening Unity.** Each project's `Packages/manifest.json` links
  Core and Bridge by relative path, so a Core change on `main` changes the Unity build the moment it is on
  disk — open the editor against a stale tree and you will debug a mismatch git already resolved.

  ```bash
  git fetch && git log --oneline HEAD..origin/main   # empty == nothing incoming
  ```
- Work on a branch and reach `main` through a PR. Never `git commit --amend`, rebase, or rewrite
  history. Do not `git push`, open a PR, or tag unless asked — when asked, that request is
  sufficient authority and no further confirmation is needed.

## Environment

**Two environments, and a path or a `dotnet` invocation that works in one may not work in the
other.** `core/` and `analysis/` can be developed and verified anywhere; Unity, the headset and the
JetRover need the Windows side. This section is about what each environment can *do* — it is not an
ownership rule, and there is no longer a restriction on where any directory may be edited.

### Linux — `core/`, `analysis/`

- Native Ubuntu on ext4, its own clone at `~/Projects/teleoperation`. Shell is zsh. There is no
  `/mnt/c`, no WSL interop, and no Unity — so `unity/` can be *edited* here but not opened, and a
  change to it is unverified until an editor sees it.
- `dotnet` here is the **Linux** SDK, installed normally. The Windows side's "never install the
  Linux SDK" rule does not apply: that rule exists because two SDKs sharing one working tree's
  `build/`/`obj/` churn each other, and this clone is never touched by a Windows `dotnet`.
  Absolute paths work; none of the `wslpath` handling below applies.
- `git-lfs` must be installed before any working-tree-modifying git command, or LFS-tracked
  binaries get written as pointer text files. The LFS payloads are Unity assets only, so leaving
  them unfetched here is fine — but the filter has to exist.
- `core/Teleop.RobotHost.Tests`' Unix-domain-socket tests are gated by `LinuxOnlyFactAttribute`,
  so they **run here and skip on Windows**. This is the only box that exercises them.

### Windows — Unity, the headset, hardware testing

- Repo lives on NTFS at `C:\Users\andre\Projects\teleoperation` (required — Unity is a
  Windows app and cannot open a project over `\\wsl$\`). Reached from WSL as
  `/mnt/c/Users/andre/Projects/teleoperation`.
- Shell is zsh under WSL, but `dotnet` is the **Windows** SDK, reached via a wrapper at
  `~/.local/bin/dotnet`. Never install the Linux SDK *on this machine* — two SDKs sharing
  `build/` and `obj/` cause rebuild churn and restore errors. That is a constraint on this
  machine's shared tree, not a rule about who may change what. Pass relative paths only; WSL
  translates the CWD for Windows processes but not arguments. Use
  `$(wslpath -w <path>)` if an absolute path is unavoidable.
- Unity, `adb`, and Unity CLI builds run on the Windows side. `git` and `git-lfs` are
  installed in WSL; never run a working-tree-modifying git command from a shell
  without `git-lfs`, or LFS-tracked binaries get written as pointer text files.
- **Unity 2022.3.46f1** (TeleopVR) — C# 9, API Compatibility Level `.NET Standard 2.1`. Sentis
  requires 2023.2+, so on-device ML inference goes through `IInferenceBackend`. ADR 0025 (the
  Phase 7 backend decision) chose plain C# in Core (`Inference/MlpBackend.cs`), no package and no
  Sentis; the learned joint predictor runs that way on the headset. Do not write
  `using Unity.Sentis` anywhere, the Unity 6 project included.
- **Unity 6000.6.4f1** (TeleopXR, ADR 0016; Android XR needs ≥ 6000.3.6f1) — also C# 9 / .NET
  Standard 2.1 (`-langversion:9.0` confirmed in its build). Galaxy XR
  is tested from the editor with Android XR **Direct Preview** over USB-C (Windows 11), the Link
  equivalent. Each `just` recipe that runs Unity names its editor and refuses while that
  project's editor is open.

### Both

- CI runs on Linux and paths are case-sensitive there, as they are on native Linux. NTFS is
  not, so a casing mismatch may work in Unity and fail everywhere else. Match on-disk casing
  exactly.
- Core's `netstandard2.1`/C# 9 constraint (invariant 6) comes from the Unity editor and binds
  **everywhere**. Code can compile and test green under the Linux SDK and still break the headset build; `audit` plus invariant 6's
  banned-feature list is the headless approximation, not a guarantee. An IL2CPP build is the
  only real check.

## Traps that have bitten this repo before

- **`bin/`/`obj/` inside the package folder.** `Directory.Build.props` redirects MSBuild
  output to `core/../build/`. If you see duplicate type definitions in Unity, something wrote
  a DLL into `core/Teleop.Core/`. Don't add output paths to the csproj.
- **`.meta` files inside `core/Teleop.Core/`.** Unity writes these into local packages. They
  are tracked on purpose. Do not delete or gitignore them.
- **Coordinate handedness.** Core is ROS convention: right-handed, Z-up, X-forward.
  Conversion happens *only* in `Bridge/CoordConversion.cs`. A second conversion site produces
  bugs that look exactly like prediction error.
- **Squash-merging a branch that produced results** makes the SHA in `manifest.json`
  unreachable. Tag before running anything citable.

## Vocabulary

- **horizon** — how far ahead a predictor is asked to extrapolate, in ms.
- **playout** — the moment a received sample is consumed for rendering or actuation.
- **correction cost** — magnitude/rate of visual correction after truth arrives. The
  nausea proxy, and the counterweight to prediction aggressiveness.
- **plant** — the robot being commanded (`IRobotPlant`): Unity physics, a Core rigid-body
  approximation, or real hardware.
- **golden log** — a committed `.tlog` in `core/testdata/` that tests replay against.

Metric definitions are in `docs/metrics.md`. Never invent a metric; if it isn't defined
there, add the definition in the same PR.
