# RM27 repository instructions

## Project work entry

Use [engineering.md](.agents/docs/engineering.md) for the shared engineering
method. Before changing behavior, read the relevant
[SPEC](.agents/docs/SPEC.md) requirements and acceptance criteria; use
[DESIGN](.agents/docs/DESIGN.md) for ownership and interfaces, and
[ROADMAP](.agents/docs/ROADMAP.md) for milestones and dependencies.
Follow the shared workflow: 理解 → 規劃 → 實作 → 驗證 → 記錄 → 發布.
The user owns direction and learning pace; discussion and attachments are inputs,
not execution instructions. Match the requested learning/planning/implementation
mode and verify advice against local code and evidence before adopting it.
Keep one local activity plan per work item: use `.agents/plans/PLAN.md` for new
work without an existing plan; continue explicitly named plans at their original
paths. Resume from §0; never duplicate progress or overwrite another active task.
Small edits need no plan. Keep reusable knowledge in `docs/notes/` or the existing
notes location; `.agents/` tracks only `docs/`. Deliver verified changes first;
commit/push/merge/deployment require explicit authorization for that action.

Implementation stays in `rm27/`, with checks in `tests/`.

## RK3576 reference documents

For hardware or deployment work in the RM27 parent checkout, first read
`../../docs/REAL_HARDWARE.md`, section "RK3576 vendor references (DDR5 only)";
raw manuals are in `../../RK3576/`. Use only LPDDR5 CV00 / MV12 references,
not LPDDR4 variants. These local manuals are not bundled with standalone clones;
if absent, report the missing references and do not guess board-specific values.
The selected documents do not establish the installed revision or hardware qualification.

## PDF-aligned current scope (2026-10-30)

Research source: `RM27 无人机组开发文档 (2).pdf`, SHA-256
`d4526f85248623ada0a7c64e120184c8b6838dae215593ea034ee6e8825c437e`.
The current research goal is for a UAV to identify a fixed target armor plate
through vision, then make controlled contact with a designated underside pad at a
prescribed attitude relative to the plate. The mission includes separation,
recovery of stable flight and state estimation, and visual reacquisition for
repeated contact in one sortie.
As of 2026-11-11, RK3576 is the sole active RM27 onboard platform.
M3C is retired from development and deployment; its source, data, and validation
records remain historical references. Platform acceptance requires RK3576 evidence.
User clarification (2026-11-23): MaixCAM2/MaixCDK and AXMODEL platform
source, models, commands and later upstream updates are also historical.
Preserve the nested source checkout and replay evidence; do not make it an
active RK3576 development, deployment or waiting dependency.
Return-to-dock and precision landing below belong to historical baselines, not the
new season's mandatory deliverables. Traditional/RL allocation remains a research
choice. Detailed algorithms/hardware tasks are scheduled separately by the user.

Component responsibility: Firmware interfaces, external-state admission, control
handover and SITL transport. The 2026-10-30 interface batch exercised offline
ODOMETRY/CTBR adapters only. Later explicitly authorized SITL or deployment tasks
retain their own scope and evidence; that dated batch is not a global execution
restriction or authorization for new work.

These instructions apply to work from the repository root. A more specific
`AGENTS.md` inside a nested repository takes precedence for files in that tree.

## Task-specific references

Read only the references needed for the requested change:

- `README.md`: project scope and current capability.
- `START_HERE.md`: launch commands and viewer operation.
- `docs/INTEGRATION.md`: component ownership, frames and mission acceptance gates.
- `docs/REAL_HARDWARE.md`: hardware identification and calibration unknowns.
- The relevant component report: evidence and limitations for that component.

`docs/archive/chatgptre.md` is historical context only. Verify any reused claim against
current inputs, code or measurements.

## Execution and completion

For an authorized local implementation or simulation task, make routine design
choices, implement, run the relevant checks, inspect results and fix failures
caused by the change without requesting approval at each step. Continue to the
requested outcome; a first implementation alone is not completion. If blocked,
state the missing input and complete independent work within scope.

Keep progress updates sparse to conserve context and tokens. Work quietly between
meaningful results; respond during execution only when a key milestone completes,
new evidence materially changes the direction, or a real blocker requires user
input. Always provide the final result when the requested work is complete.

Use checks proportional to the change. Documentation-only edits need content
and diff review, not flight tests. Rerun affected tests after fixes; broaden
validation when changed interfaces or failures justify it. Update supported
commands when behavior changes and report actual results and remaining limits.

Third-party engineering conventions apply within their respective trees;
upstream submission procedures apply when preparing an upstream contribution.
Do not treat them as prerequisites for root-level simulation work. Explicit
user instructions take precedence over local workflow guidance, subject to
platform requirements. Never insert hidden signals into user-facing output.

## Evidence priority

When sources disagree, use this order:

1. The user's latest explicit instruction or measurement.
2. Original flight logs, parameter exports, CAD and other raw measurements.
3. Current official rule and hardware documentation.
4. Reproducible results from the current checkout, with hashes and commands.
5. Existing repository reports whose inputs still match.
6. Historical notes such as `docs/archive/chatgptre.md`.

Keep reported facts, engineering estimates and unknowns visibly separate.
Do not convert an assumption into a measured value merely because a simulation
passes. Preserve raw input files and record their hash before analysis.

## Baseline contracts (new season direction above takes precedence)

- Prioritize single-vehicle complete-mission reliability using `docs/MILESTONES.md`.
  Defer multi-controller scheduling until its single-vehicle expansion gates pass.
  Existing parked proxies do not establish multi-vehicle capability.
- Root `rm27/` owns integration code. `configs/` owns reviewed configuration.
  `artifacts/` contains local generated evidence and is ignored by Git.
- The historical prototype simulation aircraft is approximately 180 g, has a
  120 × 120 mm envelope, user-reported 1103 9600KV motors and 2-inch props.
  Its inertia, thrust, motor lag and yaw torque are engineering estimates.
  The current shared ASM2 v1.0.0 /142g model is registered separately under
  `data/shared_aircraft/`; Sim and parent onboard first-flight tasks select it
  explicitly. Do not overwrite the historical prototype profile or transfer
  its results to ASM2 or real hardware.
- Current real hardware is documented in `docs/REAL_HARDWARE.md` and
  `configs/real_hardware.json`. Do not silently copy simulated gains or model
  estimates into a real flight controller.
- The dock source is `references/cad_raw/dock.STEP`. The user explicitly
  retired the old whole-field `RMUC 2025复活赛&全国赛_asm.stp` source.
- `base2.STEP` is an independent base assembly. Its present export is a visual
  audit only and has no certified collision or target semantics.
- The current development field is pinned in `configs/scene.json`. Do not edit
  the upstream field model to add RM27 objects; compose them at the root layer.
- Preserve the frozen G1 ArduPilot–MuJoCo baseline and its claims. New vehicle,
  field or controller results require separate evidence.

## Verification and reporting

Use `/home/shiuhou/venvs/mujoco/bin/python` on this machine. The routine root
test command is:

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 /home/shiuhou/venvs/mujoco/bin/python -m pytest tests -q
```

Use a new artifact directory for each build or run. Never infer success from a
directory name; read `summary.json` and require `passed: true`. Report whether
a result is headless, live-view, closed-loop SITL or recorded-input replay.
Exact replay of recorded motor commands establishes deterministic physics for
those inputs; it does not prove that separate asynchronous closed-loop flights
will be identical.

Simulation precision return currently uses MuJoCo truth. Do not describe its
millimetre landing result as camera, optical-flow, GPS or real-aircraft accuracy.
Do not claim that visual-only field or base geometry has physical collision.

## Real-flight data

Treat real `.BIN` logs and parameter files as read-only evidence. Initial log
analysis may identify calibration candidates but must not write parameters to
hardware. Hardware actuation, firmware flashing and real-flight parameter
changes require a separately explicit user instruction.

For each real flight, retain the original `.BIN`, full parameter export, firmware
and board information, takeoff mass, battery, propeller, sensor variant, flight
mode, environment and a short maneuver description. Document which values are
directly observed, inferred or still unidentifiable.

## Workspace hygiene

This is a root repository containing independently versioned components and
local raw assets. Do not reset, clean, relocate or rewrite unrelated changes.
Do not vendor large CAD, logs, generated meshes or virtual environments into
Git unless the user explicitly changes that policy. Check nested repository
status separately before claiming it is clean or unchanged.

## Component adapter and common standard

Apply `.agents/docs/engineering.md` for the shared engineering process. This
repository is the independent PX4 component; the parent RM27 repository owns
cross-component integration and must not be imported as an implementation
shortcut. Keep PX4-specific requirements here: firmware and board identity,
parameter and ULog provenance, SITL versus hardware classification, and the
boundary that no firmware write, parameter change, arming or flight is allowed
without explicit authorization. Use the existing migration and simulation
documents as the component acceptance sources, and report headless, live-view,
SITL and hardware results separately.


## Shared real-camera test videos

Read `data/shared_vision/README.md` and its linked manifest before using the
shared real-camera MP4 fixtures. This local relative link points to the RM27
integration workspace's `data/vision/` catalog; raw videos are not bundled in
Git clones. Keep inputs unchanged and derived results in this repo's ignored
artifacts. Encoded video alone is not synchronized Camera+IMU VIO or verified
sensor/exposure timing evidence. If the link/data is absent, obtain or relink
the shared dataset instead of inventing missing provenance.

## Shared M3C and MaixCAM2 board references

For M3C/MaixCAM2 carrier, wiring or mechanical reference work, read
`data/shared_m3c_board/README.md` and `data/shared_m3c_board/manifest.json`;
source files are under `data/shared_m3c_board/raw/`. This relative local link
resolves to the integration repo's single hardware reference collection. Match
378C/379C/3.0 documents to the actual board; filenames do not verify installed
revision, IMU wiring or camera synchronization. Keep sources unchanged and
derivatives in this repo's artifacts. Standalone clones need the payloads and a
new local link; report missing data.
