# RM27 autonomous micro-UAV development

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
Return-to-dock and precision landing below belong to historical baselines, not the
new season's mandatory deliverables. Traditional/RL allocation remains a research
choice. Detailed algorithms/hardware tasks are scheduled separately by the user.

Component responsibility: Firmware interfaces, external-state admission, control
handover and SITL transport. The 2026-10-30 interface batch below exercised
ODOMETRY/CTBR packet adapters without starting firmware. Later recorded SITL
results have their own firmware, plant and source identities; the original
packet-only scope does not supersede those separately authorized experiments.

Integration source when in the parent checkout: [../../docs/INTEGRATION.md](../../docs/INTEGRATION.md). The local `interface_worker.py` is a JSONL test endpoint; it does not qualify the underlying estimator/controller.

## Local cross-process interface contract

Run `python -u -m interface_worker` from this repository's root using its isolated
Python environment. Input/output is one JSON object per line; stderr is diagnostic.
Envelope: `version: 1`, `source: coordinator`, increasing integer `seq`,
`input_kind: synthetic`, `kind`, and object `payload`. `kind: hello`, payload `{}`
returns actual loaded source paths and dependency versions. Replies echo kind/seq,
identify this component, and contain `ok` with payload or typed error. Other input
provenance labels are intentionally refused by this synthetic acceptance endpoint.
The application schema below is owned by this repo; JSONL is not the final vehicle bus.

`kind: register` supplies explicit Registration (parent/child frame, clock,
rotation_ned_parent, translation_ned_parent, rotation_child_frd) and max_age_s.
`kind: localization` reconstructs the native LocalizationEstimate and runs
OdometryAdapter using receiver now_ns. `kind: ctbr` supplies action=[N,FLU rad/s×3],
frame=FLU, units=[N,rad/s], time_ns and maximum_collective_N; PX4Adapter/ForceMapping
perform FRD conversion and force normalization. Replies contain locally encoded
and decoded MAVLink ODOMETRY/SET_ATTITUDE_TARGET plus bytes_hex. No UART/network
output or firmware starts. Simulation admission is restricted to the explicitly
registered mujoco_simulation clock, with flight_qualified=false. Missing mapping,
unknown scale/time evidence and insufficient localization are refused.
Dependencies include pymavlink 2.4.49; the existing adapter path uses MuJoCo 3.12.0.


日常啟動與查看指令：[START_HERE.md](START_HERE.md)（繁體中文速查表）。

PX4 v1.17.0 migration implementation and actual simulation results:
[PX4_MIGRATION_STATUS.md](docs/PX4_MIGRATION_STATUS.md). The current
[R&D migration criteria](docs/PX4_MIGRATION_SCOPE.md) require a reproducible
complete simulation chain and correct interfaces while the vehicle design is
provisional; precision/reliability qualification remains later research. The independent
PX4 worktree contains the 150 g target model, HIL bridge, estimator-guided
micro-flight, contact recovery, rendered image inputs and native OpenVINS
evaluation and complete image-guided missions. The revised R&D migration is complete in the independent worktree;
[closeout evidence and limits](docs/PX4_MIGRATION_CLOSEOUT.md) and
[supported PX4 workflow](docs/PX4_SIMULATION.md) describe the daily entry.

[Historical MaixCAM2 / AXMODEL replay](docs/PX4_GREEN_REPLAY.md) preserves the
earlier compiled-model experiment and its failures. The nested MaixCAM2 source,
MaixCDK tools, AXMODEL models and later author updates are historical material
(2026-11-23), not a current development or waiting dependency. In the integration
checkout, active vision belongs to [RK3576 Tracking](../rm27_tracking_rk3576/README.md)
and [Onboard](../../onboard/README.md); those components are not bundled in a
standalone PX4 clone.

The Ver2 aircraft used in the SITL baseline is maintained in the separate runtime package
`rm_mjcf/rm27_drone_mjcf/` from the main project. The PX4 worktree has a
separate [Ver2 model and short SITL trial record](docs/PX4_VER2_TRIAL.md):
150 g, approximately 114 × 114 × 45 mm, with allocator geometry read from
the compiled model. That short synthetic-EV trial does not transfer the older
full-mission evidence to Ver2.
Continuous VIO research belongs to `rm27_vio`; map recovery research belongs to `rm27_slam`.

The historical RoboMaster simulation baseline covers departure, plate contact,
recovery and return to the assigned dock slot. The current mission studies visual
plate localization and controlled contact at a prescribed attitude, followed by
separation and recovery. The green light is a localization landmark.

The root project owns integration and experiment configuration; existing
simulator and upstream repositories remain independently versioned. Read the
[integration contract and status](docs/INTEGRATION.md) first. The full directory
ownership and migration map is in [docs/REPOSITORY_MAP.md](docs/REPOSITORY_MAP.md).
Evidence: [dock validation](docs/DOCK_VALIDATION.md) and
[preliminary base CAD inventory](docs/BASE_AUDIT.md).
Competition constraints and source hashes are tracked in the
[rulebook baseline](docs/RULEBOOK_BASELINE.md).
The base audit also includes commands for a separate static CAD preview.
Current real-aircraft parts and pending measurements are tracked in the
[real-hardware baseline](docs/REAL_HARDWARE.md). `docs/archive/chatgptre.md` is retained as
historical conversation context only and is not a current specification.

## Reusable local PX4 SITL transport

`Runtime(..., actuator_recorder=callback)` optionally reports each completed
motor application interval, including startup zeros. It preserves the existing
`advance` path and reports decoded normalized controls, original HIL source
identity/time, simulation interval and host boundaries. It does not reconstruct
rotor state or infer a clock mapping. Callback errors propagate after application;
callers own bounded storage and cleanup. Sim's first-flight fixture uses this
hook for its full applied-command prefix. Rebuild into a new isolated wheel when
using that fixture; an older installed 0.1.0 wheel lacks the keyword. No new flight
or hardware qualification follows from the recorder's software tests.

The independent Sim repository can install `rm27-px4-sitl` 0.1.0 and import
`rm27_px4_sitl.runtime.Runtime`. The wheel packages the existing runtime,
HIL sensor/actuator bridge, control packet adapters, build verification and
numerical flow sensor under a separate namespace, with `diagnostic`, `ekf`, `flow`, `mtf` and `combined`
profiles. It includes no flight mission or target-processing modules and does
not install the parent `rm27` package. Sim owns scene composition, takeoff/hover
orchestration and passive camera recording; the existing backend source remains
owned here. Legacy `rm27.autopilot.px4` imports continue to work.

`flow_no_mag` and `mtf_no_mag` derive the same controller parameters from `flow`
with no magnetic measurements or fusion (`SYS_HAS_MAG=0`, `EKF2_MAG_TYPE=5`).
The former retains the diagnostic 1 cm optical-flow minimum. The latter uses
an 8 cm flow minimum and a separate 2 cm–6 m range envelope, evaluated before
centimetre quantization. Flow maximum remains a conservative modeled 4 m.
These are numerical sensor profiles, not measured MTF performance. The ASM2
COM-mounted ray at rest is about 1.986 cm: the realistic profile cannot establish
ground optical-flow aiding, so the current position-controlled first-flight
script refuses to arm. Sensor configuration and the derived parameter profile
are recorded in `launch.json`. Rebuild the wheel after changing this source;
an older installed wheel does not acquire new profiles automatically.

`Runtime(..., parameter_overrides={"MC_YAW_P": 1.0,
"MC_YAW_TQ_CUTOFF": 10.0})` supports the reviewed Sim Ver2 yaw-loop experiment.
These keys accept the inclusive ranges 0–5 and 0–10 Hz, respectively. The
additional `EKF2_RNG_CTRL` key accepts **only 0**, for an explicitly declared
EV-height simulation over changing terrain; other range-fusion settings are
rejected. Distance-sensor packets still feed the existing land detector.
All values must be finite numbers, excluding booleans. Runtime copies
the input and merges it into that run's parameters and `launch.json`. The caller
must verify every expected parameter readback before arming. Checked-in profiles
remain unchanged; these overrides describe this simulation plant and are not
real-aircraft tuning instructions.
Selecting EV with `EKF2_HGT_REF=3` alone does not disable v1.17.0's default
conditional range-height aiding. An EV-only experiment must also verify in its
ULog that EV height fusion remains active and range-height fusion remains off.

Accepted telemetry exposes per-stream `source_timing` with source timestamp,
clock domain, order and receipt simulation time. Duplicates do not refresh
accepted state; a reversed source timestamp requires Runtime reconstruction.
Source-to-receipt age is not inferred across unverified clock domains.

Run from this repository using the same Python environment as Sim:

```bash
python -m pip wheel . --no-deps --no-build-isolation \
  --wheel-dir artifacts/px4-sitl-package-new
python -m pip install --no-deps \
  artifacts/px4-sitl-package-new/rm27_px4_sitl-0.1.0-py3-none-any.whl
```

Runtime dependencies are MuJoCo, NumPy, SciPy and pymavlink 2.4.49; building
the wheel also needs setuptools and wheel. The checked host environment uses
Python 3.12.3, MuJoCo 3.12.0 and NumPy 2.5.1. Always supply an explicit
`source=` path to a clean PX4 v1.17.0 checkout at
`d6f12ad1c4f70ad3230afd7d86e971421e02fef4`; its
`build/px4_sitl_default/bin/px4` and runtime `etc/` must already exist.
With the pinned checkout and its build dependencies/submodules prepared,
configure it first, then build only the firmware executable. Use the same
activated Python environment as above:

```bash
PX4_SOURCE="$PWD/artifacts/deps/PX4-Autopilot"
PX4_BUILD="$PX4_SOURCE/build/px4_sitl_default"
cmake -S "$PX4_SOURCE" -B "$PX4_BUILD" -G Ninja \
  -DCONFIG=px4_sitl_default -DCMAKE_BUILD_TYPE=RelWithDebInfo \
  -DPYTHON_EXECUTABLE="$(command -v python)"
cmake --build "$PX4_BUILD" --target px4 --parallel 4
```

This explicit target avoids the unrelated Gazebo OpticalFlow external fetch
encountered by the default ALL target. Fresh CMake configuration was checked
in a new temporary build directory; the `px4` target was actually compiled in
the runtime build directory above. An already configured checkout can use
only the final build command.
Each Runtime owns a local process and loopback-only connections, parameters,
logs and cleanup. Its diagnostic profile receives simulated IMU/barometer,
truth-derived odometry and scene-ray range. The Sim fixed-hover run uses the
existing `ekf` profile with synthetic external odometry and barometer fusion
disabled; this is truth-aided SITL, not camera navigation or aircraft qualification.

Checked locally on 2026-11-02 (America/New_York): firmware build **PASS**,
wheel/import/profile/sensor checks **PASS**, and 17 selected generic backend,
sensor-clock and flow tests **PASS** (three other cases deselected).
Evidence is in `artifacts/px4-restore-20261102/build.json` and
`artifacts/px4-sitl-package/verification.json`. The built firmware SHA-256 is
`6dd3602f0f57355688f255c9fc0458fc35504f562e0e9bbf2cd4f8db2b76fdf8`;
the checked wheel SHA-256 is
`8cc88f30fdfbf0b274cd2c223aca648ee279d8ce9c5b899e1abb908be78ea8cc`.
The [Sim repository](../rm_uav_mujoco/README.md) separately verified actual
2027-field fixed takeoff, continuous 5.004 s hover, normal LAND and automatic
disarm with this binary. Its `artifacts/sitl-camera-003/summary.json` is PASS;
467 passive RGB frames passed shared replay, with no image input to control.
All 73 expected parameters matched before arming; ULog confirms external
position/velocity/yaw fusion and normal landing disarm. This does not qualify
VIO, visual guidance, hardware or a complete field mission. No Git publication.

The updated local wheel checked on 2026-11-03 has SHA-256
`d4b1477090778242230f1455c27bc3e2b06746e5b4acc0d64edcb126e55d1951`.
Installed runtime bytes match source, packaged base profiles are unchanged, and
38 backend, timestamp-ordering and flow regression tests pass. Verification is
in `artifacts/px4-sitl-ev-height-profile/verification.json`; reproduce the source
checks without launching firmware:

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python -m pytest \
  tests/test_px4_backend.py tests/test_px4_odometry_clocks.py \
  tests/test_px4_flow.py -q
```

## Current integration

The inventory and mission commands in this section describe the retained PX4
prototype and its historical180g/150g plants. The current shared aircraft is
ASM2 v1.0.0 /142g; its separate noncontact PC first-flight integration is owned
by Sim and the parent onboard mission, with an explicit selected model/profile.
See the [Sim entry](../rm27_sim/README.md#local-first-flight-integration) and
[onboard usage](../../onboard/README.md#pc-asm2-光流測距首飛驗證). Those results do
not replace this component's pinned prototype configuration or qualify hardware.

- `configs/scene.json`: field revision, named H platform, dock placement and
  sequential mission contract.
- `configs/drone.json`: user-reported 1103 9600KV, 2-inch props, approximately
  180 g; provisional 120 × 120 mm envelope. Unmeasured dynamics are labeled.
- `configs/real_hardware.json`: historical MicoAir flight controller and PX4 v1.17.0
  firmware and sensor inventory, with unresolved installation/log fields left explicit.
- `rm27/`: CAD audit, dock conversion, scene composition, preview and single-vehicle flight gate.
- `tests/`: dock geometry, four-vehicle settling, isolated flight-interface,
  live-view state-isolation, calibration, contact, route and policy checks (459 passed, 5 skipped at closeout).
- `artifacts/`: generated models, renders and local evidence (ignored).

The dock is placed on the red H platform by default. Four separate physical
vehicle proxies occupy its slots. A separate [single-vehicle flight gate](docs/MICRO_FLIGHT.md)
uses real ArduPilot SITL for takeoff, hover, return and landing, with simulation
truth assisting precision return. The scene builder itself is a static preview.
A separate Phase 4 research experiment now reaches physical base contact and recovery through actual ArduPilot SITL with truth-assisted ego state; EKF-only contact still fails. This does not complete the accepted dock-to-dock mission or four-instance integration.
A separate [provisional base target](docs/BASE_TARGET.md) adds a green marker
and collision test patch to the existing field base without replacing it.
The [S0 batch report](docs/S0_REPORT.md) records ten independent passing dock
flights. [Calibration workflow](docs/CALIBRATION_WORKFLOW.md) provides explicit
simulation dynamics profiles, read-only DataFlash intake and contact probes.
The [staging-route experiment](docs/CORRIDOR_REPORT.md) now reaches a point
in front of the base and returns to the dock using truth-assisted SITL guidance.
This run ends without plate contact and uses truth-assisted guidance.

```bash
python -m pip install -r requirements-integration.txt -r requirements-px4.txt
# Daily complete PX4 prototype mission, in rm27_drones_px4:
python -m rm27 px4-sim doctor
MUJOCO_GL=egl python -m rm27 px4-sim run --output artifacts/px4-mission-new --instance 60
# Historical/basic component entries:
python -m rm27 build-dock --output artifacts/my-dock-scene
python -m rm27 view artifacts/my-dock-scene/scene.xml
python -m rm27.integration.check_scene artifacts/my-dock-scene/scene.xml
MUJOCO_GL=egl python -m rm27.simulation.render artifacts/my-dock-scene/scene.xml
python -m rm27 micro-flight artifacts/my-dock-scene/scene.xml --output artifacts/my-flight --instance 31
# PX4 v1.17.0 closed-loop SITL (explicit backend)
python -m rm27 micro-flight artifacts/px4-dock-150g-01/scene.xml \
  --autopilot px4 --dynamics configs/dynamics_150g.json \
  --output artifacts/my-px4-flight --instance 0
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python -m pytest tests -q
```

Add `--view` to `micro-flight` for a live MuJoCo window with flight status.
Viewing defaults to requested 1× speed; headless runs default to 5×.
Use `--speedup` to override. Closing the live window cancels the test.

Use a new build output directory. This machine uses
`/home/shiuhou/venvs/mujoco/bin/python`. CAD source expected at
`references/cad_raw/dock.STEP`; raw CAD is local and excluded from Git.
Generated XML references sibling field assets by absolute path and must be
rebuilt after moving the workspace. The converter deliberately rejects
unreviewed geometry changes rather than silently reusing obsolete colliders.

## Components and baselines

| Path | Role |
|---|---|
| `rm27/autopilot/baselines/mujoco_uav_ardupilot` | Verified G1 ArduPilot–MuJoCo baseline, commit `2369d7d` |
| `rm27/simulation/field/rmuc2026_battlefield_mjcf` | Upstream field; development scene pins `67c1327` |
| `rm27/simulation/legacy/mujoco_uav` | Standalone M0–M4 vehicle/control experiments, source-only |
| `research/astra` | Independent observation-only terminal-guidance research |
| `rm27/perception/` | Unified sensing layer: visual SLAM/localization, camera calibration, target recognition, guidance and simulator producers |
| `rm27/perception/vision/` | Historical M3C/OS04A10 / MaixCAM2 source, calibration, replay and experiment evidence |
| `docs/MIGRATION_PROVENANCE.md` | Source commits and migration records for code now under `rm27/` |
| `rm27/experiments/legacy_sitl` | Historical standalone SITL mission scripts; current root missions live under `rm27/` |

G1's historical field was `dcf1202`; its results do not certify the updated
field or the new 180 g vehicle. Each asset/controller version requires its own
regression evidence. The canonical ArduPilot dependency is under
`rm27/autopilot/vendor/`; archived PX4 and historical workspaces live outside
the repository root in `../rm27_drones_legacy/`.

For a new checkout, initialize needed components with `git submodule update --init`
and install the integration dependencies above. Ensure the field checkout is
at the revision pinned by `configs/scene.json`; builds fail on a mismatch.
Raw CAD and the rules,
photo and video supplied locally are separate source inputs; do not assume a
clone alone includes them. No hardware actuation is provided by the root CLI.

Existing research: [Astra](research/astra/README.md), [research journal](research/astra/docs/research_log.md),
[hardware evidence](research/astra/docs/hardware.md), [real experiment protocol](research/astra/docs/real_experiments.md).

The [whole-maneuver study](docs/WHOLE_MANEUVER_REPORT.md) jointly optimizes the
airborne dock-to-contact trajectory and recovery parameters, including early
thrust-direction preparation. It compares total time to held recovery against
the staged mission and transit-only time compression on the same RMUC plant.

The separate [aggressive contact/recovery laboratory](rm27/experiments/aggressive_contact/README.md)
executes continuous trajectories, physical bottom-bumper contact and recovery on
the root MuJoCo vehicle model, with paired parameter-search benchmarks. Its
[arena mission and v2 report](docs/AGGRESSIVE_CONTACT_V2_REPORT.md) reuse the
existing RMUC field and dock: airborne departure, blue-base contact, recovery,
and return near the dock, with a MuJoCo viewer. It uses truth state and direct
motor control; it does not advance the ArduPilot S2–S5 or real-flight acceptance gates.

当前研究新增 [Whole-Maneuver Teacher 报告](docs/WHOLE_MANEUVER_TEACHER_REPORT.md)：
完整场地三档连续进场／接触／恢复、同植物返航、240 次新留出比较、rate/thrust 代理与
320 条可审计 demonstrations。balanced 在本次 small/stress 各 24/24 通过，约 6.1 秒恢复确认；
仍为 truth-assisted MuJoCo 研究，未验证 SITL／视觉／真机。观看命令见 [START_HERE](START_HERE.md)。

[Whole-Maneuver Distillation](docs/WHOLE_MANEUVER_DISTILLATION_REPORT.md) 已实现并训练 BC、history、
纠偏数据和混合 student；纯动作网络在本轮未成功，learned reference + model feedback 在独立仿真测试中
保持主要 teacher 性能。包含可回放完整任务、checkpoint、数据划分、延迟／噪声 ablation 与 host runtime。

### Hybrid student Phase 3

[Architecture, ablations and deployment report](docs/HYBRID_STUDENT_DEPLOYMENT_REPORT.md):
1,698 new maneuver evaluations and a full-field round trip. On 72 fresh paired
trials, noisy 20 ms ego delay improves from 16/72 to 68/72 through causal state
propagation, analytic reference rates and model feedback. Small-noise success
remains 66/72; no claim of universal improvement. All 11 newly trained direct BC,
history and corrective MLP variants still fail their closed-loop validation.
The deployment API accepts timestamped estimates/covariance and emits body
rates + physical thrust; the MAVLink adapter is an offline prototype, with no
ArduPilot firmware or hardware validation. Root tests: 91 passed.

```bash
OPENBLAS_NUM_THREADS=1 /home/shiuhou/venvs/mujoco/bin/python -m rm27.experiments.aggressive_contact.distillation.phase3 mission --config configs/contact_phase3/deployment_selected.json --output artifacts/phase3-mission-new
/home/shiuhou/venvs/mujoco/bin/python -m rm27.experiments.aggressive_contact view --input artifacts/phase3-mission-01 --speed 1 --loop
```

The second command plays the actual recorded full-field mission. It does not
start a new closed-loop flight. The historical EGL motion GIF is recorded as
`artifacts/phase3-render-01/maneuver.gif`; it is not bundled in this checkout.

### Hybrid policy Phase 4: actual firmware integration

[ArduPilot integration and estimator report](docs/HYBRID_POLICY_SITL_REPORT.md):
actual Guided/attitude/PID/mixer control on the existing full-field MuJoCo plant.
One nominal balanced maneuver passes with privileged ego state after disabling
firmware input shaping (7.47 mm contact error, 23.03 mm margin); the paired EKF
telemetry run hits the rim (82.72 mm error). This separates interface shaping
from the remaining localization gap. SITL uses synthetic GPS, which is not the
intended onboard navigation source. Six new interface tests pass; a final root
rerun and further SITL validation were blocked by an execution-environment fault.
No hardware validation or RL. Recorded flight viewing commands are in START_HERE.

### Estimator-aware maneuver Phase 5

[Estimator requirements, commitment and non-GPS EKF report](docs/ESTIMATOR_AWARE_HYBRID_MANEUVER_REPORT.md):
254 main MuJoCo episodes and 32 actual SITL flights. A synthetic external-navigation
source now feeds real ArduPilot EKF with GPS disabled; the independent sensor-seed
holdout passes 9/12 contact/recovery tasks. This is not a camera/VIO implementation.
A paired commitment guard avoids 12 uncertain attempts but sacrifices task
availability and cannot detect an unreported localization bias. Relative frame
alignment and persistent velocity/tilt errors matter more than position RMSE alone.
The combined-error validation passes 16/16 under its explicit simulation inputs.
Root tests: 104 passed in that historical batch. The recorded non-GPS SITL
maneuver is identified by `artifacts/phase5-render-01/maneuver.gif`, which is
not bundled in this checkout.


## Shared real-camera test videos

[Shared video catalog](data/shared_vision/README.md) provides four user-supplied
real drone-camera MP4 fixtures, hashes, reported capture settings, decoding checks
and replay instructions. `data/shared_vision/` is a relative link to the shared
RM27 dataset, with one physical copy; videos are local data, not included in a
standalone clone. Keep derived test outputs separate from these inputs. See the
catalog for exposure-mapping and synchronized-IMU/timestamp limitations.

## Shared M3C and MaixCAM2 board references

Historical references only; active hardware development targets RK3576.

[Shared board catalog](data/shared_m3c_board/README.md) provides the user-supplied
M3C/MaixCAM2 schematics and 3D/mechanical files, with a SHA-256 manifest.
Use `data/shared_m3c_board/raw/` from this checkout; all local aliases share one
physical collection. Match the document to the actual board revision. Raw files
are local references supplied separately from Git clones; see the catalog for paths.

## Shared RM27 aircraft model

The current shared simulation aircraft is **ASM2 v1.0.0 (142 g)**.
For new MuJoCo work, use the **v0.1.0 collision proxy** from the
[shared aircraft catalog](data/shared_aircraft/README.md).
Existing experiments retain their pinned model and configuration.
