# Code guide

Paths in this guide are relative to `software/orca_core/`. It describes the
current entry points, module boundaries, and configuration ownership. See the
[README](../README.md) for installation and the [desktop guide](desktop-guide.md)
for operating instructions.

## Where to start

| Topic | Entry point | Continue with |
|---|---|---|
| Startup, connection, and navigation | [`launcher.py`](../orca_core/launcher.py) | `startup_checks.py`, `serial_hotplug.py`, `connect_recovery.py` |
| Manual movement and limits | [`joint_jog_ui.py`](../orca_core/joint_jog_ui.py) | `manual_control.py`, `legacy_control.py`, `legacy_motion.py` |
| Endpoint and direction calibration | [`commissioning_ui.py`](../orca_core/commissioning_ui.py) | `commissioning.py`, `manual_directions.json`, `commissioning_limits.json` |
| Saving and executing poses | [`motor_poses_ui.py`](../orca_core/motor_poses_ui.py) | `motor_poses.py`, `ConnectionController` |
| Camera following | [`vision/ui.py`](../orca_core/vision/ui.py) | `upstream.py`, `tracking.py`, `legacy_follow.py` |
| Gesture recognition and the game | [`vision/rps_ui.py`](../orca_core/vision/rps_ui.py) | `gestures.py`, `gesture_learning.py`, `rps_game.py`, `rps_motion.py` |
| General Python API | [`__init__.py`](../orca_core/__init__.py) | `hand_factory.py`, `base_hand.py`, `hardware_hand.py` |
| Serial communication and servos | [`hardware/motor_factory.py`](../orca_core/hardware/motor_factory.py) | `motor_client.py`, `sts3215_client.py`, `feetech/` |

## Runtime entry points and call paths

On Windows, `start_orca.bat` / `start_orca.pyw` select the registered Conda
environment and launch the desktop. Developers can also run
`python -X utf8 -m orca_core.launcher` directly. `launcher.main()` creates
`LauncherWindow`; `ConnectionController` manages the shared serial connection,
background connection tasks, connection poses, and cancellation.

The current desktop accepts right-hand STS3215 configurations and defaults to
`configs/sts3215-right/config.yaml`. The general API supports additional hand
variants; that does not extend the desktop's supported hardware.

```mermaid
flowchart TD
    A[Launch scripts] --> B[launcher.main / LauncherWindow]
    B --> C[ConnectionController]
    C --> D[load_hand / OrcaHand]
    D --> E[motor_factory / STS3215Client]
    E --> F[Shared serial port]
    B --> G[Manual and pose pages]
    G --> H[legacy_control / legacy_motion]
    B --> I[VisionPage]
    I --> J[Tracker / LegacyFollowWorker]
    J --> H
    H --> F
```

Manual and visual motion reuse the connected port and the movement logic in
`legacy_motion.py`. `legacy_control.bus_for()` obtains the existing serial
transport from `hand.motor_client`; callers use the bus lock. New desktop
features should reuse these control paths and confirmed limits.

## Module responsibilities

### Desktop control

`launcher.py` owns page and connection lifecycles. The `*_ui.py` modules arrange
Tk widgets and user interactions; their corresponding business modules handle
validation, background tasks, and persistence. `utils/tk_*` provides display
scaling, theming, and window cleanup. `utils/ui_language.py` retains the common
display interface; the current application uses English.

`LegacyLimits` handles confirmed travel, valid arcs crossing encoder zero, and
inward margins; `legacy_motion.py` implements movement. `commissioning.py`,
`manual_limits.py`, and `motor_poses.py` handle calibration, limit data, and named
poses. `motion_speed.py` supplies the shared speed for held jogging, pose
execution, following, and the game.

`limit_debug.py` / `limit_debug_ui.py` and `live_view.py` provide observation
tools. Diagnostic records remain separate from production parameters and do not
automatically replace motion limits. Modules named `legacy` inside `orca_core/`
are still used by the desktop; they are distinct from the `legacy/scs225/` archive.

### Vision and interaction

`vision/upstream.py` selects and manages the tracking backend; `tracking.py`
provides local tracking and shared configuration. The default upstream backend
runs through `scripts/upstream_teleop_worker.py` in a separate environment.
Installed environments and model caches are reused, and hand tracking and the
game share a resident model instance.

`vision/legacy_follow.py` maps visual joint angles to confirmed motor travel,
checks frame validity and UI liveness, smooths targets, and passes movement to
the existing controller. `demonstration.py`, `axis_calibration.py`, and
`pose_references.py` maintain demonstration and angle mappings. `gestures.py` /
`gesture_learning.py` handle recognition and local samples; `rps_game.py` manages
round state and `rps_motion.py` executes saved game poses.

`collision.py` / `collision_guard.py` provide optional collision checks. The
shipped `vision_collision.json` has `enabled: false`; geometry templates and
incomplete physical calibration do not establish verified whole-hand collision
protection. Visual following leaves the wrist under manual control. Desktop
motion retains the existing voltage, feedback, and endpoint checks and does not
use the newer current/stall profile gates.

### General API, hardware, and sensing

`hand_factory.load_hand()` selects a motor-only, joint-feedback, tactile, or
combined hand from its configuration. `BaseHand` defines the interface;
`hardware_hand.py` and `hardware_hand_sensing.py` provide implementations and
mocks. Public exports live in `orca_core/__init__.py`, with compatibility checks
in `tests/test_public_api_surface.py`. `api/api.py` is a separate HTTP frontend;
the desktop does not route commands through it.

`hardware/motor_factory.py` registers STS3215, Dynamixel, Feetech, and their mock
clients. `hardware/feetech/` contains the vendored protocol SDK.
`hardware/sensing/`, `hand_serial_link.py`, `joint_encoder_client.py`, and
`tactile_client.py` handle the connector board, encoders, and tactile data.
`control/` provides the joint-feedback loop; `maintenance/` implements tensioning,
calibration, and motor-chain routines; `kinematics/` provides kinematics. These
general modules retain compatibility and test roles even when the desktop does
not directly use them.

## Configuration and data ownership

Configuration paths remain stable for launchers, calibration references, and
saved poses. Files are grouped by ownership below.

| Category | Files or directory | Version-control policy |
|---|---|---|
| Installation and dependencies | `pyproject.toml`, `uv.lock`, `environment.yml`, `requirements-upstream.txt` | Track; desktop development and the isolated vision runtime have separate dependency definitions |
| Project hand connection and calibration | `configs/sts3215-right/`: `config.yaml`, `commissioning_limits.json`, `manual_directions.json`, `motor_poses.json`, reference poses, and angle samples | Track; these describe the current assembly and must be reviewed for another hand |
| Original endpoint references | Root `servo_records.txt`, `servo_limits.json`, `servo_debug.json` | Track; retain the original references separately from later endpoint marks |
| Shared action parameters | `motion_speed.json` | Track; the current default is 350 counts/s |
| Vision runtime and mappings | `vision_teleop.json`, `upstream_teleop.json`, `vision_legacy_mapping.json`, `vision_axis_calibration.json`, `vision_collision.json` | Track; preserve backend settings, source revisions, mappings, and collision settings |
| Demonstration and learning records | `vision_demonstrations.json`, `vision_demonstrations.before_learning.json`, `vision_demonstration_learning_report.json` | Track the curated demonstration data, pre-learning snapshot, and report for traceability |
| Newly generated shared hand settings | `calibration.yaml`, reviewed `vision_gestures.json`, and similar files | Review and track when used; do not blanket-ignore JSON/YAML |
| Per-computer overrides | `orca_environment.local.json`, `motion_speed.local.json` | Ignore; these hold local interpreter paths and speed overrides |
| Installed assets and generated records | `.venv/`, `.conda-teleop/`, `.cache/`, logs, test caches, and capture history | Ignore; rebuild with setup scripts and do not delete installed caches as duplicate source |

`orca_core/models/` contains general hand templates; this project's assembly data
belongs in `configs/sts3215-right/`. Original motor endpoints and joint-angle
calibration serve different purposes. Existing endpoint records do not establish
that all joint geometry and collision parameters have been physically measured.

## Scripts, examples, and tests

| Directory or script | Purpose |
|---|---|
| `scripts/configure_environment.py` | Register the current Conda environment for launchers without hardware I/O |
| `scripts/check_checkout.py` | Validate shared files, visual mappings, poses, and speed; `--git` additionally checks tracking and commit status |
| `scripts/setup_*.py` | Install vision runtimes, models, and optional visualization assets; see the inventory in `environment.yml` |
| `scripts/detect.py`, `check_motor.py`, `calibrate.py`, `tension.py`, and related commands | Hardware diagnostics and maintenance; review help and operation guides before use |
| `examples/` | Public-API demonstrations, recording, replay, and sequence examples |
| `tools/` | Downstream compatibility checks and URDF kinematics data generation |
| `tests/` | Regression checks for modules, protocols, configuration, control states, UI lifecycle, and public APIs |

For code and configuration validation, run from `software/orca_core/`:

```sh
uv sync --locked --group dev
uv run python scripts/check_checkout.py
uv run python -X utf8 -m orca_core.launcher --help
uv run pytest tests/ -n0
```

Tests use mocks and temporary directories; Tk tests may require a graphical
session. `-n0` gives sequential output; omitting it enables configured parallel
execution. After committing, run `uv run python scripts/check_checkout.py --git`
to verify shared runtime files are tracked and committed. It does not check
GitHub upload, installed model readiness, or physical motion.

Active CI lives in the repository root `.github/workflows/`:
`desktop-install.yml` performs the Windows installation smoke check and startup
import check; `software-tests.yml` runs mock regressions and Git delivery checks
on Linux and Windows. This directory's nested `.github/workflows/` preserves
workflows from the standalone upstream repository. GitHub does not run those
nested workflows here; change the root workflows to update active CI.

## Archive and licenses

`legacy/scs225/` retains old SCS225 dual-bus, per-finger calibration, and ROS/RViz
experiments outside the installed package. SCS225 is not registered in the
current motor factory. The repository's `software/orca_core_official` submodule
is an official-source reference; install the current desktop from this directory.
The separately downloaded `.cache/upstream` serves the isolated vision runtime.

ORCA Core retains its [MIT license](../LICENSE). The project also retains the
[ORCA UI reference license](../../../docs/references/LICENSE-orca-ui.txt).
