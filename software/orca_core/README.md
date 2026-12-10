# ORCA Core / STS3215 control desk

Python control software for the project's right-hand ORCA assembly: 16 finger
motors and one wrist motor, driven by STS3215 servos. The English desktop brings
together connection management, manual jogging, endpoint calibration, saved
poses, camera hand tracking, gesture learning, and Rock Paper Scissors.

This directory is included in the project repository; it is not a submodule.
The general ORCA Core API and its other supported motor/sensing backends remain
available alongside the project's desktop application.

## Start here

| Task | Documentation |
|---|---|
| Understand the code and configuration | [Code guide](docs/code-guide.md) |
| Use the desktop and saved poses | [Desktop operation guide](docs/desktop-guide.md) |
| Calibrate and move joints | [Joint control](docs/joint_control.md) · [STS3215 operation](docs/sts3215.md) |
| Install and diagnose camera tracking | [Vision guide](docs/vision.md) |
| Inspect demonstration mappings | [Demonstration guide](docs/demonstration.md) |
| Consult archived SCS225 experiments | [Legacy archive](legacy/scs225/README.md) |

## Install and launch on Windows

Install Git and Miniconda or Anaconda. In Anaconda Prompt:

```bat
git clone https://github.com/LinkisLethe/ORCA-Hand-v2-Project.git
cd ORCA-Hand-v2-Project\software\orca_core
conda env create -f environment.yml
conda activate robot_project
python scripts/configure_environment.py
python -m pip check
python scripts/check_checkout.py
python -X utf8 -m orca_core.launcher --help
```

A plain clone selects the default branch. For a delivered review version, select
its branch or commit before installing; ZIP users should select the same branch.
For an existing environment, use
`conda env update -n robot_project -f environment.yml`.

The commands above do not connect motors or open the camera. When ready to
operate the hand, run `start_orca.bat` or double-click `start_orca.pyw`.
Launching the desktop automatically attempts a serial connection and may move
to a selected connection pose. Its default configuration is
`configs/sts3215-right/config.yaml` with automatic port discovery at 1,000,000 baud.
The shipped endpoint, direction, and pose data belong to this hand; verify and
calibrate another assembly before moving it.

Environment registration writes this computer's interpreter paths to the ignored
`orca_environment.local.json`. Subsequent double-click launches use that file.

### Camera tracking and the game

Install the separate vision runtime once, from `software/orca_core/`:

```bat
conda activate robot_project
python scripts/setup_upstream_teleop.py --prefix .conda-teleop
conda run -p .conda-teleop python -I -X utf8 scripts/upstream_teleop_worker.py --settings upstream_teleop.json --check
```

Installation downloads pinned sources, packages, and model assets. The check
does not open a camera or connect motors. See the [vision guide](docs/vision.md#installation-and-diagnostics)
for diagnostics and optional collision geometry. Camera preview can run without
a robot. Continuous following requires explicit enablement; the wrist remains
manual. `vision_collision.json` currently disables the optional collision gate,
whose geometry and physical measurements still need validation.

## Develop and validate

Run these commands from this directory with `uv` installed:

```sh
uv sync --locked --group dev
uv run python scripts/check_checkout.py
uv run python -X utf8 -m orca_core.launcher --help
uv run pytest tests/ -n0
```

The suite uses mocks; some Tk checks require a graphical session. Use
`uv run pytest tests/` for parallel execution. A narrower desktop check is:

```sh
uv run pytest tests/test_checkout.py tests/test_launcher.py tests/test_startup_checks.py tests/test_commissioning.py tests/test_sts3215_client.py -n0
```

After committing, run `uv run python scripts/check_checkout.py --git` to check
that shared runtime files are tracked and committed. It does not verify a
GitHub push, downloaded models, or physical motion. Hardware movement needs
separate supervised verification.

## Repository layout

| Path | Purpose |
|---|---|
| `orca_core/` | Installed Python package: desktop, control, vision, hardware, and API |
| `configs/sts3215-right/` | Shared configuration and calibration records for the project hand |
| Root JSON/TXT files | Shared motion, vision, and endpoint references; ownership is documented in the [code guide](docs/code-guide.md#configuration-and-data-ownership) |
| `scripts/` | Setup, diagnostics, calibration, and command-line entry points |
| `tests/`, `examples/`, `tools/` | Regression checks, API examples, and maintainer utilities |
| `docs/` | Operation and development documentation |
| `legacy/scs225/` | Archived experiments, outside the installed package |

Keep calibration and curated poses in Git. Local interpreter paths, speed
overrides, model downloads, caches, and generated logs stay local. Do not delete
`.cache/upstream` or `.cache/collision_reference` as routine cleanup: they supply
installed vision dependencies and geometry. The [desktop guide](docs/desktop-guide.md)
contains the full operating instructions and control limits.

## License

The ORCA Core code retains its [MIT license](LICENSE). The project also retains
the [ORCA UI reference license](../../docs/references/LICENSE-orca-ui.txt).
