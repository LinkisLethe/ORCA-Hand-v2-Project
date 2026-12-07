# Right-hand tracking and following

The official `orca_teleop` tracker and RMSprop URDF retargeter run in a separate
Conda environment. They emit targets over private pipes and never create a hardware
sink. This project retains the STS3215 driver, limits and protection. The interface,
models and bridge support the right hand only.

## Workflow

1. Open **Hand tracking**, select the camera index and click **Start tracking**.
   Opening the page does not start the camera or enable motors.
2. Allow a few seconds for loading. Keep the right hand visible while the retargeter
   collects 30 valid frames for hand-scale calibration. This emits no targets and
   does not calibrate the physical motors.
3. Inspect the image and 16 finger targets, including spread and thumb base joints.
   The wrist is excluded.
4. Complete physical calibration and protection, check the confirmation and click
   **Enable following**.
5. Stop camera, stop following, clear confirmation, leave the page, disconnect or
   close the application to stop following.

The selected backend is the official RMSprop URDF retargeter. The upstream default
`adaptive_analytical` requires `pin>=3.8`, unavailable from the configured pip source
for this Windows/Python 3.10 installation. Unrelated simulator, headset and glove
components are not installed. The adapter detects up to two hands and only accepts
one confident right-hand match, using official world-landmark extraction.
An earlier left-hand detection cannot overwrite right-hand targets. Ambiguous
multiple right hands pause output.

## Physical mapping and protection

`vision_teleop.json` keeps `hardware.confirmed: false` until physical verification.
Connect a calibrated STS3215 right hand and check direction, zero and range for all
16 joints. Official v2 configuration and URDF files describe kinematics, not the
actual assembly calibration.

`joint_adjustments` in `upstream_teleop.json` supports per-joint `gain`, `offset_deg`,
`min_deg` and `max_deg`. The default maps same-named joints directly in degrees:

```json
{"joint_adjustments": {"index_mcp": {"gain": 1.0, "offset_deg": 0.0}}}
```

Configure every motor in `hardware.position_limits_counts` with measured clearance
and no zero crossing, plus measured `load_protection`, `torque_limit_raw` and
`position_speed_counts_s`. Set `confirmed` only after checking these values, reload
settings and restart tracking. Recorded endpoints and marks are references, not
automatic calibration. See [STS3215](sts3215.md).

Control starts at measured joint angles, then smooths targets and sends at 20 Hz,
with a default joint speed cap of 30 degrees/s. Bounds intersect mapping bounds with
calibrated ROM; encoder limits and fault latches remain enforced below.

The receiver validates session, increasing sequence, right-handedness, `deg` units,
the complete 16-joint set, finite values, confidence and original capture time.
Inference and transmission count toward the default 0.35-second timeout. Frames are
never re-timestamped or replayed. This timing protocol is for processes on the same
computer, not a cross-machine network.

Hand loss, process exit, invalid communication, stale frames, a missing UI heartbeat
for 0.35 seconds or driver faults stop following and release controlled torque.
Re-arm manually to resume. UI unresponsiveness stops following even if the tracker
continues producing images. Closing or CLI Ctrl+C cleans up tracking and the camera.
Windows Job Objects contain descendants after a forced exit, but forced termination
cannot guarantee torque-release commands reach hardware.

## Installation and diagnostics

`orca_environment.local.json` holds `conda_prefix` and `teleop_conda_prefix`.
Source revisions are pinned in `upstream_teleop.json`; third-party dependencies are
pinned in `requirements-upstream.txt`. From a Conda-enabled terminal:

```powershell
python scripts/setup_upstream_teleop.py --prefix C:\anaconda\envs\orca_teleop
```

The installer downloads pinned source, verifies Git blob hashes, creates a separate
Conda environment, installs packages and checks model loading. It does not create a
venv or replace the main driver. Sources and right-hand URDF files are cached under
`.cache/upstream`.

Checks without opening a camera or serial port:

```powershell
conda run -n orca_teleop python -I -X utf8 scripts/upstream_teleop_worker.py --settings upstream_teleop.json --check
conda run -n robot_project python -X utf8 -m pytest tests/test_upstream_bridge.py tests/test_vision.py -n0
```

`.cache/upstream_teleop.log` is overwritten on each start. The optional upstream
integration test uses a public Google image and skips when assets or environment
are absent. A 40-frame check produced ten fresh 16-joint outputs after 30 calibration
frames. Actual camera and mechanical motion remain unverified.

The bridge does not save or upload frames; images travel through local pipes.
Third-party libraries may perform telemetry. Explicit `tracker_backend: "local"`
selects the older ten-joint geometric estimator. The default is `"upstream"`, with
no silent fallback.

Pinned sources: [orca_teleop](https://github.com/orcahand/orca_teleop/tree/0a6b459b1f387cc2eafe1025930cc04daee47d40),
[orca_core](https://github.com/orcahand/orca_core/tree/4d7cd9a3820a5b566023d92d99c67e6305c0c3a4),
[right-hand URDF](https://github.com/orcahand/orcahand_description/blob/78580a550c30cf03e3d984380227eeeca4d06b26/v2/models/urdf/orcahand_right.urdf).
