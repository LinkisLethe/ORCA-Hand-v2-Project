# Right-hand tracking and following

The official `orca_teleop` tracker and RMSprop URDF retargeter run in a separate
Conda environment. They emit targets over private pipes and never create a hardware
sink. The desktop translates targets through the unchanged legacy velocity controller
and its confirmed endpoint limits. The interface,
models and bridge support the right hand only.

## Workflow

1. Open **Hand tracking**, select the camera index and click **Start tracking**.
   Opening the page does not start the camera or enable motors.
2. Allow a few seconds for loading. Keep the right hand visible while the retargeter
   collects 30 valid frames for hand-scale calibration. This emits no targets and
   does not calibrate the physical motors.
3. Inspect the image and 16 finger targets, including spread and thumb base joints.
   The wrist is excluded.
4. Mark both endpoints and directions in Limit calibration. Inspect the new
   Motor / Mapping column: only Ready joints will move. Check the confirmation
   and click **Enable following**. There is no separate limit-monitoring switch.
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

`vision/legacy_follow.py` reads the same `commissioning_limits.json`,
`manual_directions.json` and original references as Joint control. Partial marks
and unknown directions exclude that motor. The official URDF produces 16 finger
angles; wrist motor 1 remains manual. No calibration records are rewritten.

The adapter normalizes each model angle across the configured joint ROM and maps
it to the confirmed circular motor arc, retaining 35 counts of clearance at each
end. Increasing flexion maps toward the endpoint labelled Inward. This is a
normalized pose mapping, not a measured joint-angle transmission ratio. It does
not require `calibration.yaml` or the older position-mode hardware confirmation.

Spread joints and custom direction labels are excluded until their high-angle
direction is explicitly specified in `vision_legacy_mapping.json`. For example,
after observing that increasing model angle corresponds to the saved Right label:

```json
{"index_abd": {"direction_at_max": "Right", "min_deg": -25, "max_deg": 30}}
```

The range defaults to the hand configuration's joint ROM. The label must exactly
match a saved endpoint. Empty `{}` keeps automatic Inward/Outward flexion mappings.
Do not infer Left/Right signs for spread joints from their motor numbers.

`joint_adjustments` in `upstream_teleop.json` supports per-joint `gain`, `offset_deg`,
`min_deg` and `max_deg`. The default maps same-named joints directly in degrees:

```json
{"joint_adjustments": {"index_mcp": {"gain": 1.0, "offset_deg": 0.0}}}
```

Targets start at the measured motor position mapped back into the model range.
They update at 20 Hz with 0.15-second smoothing and a model-angle rate limit of
30 degrees/s. Each selected motor uses an original `StepController` on the shared
bus. Nonzero commands use the original speed 60, acceleration 30 and initialization
order; near-limit slowdown remains 30 counts/s. An 11-count target deadband avoids
hunting. Each motor halts at its target or its existing boundary independently;
reversing away from a boundary is allowed. Cross-zero arcs retain their confirmed
direction; the adapter never substitutes the shortest encoder path.

The old current/rise/stall profile and position-mode gates are not used by this
desktop path. `legacy_motion.py` and `legacy_control.py` remain unchanged. The
older `FollowBridge` is retained for API compatibility, but the desktop constructs
`LegacyFollowWorker`. A visual liveness wrapper checks freshness immediately before
nonzero speed writes without altering the underlying serial commands.

The receiver validates session, increasing sequence, right-handedness, `deg` units,
the complete 16-joint set, finite values, confidence and original capture time.
Inference and transmission count toward the default 0.35-second timeout. Frames are
never re-timestamped or replayed. This timing protocol is for processes on the same
computer, not a cross-machine network.

Hand loss, process exit, invalid communication, stale frames, a missing UI heartbeat
for 0.35 seconds or a controller error stop following and release controlled torque.
Changes to endpoint or mapping files during following also stop it; re-enable to
load the updated records. The connection page automatically shows saved limit
readiness, without opening a second serial sampler.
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
