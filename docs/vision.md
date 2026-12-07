# Right-hand tracking and following

The official `orca_teleop` tracker and RMSprop URDF retargeter run in a separate
Conda environment. They emit targets over private pipes and never create a hardware
sink. The desktop translates targets through the legacy velocity controller
and its confirmed endpoint limits; collision-gated mode adds feedback checks and
a lower speed command. The interface,
models and bridge support the right hand only.

## Workflow

1. Open **Hand tracking** to start the camera automatically. The application
   preloads the official models in a separate process after startup, without
   opening a camera. Page entry sends the selected camera index to that process.
   If opening fails, select another index and click **Retry camera**.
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

Leaving the page stops following and closes the camera while retaining the loaded
models in the same process. Returning opens only the camera; it does not reload
the models. Frames from earlier camera sessions are discarded.
**Stop camera** stays stopped while the page remains open; **Retry camera** or
re-entering the page starts it again. Reloading settings or closing the application
fully shuts down the worker; reloading then starts fresh models and the camera.
Camera startup never enables motor following automatically.

The selected backend is the official RMSprop URDF retargeter. The upstream default
`adaptive_analytical` requires `pin>=3.8`, unavailable from the configured pip source
for this Windows/Python 3.10 installation. Unrelated simulator, headset and glove
components are not installed. The adapter detects up to two hands and only accepts
one confident right-hand match, using official world-landmark extraction.
An earlier left-hand detection cannot overwrite right-hand targets. Ambiguous
multiple right hands pause output.

## Physical mapping and protection

### Inter-finger collision gate

#### V1000 CAD audit and supervised angle sampling

`scripts/audit_v1000_joint_axes.py` resolves exact cylindrical surfaces from the
pinned V1000 STEP parts. All 16 joint axis lines match on both parent and child
parts within 0.05 mm. The supplied 3MF's 16 finger solids also match the V1000
geometry: normalized vertex overlap exceeds 99.9% at 0.001 mm rounding, and the
print/component transforms are rigid (no scale or mirror). Slicer modifier cubes
are excluded. The report is `.cache/collision_reference/joint_axes_report.json`.
Axis-line matching does not by itself establish axial assembly position, zero
phase, skin thickness or printed tolerances.

The audit generates `.cache/collision_reference/v1000_collision.urdf`. It keeps
the reference skin collision pieces and adds the actual V1000 solid meshes in
their audited local frames; the runtime bounding boxes fully contain their
triangles. The original reference boxes under-covered some V1000 solids by up to
about 0.96 mm, so this coverage correction is separate from the 1 mm clearance.
The original retargeting model is not modified. Full hardware verification remains
false; completed CAD axis and solid coverage checks have their own configuration
fields.

The user elected to retain 1 mm clearance and a 0.35 s horizon without further
measurement. `parameter_validation` records that decision. The motor speed bound
uses a configurable **assumption** of 60 counts/s (twice command cap 30), not a
measured maximum; the status identifies it as assumed. A future measured bound
can override it via `measured_speed_bound_counts_s`. This assumption is not a
guaranteed worst-case bound.

`scripts/sample_finger_angles.py` is a supervised console session, not an automatic
sweep. Running it without `--connect` prints usage and opens no serial port. For a
session, disconnect the desktop/other serial owners first, then run:

```powershell
python scripts/sample_finger_angles.py --connect
```

The assistant can keep this process open and issue one command at a time while
the operator supplies approximate angles. No command is queued automatically.
Commands are `select index_mcp`, `jog +`, `jog -`, `capture`,
`record TOKEN DEGREES`, `samples`, `export`, `release`, and `quit`.
Selection only reads configuration. A jog moves one selected motor one small
encoder step (about 11 counts, **not** one degree of finger motion), at command 30,
within the existing safe arc and margins. It then stops; it does not sweep to an
endpoint or move the other joints. The operator judges clearance during sampling;
the not-yet-calibrated geometric guard cannot protect these manual jogs.

`capture` verifies the joint is stationary and returns an encoder count and a
token. `record` accepts the operator's angle only for that token, rechecks that
the joint has not moved, and records `source: user_estimate` and approximate
accuracy. Movement, joint change, release or 90 seconds of console inactivity
invalidates the capture; inactivity releases the selected motor. EOF, quit and
interrupt also release it. Raw samples go to the hand's `vision_angle_samples.json`;
existing endpoint files are untouched. `export` validates monotonic interpolation
and unchanged endpoint signatures, merges completed joints into the collision
configuration, and leaves verification flags unchanged. Duplicate/flat estimates
are retained as raw observations but cannot silently produce an invalid mapping.

`vision_collision.json` enables the new inter-finger gate. The supplied configuration
deliberately prevents hardware following until the V1000 model match and measured
encoder-to-angle data are available. Camera preview remains available. Do not mark
the model verified merely because the downloaded files exist.

The user's print project is `ORCA_v1000_NB_Right_P1S.3mf`, based on hardware commit
`a5743dc54612371127ba8503d928ba3a6436c2d8`, with N-B base replacements. The pinned
official description used for retargeting is newer. `scripts/setup_collision_models.py`
downloads checksum-verified official meshes and the V1000 finger/palm source files.
`scripts/check_collision_models.py` checks the inventory and writes a dimensional
comparison to `.cache/collision_reference/check_report.json`. The official meshes
are reference geometry, not a verified exact match to this V1000 print. Similar
bounding dimensions do not establish matching joint axes, skin, or assembled pose.

The collision gate encloses each official convex mesh in an oriented bounding box,
which can conservatively reject some non-colliding poses. It checks every pair of
different fingers, including joints excluded from visual following. It does not
check finger/palm, within-finger contact, objects, the wrist or the modified N-B base.
`check_path` includes inflation between interpolated samples; the live gate instead
checks a conservative reachable region for the next motion window, covering
independent motor movement rather than assuming all motors move in synchronization.

Before each guarded batch, motors are halted, all 16 finger encoders are read, and
the reachable region is checked. Unsafe batches remain halted. Allowed batches use
a speed command capped at 30. Existing endpoint margins, stale-frame rejection and
manual re-arming remain active. Feedback age is measured from the start of the read
batch and rechecked before nonzero writes. This is a software check, not a certified
real-time stop: serial/OS delays, mechanical compliance, calibration error and
external movement can exceed its assumptions.

Existing `commissioning_limits.json` and `manual_directions.json` are still read to
define the safe circular encoder arc. The operator confirmed these endpoints were
early safe stops, **not physical joint angle extrema**. They must not be assigned
the URDF ROM endpoints. Each of the 16 joints instead needs `joint_samples`, a list
of at least two objects with `position_counts` (integer encoder count) and
`angle_deg` (measured angle in that URDF joint's coordinates). Additional samples
should capture nonlinear transmission. Samples must be strictly monotonic along
the confirmed arc. The guard refuses extrapolation; commands are bounded by both
measured coverage and the existing safe encoder limits. No saved endpoints are
overwritten. A reverse-moving motor is handled by decreasing measured angles.

Before activation, verify geometry/joint frames and enter the report's digest as
`verified_model_sha256`; set `hardware_match_verified` only after this verification.
An upper encoder speed bound measured for commands up to 30 can be entered as
`measured_speed_bound_counts_s`; otherwise the explicitly labelled configured
assumption is used. Choose clearance, feedback lease and motion horizon
to cover model/measurement uncertainty, full read/write latency and stopping delay;
the initial numerical values are provisional, not hardware validation. The horizon
must exceed the feedback lease. Simply lowering the requested speed does not prove
a proportionally smaller actual speed, so the gate always uses the measured bound.

Legacy configurations without a collision file retain their old unguarded behavior;
`enabled: false` explicitly disables the gate. The distributed configuration enables
it and cannot enable following with the missing evidence. There is no automatic
escape motion from an already-overlapping pose.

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
pinned in `requirements-upstream.txt`. After the README's desktop installation,
run these from the repository root in Anaconda Prompt:

```powershell
conda activate robot_project
python scripts/setup_upstream_teleop.py --prefix .conda-teleop
python scripts/setup_collision_models.py
python scripts/check_collision_models.py
python scripts/audit_v1000_joint_axes.py
```

The installer downloads pinned source, verifies Git blob hashes, creates a separate
Conda environment, installs packages and checks model loading. It does not create a
venv or replace the main driver. Sources and right-hand URDF files are cached under
`.cache/upstream`.
The geometry installer also downloads the audited print project and verifies its
SHA-256 before use. The audit rebuilds the derived URDF and report under
`.cache/collision_reference`; none of these commands opens the serial port or camera.
Network access to GitHub and the Python/Conda package indexes is required during
installation. Downloads are reusable; do not copy another computer's ignored
`orca_environment.local.json`. The setup script registers the new teleop prefix.

These steps restore the software and preview assets. They do not supply missing
physical measurements: this checkout's `vision_collision.json` has
`hardware_match_verified: false` and empty `joint_samples`, so hardware following
remains unavailable until the measurement workflow above is complete. Manual
joint control and saved poses use their existing endpoint records independently.

Checks without opening a camera or serial port:

```powershell
conda run -p .conda-teleop python -I -X utf8 scripts/upstream_teleop_worker.py --settings upstream_teleop.json --check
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
