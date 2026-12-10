# Right-hand tracking and following

The official `orca_teleop` tracker and RMSprop URDF retargeter run in a separate
Conda environment. They emit targets over private pipes and never create a hardware
sink. The desktop translates targets through the legacy velocity controller
and its confirmed endpoint limits; collision-gated mode adds feedback checks and
a lower speed command. The interface,
models and bridge support the right hand only.

## Workflow

The tracking preview now uses Google's pretrained MediaPipe Gesture Recognizer
bundle for both landmarks and gesture classes. No user training samples are
required. Labels include Closed_Fist, Open_Palm, Pointing_Up, Thumb_Down, Thumb_Up,
Victory and ILoveYou. The UI shows Chinese labels and model confidence at 0.6 or
higher; unsupported poses (including OK in this stock model) show Unknown. Hand
loss and stale frames clear labels. These labels are display-only; continuous
motor following still uses the 16 retargeted angles and existing motor limits.

`python scripts/setup_gesture_model.py` restores the version-1 model at
`.cache/vision/gesture_recognizer.task`, with pinned SHA256
`97952348cf6a6a4915c2ea1496b4b37ebabc50cbbf80571435643c455f2b0482`.
The upstream installer also restores it automatically when configured.
Source: https://developers.google.com/edge/mediapipe/solutions/vision/gesture_recognizer

1. Open **Hand tracking** to start the camera automatically. The application
   preloads the official models in a separate process after startup, without
   opening a camera. A blank image warms up the first recognition call during
   preload. Page entry sends the selected camera index to that process.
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
the models. Hand tracking and Rock paper scissors share that resident backend;
switching between them closes and reopens only the camera. Frames from earlier
camera sessions are discarded. Camera opening is retried for up to 5 seconds,
and the first image has a separate 5-second allowance, including temporarily
empty reads. Subsequent image waits retain the 1-second timeout and existing
stale-target protection. Camera failure releases capture but retains models for
**Retry camera**.
**Stop camera** stays stopped while the page remains open; **Retry camera** or
re-entering the page starts it again. Reloading settings or closing the application
fully shuts down the worker; reloading then starts fresh models and the camera.
Camera startup never enables motor following automatically.

During legacy following, a brief recognition dropout immediately sends zero
velocity to all participating motors while retaining the prepared controllers.
A fresh valid frame resumes the same session without another arming delay.
This standby lasts only until the last valid capture's existing frame lease
expires (350 ms by default); arriving frames without valid targets do not renew
it. Expiry, explicit stop, UI heartbeat loss and control faults still release
torque. Short standby retains holding torque. Diagnostics distinguish `paused`
from `starting` and record `resume_count`, target availability and tracker status.

The selected backend is the official RMSprop URDF retargeter. The upstream default
`adaptive_analytical` requires `pin>=3.8`, unavailable from the configured pip source
for this Windows/Python 3.10 installation. Unrelated simulator, headset and glove
components are not installed. The adapter detects up to two hands and only accepts
one confident right-hand match, using official world-landmark extraction.
An earlier left-hand detection cannot overwrite right-hand targets. Ambiguous
multiple right hands pause output.

## Physical mapping and protection

`visual_position_limits_counts` in `vision_teleop.json` adds encoder limits only
to visual following. Thumb root spread (`thumb_abd`, motor 14) is restricted to
3000–3200 counts. Targets are clipped after mapping, and the velocity controller
uses the same boundaries for braking and stopping. The range intersects the
existing calibrated travel; manual sliders, saved poses and calibration records
retain their original limits. A starting position outside the visual range is
directed back into it. Incompatible coupled thumb-root poses are rejected before
motor commands rather than bypassing the visual limits.

Thumb middle flexion (`thumb_mcp`, motor 15) uses its own paired demonstration
angles and encoder positions, independently of the other fingers. Reaching a
taught endpoint overrides the visual deadband, so a nearly straight accepted
angle cannot hold a residual bend. The saved straight position is used instead
of assuming that the mechanical outward limit is straight. These independent
thumb axes do not use the full-hand model's `thumb_follow_response` gain.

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
it to the confirmed circular motor arc, retaining 20 counts of clearance at each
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
They update at up to 50 Hz with 0.04-second smoothing in calibrated encoder
counts. When the target is far enough away, smoothing advances it at 70–100% of
the shared action speed (245–350 counts/s at a setting of 350), replacing the
fixed 45 degrees/s target cap. Smaller remaining distances are reached without
overshoot. Frame intervals are accounted for up to the visual timeout; stale
frames still stop following. Coupled thumb roots retain their shared path, with
the longest-travel axis defining its speed. This target rate does not override
motor deadbands, approach/endpoint braking, or collision protection.
Camera capture runs independently of inference and retains only its latest
frame. Landmark inference also runs independently of IK, retaining one latest
result so a slow solver cannot build a queue of old skeletons. Capture timestamps
remain unchanged and the original stale-frame checks still apply.
Control polling waits only for the remainder of its interval, rather
than adding a fixed delay after serial work. A target that moves away again
can restore the configured motor speed after approach braking; endpoint and
collision caps still take priority. Startup validates a fresh camera frame
after zero-speed preparation instead of expiring the original pre-read frame.
The follow page shows frame processing time, frame age and control-loop time.
`.cache/vision_follow_live.json` also records `loop_ms`, `start_count` and
`last_tracking_pause` for diagnosing repeated recovery. `timings_ms` separates
landmark inference, IK, result waiting and preview encoding. A bounded background
writer saves samples at up to 10 Hz to `.cache/vision_follow_history.jsonl`
(5 MB plus one backup); it performs no disk writes on the motor-control thread.
History retains pre-stop thumb targets, measured counts, signed commanded speed,
remaining distance, endpoint slowdown and straight calibration/band. It contains
no camera images. Configured rates are
upper bounds: actual throughput depends on camera inference and serial latency.

For a camera-free CPU IK benchmark, run the upstream interpreter with
`-I scripts/benchmark_retarget_latency.py --output .cache/retarget_latency_benchmark.json`.
It compares one and two PyTorch threads on the same synthetic pose trajectory
and reports median/p95 latency and output differences; it does not measure
camera recognition or physical response.
Each selected motor uses an original `StepController` on the shared
bus. At the start of tracking, all fingers read the shared action speed from the
desktop sidebar setting stored in `motion_speed.local.json`, with the shared
profile in `motion_speed.json` as the default. The shared profile is set to
350 counts/s. The same setting applies to pose playback and continuous jogging.
With `thumb_tip_straight` calibrated, the thumb tip uses its local bone bend.
`thumb_tip_open_deg` defines a straight band (10 degrees in the desktop profile;
omitting it retains the zero-degree reference). Angles inside that band target
the saved straight encoder position, never beyond it. Larger angles interpolate
continuously to the same inward endpoint. Tip visual deadband is one degree,
and entering the straight band always updates the accepted angle. Missing tip
landmarks still pause that axis rather than treating missing data as straight.
`thumb_follow_response` increases learned motor-target displacement around the
saved `Naturally open` reference: currently 2.0 for `thumb_mcp` and 2.5 for
`thumb_dip`. Gains must be finite and between 1 and 3. This changes the thumb's
response away from that reference, including other demonstrated poses, but does
not modify saved examples, physical endpoints, speed caps, or the coupled root
path. Outputs still clamp to the 20-count endpoint margins. Omit this
setting to retain the original response. A unique valid natural-open example is
required when the gain is enabled.
Acceleration remains 30;
the collision guard retains its lower cap, and near-limit slowdown remains
30 counts/s. An 11-count target deadband avoids
hunting. Each motor halts at its target or its existing boundary independently;
reversing away from a boundary is allowed. Cross-zero arcs retain their confirmed
direction; the adapter never substitutes the shortest encoder path.
Before reversing a previously driven joint, the adapter holds zero speed until
fresh encoder feedback stays within a 3-count range for at least 100 ms. This
also applies after a target-deadband stop. The nonblocking wait affects only that
joint, appears as "Waiting for reversal to settle", and retains the original unexpected-direction
fault threshold, frame lease and limit checks. First motion and same-direction
motion have no extra settling delay.
The workstation now sets `check_motion_direction: false` for camera following,
at the operator's request. Opposite encoder displacement no longer raises the
unexpected-direction fault in that mode. Saved limits, visual leases, manual
stop and reversal settling remain active. Omission defaults to `true`; manual
joint control and saved-pose movement retain their existing direction checks.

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
The current `auto_follow: false` requires the user to turn following on.
With `auto_follow: true`, the first visit to Hand tracking requests automatic following;
later visits respect a manual stop.
The button can also request following before a hand is visible; it waits for
fresh valid targets and starts after 150 ms of readiness. A lost/stale hand
releases controlled torque and automatically resumes after reacquisition.
Only Stop/Esc or cancelling confirmation turns the switch off. Leaving the page
or stopping the camera suspends motor motion while preserving that selection;
returning to tracking resumes when ready. Hardware/control faults also preserve
the selection but latch motion off, requiring an explicit off/on retry. They are
never retried in a loop. The switch starts off after restarting the application.
Normal cancellation during startup, preparation or movement is not a hardware
fault. Actual faults remain latched even when the page releases its worker.
The readiness or fault reason appears above the camera so it remains visible
when the window is too short to display the bottom status area.
UI unresponsiveness stops following even if the tracker
continues producing images. Closing or CLI Ctrl+C cleans up tracking and the camera.
Windows Job Objects contain descendants after a forced exit, but forced termination
cannot guarantee torque-release commands reach hardware.

## Installation and diagnostics

### Live single-hand tracking

The upstream worker accepts exactly one detected hand and preserves the raw
world landmarks even when the model's Left/Right classification changes during
a turn. The UI identifies this as single-hand control of the right robot hand;
keep only the intended hand in view. Two detected hands pause output. Detection,
presence and tracking thresholds use 0.5; the configured classification confidence
still gates accepted output. Palm/back label changes do not relabel or mirror
world coordinates. This does not reconstruct fully occluded fingers.

The pipeline submits up to 30 camera frames/s, reports processing time, and keeps
the existing 20 Hz motor target loop. Frame timestamps are never refreshed to
hide latency. `python scripts/check_live_tracking.py` runs a guided 60-second
camera-only check and writes local timing/target statistics to
`.cache/live_tracking_report.json`; it does not open a serial port.

### Learn from saved demonstrations

The default live profile maps thumb CMC (motor 17) and abduction (motor 14)
from their own visual angles within the calibrated travel. A root axis with
insufficient current calibration is skipped independently. The
`finger_pose_follow` references remain active for the four fingers.
`natural_open_reference` selects the separate thumb-root positions used by
the Return to natural open action. Existing profiles can still explicitly
enable the paired live path through `thumb_root_hold`.

The demonstration tab displays the current learning mode without mode-switch
buttons. The selected method is `pose_learning_v2` in
`vision_demonstrations.json`. Existing paired visual angles
and encoder positions are the training data; no gesture labels or new recordings
are required. The model uses the whole visual pose to distinguish poses that have
similar angles at one joint. Version 2 continuously maps flexion angles along the
confirmed Inward/Outward arc; spread slopes are fitted from paired data with
regularization. Demonstrations supply a local residual correction. It normalizes
each feature by its recorded range, with a 15-degree floor and an observed-noise
floor, then uses inverse fourth-power distance weighting for the residual. Identical visual
poses with different robot targets are averaged, not rejected.

`finger_pose_follow.pose_ids` selects an open and a closed saved motor pose for
independent four-finger flexion. When enabled, these eight MCP/PIP targets
override the whole-pose residual model: each joint's own 3D skeletal bend maps
continuously between its recorded open/closed encoder positions. MCP estimation
projects out lateral spread; PIP uses adjacent phalanges. The neutral zone is
8 degrees, with full closure at 85 degrees MCP / 90 degrees PIP. These are
initial visual ranges, not measurements of the user's finger motion. A point
pose can therefore combine the index's paper positions with the other fingers'
rock positions without whole-hand interpolation pulling the index off target.
Claw poses can still bend PIP independently of MCP. Abduction, distal thumb
control and the paired thumb-root constraint retain their existing mappings.
Missing/invalid skeletal data pauses following; it does not silently switch
back to the previous whole-pose targets. Saved-pose calibration signatures,
wrapped encoder arcs, margins, smoothing, speed limits and cancellation remain
enforced. Editing either reference pose requires restarting following. This
mode cannot be combined with measured collision-angle mapping.

Learned targets can go beyond recorded demonstrations, within the existing
20-count limit margins. Independent four-finger targets stay between the
selected open/closed motor positions.
Unrecorded and unrecognized gestures still generate continuous skeletal targets;
gesture names never gate motion. A few examples cannot guarantee accurate
reproduction of arbitrary unseen finger combinations. This is paired motion
learning, separate from the pretrained gesture-name display. The learned mode
uses servo degrees internally for smoothing/rate limiting, with unchanged motor
speed caps and fresh-feedback startup. The wrist remains manual.

Saving/deleting a demonstration updates the model on the next follow start.
Changed limits, directions or visual configuration still invalidate affected
records. Editing the data during following stops it, requiring manual re-arm.
Setting `enabled` to false in the demonstration store disables learned following
without deleting examples.

`python scripts/learn_demonstrations.py` evaluates the current data offline and
writes `vision_demonstration_learning_report.json`. Training error measures
reproduction only; `prototype_leave_one_out_mae_counts` evaluates the old
prototype interpolation, not v2 generalization or real hardware accuracy.
`--apply` backs up the original store once, then
selects learned following. Neither command opens the serial port or starts motion.
The model is deterministically rebuilt from the source records, so there is no
separate weight file that can silently go stale. The older monotonic mapping is
retained for existing stores without a method and the two-pose direction utility.
Version 1 stores also retain their original interpolation until migrated with
`scripts/learn_demonstrations.py --apply`.

Before live motion, the follow worker initializes every selected motor at zero
speed, then reads fresh encoder feedback and the latest camera frame. Slow
initialization cannot consume a stale frame's motion lease. The UI separates
starting/running/stopping, displays measured encoder position versus target,
and `.cache/vision_follow_live.json` provides a local diagnostic snapshot.
Its `motor_faults` records include command direction, starting encoder position,
observed position, displacement, elapsed time and speed for direction failures.
These readings can help distinguish startup from reversal; a small reverse
reading alone does not establish whether the cause is inertia, tendon coupling
or a hardware fault.

To calibrate spread directions, save two paired demonstrations named `Fingers together`
and `Fingers spread`. For each, capture the human right hand, manually match the robot
pose, then read and save its encoders. Include the thumb's inward/outward spread.
Run `python scripts/calibrate_visual_spread.py` to preview all five mappings, then
add `--apply` to save them to `vision_legacy_mapping.json`. Only those two named
poses are used; other demonstrations remain unchanged. The script requires valid
pairs for all five spread joints before writing anything and never connects to
hardware. Reload settings with demonstration-store `enabled` set to false
to combine the five measured spread mappings with the eleven flexion mappings.
Enable following explicitly on the tracking tab after reviewing the ready joints.

`orca_environment.local.json` holds `conda_prefix` and `teleop_conda_prefix`.
Source revisions are pinned in `upstream_teleop.json`; third-party dependencies are
pinned in `requirements-upstream.txt`. After the README's desktop installation,
run these from `software/orca_core` (the directory containing `environment.yml`) in Anaconda Prompt:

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

`setup_upstream_teleop.py` restores the runtime and recognition model needed by
both camera pages, including Rock paper scissors. The three geometry commands
restore assets for the optional collision gate; they are not prerequisites for
camera recognition or the currently selected legacy following mode.
This checkout's `vision_collision.json` has `enabled: false`,
`hardware_match_verified: false` and empty `joint_samples`. Enabling that gate
requires completing the measurement workflow above. Downloading geometry alone
does not provide physical measurements or verify collision protection. Legacy
following uses the saved per-hand mappings and endpoint limits independently.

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
