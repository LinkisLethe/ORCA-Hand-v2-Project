# ORCA Core / Right-hand STS3215 control desk

The desktop interface uses English throughout, including status messages,
diagnostics, calibration, pose editing, hand tracking, and the game. Legacy
`ORCA_LANGUAGE` settings no longer change the display language. Selected joints
stay dark; holding a mouse or keyboard direction button darkens that button
further, and releasing it restores the normal state. Limit alerts remain red.
The thumb buttons are Tip flexion, Mid flexion, Root spread, and Root flexion.

`configs/sts3215-right/` contains the limits, directions, endpoint records, and
saved poses for this hand, including Initial state, scissors, paper, rock,
Left-hand single finger, Pinch, Full-hand grasp, and Spread then grasp.
Pose IDs, motor targets, and calibration signatures are preserved when names
are translated. The root `servo_limits.json` retains
the original endpoint references; newly marked endpoints are stored in
`commissioning_limits.json`. Check the physical hardware and calibration again
before using another hand.

The active desktop targets one right hand: finger motors 2-17 and wrist motor 1.
All control pages share one serial connection. Connecting checks saved limits and
moves confirmed joints to a saved pose only when one is selected for connection.

The application checks serial-port changes every 0.5 seconds in the background.
Unplugging stops the old controller and closes its connection; plugging back in
rescans the hand. The default `port: auto` handles COM port changes. Communication
failures retry every second without the former five-attempt startup limit.
Clicking Disconnect keeps the device disconnected until the next unplug/replug
cycle. Configuration errors and motion faults are not bypassed by retries.
Reconnecting still runs the connection checks and selected startup pose;
hand following must be enabled again.

## Camera gesture recognition and learning

The gesture preview can outline the detected hand and show its gesture label.
The model loads and warms up in the background at startup without opening the
camera. Hand tracking and Rock Paper Scissors share the resident model.
Switching pages or stopping the camera releases only the camera; returning
reuses the model. Camera opening retries for up to 5 seconds, with another
5 seconds allowed for the first frame. The model remains loaded after camera
failure so the camera can be retried. Exiting or reloading settings closes
the model backend.

Built-in gestures include Rock, Paper, Scissors, Point, Thumb Up, and OK.
Local and upstream vision modes support gesture matching; ambiguous matches
show Unknown, and labels require stable results. Recognition labels are for
display and do not automatically execute saved motor poses.

In Gesture learning, choose or enter a name, hold your right hand steady, and
click Learn gesture (3 s). Successful captures save automatically. Record the
same gesture from several viewpoints or delete individual samples. Captures
require enough consecutive valid frames; a lost hand, low confidence, or large
pose changes cancel the capture. `vision_gestures.json`, next to the vision
configuration, stores landmark features rather than photographs. No robot
connection is required. Saved scissors, paper, and rock motor positions are not
visual training samples; capture each gesture with the camera to personalize
recognition.

Built-in matching uses finger flexion, extension, and fingertip distances.
Custom matching compares normalized landmark features and the separation
between the best match and other labels. Occlusion, extreme viewing angles,
and similar gestures may still produce Unknown.

## Rock Paper Scissors

Open 03 Rock Paper Scissors to play against the robot. Connect the hand and save
complete Rock, Paper, and Scissors finger poses in 02 Joints and poses. Limits
and directions must still match the saved calibration. The game checks all three
poses; opening the page starts only the camera. Start round authorizes the move.

The robot randomly selects its move at the start of each round and begins the
saved pose with one second left in the three-second countdown. Its choice is
independent of the detected player gesture, so draws remain possible. The
preview and Current gesture show live recognition before, during, and after
the round; the locked round gesture is displayed separately.

After the countdown, hold Rock, Paper, or Scissors steady. The camera has
5 seconds to recognize a stable gesture. The robot must also finish moving:
completed joints hold torque, and the whole hand may correct at low speed for
up to another 5 seconds. Positions must remain stable for 0.2 seconds before
completion. Scores update only after recognition and motion both complete.
Restart round stops the old motion before starting a new countdown, retains
completed scores, and never scores the old round twice. If the hand is absent,
the game waits for it to return. A positioning failure keeps the connection
after torque release is confirmed, allowing another round.

Recognition reuses learned visual samples. Unrecognized gestures, incomplete
moves, and cancelled rounds are not scored. Esc, Stop, leaving the game page,
or losing window focus cancels the round. Motion uses the existing limits,
speed, stop, and interface heartbeat checks. The game does not change saved
poses or enable continuous visual following.

## Start

### First install (Windows / Anaconda Prompt)

Install Git and Miniconda or Anaconda, then run the following from Anaconda Prompt:

```bat
git clone --branch test https://github.com/LinkisLethe/ORCA-Hand-v2-Project.git
cd ORCA-Hand-v2-Project\software\orca_core
conda env create -f environment.yml
conda activate robot_project
python scripts/configure_environment.py
python -m pip check
python scripts/check_checkout.py
python -m orca_core.launcher --help
start_orca.bat
```

Run these commands from this directory (the one containing `environment.yml`).
The current development version is on `test`; a plain clone selects the repository's
default branch, which may contain an older version. Download ZIP users should also
select `test` before downloading, then enter `software/orca_core`.
The registration step records this computer's Python path, allowing subsequent
double-click launches without activating Conda. It preserves the separate vision
environment setting. For an existing environment, use
`conda env update -n robot_project -f environment.yml` instead of creating it again.
The help command does not connect hardware; launching the desktop automatically
attempts a serial connection. Install the USB serial adapter's driver if Windows
does not show its COM port.

This installs the desktop, manual control, calibration and saved poses. Before
using either hand tracking or Rock paper scissors, install the separate vision
runtime and its models once, from the same directory:

```bat
conda activate robot_project
python scripts/setup_upstream_teleop.py --prefix .conda-teleop
conda run -p .conda-teleop python -I -X utf8 scripts/upstream_teleop_worker.py --settings upstream_teleop.json --check
```

These commands need network access to download the pinned sources, packages and
gesture model; they do not open the camera or connect motors. Subsequent launches
reuse the installed environment and models. A clone or ZIP alone is not an offline
ready-to-run installation. See [the vision guide](docs/vision.md#installation-and-diagnostics)
for additional diagnostics and optional collision geometry installation.
The shipped calibration and saved poses describe this particular assembled hand;
another hand needs its own endpoint and direction calibration before movement.
Camera preview can run without hardware. This checkout uses saved per-hand angle
mappings for legacy visual following; `vision_collision.json` currently has
`enabled: false`. Enabling the optional collision gate additionally requires the
geometry and physical measurements described in that guide.

### Live 3D

Install display dependencies and download the official right-hand model in the control desk environment:

```powershell
python -m pip install -e ".[live-view]"
python scripts/setup_live_view.py
```

Connect the STS3215 right hand, then click Open live 3D view on Device connection.
The browser displays a pose derived from motor feedback using the existing serial
connection. Angle samples matching the current calibration are interpolated.
Joints with only flexion endpoints use estimates based on endpoints and model
angle ranges, labeled accordingly. Joints with unconfirmed directions remain at
model zero and are listed on the page. Closing the view or disconnecting ends
feedback reading.

### Joint sliders

Click Open joint sliders on Device connection to adjust finger or wrist sliders
in the browser. Local calibration sliders show simulated motor readings and
converted angles; Official range sliders directly set model angles. The hand
and camera can both remain disconnected.

Run `start_orca.bat` for the console launcher or `start_orca.pyw` for the windowed
launcher. Both use the registered Conda environment (`robot_project` by default).
Close the window or use console Ctrl+C to stop and exit.

Alternatively, activate `robot_project` and run `python -X utf8 -m orca_core.launcher`.
On another computer, use `conda env create -f environment.yml`.
Environment paths are saved in the ignored `orca_environment.local.json`.

Leave the Connection configuration blank to use
`configs/sts3215-right/config.yaml`: STS3215, automatic port, 1,000,000 baud.
Do not open two programs on the same serial port.
The desk automatically attempts a connection once at startup, using the configured
automatic port discovery. Connection failure exposes **Retry connection**; manual
disconnect stays disconnected until **Connect device** is clicked. When a saved
connection pose is selected, its motors move together using the shared action speed and
the existing legacy controller. Each motor stops independently at its target;
initialization finishes for all motors before movement starts.
Within 35 counts of the target, speeds above 60 drop to 60 counts/s for the final approach.
Motors already within 3 counts of the
target stay still. Out-of-range feedback allows retreat toward the nearest end
of the confirmed arc; outward commands stop at the boundary. The existing
20-count margins remain active. Unconfirmed limits/directions are reported and
skipped. Recovery never changes calibration files.
Controls become available after recovery ends. Esc, Stop recovery, changing pages,
disconnecting, or closing stop recovery; an unresponsive UI also cancels it.
Open Joint control for manual movement;
the optional Limit observation button opens read-only feedback separately.

## Default and special poses

The shared `LegacyLimits` layer clamps valid encoder targets to the confirmed
travel with its 20-count margin, including arcs crossing encoder zero. Pose
editing, saved-pose playback, demonstration mappings and visual following use
these boundaries. Manual steps and holds stop at the boundary and allow inward
retreat after an overrun. Future desktop control paths should reuse
`clamp_position` for targets and `position_offset` / `distance_to_limit` for
feedback instead of adding separate out-of-range rejection rules.
Demonstration records preserve `observed_position` separately from the bounded
`position` target; reading and saving never move the motors. Invalid encoder
data, unconfirmed calibration and collision checks remain separate checks.

Open **05 Pose settings** or **Default & special poses** on Connection.

1. Select a saved pose, or click **New pose** and edit **Pose name**.
   **Read current positions** fills the draft from
   live feedback without moving motors.
2. Select a motor row. Set **Target (counts)** (0-4095), then **Apply motor**.
   Clear **Include motor** to leave that motor
   untouched when executing this pose. The table includes all 17 configured motors.
   You can also use the on-screen arrows or keyboard Left/Right to move the selected
   motor: tap for an 11-count step, hold for continuous motion at the shared action speed,
   and release to stop. Recorded limits remain active; the blocked arrow turns red.
   After movement stops, its measured position fills Target in the unsaved draft.
   Select a table row to use keyboard arrows; while typing in an entry they edit
   text. Enter in a motor field or Apply motor returns focus to the motor controls.
3. **Save pose** stores the named targets; saving sends no motion.
4. **Use on connection** makes that pose the next connection's default.
   **Move to saved pose** executes a saved pose now.
5. **Delete pose**, beside Stop / Release torque, removes the selected saved pose.
   Deleting the connection default clears automatic movement; other poses remain.
   The former built-in Automatic midpoint item has been removed.

Each included motor needs confirmed limits and direction. Targets must lie along
its marked travel, including cross-zero travel, with the 20-count clearance.
Feedback up to 3 counts beyond that clearance is replaced by the existing boundary
when filling targets, saving, and executing. Larger overruns are rejected. Raw
feedback remains visible separately from the bounded target. A missing
startup reference clears automatic movement and does not block saving other poses.
Speeds slow near targets and limits. Motors start together and stop independently.
Stop / Release torque, Esc, leaving the page, or disconnecting cancels movement.
Changed endpoint/direction calibration requires reviewing and re-saving named poses.
Pose files are saved as `motor_poses.json` beside the selected hand's
`calibration.yaml`; they do not replace endpoint records or change the legacy motor
controller. Without a startup selection, connecting sends no pose movement.

## Motion speed

Enter Action speed (counts/s) at the lower left and click Apply speed to save
the setting locally. `motion_speed.json` provides the shared default, currently
350; local changes go to the untracked `motion_speed.local.json`. Held jogging,
pose playback, the game, and live following, including the thumb, read the same
value when each action starts. Legacy multipliers are converted using a base of
180. Tap jogging, limit calibration, and slowing near travel boundaries retain
their existing behavior. Higher speeds start slowing earlier near pose targets.

Live following smooths targets in calibrated motor counts instead of using a
fixed 45-degree-per-second target limit. With enough distance remaining, target
speed is 70-100% of the selected speed (245-350 counts/s at 350). A nearer target
is reached directly without overshoot. Linked thumb paths use the axis with the
longest travel to determine overall progression. This constrains target movement;
motors still obey stop deadbands, target slowdown, travel limits, and collision
protection. Stop and re-enable following after changing speed.

The default target update limit is 50 Hz with 40 ms smoothing. The camera
captures continuously in the background while inference consumes only the
latest frame. The following page displays frame processing time, frame age,
and control-loop time. Distant targets restore motion speed; limit and collision
slowdowns still take priority. Actual response depends on camera, model, and
serial communication latency.

The thumb tip uses its calibrated straight position. `thumb_tip_open_deg` is
currently 10 degrees: bend angles up to that threshold target the straight
position, and larger angles map continuously to the original inward endpoint.
The visual deadband is 1 degree. Entering the straight region updates the target
immediately to avoid residual bend from recognition noise. Loss of the skeleton
still pauses that axis.

## Control and calibration

1. **Move directly.** Connect, open Joint control, select joints and use the arrows.
   A single selection shows its recorded directions; multiple selections use a
   table. Motors 2-17 reuse their existing endpoints and inward margins. Missing
   wrist or joint-angle calibration does not block finger motor steps.
2. **Edit limits.** Open Limit calibration, select a motor number, position it with
   the arrows, then enter the joint name and direction and click Mark current limit.
   A valid endpoint pair updates only that motor's soft limits. Partial marks and
   mark history are retained. Position reading and inward margins are automatic.
   Wrist exploratory intervals cannot exceed half a turn.
3. **Tracking mapping.** Visual following maps model angles to confirmed motor
   endpoints through the unchanged legacy controller. Only ready joints move;
   unknown spread directions require an explicit `vision_legacy_mapping.json` entry.
4. **Visual following.** Start tracking, inspect Motor / Mapping, then enable
   following. Limits are checked automatically. MediaPipe and official orca_teleop
   run in a separate Conda environment; the wrist remains manual.

Manual movement uses the original controller's voltage, feedback, direction and
endpoint checks. Visual following calls the same controller, adding camera-loss
and UI-liveness stops. The newer current/stall profile gates are not used by this
desktop path. See the detailed operation documents for its limits.

See [joint control](docs/joint_control.md), [STS3215 operation](docs/sts3215.md)
and [hand tracking](docs/vision.md).

## Data ownership

- `servo_records.txt` and `servo_limits.json`: original endpoint records.
- `vision_teleop.json`: production soft limits and protection settings.
- `vision_legacy_mapping.json`: optional model angle ranges and endpoint directions
  for the desktop legacy follower; `{}` uses confirmed flexion labels.
- `commissioning_limits.json`, beside the selected hand's `calibration.yaml`:
  verified maximum endpoints, margins and raw feedback samples.
- `calibration.yaml`: per-joint motor/angle mapping, with partial progress saved.
- `manual_directions.json`: confirmed motion directions and circular endpoint travel.
- `motor_poses.json`: named targets, stored speeds and optional connection pose.
- `vision_collision.json` and `vision_angle_samples.json`: collision settings and
  measured encoder/angle samples (the latter is created when samples are recorded).
- `commissioning_samples.jsonl` and `commissioning_errors.jsonl`: pose history
  and failure diagnostics beside the calibration file.
- Limit observation and debug marks remain diagnostic references; they do not
  silently rewrite production motion limits.

Keep these configuration files in Git, including newly created files under
`configs/sts3215-right/`. A file showing `??` in `git status` is not ignored, but
must still be added and committed before others can obtain it. Before publishing,
run `python scripts/check_checkout.py --git`: it validates all 16 visual mappings,
the three game poses and the shared speed, then rejects missing, untracked/ignored
runtime files and uncommitted changes. Without `--git`, the same configuration
check also works in a downloaded ZIP. It does not verify remote upload, installed
Python dependencies, downloaded model readiness or physical motion.
Local environment
paths, downloaded models, logs and generated observation history are ignored.
Do not delete `.cache/upstream` or `.cache/collision_reference` as routine cleanup:
they supply the installed vision runtime and geometry; rebuild them with the vision
setup scripts if missing. The nested, obsolete package dependency/lock manifests
have been removed; install from the root `pyproject.toml` only.
The model/download inventory is recorded as comments in `environment.yml`.
Large model weights and CAD meshes are excluded from Git. Unused SCS-225 CAD and
illustrations have been removed from the current source tree; existing historical
Git commits retain them. Local cleanup preserves a copy in `.cache/archive/`.

## Repository boundaries

The desktop uses `launcher.py`, `commissioning.py` / `commissioning_ui.py`,
`manual_control.py` / `joint_jog_ui.py`, `vision/` and the STS3215 driver. Raw calibration
is independent of joint-angle control. Manual and desktop visual movement reuse
`legacy_motion.py`; vision adds its own target adapter and liveness checks.

Old SCS225 per-finger scripts, pose tools, ROS/RViz experiments and their dual-bus
configuration are in [legacy/scs225](legacy/scs225/README.md), outside the installed
package. SCS225 is not registered in the current motor factory. The old README is
retained there as history. Generic upstream APIs and supported/mock drivers remain
for compatibility and testing. `.cache/upstream` supplies the separate vision
runtime and is not a duplicate desktop controller.

## Validation

Run backend tests with `python -X utf8 -m pytest tests/test_commissioning.py tests/test_sts3215_client.py -n0`.
Run UI checks separately with `python -X utf8 -m pytest tests/test_launcher.py tests/test_startup_checks.py -n0`.

Tests cover simulated motion, faults, cleanup, limits-first transitions and file
persistence. Real hardware movement requires supervised verification. Forced
process termination cannot guarantee torque release.
