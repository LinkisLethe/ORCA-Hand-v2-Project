# ORCA Core / Right-hand STS3215 control desk

The active desktop targets one right hand: finger motors 2-17 and wrist motor 1.
All control pages share one serial connection. Connecting never enables motion.

## Start

Run `start_orca.bat` for the console launcher or `start_orca.pyw` for the windowed
launcher. Both use the configured Conda environment (`robot_project` here).
Close the window or use console Ctrl+C to stop and exit.

Alternatively, activate `robot_project` and run `python -X utf8 -m orca_core.launcher`.
On another computer, use `conda env create -f environment.yml`.
Environment paths are saved in the ignored `orca_environment.local.json`.

Leave the Connection configuration blank to use
`configs/sts3215-right/config.yaml`: STS3215, automatic port, 1,000,000 baud.
Do not open two programs on the same serial port.
Connect device only establishes communication. Open Joint control for movement;
the optional Limit observation button opens read-only feedback separately.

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
3. **Tracking calibration.** Visual following still requires a measured joint-angle
   map in calibration.yaml. The limit-marking page does not create this map; its
   former angle-mapping controls have been removed to keep marking focused.
4. **Verify visual following.** Measure production current/rise/stall profiles,
   torque and speed caps, then use Readiness check and explicitly arm tracking.
   MediaPipe and official orca_teleop run in a separate Conda environment. Tracking
   controls the fingers, not the wrist.

Manual movement uses small bounded steps with current, stall and feedback checks.
It does not require the full visual-following configuration. An out-of-range
selected motor blocks the group step before any movement goal is sent.

See [joint control](docs/joint_control.md), [STS3215 operation](docs/sts3215.md)
and [hand tracking](docs/vision.md).

## Data ownership

- `servo_records.txt` and `servo_limits.json`: original endpoint records.
- `vision_teleop.json`: production soft limits and protection settings.
- `commissioning_limits.json`, beside the selected hand's `calibration.yaml`:
  verified maximum endpoints, margins and raw feedback samples.
- `calibration.yaml`: per-joint motor/angle mapping, with partial progress saved.
- `commissioning_samples.jsonl` and `commissioning_errors.jsonl`: pose history
  and failure diagnostics beside the calibration file.
- Limit observation and debug marks remain diagnostic references; they do not
  silently rewrite production motion limits.

## Repository boundaries

The desktop uses `launcher.py`, `commissioning.py` / `commissioning_ui.py`,
`manual_control.py` / `joint_jog_ui.py`, `vision/` and the STS3215 driver. Raw calibration
is independent of joint-angle control. Direct motor steps reuse commissioning guards; visual following retains production motion guards.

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
