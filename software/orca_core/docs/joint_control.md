# Joint control: original backend, current UI

The Joint control and Limit calibration pages now use the working controller from
`Desktop/robo test/test.py`. `orca_core/legacy_motion.py` contains its serial packet
reader/writer and `StepController`, with only serial and limit dependencies bound
to instances. `orca_core/legacy_control.py` connects it to the current UI and saved
records. Neither page sends movement through `CommissioningSession` or the newer
STS manual initialization/check/latch path.

## Operation

1. Close the old Chinese controller and restart `start_orca.bat`.
2. Connect, open Joint control, and select one or several calibrated joints.
3. Tap a mouse arrow or keyboard Left/Right for about 11 encoder counts.
4. Hold for 350 ms to move continuously. The default hold speed is 180 counts/s;
   Joint control allows 30..300 counts/s. Release to send zero speed.
5. Stop / Release torque, changing pages, or closing the window stops the worker
   and releases torque. Ctrl+C uses the existing window shutdown handler.

As in the original, a completed tap or released hold sends zero speed and retains
torque. Stop and exit release torque. Initialization uses mode 1, acceleration 30,
tap speed 60, and the original register write order. Short steps have a two-second
deadline. The original low-voltage check, direction check and confirmed endpoint
slowdown/stop behavior are retained. Limits stop each selected motor independently.
When a motor reaches a limit or an arrow attempts to move farther into it, its
joint button and that direction arrow turn red. The indication stays after release;
moving back in the opposite direction clears it. With multiple selected joints,
only blocked joint buttons turn red; other joints keep their normal motion behavior.

The same original controller now also handles wrist motor 1. Its card remains
visible and selectable before calibration, but its motion arrows are locked.
The UI orders fingers left-to-right: Little, Ring, Middle, Index, Thumb.

## Direction and limits

Original endpoint labels alone do not determine the positive encoder direction.
Open Limit calibration, select one motor, and mark both arrow endpoints with
their actual movement directions. This selects the circular interval, including
4095-to-0 crossings. New measurements replace references without deleting history.
Left and Right retain the original negative and positive motor commands; they do
not imply a universal inward or outward hand motion. The calibration arrows show
direction names only when confirmed or freshly marked for that arrow. Select a
direction label after observing the motion. Selecting it returns keyboard focus
to the movement controls; Enter also finishes editing a typed label.

During a new calibration, the table shows only the fresh endpoint marks for that
motor and explicitly names the missing left or right mark. Older reference values
remain saved but are not displayed as completed marks for the new pair. Marking
both ends with the same direction name reports an error and keeps control locked
until one of the labels is corrected and that endpoint is marked again.

**Joint control refuses to start if any selected motor lacks confirmed direction
and usable limits.** The check runs in the backend before serial writes as well
as disabling the UI arrows. Confirmation belongs on the marking page; there is
no confirmation shortcut in Joint control. One new mark remains incomplete and
locks normal control until the other end is marked. Existing matching direction
confirmations remain usable; motor 14 has no automatic confirmation exemption.

The newer trial-range gates, current cutoff, load-fault latch and torque-state
readback checks are not part of this manual backend. The observation sampler is
closed when entering a manual page, and the newer load-monitor thread is stopped
before manual commands start. This is a deliberate return to the requested old
behavior, not a claim that those protections are operating invisibly.

## Marking an endpoint

Open Limit calibration, select a finger or wrist motor, and move with the same arrows.
Saved motor records and the selector are visible before connection; movement and
marking stay disabled until a device connects. Selecting a motor returns keyboard
focus to the control area after the dropdown closes. Clicking a movement arrow
also returns focus there, so Left/Right continue to control that motor. Arrow keys
inside the joint-name or movement-direction editor remain normal editing keys.
Tap or hold; release before marking. Enter the joint name and actual movement
direction, then click Mark left limit or Mark right limit. Position is read from
the original register reader. Current is optional recording data, not a motion
prerequisite. Records append to `servo_records.txt` and the JSON history beside
the hand calibration file; the JSON endpoint store feeds the current tables.

The marking page deliberately permits supervised movement before direction
confirmation, using the original velocity controller without a normal-control
calibration prerequisite. Enter real movement labels, not Count + or Count -.
After both marks are saved, Joint control refreshes its readiness automatically.
For the wrist, saved travel must be at most 2048 counts (180 degrees). During an
unmeasured wrist session, the observed travel envelope is also bounded to a half
turn with the legacy stopping margin. This envelope is not a measured mechanical
stop. Invalid or partial marks are retained, but cannot unlock normal movement.

Visual following now adds a normalized model-angle-to-endpoint adapter above the
same unchanged legacy controller. It reuses confirmed manual marks and excludes
unmarked joints. It does not claim measured physical joint angles. See
[hand tracking](vision.md) for mapping rules and automatic stop behavior.

Failures remain visible and Copy status includes the last error. They are also
appended to `commissioning_errors.jsonl`. Offline tests compare original and
extracted controller operations and exercise the frontend adapter with serial
packets. These tests do not replace an operator hardware check.
