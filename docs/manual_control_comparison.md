# Manual control comparison

## Current implementation

At the operator's request, both manual pages now use the extracted original
`StepController` and serial packet functions in `orca_core/legacy_motion.py`.
This supersedes the intermediate restoration described below. The old controller
is used directly through a frontend adapter, including zero-speed hold on release.
The latest requested policy locks Joint control until direction and endpoints are
confirmed on Limit calibration. That page permits supervised initial movement
using the same old engine. Wrist motor 1 is included, with a half-turn maximum;
it remains locked in normal control until marked.
See [Joint control](joint_control.md) for current operating instructions. The
following sections retain the diagnosis and intermediate implementation history.

This comparison describes the failing version before the velocity-step restoration.
The operator confirmed that `Desktop/robo test/test.py` can move the hand on
2026-12-07. The new Control Desk reported motor 8 at 2047 counts, target 2058,
speed 0 counts/s and current 6.5 mA before its step timeout. This establishes a
working hardware/control baseline; it does not identify a single failed setting.

| Behavior | Working original UI | Current Control Desk |
| --- | --- | --- |
| Motor mode | Mode 1, signed velocity commands | Mode 0, absolute position goals |
| Short step | Integrates encoder displacement until about 11 counts, then commands zero speed | Sets an 11-count position target and waits for a 2-count arrival tolerance |
| Speed | 60 counts/s for a tap | 30 counts/s |
| Acceleration | Explicitly writes register 41 to 30 | Does not explicitly configure register 41 |
| Torque budget | Does not write the SRAM torque limit | Writes register 48 to 50 out of 1000 (5%) before each step |
| Step deadline | 2 seconds | `max(0.8, 2 * step_counts / speed_counts_s)`, currently 0.8 seconds |
| Endpoints | Uses confirmed positive direction to select a circular interval | Sorts endpoint counts into a non-wrapping interval |
| Unknown direction | Does not apply an endpoint interval until direction is confirmed | Infers arrow labels from sorted endpoints |
| Protection | Voltage check, direction check, timeout and confirmed endpoint bounds | Additional current cutoff, feedback watchdog, torque release verification and fault latch |

## Findings

The strongest parameter suspect is the new, uncalibrated 5% torque budget.
The mode and deadline also differ. A no-motion timeout at 6.5 mA is not proof of
a mechanical obstruction or an overcurrent event. Increasing the timeout alone
does not establish that the motor can move with the configured torque budget.
Do not claim a confirmed root cause until these differences are tested separately
on hardware. Offline mock motors immediately follow position writes, so passing
those tests cannot validate real startup torque or arrival time.

Motor 7 has a separate coordinate issue: 4066 is outside the new numeric interval
817..3293, but inside the alternative circular interval 3293..4095..0..817.
Two endpoint values and anatomical direction labels alone do not select the
physical arc. The original UI asks the operator what increasing counts do;
the new UI lost this confirmation step. Unknown directions in the original UI
also mean that being able to move does not prove its endpoint protection is active.

The confirmed working original controller is retained for comparison. Its motor
commands and parameters were not changed during this review, and no hardware
motion was issued by the agent. Both selectors now display, from left to right:
Little, Ring, Middle, Index, Thumb. Joint IDs and mappings are unchanged.

The Control Desk now uses the original velocity-step sequence for both manual
movement and endpoint marking: mode 1, 60 counts/s, acceleration 30, measured
11-count displacement, and a two-second timeout. It no longer writes position
targets or a default 5% torque budget. Current monitoring, release verification
and the UI watchdog remain. These changes have offline regression coverage and
still require an operator hardware test. Circular limits still require an explicit
positive-direction record; unconfirmed arcs are not inferred from current position.

## Hardware-confirmed initialization failure

With operator authorization, a zero-motion test on motor 2 wrote only torque off,
acceleration 30 and speed zero. Register 40 subsequently read 1 even though no
torque-enable packet was sent. The old UI did not assert that torque stayed off
after these setup writes; the replacement incorrectly did. Cleanup restored
register 40 to 0.

After explicitly releasing torque again after setup writes, three consecutive
hardware checks returned mode 1, torque 0, acceleration 30, speed 0 and unchanged
position 2145. No nonzero speed or position goal was sent. Local evidence is in
`.cache/motor2_zero_motion_setup.json` and
`.cache/motor2_zero_motion_setup_fixed.json`. This validates initialization and
release, not real movement under load.

The control page also restores observed right-arrow direction confirmation and
circular manual limits. Unconfirmed original records allow single-joint probes
that cannot cross either known endpoint, rather than guessing a numeric interval.
The startup joint-angle calibration warnings no longer incorrectly present all
STS manual endpoint records as absent.

## Restored hold controls

The initial velocity restoration implemented taps but omitted the original UI's
350 ms transition to continuous movement. Joint control now supports mouse and
keyboard holds, defaulting to 180 counts/s with a 30..300 speed input. Release
cancels pending starts and stops continuous movement. Each motor slows near its
own endpoint and stops independently; current faults stop the selected group.
The same implementation serves index tip (motor 2), middle tip (motor 9), and all
other selectable joints. Regression tests cover both fingers, circular motion,
release during setup, endpoint stopping and keyboard repeat. These are offline
tests; the operator has confirmed index movement, but the latest middle-tip
failure has no retained original message and remains unconfirmed.
