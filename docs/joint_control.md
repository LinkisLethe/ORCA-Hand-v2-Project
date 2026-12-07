# Joint control

Open `start_orca.pyw`, select the actual hand configuration on **Connection**, connect,
then open **Joint control**. The selector groups 16 finger joints anatomically and
provides a separate wrist entry: 17 joints in total. Wrist motor 1 is limited to a
maximum joint travel of 180 degrees. The existing driver owns communication, modes
and limits; IDs from external demonstration scripts are not copied.

## Operation

1. Select one or more joints present in the connected configuration.
2. Verify calibration, mapping and protection, check the confirmation, then click
   **Arm selected**. Targets start at measured positions.
3. Tap an arrow key or direction button for an approximately one-degree step. Hold
   longer than 350 ms to jog at 1-15 degrees/s (default 5).
4. Releasing during continuous jogging reads and holds the actual position, with
   torque still enabled. A quick tap submits one bounded step even if released
   immediately. Unprocessed taps replace each other; they do not accumulate.
5. **Stop / Release torque** or **Esc** clears pending motion and releases selected
   joints. Leaving the window, switching pages, disconnecting, closing, or a missing
   UI heartbeat for 350 ms also stops control. Restart requires explicit arming.

Arrow keys in text fields edit text. Joint selection is locked while control is
engaged. Displayed angles are joint targets, not raw encoder counts. The operation
dock remains below the scrollable selector so Stop stays accessible.

## Wrist and hardware prerequisites

Wrist endpoints have not been measured. `manual_wrist.confirmed` remains `false`
and `joint_limits_deg` remains `null` in `vision_teleop.json`. The wrist selector is
disabled until its endpoints are confirmed. Select all skips the locked wrist so
finger selection remains usable. The backend independently rejects unconfirmed
wrist arming, even when called outside the UI.

After measuring, supply the actual joint interval `[low, high]`, with a positive
span no greater than 180 degrees, and confirm it. The configuration must map
`wrist` to motor 1. Position calibration, motor 1 encoder soft limits and current
protection are also required. Effective travel is the intersection of the confirmed
range and calibrated joint ROM. Jogging is clamped to that interval.

A half-turn does not imply encoder counts 0-2048 or joint angles -90 to 90. No
endpoints are fabricated. Visual following controls only the 16 finger joints.

Names correspond to standard keys: `index_mcp` is index base flexion and
`index_pip` is index tip flexion. Motor IDs and inversion come from the connected
`config.yaml` and calibration. Verify these against actual wiring and assembly.
Recorded text endpoints are not automatically validated control limits.

Jogging and visual following share the `hardware` section of `vision_teleop.json`:

- `confirmed: true`, set only after physical calibration and verification.
- `position_limits_counts` for every motor, with clearance and no zero crossing.
- Measured `load_protection` profiles for every motor.
- Valid `torque_limit_raw` and `position_speed_counts_s` caps.

A connected, calibrated hand is required. Current faults release the faulted
motor and latch; manual control then stops its selected joints. Faults never
automatically clear. Debug alerts and marking remain in the observation window.

## Closing and console interrupts

Closing the main window or pressing **Ctrl+C** in its launching CLI requests the
same cleanup: stop manual control and following, release the camera, stop debug
sampling, disconnect the hand, then destroy the windows. Cleanup continues if an
individual component fails, and logs errors. A pending disconnect is awaited.

When the bootstrap switches Conda environments, a private pipe forwards shutdown
to the GUI child. Windows Job Objects also contain descendant processes. Closing
the window ends the waiting launcher. Forced termination does not execute Python
cleanup and cannot guarantee torque release; prefer normal Stop or Close.

Physical directions, load thresholds and motion still require hardware verification.
