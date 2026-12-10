# Demonstration-calibrated following

In **Hand tracking > Demonstration calibration**, pair visual angles from your hand
with measured robot positions. This mode retains motor limits, inward margins,
vision-timeout stops, and the control-page heartbeat. Capturing and reading are
read-only and do not send motion commands.

1. Connect the hand and confirm both limit endpoints and directions for the required joints.
2. Hold your right hand steady and click **Capture visual angles (3 s)**.
   At least 15 distinct valid frames spanning 2 seconds are required. Each joint's
   95th-to-5th percentile angle spread must not exceed 6 degrees. Successful
   captures use median angles. A lost hand, low confidence, or stale frames
   cancel the capture.
3. Click **Adjust robot hand**, then position the robot to match. Return to
   Demonstration calibration; the visual sample is retained. Positions must be
   at least 20 counts inside the recorded endpoints.
4. Once stationary, click **Read current motor positions**. The program reads
   twice to check that the hand is still. Enter a pose name, review the table,
   and click **Save demonstration**.
5. Save at least two different poses, then enable **Use demonstration mapping**.
6. Return to Hand tracking, review available joints and exclusion reasons, then
   enable following.

Each joint uses independent piecewise linear interpolation. Targets outside the
demonstrated angle range clamp to its endpoints; they are not extrapolated.
Joints with only one valid point, less than 5 degrees of total angle change,
insufficient motor travel, or conflicting directions are excluded. Similar
angles spanning less than 3 degrees can be merged, but motor positions differing
by more than 20 counts in the same group are conflicting. Adjacent valid points
must differ by more than 10 motor counts, with a consistent direction throughout.
Demonstration mode limits motor speed commands to 30 in the original controller
units, not joint degrees per second.

Records are stored in `vision_demonstrations.json` beside `vision_teleop.json`.
Each record includes visual medians, variation, valid frame count, measured
positions, and endpoint/direction signatures. Changes to endpoints, directions,
or visual/joint configuration require recalibrating affected records. Deleting
records until fewer than two remain does not automatically restore the original
mapping; disable demonstration mapping explicitly to use the original limit
proportions. Unsaved visual samples last only for the current program session
and must be captured again after reconnecting.

Demonstration angles are visual target coordinates, not measured physical joint
angles, and cannot calibrate collision protection. Demonstration mappings and
measured collision mappings cannot be enabled together; the collision setting
is not changed automatically. Independent motor limits cannot prevent all
finger-to-finger collisions. Verify transitions between recorded poses with
small, slow movements first.
