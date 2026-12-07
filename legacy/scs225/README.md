# Archived SCS225 experiments

These 16 standalone scripts and their dual-bus configuration were moved out of
`orca_core` because they target an unregistered SCS225 backend, not the active
right-hand STS3215 desktop. They include ROS/RViz demos, pose tools and individual
joint calibration experiments. Several execute hardware operations at module
import time; they are not imported or packaged by the current application.

Files are retained for reference, not advertised as supported entry points.
Do not use their automatic current-based calibration on the STS3215 hand.
The old driver source remains isolated in `orca_core/hardware/scs225_client.py`
and `dual_scs225_client.py` for historical reference; neither is registered.

Use `start_orca.bat` at the repository root and the staged calibration workflow
documented in [STS3215](../../docs/sts3215.md).
