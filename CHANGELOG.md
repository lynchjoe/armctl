# Changelog

All notable changes to this project are documented here.
Format based on Keep a Changelog; this project uses Semantic Versioning.

## [0.0.1] - 2026-12-28

First public release.

### Added
- `RobotArm` interface with SI units throughout, and `connect_arm()` to select a
  backend by name.
- Universal Robots backend: RTDE-register protocol against the URScript program in
  `polyscope/`, with a firmware heartbeat watchdog, sequence-numbered commands,
  interruptible stop, explicit fault reset and Dashboard play/stop.
- UFactory xArm5 backend on the xArm Python SDK, with enable, disable and freedrive.
- Discrete moves, Cartesian servo streaming (`stream_poses`) and state reads on both
  backends.
- `run_loop` control loop linking the arm to an external device through the
  `DataSource`/`DataSink` protocols, with stale-data and tick-deadline fail-safes.
- `ServoLimits` jump guard on streamed setpoints.
- Tool levelling (`level_treatment_head`) on both backends.
- `scripts/deploy_polyscope.py` to copy the URScript to a UR controller.
- MATLAB wrapper (`matlab/+armctl`).

### Not yet implemented
- `servo_joints` and digital IO on both backends; `enable`/`disable` on UR.
