# armctl

One Python API for Universal Robots and UFactory xArm arms over Ethernet, plus a
control loop that links the arm to an external device in either direction: the device
can drive the robot, the robot can drive the device, or both at once.

armctl was developed at the University of Michigan Histotripsy Center to position
histotripsy (focused-ultrasound therapy) transducers with robot arms. The library is
general, but that origin explains a few names: the "treatment head" in
`level_treatment_head` is the transducer mounted on the flange.

```python
from armctl import MotionParams, connect_arm

with connect_arm("ur", host="192.168.1.1") as arm:     # connects; stops + disconnects on exit
    pose = arm.get_pose()
    arm.move_pose(pose.translated(dz=0.01),            # 1 cm up, orientation unchanged
                  MotionParams(velocity=0.05, acceleration=0.05, blend_radius=0.0))
```

Swap `"ur"` for `"xarm"` and the same script drives the other arm. Everything in the
API is SI: metres, radians, axis-angle rotations. Each backend converts to and from its
vendor's units at its own boundary.

> **This code moves real robots.** It is research software, developed and tested on one
> UR5 (CB3, Polyscope 3.11) and four xArm5s. Read the safety section below, start with
> small moves at low speed, and keep the emergency stop within reach.

## What it does

- **Discrete moves:** `move_pose` and `move_joints`, blocking until the arm has arrived.
- **Streamed setpoints:** `stream_poses` sends a trajectory at a fixed rate (125 Hz by
  default) in the controller's servo mode.
- **Device in the loop:** `run_loop` calls your control function once per tick with the
  freshest device data and arm state, and applies the command it returns. You write no
  threads.
- **State reads:** `get_pose`, `get_joint_state`.
- **Tool levelling:** `level_treatment_head` brings the flange-mounted tool (for us, the
  transducer) level with a small wrist-only move.
- **MATLAB wrapper:** a thin `+armctl` package that calls the Python package through
  MATLAB's `py.` interface.

Not implemented yet: `servo_joints` and digital IO on both backends, and
`enable`/`disable` on UR. These raise `NotImplementedError`.

## Supported hardware

| Backend | Name in `connect_arm` | Tested on | Notes |
|---|---|---|---|
| Universal Robots | `"ur"` | UR5, CB3, Polyscope 3.11 | Needs a program on the controller (below). e-Series is untested. |
| UFactory xArm | `"xarm"` | xArm5 | `connect()` refuses arms with a different axis count. |

## Install

armctl is not on PyPI. Clone the repository and install it in editable mode, picking the
extras you need:

```bash
pip install -e ".[ur]"            # Universal Robots
pip install -e ".[xarm]"          # UFactory xArm
pip install -e ".[ur,dev]"        # UR plus tests and lint
```

The `ur` extra pulls UR's official
[RTDE Python Client Library](https://github.com/UniversalRobots/RTDE_Python_Client_Library)
from GitHub, since it is not published on PyPI. Python 3.12 or newer.

## Universal Robots: one-time controller setup

The UR backend does not use `ur_rtde`. It talks to a URScript program that runs on the
controller, over RTDE registers, so that program has to be installed once:

1. Copy `polyscope/armctl_lib.script` to `/programs/` on the controller:
   `python scripts/deploy_polyscope.py HOST` (over ssh/scp), or a USB stick.
2. On the pendant, build a program named `armctl` with two nodes:
   - BeforeStart > Script (File) `/programs/armctl_lib.script`
   - Robot Program > Script (Line) `armctl_main()`
3. Save it and leave it loaded. `connect()` presses Play through the Dashboard server
   and `disconnect()` stops it.

The program name must differ from the script's file name, because Polyscope writes
`<program>.script` next to the program on every save. The register map and the
reasoning behind the protocol are in the header of `polyscope/armctl_lib.script`;
[docs/getting_started.md](docs/getting_started.md) covers updating the script.

## Streaming and closed-loop control

Stream any iterable of poses; the first one must be close to where the arm already is:

```python
import math

start = arm.get_pose()
n = 250                                                  # 2 s at 125 Hz
path = [start.translated(dx=0.0125 * (1 - math.cos(math.pi * i / n)))
        for i in range(n + 1)]                           # 25 mm along x, at rest at both ends
arm.stream_poses(path, rate_hz=125)
```

Put a device in the loop by handing `run_loop` a control function:

```python
from armctl import Command, Tick, run_loop

home = arm.get_pose()

def control(tick: Tick) -> Command:
    # tick.data: freshest sample from the device; tick.pose: arm pose this tick
    target = home.translated(dz=0.01 * tick.data)
    return Command(arm=target, device={"z": tick.pose.z})

run_loop(arm, control, source=device, sink=device, observe=("pose",), rate_hz=30)
```

`source`, `sink` and `observe` decide the direction. A device is any object with
`start()`, `stop()` and `latest()` (a source) and/or `send()` (a sink); see
[docs/writing_a_data_source.md](docs/writing_a_data_source.md) and
`examples/closed_loop_experiment.py`.

## Safety behaviour

- **Jump guard:** streamed Cartesian setpoints are checked before they are sent. The
  first must be within 5 mm and about 1.1 degrees of the arm's current pose, and each
  later one within a per-step limit of the previous. A violation raises `SafetyError`
  and nothing is sent. Limits are in `ServoLimits`.
- **Stale data:** `run_loop` stops the arm and raises `SafetyError` if the source's
  data is older than `max_staleness_s`, or if one tick runs past `max_tick_s`. The tick
  deadline is watched from a separate thread, so it fires while a tick is hung.
- **Always stops on exit:** leaving the `with` block or `run_loop`, normally or through
  an exception, stops the arm.
- **UR heartbeat:** the controller's own RTDE watchdog stops the program if the Python
  process goes silent for about a second. A trip is a protective stop that an operator
  unlocks on the pendant; armctl never unlocks one for you.

None of this replaces the robot's own safety configuration or a risk assessment of your
setup.

## Layout

```
src/armctl/
  core/         robot-agnostic contracts and types (RobotArm, Pose, exceptions)
  backends/     vendor adapters implementing RobotArm (UR, UFactory)
  control/      control loop, thread-safe buffer, watchdog, session helper
  factory.py    connect_arm(); imports a backend only when it is asked for
polyscope/      robot-side URScript, and a README describing the pendant program
matlab/         MATLAB wrapper
examples/       runnable scripts
docs/           guides
```

Dependencies point inward toward `core/`. Device adapters live in your own experiment
code and only need to satisfy the two small protocols in `control/sources.py`, so armctl
never depends on instrument software.

## Documentation

- [Getting started](docs/getting_started.md)
- [Connecting a device](docs/writing_a_data_source.md)
- [MATLAB](docs/matlab.md)

## Development

```bash
pytest               # unit tests; hardware tests are deselected by default
pytest -m hardware   # connects to real robots; see below
nox -s lint          # ruff, then mypy
```

The unit tests run against fakes in `tests/conftest.py` and need no robot. The hardware
tests connect and read state without commanding motion. Each is skipped unless its
address is set: `ARMCTL_UR_HOST` for a UR (or URSim), `ARMCTL_XARM_HOST` for an xArm.

## Credits

Written by Joseph Lynch at the University of Michigan Histotripsy Center.

## License

BSD 3-Clause. See [LICENSE](LICENSE).
