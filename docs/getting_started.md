# Getting started

armctl gives every supported arm the same small interface, `RobotArm`. You ask
`connect_arm()` for an arm by name, use it inside a `with` block, and every position
you pass or read is SI: metres, radians, axis-angle rotations.

## 1. Install

armctl needs Python 3.12 or newer and is not on PyPI. From a clone of the repository:

```bash
pip install -e ".[ur]"        # Universal Robots
pip install -e ".[xarm]"      # UFactory xArm
```

The `ur` extra installs UR's official RTDE Python Client Library from GitHub (it is not
on PyPI). The `xarm` extra installs `xarm-python-sdk`. A backend whose SDK is missing
raises `BackendUnavailableError` when you connect, not when you import armctl.

## 2. Prepare the robot

### Universal Robots

The UR backend talks to a URScript program running on the controller, so that program
must be installed once. The backend was developed on a UR5 with a CB3 controller and
Polyscope 3.11.

1. Copy `polyscope/armctl_lib.script` to `/programs/` on the controller. Either run
   `python scripts/deploy_polyscope.py HOST`, which uses ssh/scp, or carry it over on a
   USB stick.
2. On the pendant, create a program named `armctl` with exactly two nodes:
   - BeforeStart > Script (File) `/programs/armctl_lib.script`
   - Robot Program > Script (Line) `armctl_main()`
3. Save it and leave it loaded. [polyscope/README.md](../polyscope/README.md) shows
   what the finished program tree looks like and explains why it is that small.

Do not name the program `armctl_lib`: Polyscope writes `<program>.script` beside the
program on every save and would overwrite the deployed file.

After that the pendant is only needed to unlock a protective stop. `connect()` checks
that `armctl.urp` is the loaded program and that the safety mode is normal or reduced,
starts its heartbeat, and presses Play through the Dashboard server. `disconnect()` stops the
program again. If a different program is loaded, `connect()` refuses and leaves the
pendant as it found it.

#### Updating the script

When you change `armctl_lib.script`, deploy it again, then stop, exit and reload the
program on the pendant so the controller compiles the new file.

```bash
python scripts/deploy_polyscope.py HOST            # copy; keeps a timestamped .bak on the controller
python scripts/deploy_polyscope.py HOST --check    # compare checksums only
python scripts/deploy_polyscope.py HOST --dry-run  # print the commands, run nothing
```

- The deploy refuses to run while the program is playing.
- It logs in over ssh as `root` by default (`--user` changes it) and never takes a
  password itself: use ssh keys, or type the password at ssh's prompt.
- `Compile error: Duplicate label 1` on the pendant means the program was saved under
  the script's name and Polyscope's export has overwritten the deployed file.
- Compile and runtime errors from the script are logged on the controller in
  `/tmp/log/urcontrol/current`.

### UFactory xArm

No controller-side setup. The backend is written for the 5-axis xArm5; `connect()`
refuses an arm that reports a different axis count. It also refuses a controller that
reports an error code, with a message naming the faulted joint where the SDK gives one.

## 3. Connect and read state

```python
from armctl import connect_arm

with connect_arm("ur", host="192.168.1.1") as arm:
    print(arm.get_pose())           # Pose: x, y, z (m), rx, ry, rz (axis-angle, rad)
    print(arm.get_joint_state())    # JointState: positions (rad), velocities (rad/s) or None
```

`connect_arm("xarm", host=...)` returns the xArm backend with the same methods. The
`with` block connects on entry. On exit, including on an exception, it stops the arm
and disconnects.

## 4. Move

A discrete move blocks until the arm has arrived. `MotionParams` is required.

```python
from armctl import MotionParams, connect_arm

slow = MotionParams(velocity=0.05, acceleration=0.05, blend_radius=0.0)

with connect_arm("ur", host="192.168.1.1") as arm:
    home = arm.get_pose()
    arm.move_pose(home.translated(dz=0.01), slow)   # 1 cm up in the base frame
    arm.move_pose(home, slow)
```

`velocity` and `acceleration` are in m/s and m/s² for `move_pose`, and in rad/s and
rad/s² for `move_joints`. Start from the arm's current pose and offset it, as above,
rather than typing in an absolute pose for a robot you have not measured.

## 5. Stream a trajectory

`stream_poses` puts the controller in servo mode, sends one pose per period, waits for
the arm to settle, and leaves servo mode. It accepts any iterable, including a
generator.

```python
import math

with connect_arm("ur", host="192.168.1.1") as arm:
    start = arm.get_pose()
    n = 250                                                  # 2 s at 125 Hz
    path = (start.translated(dx=0.0125 * (1 - math.cos(math.pi * i / n)))
            for i in range(n + 1))                           # 25 mm along x
    arm.stream_poses(path, rate_hz=125)
```

Two rules keep a stream safe:

- **Start where the arm is.** The first pose must be within 5 mm and about 1.1 degrees
  of the current pose, and each later pose within a per-step limit of the one before
  it. Otherwise `SafetyError` is raised and nothing is sent. Pass
  `limits=ServoLimits(...)` to change the limits.
- **Start and end at rest.** Ease the speed in and out, as the cosine above does. A
  stream that ends at speed stops short of its last pose.

`examples/ur_servo_circle.py` and `examples/xarm_servo_circle.py` stream a circle with
a speed ramp at each end.

## 6. Put a device in the loop

`run_loop` runs your control function at a fixed rate and handles the timing, the
stale-data check and the cleanup. See [Connecting a device](writing_a_data_source.md).

## When something goes wrong

Every error armctl raises derives from `ArmError`:

| Exception | Meaning |
|---|---|
| `ArmConnectionError` | Could not reach the robot, or the connection dropped. |
| `MotionError` | The controller rejected a command, or a move failed or timed out. |
| `SafetyError` | A guard refused to act: setpoint jump, stale data, tick overrun, bad safety mode. |
| `ConfigurationError` | Unknown robot name or bad configuration. |
| `BackendUnavailableError` | The backend's SDK is not installed. |

On UR, `arm.reset_faults()` clears the robot-side fault register after a rejected
command. It does not unlock a protective stop or restart a stopped program; do those on
the pendant, then reconnect. On xArm, `arm.enable()` re-arms the arm after `stop()` or
a clearable error.

## What is not implemented

`servo_joints` and digital IO on both backends, and `enable`/`disable` on UR, raise
`NotImplementedError`.
