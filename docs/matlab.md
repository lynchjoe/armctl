# MATLAB

MATLAB calls the Python `armctl` package through its built-in `py.` interface, so the
library is written once in Python. The `matlab/+armctl` folder is a thin wrapper that
converts between MATLAB arrays and armctl's types.

## Setup

1. Install armctl in a Python environment whose version your MATLAB release supports.
   armctl needs Python 3.12 or newer, so the release must support 3.12.
   Supported Python versions vary by release; check MathWorks' compatibility table.
2. Point MATLAB at that interpreter: `pyenv('Version', '/path/to/python')`.
3. Add the repository's `matlab/` folder to the MATLAB path. `+armctl` is a package
   namespace, so functions are called as `armctl.connectArm(...)`.

## Use

```matlab
arm = armctl.connectArm('ur', '192.168.1.1');   % or 'xarm'

p = arm.getPose();            % 1x6 [x y z rx ry rz], metres and radians
p(3) = p(3) + 0.01;
arm.movePose(p, 0.05, 0.05);  % pose, velocity, acceleration

clear arm                     % stops the arm and disconnects
```

| Method | Does |
|---|---|
| `armctl.connectArm(robot, host)` | Connects and returns an `armctl.Arm`. |
| `getPose()` | Current TCP pose as a 1x6 double. |
| `movePose(pose, v, a)` | Discrete move, blocking. |
| `streamPoses(poses, rate_hz)` | Streams an Nx6 matrix of poses; `rate_hz` defaults to 125. |
| `stop()` | Stops the arm. |

`streamPoses` hands the whole trajectory to Python in one call, because crossing the
MATLAB/Python boundary once per point is slow enough to delay the first setpoint. The
same jump guard applies as in Python: the first row must be the arm's current pose, or
within 5 mm of it.

The wrapper covers only the calls above. Anything else on the Python object, such as
the control loop, has no MATLAB wrapper yet.

Examples are in `matlab/examples/`.
