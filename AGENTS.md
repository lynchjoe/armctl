# AGENTS.md

Guidance for coding agents (and new contributors) working in this repository.

## Safety

This package moves real robots. The scripts in `examples/` and the tests marked
`hardware` command motion on whatever arm they connect to. Do not run them unless the
person you are working with asks for it. The default `pytest` run uses fakes only.

## Commands

```bash
pip install -e ".[ur,dev]"            # UR backend + tests/lint (pick extras as needed)

pytest                                # unit tests; hardware tests are deselected by default
pytest tests/unit/test_loop.py        # one file
pytest -m hardware                    # hardware tests; need ARMCTL_UR_HOST / ARMCTL_XARM_HOST

nox -s lint                           # ruff, then mypy
ruff check src tests
mypy src
```

## Architecture

The dependency arrow always points inward toward `core/`. Nothing in `core/` imports
from `backends/` or `control/`.

```
core/         robot-agnostic contracts (RobotArm ABC, types, exceptions)
backends/     vendor adapters implementing RobotArm (UR via a custom RTDE-register protocol, UFactory via xarm-python-sdk)
control/      coordination layer: control loop, thread-safe buffer, watchdog, session helper
factory.py    connect_arm() entry point; imports backends lazily to avoid missing-SDK errors
```

Device adapters (for lab instruments, sensors and so on) live in the user's experiment
code, not in this package. They only implement the protocols in `control/sources.py`.

**Key invariant:** all units are SI throughout the internal API: joint angles in
radians, positions in metres, axis-angle rotations in radians. Each backend converts
to and from vendor units at its own boundary (`backends/<vendor>/driver.py`).

### Data flow with a device in the loop

The loop is direction-agnostic: `run_loop(arm, control_fn, source=..., sink=..., observe=...)`
supports device→robot (pass `source`), robot→device (pass `sink` plus
`observe=("pose",)` or `("joints",)`), or both at once.

1. Devices are started inside run_loop's cleanup scope, so a failed `start()` still
   stops the devices already started.
2. A `DataSource` runs a background reader thread, pushing each frame into a
   `LatestValue` buffer (`control/buffer.py`). Sample timestamps must be
   `time.perf_counter()`; an implausible age (< -10 ms or > 1e6 s) raises `SafetyError`.
3. Each tick (`rate_hz`) `run_loop()` (`control/loop.py`) calls `source.latest()`
   (non-blocking), checks staleness via `Watchdog`, reads any arm state named in
   `observe` (checked against `max_pose_age_s` via `arm.get_state_age()`; `None` =
   unknown, unchecked), and passes a `Tick` (`.data`, `.pose`, `.joints`, `.t`, `.seq`,
   `.data_seq`) to `control_fn`. `data_seq` increments only when the source delivers a
   sample with a new timestamp.
4. `control_fn` returns a `Command`: `.arm` (a `Pose`/`JointState`) is servoed via
   `arm.servo_pose()`/`arm.servo_joints()`, `.device` is delivered via `sink.send()`,
   `.done=True` ends the loop after this tick. A bare `Pose | JointState | None` is
   shorthand for an arm-only command.
5. Servo mode: the first tick with an arm setpoint calls
   `arm.begin_servo(period_s=1/rate_hz)`; exit calls `arm.end_servo()` then
   `arm.stop()`. Pose setpoints pass `ServoGuard` (`core/base.py`, limits in
   `ServoLimits`): the first setpoint must be within `max_first_step_m` /
   `max_first_step_rad` of `get_pose()`, each later one within the per-step limits of
   the previous (rotation = relative rotation angle, `transforms.rotvec_angle_between`),
   else `SafetyError`. Non-JointState setpoints go through `Pose.coerce`.
   `stream_poses` uses the same guard and wraps the stream in
   `begin_servo(period_s=1/rate_hz)`/`end_servo()`.
6. Fail-safe: stale source data, or a tick (source read → observe → control_fn → apply
   → `sink.send`) running past `max_tick_s` (default 2 periods), stops the arm and
   raises `SafetyError`. The tick deadline is watched from a separate thread, so it
   fires while the tick is still hung, and also calls `sink.abort()` if the sink
   defines it.
7. `run_loop` returns `LoopResult(reason, ticks, elapsed_s)` with reason `"done"` or
   `"interrupted"` (Ctrl-C, or `stop_event` set). Other exceptions propagate after
   cleanup, carrying `exc.loop_result` with reason `"error"`.
8. `run_loop` may run on a worker thread, for a device whose event loop must own the
   main thread. KeyboardInterrupt only reaches the main thread, so pass
   `stop_event=threading.Event()` and set it from the main thread; it is checked every
   tick, wakes the inter-tick sleep, and exits through the normal cleanup. The
   source/sink methods then run on that worker thread and must not touch
   main-thread-affine state.

### Servo-mode contract for backends

- `begin_servo(period_s=...)` enters streaming mode and seeds the setpoint with the
  current pose. `period_s` is the servo period: UR writes it as servoj `t`, xArm
  ignores it.
- `end_servo()` leaves servo mode with a controlled stop and must be safe when not in
  servo mode. `stop()` also ends it.
- Backends set `self._servo_active` accordingly, and `servo_pose`/`servo_joints` call
  `self._require_servo(...)`, so they raise `MotionError` outside servo mode.
- `get_state_age()` defaults to `None`.
- A backend whose `servo_pose` blocks until the next controller state packet sets
  `paces_servo_on_feedback = True` (UR). `stream_poses` then skips its own sleep;
  otherwise it sleeps to an absolute `next_t += dt` schedule. `run_loop` skips its
  sleep only when also `1/rate_hz <= arm.feedback_period_s` (UR: `1/config.frequency`);
  slower rates keep the absolute schedule.

### Adding a new backend

1. Create `src/armctl/backends/<vendor>/config.py` (dataclass with connection params)
   and `driver.py` (subclass of `RobotArm`).
2. Register the backend in `factory.py` by adding an entry to `_REGISTRY`.
3. Add the vendor SDK as an optional extra in `pyproject.toml`.
4. Use the `_load_sdk()` pattern (lazy import inside `connect()`) so a missing SDK
   raises `BackendUnavailableError` rather than an import error at package load time.
5. Assign `.native` only when the backend wraps a real vendor SDK object.

### Connecting a device

Implement the protocols from `control/sources.py`: `DataSource` (`start()`, `stop()`,
non-blocking `latest() -> Sample | None`) to produce data, and/or `DataSink`
(`start()`, `stop()`, `send(data)`) to accept commands; one object may be both. A sink
may also define an optional `abort()` (not part of the Protocol): run_loop calls it on
a tick-deadline trip, possibly from the watcher thread, so it must be thread-safe and
must not block. Use `LatestValue` from `control/buffer.py` to decouple a background
reader from the control loop's polling. `examples/closed_loop_experiment.py` is a
template; `docs/writing_a_data_source.md` is the guide.

## Testing without hardware

`tests/conftest.py` provides `FakeArm` (models servo mode; `servo_pose` reaches
`.pose` instantly; `get_state_age()` is 0), `FakeSource`, and `FakeDevice` (source +
sink) fixtures. Unit tests use these. Hardware tests are gated with
`@pytest.mark.hardware` and excluded from the default `pytest` run.

## Status of backends

Both backends implement connect, discrete moves, Cartesian servo streaming, state reads
and tool levelling. Still `NotImplementedError`: `servo_joints` and digital IO on both;
`enable`/`disable` on UR.

- **UR** (`backends/universal_robots/`): a custom RTDE-register protocol (UR's `rtde`
  client library, not `ur_rtde`) talking to the URScript program
  `polyscope/armctl_lib.script`. That file's header is the authoritative register map
  and must stay in step with `recipes.xml`. Protocol: sequence-number command trigger
  with ack/done echo, firmware RTDE watchdog (`rtde_set_watchdog` "stop"), interruptible
  stop via a motion thread, explicit `reset_faults()`. The pendant program is two nodes
  (`polyscope/README.md`), and its name must differ from the deployed script's file
  name, since Polyscope exports `<program>.script` on save.
- **xArm** (`backends/ufactory/`): xArm-Python-SDK, xArm5 only. The SDK speaks
  degrees and millimetres. State reads are request/reply RPCs; nonzero codes raise
  `ArmConnectionError`. The SDK gives no state timestamp, so `get_state_age()` returns
  `None`.
