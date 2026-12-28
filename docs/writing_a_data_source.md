# Connecting a device

`run_loop` is a fixed-rate loop that sits between the arm and one external device. Each
tick it collects the inputs you asked for into a `Tick`, calls your control function,
and applies the `Command` it returns. The device is your own code: it only has to
satisfy one or both of two small protocols, so armctl never imports instrument software.

## The two protocols

Both live in `armctl/control/sources.py`, and one object may implement both.

- `DataSource`, a device that produces data: `start()`, `stop()`, and a non-blocking
  `latest() -> Sample | None`.
- `DataSink`, a device that accepts commands: `start()`, `stop()`, and `send(data)`.

The protocols are duck typed: they are `typing.Protocol` classes, so your class does
not inherit from them, and any object that has the methods qualifies. If your
instrument's own class lacks them, wrap it in a small adapter class. Both protocols are
`runtime_checkable`, which only means `isinstance(device, DataSource)` works; it does
not change your class.

Who controls whom is decided when you call `run_loop`:

```python
run_loop(arm, control, source=device)                      # device drives robot
run_loop(arm, control, sink=device, observe=("pose",))     # robot drives device
run_loop(arm, control, source=device, sink=device,
         observe=("pose",))                                # both directions
```

## Writing a source

A source usually wraps a background reader thread. `LatestValue` is a thread-safe
single-slot buffer that keeps only the newest value and timestamps it for you, so the
loop always reads fresh data and never queues up behind a slow device.

```python
import threading

from armctl import Sample
from armctl.control.buffer import LatestValue


class MySensor:
    def __init__(self) -> None:
        self._buffer: LatestValue[float] = LatestValue()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    def start(self) -> None:
        self._stop.clear()
        self._thread = threading.Thread(target=self._read, daemon=True)
        self._thread.start()

    def _read(self) -> None:
        while not self._stop.is_set():
            self._buffer.set(read_one_frame())     # your acquisition and processing

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join()

    def latest(self) -> Sample | None:
        return self._buffer.get()                  # never blocks
```

If you build a `Sample` yourself, its `timestamp` must come from `time.perf_counter()`.
The loop measures staleness on that clock, and a timestamp from `time.time()` raises
`SafetyError`.

## Writing a sink

`send(data)` is called at most once per tick, from the loop's thread, with whatever
your control function put in `Command.device`. It must return quickly; queue the work
or hand it to another thread if delivery is slow.

A sink may also define `abort()`. It is not part of the protocol. `run_loop` calls it
when a tick overruns its deadline, possibly from a watcher thread while the loop is
still stuck inside `send()`, so it must be thread-safe and must not block.

## The control function

```python
from armctl import Command, Tick

def control(tick: Tick) -> Command:
    ...
```

`Tick` carries this tick's inputs. A field is `None` unless you configured it.

| Field | Content |
|---|---|
| `data` | Newest sample's data, when `source` is given. |
| `pose` | Arm TCP pose, when `"pose"` is in `observe`. |
| `joints` | Arm joint state, when `"joints"` is in `observe`. |
| `t` | Seconds since the loop started. |
| `seq` | Tick counter: 0, 1, 2, ... |
| `data_seq` | Count of distinct samples seen. A change since the last tick means `data` is new. |

`Command` says what to do this tick. Either side may be left out.

| Field | Effect |
|---|---|
| `arm` | A `Pose` or `JointState` setpoint to servo. |
| `device` | Payload passed to `sink.send()`. |
| `done` | `True` ends the loop after this tick's commands are applied. |

Returning a bare `Pose`, `JointState` or `None` is shorthand for an arm-only command.

With a source configured, the control function is not called until the first sample
has arrived.

## What the loop guarantees

- **Servo mode is handled for you.** The first tick with an arm setpoint enters servo
  mode; leaving the loop ends it and stops the arm.
- **Setpoints are checked.** Pose setpoints pass the same jump guard as `stream_poses`:
  the first must be near the arm's current pose and each later one near the previous.
- **Stale data stops the arm.** If the source's newest sample is older than
  `max_staleness_s`, the arm is stopped and `SafetyError` is raised.
- **A hung tick stops the arm.** A tick that runs past `max_tick_s` (two periods by
  default) stops the arm, calls `sink.abort()` if it exists, and raises `SafetyError`.
- **Devices are stopped.** `run_loop` starts the source and sink and stops them on the
  way out, including after a failed `start()`. Pass `manage_devices=False` to manage
  them yourself.

`run_loop` returns a `LoopResult` with `reason` `"done"` or `"interrupted"` (Ctrl-C or
`stop_event`), the tick count and the elapsed time. Any other exception propagates
after cleanup with the result attached as `exc.loop_result`.

## Running the loop off the main thread

Ctrl-C only reaches the main thread. If your device's event loop must own the main
thread, run `run_loop` on a worker thread and stop it with an event:

```python
stop = threading.Event()
worker = threading.Thread(target=run_loop, args=(arm, control),
                          kwargs={"source": device, "stop_event": stop})
worker.start()
...
stop.set()       # checked every tick; exits through the normal cleanup
worker.join()
```

The source and sink methods then run on the worker thread, so they must not touch
state that belongs to the main thread.

`examples/closed_loop_experiment.py` is a template to copy.
