"""The canonical device-in-the-loop script. Copy and adapt this.

The loop is direction-agnostic — the same run_loop covers all three setups:

  device drives robot:  run_loop(arm, control, source=device)
  robot drives device:  run_loop(arm, control, sink=device, observe=("pose",))
  two-way street:       run_loop(arm, control, source=device, sink=device,
                                 observe=("pose",))

Your control function reads whatever it needs from the Tick and returns a
Command saying what (if anything) to send each side this tick."""
from __future__ import annotations

import threading
from typing import Any

from armctl import Command, Pose, Sample, Tick, connect_arm, run_loop
from armctl.control.buffer import LatestValue


class MyDevice:
    """Template adapter for your instrument. It is both a DataSource (the
    background reader pushes each processed frame into a LatestValue buffer so
    latest() never blocks) and a DataSink (send() forwards a command to the
    device). Implement only the half you need."""

    def __init__(self, host: str) -> None:
        self.host = host
        self._buffer: LatestValue[Any] = LatestValue()
        self._reader: threading.Thread | None = None

    def start(self) -> None:
        # TODO: connect to your instrument and start a background reader that
        #       calls self._buffer.set(processed_frame) for each new frame.
        raise NotImplementedError

    def stop(self) -> None:
        # TODO: stop the reader and disconnect.
        raise NotImplementedError

    def latest(self) -> Sample | None:
        return self._buffer.get()

    def send(self, data: Any) -> None:
        # TODO: deliver one command to the instrument (e.g. steering angles).
        raise NotImplementedError


def control(tick: Tick) -> Command:
    """Your science here: map this tick's inputs to this tick's outputs."""
    # TODO: replace with your real control law.
    z = 0.30 + 0.0 * tick.data
    return Command(
        arm=Pose(x=0.4, y=0.0, z=z, rx=3.14159, ry=0.0, rz=0.0),
        device={"focus": (tick.pose.x, tick.pose.y, tick.pose.z)},
    )


def main() -> None:
    device = MyDevice(host="192.168.1.50")
    with connect_arm("ur", host="192.168.1.1") as arm:
        run_loop(
            arm,
            control,
            source=device,          # device data -> tick.data
            sink=device,            # Command.device -> device.send()
            observe=("pose",),      # arm pose -> tick.pose
            rate_hz=30,
            max_staleness_s=0.1,
        )


if __name__ == "__main__":
    main()
