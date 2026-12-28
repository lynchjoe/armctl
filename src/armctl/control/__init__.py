"""Coordination layer: owns the control loop, concurrency, and the watchdog.
This is framework-style code — it calls the user's control function; the user
does not manage threads. Data can flow device→arm, arm→device, or both."""
from .loop import Command, LoopResult, Tick, run_loop
from .sources import DataSink, DataSource, Sample

__all__ = ["run_loop", "Tick", "Command", "LoopResult", "DataSource", "DataSink", "Sample"]
