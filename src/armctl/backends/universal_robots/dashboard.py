"""Minimal client for the UR Dashboard server (TCP 29999, CB3 / Polyscope 3.x).

Line protocol: a greeting line on connect, then one command per line and one
reply line each. Only a small subset is allowed (ALLOWED_COMMANDS); anything
else raises before it reaches the socket. Unlocking a protective stop, closing
popups, powering, brake release, load/shutdown are operator actions on the
pendant by design, so this client cannot send them.

`play` is allowed: the armctl pendant program arms its own RTDE watchdog and
never moves without a cmd_seq change from Python (polyscope/armctl_lib.script),
so starting it moves nothing. URArm.connect() checks the loaded program name
and safety mode before playing.
"""
from __future__ import annotations

import socket
import time

from ...core.exceptions import ArmConnectionError, MotionError
from ...utils.logging import get_logger

logger = get_logger(__name__)

DASHBOARD_PORT = 29999

ALLOWED_COMMANDS = frozenset(
    {"stop", "play", "programState", "safetymode", "robotmode", "get loaded program"}
)

PROGRAM_STATES = ("PLAYING", "STOPPED", "PAUSED")


class Dashboard:
    """One TCP session to the Dashboard server.

    Allow-listed to stop / play / programState / safetymode / robotmode / get
    loaded program; `send()` raises ValueError on anything else. In particular it can
    never unlock a protective stop: that is an operator action by design.
    Socket errors raise ArmConnectionError.
    """

    def __init__(self, host: str, port: int = DASHBOARD_PORT, timeout_s: float = 2.0) -> None:
        self.host = host
        self.port = port
        self.timeout_s = timeout_s
        self._sock: socket.socket | None = None
        self._buf = b""
        self.greeting: str | None = None

    # -- session ----------------------------------------------------------
    def connect(self) -> None:
        if self._sock is not None:
            return
        try:
            self._sock = socket.create_connection((self.host, self.port), timeout=self.timeout_s)
            self._sock.settimeout(self.timeout_s)
            self._buf = b""
            self.greeting = self._readline()  # "Connected: Universal Robots Dashboard Server"
        except (OSError, ArmConnectionError) as e:
            self.close()
            raise ArmConnectionError(
                f"dashboard {self.host}:{self.port} unreachable: {e}"
            ) from e

    def close(self) -> None:
        if self._sock is not None:
            try:
                self._sock.close()
            except OSError:
                pass
        self._sock = None
        self._buf = b""

    def __enter__(self) -> Dashboard:
        self.connect()
        return self

    def __exit__(self, *exc) -> None:
        self.close()

    # -- protocol -----------------------------------------------------------
    def _readline(self) -> str:
        assert self._sock is not None
        while b"\n" not in self._buf:
            chunk = self._sock.recv(1024)  # raises socket.timeout (an OSError)
            if not chunk:
                raise ArmConnectionError(f"dashboard {self.host}:{self.port} closed the connection")
            self._buf += chunk
        line, self._buf = self._buf.split(b"\n", 1)
        return line.decode(errors="replace").strip()

    def send(self, command: str) -> str:
        """Send one allow-listed command, return its reply line."""
        if command not in ALLOWED_COMMANDS:
            raise ValueError(
                f"dashboard command {command!r} is not allowed; armctl only sends "
                f"{sorted(ALLOWED_COMMANDS)}. Unlocking a protective stop, popups, "
                "power, brakes and load are operator actions on the pendant."
            )
        self.connect()
        assert self._sock is not None
        try:
            self._sock.sendall(command.encode() + b"\n")
            return self._readline()
        except OSError as e:
            self.close()
            raise ArmConnectionError(
                f"dashboard {self.host}:{self.port} failed on {command!r}: {e}"
            ) from e

    # -- queries ------------------------------------------------------------
    def program_state(self) -> tuple[str, str]:
        """('PLAYING' | 'STOPPED' | 'PAUSED', program name)."""
        reply = self.send("programState")
        parts = reply.split(maxsplit=1)
        if not parts or parts[0] not in PROGRAM_STATES:
            raise ArmConnectionError(f"unexpected programState reply: {reply!r}")
        return parts[0], parts[1] if len(parts) > 1 else ""

    def safety_mode(self) -> str:
        """e.g. 'NORMAL', 'REDUCED', 'PROTECTIVE_STOP'."""
        return self._labelled("safetymode", "Safetymode:")

    def robot_mode(self) -> str:
        """e.g. 'RUNNING', 'IDLE', 'POWER_OFF'."""
        return self._labelled("robotmode", "Robotmode:")

    def loaded_program(self) -> str | None:
        """Path of the loaded program, or None if nothing is loaded."""
        reply = self.send("get loaded program")
        if reply.startswith("Loaded program:"):
            return reply.split(":", 1)[1].strip()
        if reply.startswith("No program loaded"):
            return None
        raise ArmConnectionError(f"unexpected 'get loaded program' reply: {reply!r}")

    def _labelled(self, command: str, label: str) -> str:
        reply = self.send(command)
        if not reply.startswith(label):
            raise ArmConnectionError(f"unexpected {command} reply: {reply!r}")
        return reply[len(label):].strip()

    # -- actions --------------------------------------------------------------
    def stop_program(self, timeout_s: float = 3.0, poll_s: float = 0.05) -> None:
        """Stop the pendant program and wait until programState is STOPPED.

        No-op if already STOPPED. Raises MotionError if it is still not stopped
        after timeout_s, ArmConnectionError if the server is unreachable.
        """
        state, _ = self.program_state()
        if state == "STOPPED":
            return
        reply = self.send("stop")
        if not reply.startswith("Stopped"):
            # e.g. "Failed to execute: stop"; the poll below decides.
            logger.warning("dashboard stop replied %r", reply)
        deadline = time.monotonic() + timeout_s
        while True:
            state, name = self.program_state()
            if state == "STOPPED":
                return
            if time.monotonic() >= deadline:
                raise MotionError(
                    f"pendant program {name!r} still {state} {timeout_s:.1f}s after dashboard stop"
                )
            time.sleep(poll_s)

    def play_program(self, timeout_s: float = 3.0, poll_s: float = 0.05) -> None:
        """Play the loaded program and wait until programState is PLAYING.

        Raises MotionError on a "Failed to execute: play" reply (e.g. protective
        stop, no program loaded) or if it is not PLAYING after timeout_s.
        """
        reply = self.send("play")
        if not reply.startswith("Starting program"):
            raise MotionError(f"dashboard play refused: {reply!r}")
        deadline = time.monotonic() + timeout_s
        while True:
            state, name = self.program_state()
            if state == "PLAYING":
                return
            if time.monotonic() >= deadline:
                raise MotionError(
                    f"pendant program {name!r} still {state} {timeout_s:.1f}s after dashboard play"
                )
            time.sleep(poll_s)
