"""Shared data types. CONVENTION: everything in this package is SI internally —
joint angles in radians, positions in metres, axis-angle rotations in radians.
Each backend converts to/from its vendor units at its own boundary."""
from __future__ import annotations

from dataclasses import dataclass, replace

@dataclass(frozen=True)
class JointState:
    """
    Joint angles     (rad)
    Joint velocities (rad/s)

    Note: Joint velocities are read only by the user. The robot cannot accept individual joint
          velocities for any of its internal move functions
    """
    positions:      tuple[float, ...]
    velocities:     tuple[float, ...] | None = None

    @classmethod
    def from_vec(cls, j_vec) -> JointState:
        return cls(positions=tuple(j_vec))

    def __repr__(self) -> str:
        s =  (f"JointState"
              f"\nPositions (rad):    {tuple(round(j, 4) for j in self.positions)}")
        if self.velocities is not None:
                s += f"\nVelocities (rad/s): {tuple(round(jv, 4) for jv in self.velocities)}"
        return s

@dataclass(frozen=True, repr=False)
class Pose:
    """TCP pose: position in metres, orientation as axis-angle (rad)."""
    x:  float
    y:  float
    z:  float
    rx: float
    ry: float
    rz: float

    @classmethod
    def from_vec(cls, pose_vec) -> Pose:
        """From 6 numbers (x, y, z, rx, ry, rz), SI."""
        x, y, z, rx, ry, rz = pose_vec
        return cls(x=float(x), y=float(y), z=float(z), rx=float(rx), ry=float(ry), rz=float(rz))

    @classmethod
    def coerce(cls, obj) -> Pose:
        """obj itself if a Pose; else built from its .x .y .z .rx .ry .rz
        attributes, or from a length-6 sequence (SI). TypeError otherwise."""
        if isinstance(obj, Pose):
            return obj
        if all(hasattr(obj, f) for f in _POSE_FIELDS):
            return cls.from_vec([getattr(obj, f) for f in _POSE_FIELDS])
        if not isinstance(obj, (str, bytes)):
            try:
                n = len(obj)
            except TypeError:
                n = None
            if n == 6:
                return cls.from_vec(obj)
        raise TypeError(
            f"cannot make a Pose from {type(obj).__name__}; expected a Pose, an object "
            "with x, y, z, rx, ry, rz attributes, or 6 numbers."
        )

    def __getitem__(self, index: int) -> float:
        return (self.x, self.y, self.z, self.rx, self.ry, self.rz)[index]

    def __len__(self) -> int:
        return 6

    def __iter__(self):
        yield from (self.x, self.y, self.z, self.rx, self.ry, self.rz)

    def __repr__(self) -> str:
        return (f"Pose (m):           (x={self.x:.4f}, y={self.y:.4f}, z={self.z:.4f}, rx={self.rx:.4f}, ry={self.ry:.4f}, rz={self.rz:.4f})")


    def translated(self, dx: float = 0.0, dy: float = 0.0, dz: float = 0.0) -> Pose:
        """Return a new Pose offset by (dx, dy, dz) metres; orientation unchanged."""
        return replace(self, x=self.x + dx, y=self.y + dy, z=self.z + dz)

_POSE_FIELDS = ("x", "y", "z", "rx", "ry", "rz")


def poses_from_flat(values, stride: int = 6) -> list[Pose]:
    """Build a list of Pose from one flat [x,y,z,rx,ry,rz, x,y,z,...] sequence.

    Exists so cross-language callers (e.g. MATLAB) can hand over an entire
    trajectory as a single flattened array in one call, instead of crossing
    the language boundary once per point to construct each Pose.
    """
    values = list(values)
    return [Pose(*values[i:i + stride]) for i in range(0, len(values), stride)]

@dataclass
class MotionParams:
    """Common motion tuning. Backends map these onto vendor parameters and
    ignore those that do not apply."""
    velocity: float         # m/s or rad/s depending on move type
    acceleration: float
    blend_radius: float     # m



@dataclass(frozen=True)
class ServoLimits:
    """Jump guards for streamed Cartesian setpoints (stream_poses, run_loop):
    translation (metres) and orientation (relative rotation angle, rad)."""
    max_first_step_m: float = 0.005
    """First setpoint vs arm.get_pose(): farther than this raises SafetyError
    before servo mode is entered."""

    max_speed_mps: float = 0.1
    """Sets the default per-step limit, 1.5 * max_speed_mps / rate_hz."""

    max_step_m: float | None = None
    """Per-step limit (setpoint vs previous setpoint); overrides the speed-derived default."""

    max_first_step_rad: float = 0.02
    """First setpoint's rotation from arm.get_pose() (~1.1 deg)."""

    max_ang_speed_rps: float = 0.5
    """Sets the default per-step rotation limit, 1.5 * max_ang_speed_rps / rate_hz."""

    max_step_rad: float | None = None
    """Per-step rotation limit; overrides the speed-derived default."""

    def step_limit_m(self, rate_hz: float) -> float:
        if self.max_step_m is not None:
            return self.max_step_m
        return 1.5 * self.max_speed_mps / rate_hz

    def step_limit_rad(self, rate_hz: float) -> float:
        if self.max_step_rad is not None:
            return self.max_step_rad
        return 1.5 * self.max_ang_speed_rps / rate_hz
