"""Unit conversions kept in one place so unit bugs have exactly one home."""
from __future__ import annotations

import math


def deg2rad(x: float) -> float:
    return x * math.pi / 180.0


def rad2deg(x: float) -> float:
    return x * 180.0 / math.pi


def mm2m(x: float) -> float:
    return x / 1000.0


def m2mm(x: float) -> float:
    return x * 1000.0
