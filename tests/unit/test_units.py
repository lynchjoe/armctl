import math

from armctl.core import units


def test_deg_rad_roundtrip():
    assert math.isclose(units.rad2deg(units.deg2rad(90.0)), 90.0)


def test_mm_m_roundtrip():
    assert math.isclose(units.m2mm(units.mm2m(1234.0)), 1234.0)
