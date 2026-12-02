"""Tier 1 coverage for the ACU wire <-> joint conversions in acu_sim_bridge.py.

- Pitch: the control stack's wire values (full front/back, acu_node's
  bang-bang extremes, neutral) land where the SDF joint expects them;
  clamping; feedback is the exact inverse in metres.
- Roll: centidegrees -> radians, limits, clamping.
"""

from __future__ import annotations

import math

import pytest
from nautilus_hal.bridges.acu_sim_bridge import (
    PITCH_HALF_STROKE_M,
    pitch_joint_to_wire_m,
    pitch_wire_to_joint,
    roll_wire_to_joint,
)
from py_pkg.robot_specs import ACU_PITCH_MM_PER_M, ACU_PITCH_NEUTRAL_MM
from py_pkg.scenarios.spec.control import AcuPitchSpec

SDF_PITCH_LIMIT_M = 0.05975  # ACU_pitch_joint <upper> in model.sdf


def test_half_stroke_matches_sdf_joint_limit():
    assert PITCH_HALF_STROKE_M == pytest.approx(SDF_PITCH_LIMIT_M)


# ---------------------------------------------------------------------------
# Pitch
# ---------------------------------------------------------------------------


@pytest.mark.parametrize(
    "wire_mm, joint_m",
    [
        (-119.5, +0.05975),  # full front -> front end of the joint
        (-110.0, +0.05025),  # acu_node "diving" extreme
        (-59.75, 0.0),  # exact centre
        (-10.0, -0.04975),  # acu_node "climbing" extreme
        (0.0, -0.05975),  # full aft
    ],
)
def test_pitch_wire_to_joint_table(wire_mm, joint_m):
    got, clamped = pitch_wire_to_joint(wire_mm)
    assert got == pytest.approx(joint_m, abs=1e-12)
    assert not clamped


def test_pitch_bang_bang_extremes_stay_off_the_end_stops():
    # acu_node's two extremes must not command the joint into its stops.
    for limit_m in AcuPitchSpec().output_limits:
        joint, _ = pitch_wire_to_joint(round(limit_m * ACU_PITCH_MM_PER_M))
        assert abs(joint) < SDF_PITCH_LIMIT_M - 0.005


def test_pitch_neutral_is_the_joint_centre():
    joint, clamped = pitch_wire_to_joint(ACU_PITCH_NEUTRAL_MM)
    assert not clamped
    assert abs(joint) <= 0.0005  # Int16 mm wire: within half a millimetre


def test_more_negative_wire_is_further_forward():
    fronts = [pitch_wire_to_joint(mm)[0] for mm in (0, -30, -60, -90, -119)]
    assert fronts == sorted(fronts)


@pytest.mark.parametrize(
    "wire_mm, joint_m",
    [(5.0, -0.05975), (32767.0, -0.05975), (-130.0, +0.05975), (-32768.0, +0.05975)],
)
def test_pitch_out_of_range_clamps_and_flags(wire_mm, joint_m):
    got, clamped = pitch_wire_to_joint(wire_mm)
    assert got == pytest.approx(joint_m)
    assert clamped


@pytest.mark.parametrize("wire_mm", [-119.5, -110.0, -60.0, -59.75, -10.0, 0.0])
def test_pitch_feedback_is_inverse_in_metres(wire_mm):
    joint, _ = pitch_wire_to_joint(wire_mm)
    assert pitch_joint_to_wire_m(joint) == pytest.approx(
        wire_mm / ACU_PITCH_MM_PER_M, abs=1e-12
    )


# ---------------------------------------------------------------------------
# Roll
# ---------------------------------------------------------------------------


@pytest.mark.parametrize(
    "cdeg, rad",
    [(0, 0.0), (1500, math.radians(15)), (-1500, -math.radians(15)),
     (3000, math.radians(30)), (-3000, -math.radians(30))],
)
def test_roll_wire_to_joint_table(cdeg, rad):
    got, clamped = roll_wire_to_joint(cdeg)
    assert got == pytest.approx(rad, abs=1e-12)
    assert not clamped


def test_roll_limit_matches_sdf_joint_limit():
    got, _ = roll_wire_to_joint(3000)
    assert got == pytest.approx(0.5236, abs=1e-4)  # ACU_roll_joint <upper>


@pytest.mark.parametrize("cdeg, rad", [(3001, math.radians(30)), (-32768, -math.radians(30))])
def test_roll_out_of_range_clamps_and_flags(cdeg, rad):
    got, clamped = roll_wire_to_joint(cdeg)
    assert got == pytest.approx(rad)
    assert clamped
