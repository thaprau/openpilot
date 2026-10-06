from types import SimpleNamespace

import pytest

from cereal import log
from openpilot.selfdrive.controls.lib.longitudinal_planner import (
  LeadApproachAccelPenalty,
  is_lead_approach_detected,
)


def make_lead(status=False, d_rel=0.0, v_rel=0.0):
  return SimpleNamespace(status=status, dRel=d_rel, vRel=v_rel)


def make_radar_state(lead_one=None, lead_two=None):
  return SimpleNamespace(
    leadOne=lead_one or make_lead(),
    leadTwo=lead_two or make_lead(),
  )


def test_lead_approach_inactive_without_relevant_lead():
  assert not is_lead_approach_detected(20.0, make_radar_state(), log.LongitudinalPersonality.standard)


def test_lead_approach_inactive_below_minimum_speed():
  radar_state = make_radar_state(make_lead(status=True, d_rel=10.0, v_rel=-4.0))
  assert not is_lead_approach_detected(2.0, radar_state, log.LongitudinalPersonality.standard)


def test_lead_approach_inactive_when_closing_too_slowly():
  radar_state = make_radar_state(make_lead(status=True, d_rel=25.0, v_rel=-0.2))
  assert not is_lead_approach_detected(20.0, radar_state, log.LongitudinalPersonality.standard)


def test_lead_approach_detected():
  radar_state = make_radar_state(make_lead(status=True, d_rel=35.0, v_rel=-2.0))
  assert is_lead_approach_detected(20.0, radar_state, log.LongitudinalPersonality.standard)


def test_lead_approach_penalty_only_reduces_positive_accel():
  penalty = LeadApproachAccelPenalty(0.05, 0.10)
  penalty.blend = 1.0

  assert penalty.apply(1.0) == pytest.approx(0.9)
  assert penalty.apply(0.0) == 0.0
  assert penalty.apply(-1.0) == -1.0


def test_lead_approach_penalty_can_be_changed_live():
  penalty = LeadApproachAccelPenalty(0.05, 0.10)
  penalty.blend = 1.0

  penalty.set_max_penalty(0.25)
  penalty.update(True)

  assert penalty.apply(1.0) == pytest.approx(0.895)

  for _ in range(29):
    penalty.update(True)
  assert penalty.apply(1.0) == pytest.approx(0.75)


def test_lead_approach_penalty_timing():
  penalty = LeadApproachAccelPenalty(0.05, 0.10)

  # One second to ramp from no penalty to the full 10% reduction.
  for _ in range(20):
    penalty.update(True)
  assert penalty.blend == pytest.approx(1.0)

  # Hold the full reduction for two seconds after detection clears.
  for _ in range(40):
    penalty.update(False)
  assert penalty.blend == pytest.approx(1.0)

  # Two seconds to smoothly remove the reduction.
  for _ in range(40):
    penalty.update(False)
  assert penalty.blend == pytest.approx(0.0)
  assert not penalty.active


def test_lead_approach_penalty_retrigger_is_smooth():
  penalty = LeadApproachAccelPenalty(0.05, 0.10)

  for _ in range(20):
    penalty.update(True)
  for _ in range(40):
    penalty.update(False)
  released_blend = penalty.update(False)
  retriggered_blend = penalty.update(True)

  assert released_blend == pytest.approx(0.975)
  assert retriggered_blend == pytest.approx(1.0)
