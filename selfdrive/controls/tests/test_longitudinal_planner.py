from types import SimpleNamespace

import pytest

from cereal import log
from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.values import CAR
from openpilot.common.params import Params
from openpilot.selfdrive.controls.lib.longitudinal_planner import (
  LeadApproachAccelPenalty,
  LongitudinalPlanner,
  is_lead_approach_detected,
)
from openpilot.selfdrive.test.longitudinal_maneuvers.plant import Plant


def make_lead(status=False, d_rel=0.0, v_rel=0.0):
  return SimpleNamespace(status=status, dRel=d_rel, vRel=v_rel)


def make_radar_state(lead_one=None, lead_two=None):
  return SimpleNamespace(
    leadOne=lead_one or make_lead(),
    leadTwo=lead_two or make_lead(),
  )


def make_planner():
  CP = CarInterface.get_non_essential_params(CAR.HONDA_CIVIC)
  CP_SP = CarInterface.get_non_essential_params_sp(CP, CAR.HONDA_CIVIC)
  return LongitudinalPlanner(CP, CP_SP)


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


@pytest.mark.parametrize("max_penalty", [0, 30, 50, 100])
def test_lead_approach_penalty_setting(max_penalty):
  params = Params()
  params.put("LeadApproachAccelPenalty", max_penalty)

  planner = make_planner()

  assert planner.lead_approach_accel_penalty.max_penalty == pytest.approx(max_penalty / 100.0)
  assert params.get("LeadApproachAccelPenalty") == max_penalty


@pytest.mark.parametrize(("setting", "expected"), [(-200, -1.0), (-20, -0.2), (0, 0.0), (50, 0.5), (200, 2.0), (300, 2.0)])
def test_lead_approach_accel_max_setting(setting, expected):
  params = Params()
  params.put("LeadApproachAccelMax", setting)

  planner = make_planner()

  assert planner.lead_approach_accel_penalty.max_accel == pytest.approx(expected)
  assert params.get("LeadApproachAccelMax") == round(expected * 100)


def test_lead_approach_accel_max_defaults_to_off():
  planner = make_planner()
  penalty = planner.lead_approach_accel_penalty
  for _ in range(20):
    penalty.update(True)

  assert penalty.max_accel == 2.0
  assert penalty.apply(1.0) == pytest.approx(0.9)
  assert penalty.apply(-0.1) == -0.1


@pytest.mark.parametrize("max_penalty", [0.0, 0.5, 1.0])
@pytest.mark.parametrize("accel", [1.0, 0.0, -0.1, -0.2, -1.0])
def test_lead_approach_negative_cap_preserves_stronger_braking(max_penalty, accel):
  penalty = LeadApproachAccelPenalty(0.05, max_penalty, max_accel=-0.2)

  assert penalty.apply(accel) == accel
  for _ in range(20):
    penalty.update(True)

  assert penalty.apply(accel) == pytest.approx(min(accel, -0.2))


def test_lead_approach_accel_max_ramps_holds_and_releases():
  penalty = LeadApproachAccelPenalty(0.05, 0.0, max_accel=-0.2)

  for _ in range(10):
    penalty.update(True)
  assert penalty.apply(1.0) == pytest.approx(0.4)

  for _ in range(10):
    penalty.update(True)
  assert penalty.apply(1.0) == pytest.approx(-0.2)

  for _ in range(40):
    penalty.update(False)
  assert penalty.apply(1.0) == pytest.approx(-0.2)

  for _ in range(20):
    penalty.update(False)
  assert penalty.apply(1.0) == pytest.approx(0.4)

  for _ in range(20):
    penalty.update(False)
  assert penalty.apply(1.0) == pytest.approx(1.0)
  assert not penalty.active


def test_lead_approach_accel_max_can_be_changed_live():
  penalty = LeadApproachAccelPenalty(0.05, 1.0, max_accel=-0.2)
  penalty.blend = 1.0
  penalty.set_max_accel(-0.4)

  penalty.update(True)
  assert penalty.apply(1.0) == pytest.approx(-0.225)

  for _ in range(7):
    penalty.update(True)
  assert penalty.apply(1.0) == pytest.approx(-0.4)

  penalty.set_max_accel(2.0)
  for _ in range(96):
    penalty.update(True)
  assert penalty.apply(1.0) == pytest.approx(0.0)


@pytest.mark.parametrize("e2e", [False, True])
def test_lead_approach_accel_max_requires_custom_detection(e2e):
  params = Params()
  params.put("LeadApproachAccelPenalty", 100)
  params.put("LeadApproachAccelMax", -20)
  plant = Plant(lead_relevancy=True, speed=20.0, distance_lead=200.0, personality=1, e2e=e2e)
  plant.v_lead_prev = 18.0

  # A visible lead far ahead must not trigger the custom approach cap.
  for _ in range(20):
    plant.step(v_lead=18.0, v_cruise=30.0)
  assert not plant.planner.lead_approach_active
  assert plant.planner.output_a_target > 0.0

  plant.distance_lead = plant.distance + 45.0
  for _ in range(20):
    plant.step(v_lead=18.0, v_cruise=30.0)
  assert plant.planner.lead_approach_active
  assert plant.planner.output_a_target <= -0.2 + 1e-6

  params.put("LeadApproachAccelMax", -40)
  for _ in range(40):
    plant.step(v_lead=18.0, v_cruise=30.0)
  assert plant.planner.lead_approach_accel_penalty.max_accel == pytest.approx(-0.4)
  assert plant.planner.output_a_target <= -0.4 + 1e-6

  # Clearing detection must eventually release both limits.
  for _ in range(80):
    plant.step(v_lead=18.0, prob_lead=0.0, v_cruise=30.0)
  assert not plant.planner.lead_approach_active
  assert plant.planner.output_a_target > 0.0


@pytest.mark.parametrize("max_penalty", [0.0, 0.10, 0.30, 0.50, 1.0])
def test_lead_approach_penalty_only_reduces_positive_accel(max_penalty):
  penalty = LeadApproachAccelPenalty(0.05, max_penalty)
  penalty.blend = 1.0

  assert penalty.apply(1.0) == pytest.approx(1.0 - max_penalty)
  assert penalty.apply(0.0) == 0.0
  assert penalty.apply(-1.0) == -1.0


def test_lead_approach_full_penalty_ramps_in_and_releases():
  penalty = LeadApproachAccelPenalty(0.05, 1.0)

  for _ in range(10):
    penalty.update(True)
  assert penalty.apply(1.0) == pytest.approx(0.5)

  for _ in range(10):
    penalty.update(True)
  assert penalty.apply(1.0) == pytest.approx(0.0)
  assert penalty.apply(-1.0) == -1.0

  for _ in range(40):
    penalty.update(False)
  assert penalty.apply(1.0) == pytest.approx(0.0)

  for _ in range(40):
    penalty.update(False)
  assert penalty.apply(1.0) == pytest.approx(1.0)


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
