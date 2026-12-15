from types import SimpleNamespace

from openpilot.cereal import log
from openpilot.common.parameterized import parameterized
from openpilot.common.test import OpenpilotTestCase
from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.values import CAR
from openpilot.common.params import Params
from openpilot.selfdrive.controls.lib.longitudinal_planner import (
  LeadApproachAccelPenalty,
  LongitudinalPlanner,
  is_lead_approach_detected,
)
from openpilot.selfdrive.test.longitudinal_maneuvers.maneuver import Maneuver
from openpilot.selfdrive.controls.radard import KalmanParams, Track
from openpilot.common.realtime import DT_MDL


def make_lead(present=False, d_rel=0.0, v_rel=0.0):
  return SimpleNamespace(present=present, dRel=d_rel, vRel=v_rel)


def make_radar_state(lead_one=None, lead_two=None):
  return SimpleNamespace(
    leadOne=lead_one or make_lead(),
    leadTwo=lead_two or make_lead(),
  )


def make_planner(init_v=0.):
  CP = CarInterface.get_non_essential_params(CAR.HONDA_CIVIC)
  CP_SP = CarInterface.get_non_essential_params_sp(CP, CAR.HONDA_CIVIC)
  return LongitudinalPlanner(CP, CP_SP, init_v=init_v)


class TestLeadApproach(OpenpilotTestCase):
  def test_lead_approach_inactive_without_relevant_lead(self):
    assert not is_lead_approach_detected(20.0, make_radar_state(), log.LongitudinalPersonality.standard)

  def test_lead_approach_inactive_below_minimum_speed(self):
    radar_state = make_radar_state(make_lead(present=True, d_rel=10.0, v_rel=-4.0))
    assert not is_lead_approach_detected(2.0, radar_state, log.LongitudinalPersonality.standard)

  def test_lead_approach_inactive_when_closing_too_slowly(self):
    radar_state = make_radar_state(make_lead(present=True, d_rel=25.0, v_rel=-0.2))
    assert not is_lead_approach_detected(20.0, radar_state, log.LongitudinalPersonality.standard)

  def test_lead_approach_detected(self):
    radar_state = make_radar_state(make_lead(present=True, d_rel=35.0, v_rel=-2.0))
    assert is_lead_approach_detected(20.0, radar_state, log.LongitudinalPersonality.standard)

  @parameterized.expand([0, 30, 50, 100])
  def test_lead_approach_penalty_setting(self, max_penalty):
    params = Params()
    params.put("LeadApproachAccelPenalty", max_penalty, block=True)

    planner = make_planner()

    self.assertAlmostEqual(planner.lead_approach_accel_penalty.max_penalty, max_penalty / 100.0)
    assert params.get("LeadApproachAccelPenalty") == max_penalty

  @parameterized.expand([(-200, -1.0), (-20, -0.2), (0, 0.0), (50, 0.5), (200, 2.0), (300, 2.0)])
  def test_lead_approach_accel_max_setting(self, setting, expected):
    params = Params()
    params.put("LeadApproachAccelMax", setting, block=True)

    planner = make_planner()

    self.assertAlmostEqual(planner.lead_approach_accel_penalty.max_accel, expected)
    assert params.get("LeadApproachAccelMax") == round(expected * 100)

  def test_lead_approach_accel_max_defaults_to_off(self):
    planner = make_planner()
    penalty = planner.lead_approach_accel_penalty
    for _ in range(20):
      penalty.update(True)

    assert penalty.max_accel == 2.0
    self.assertAlmostEqual(penalty.apply(1.0), 0.9)
    assert penalty.apply(-0.1) == -0.1

  @parameterized.expand([(p, a) for p in (0.0, 0.5, 1.0) for a in (1.0, 0.0, -0.1, -0.2, -1.0)])
  def test_lead_approach_negative_cap_preserves_stronger_braking(self, max_penalty, accel):
    penalty = LeadApproachAccelPenalty(0.05, max_penalty, max_accel=-0.2)

    assert penalty.apply(accel) == accel
    for _ in range(20):
      penalty.update(True)

    self.assertAlmostEqual(penalty.apply(accel), min(accel, -0.2))

  def test_lead_approach_accel_max_ramps_holds_and_releases(self):
    penalty = LeadApproachAccelPenalty(0.05, 0.0, max_accel=-0.2)

    for _ in range(10):
      penalty.update(True)
    self.assertAlmostEqual(penalty.apply(1.0), 0.4)

    for _ in range(10):
      penalty.update(True)
    self.assertAlmostEqual(penalty.apply(1.0), -0.2)

    for _ in range(40):
      penalty.update(False)
    self.assertAlmostEqual(penalty.apply(1.0), -0.2)

    for _ in range(20):
      penalty.update(False)
    self.assertAlmostEqual(penalty.apply(1.0), 0.4)

    for _ in range(20):
      penalty.update(False)
    self.assertAlmostEqual(penalty.apply(1.0), 1.0)
    assert not penalty.active

  def test_lead_approach_accel_max_can_be_changed_live(self):
    penalty = LeadApproachAccelPenalty(0.05, 1.0, max_accel=-0.2)
    penalty.blend = 1.0
    penalty.set_max_accel(-0.4)

    penalty.update(True)
    self.assertAlmostEqual(penalty.apply(1.0), -0.225)

    for _ in range(7):
      penalty.update(True)
    self.assertAlmostEqual(penalty.apply(1.0), -0.4)

    penalty.set_max_accel(2.0)
    for _ in range(96):
      penalty.update(True)
    self.assertAlmostEqual(penalty.apply(1.0), 0.0)

  @parameterized.expand([False, True])
  def test_lead_approach_accel_max_requires_custom_detection(self, only_lead2):
    params = Params()
    params.put("LeadApproachAccelPenalty", 100, block=True)
    params.put("LeadApproachAccelMax", -20, block=True)
    maneuver = Maneuver("Lead approach", 10., lead_relevancy=True, only_lead2=only_lead2,
                        initial_speed=20., speed_lead_values=[18., 18.], personality=1)
    maneuver.track = Track(0, 18., KalmanParams(DT_MDL))
    planner = make_planner(init_v=20.)

    def run_frames(count, distance, present=True):
      for i in range(count):
        maneuver.v_ego[i] = 20.
        maneuver.x_lead[i] = distance
        maneuver.lead_present[i] = present
        maneuver.prob_lead[i] = float(present)
        planner.update(maneuver._make_messages(i))

    run_frames(20, 200.)
    assert not planner.lead_approach_active
    assert planner.output_a_target > 0.
    run_frames(20, 45.)
    assert planner.lead_approach_active
    assert planner.output_a_target <= -0.2 + 1e-6

    params.put("LeadApproachAccelMax", -40, block=True)
    run_frames(40, 45.)
    self.assertAlmostEqual(planner.lead_approach_accel_penalty.max_accel, -0.4)
    assert planner.output_a_target <= -0.4 + 1e-6
    run_frames(80, 200., present=False)
    assert not planner.lead_approach_active
    assert planner.output_a_target > 0.

  @parameterized.expand([0.0, 0.10, 0.30, 0.50, 1.0])
  def test_lead_approach_penalty_only_reduces_positive_accel(self, max_penalty):
    penalty = LeadApproachAccelPenalty(0.05, max_penalty)
    penalty.blend = 1.0

    self.assertAlmostEqual(penalty.apply(1.0), 1.0 - max_penalty)
    assert penalty.apply(0.0) == 0.0
    assert penalty.apply(-1.0) == -1.0

  def test_lead_approach_full_penalty_ramps_in_and_releases(self):
    penalty = LeadApproachAccelPenalty(0.05, 1.0)

    for _ in range(10):
      penalty.update(True)
    self.assertAlmostEqual(penalty.apply(1.0), 0.5)

    for _ in range(10):
      penalty.update(True)
    self.assertAlmostEqual(penalty.apply(1.0), 0.0)
    assert penalty.apply(-1.0) == -1.0

    for _ in range(40):
      penalty.update(False)
    self.assertAlmostEqual(penalty.apply(1.0), 0.0)

    for _ in range(40):
      penalty.update(False)
    self.assertAlmostEqual(penalty.apply(1.0), 1.0)

  def test_lead_approach_penalty_can_be_changed_live(self):
    penalty = LeadApproachAccelPenalty(0.05, 0.10)
    penalty.blend = 1.0

    penalty.set_max_penalty(0.25)
    penalty.update(True)

    self.assertAlmostEqual(penalty.apply(1.0), 0.895)

    for _ in range(29):
      penalty.update(True)
    self.assertAlmostEqual(penalty.apply(1.0), 0.75)

  def test_lead_approach_penalty_timing(self):
    penalty = LeadApproachAccelPenalty(0.05, 0.10)

    # One second to ramp from no penalty to the full 10% reduction.
    for _ in range(20):
      penalty.update(True)
    self.assertAlmostEqual(penalty.blend, 1.0)

    # Hold the full reduction for two seconds after detection clears.
    for _ in range(40):
      penalty.update(False)
    self.assertAlmostEqual(penalty.blend, 1.0)

    # Two seconds to smoothly remove the reduction.
    for _ in range(40):
      penalty.update(False)
    self.assertAlmostEqual(penalty.blend, 0.0)
    assert not penalty.active

  def test_lead_approach_penalty_retrigger_is_smooth(self):
    penalty = LeadApproachAccelPenalty(0.05, 0.10)

    for _ in range(20):
      penalty.update(True)
    for _ in range(40):
      penalty.update(False)
    released_blend = penalty.update(False)
    retriggered_blend = penalty.update(True)

    self.assertAlmostEqual(released_blend, 0.975)
    self.assertAlmostEqual(retriggered_blend, 1.0)
