#!/usr/bin/env python3
import math
from types import SimpleNamespace

import numpy as np

import openpilot.cereal.messaging as messaging
from opendbc.car.interfaces import ACCEL_MIN, ACCEL_MAX
from openpilot.common.constants import CV
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.controls.lib.accel_boost import AccelBoost
from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalMpc, LongitudinalPlanSource, get_T_FOLLOW
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import T_IDXS as T_IDXS_MPC
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N, get_accel_from_plan, should_stop
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX, V_CRUISE_UNSET
from openpilot.common.swaglog import cloudlog

from openpilot.sunnypilot import PARAMS_UPDATE_PERIOD, get_sanitize_int_param
from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlannerSP

J_CRUISE_VALS = [1.6, 1.2, 0.8, 0.6]
J_CRUISE_BP = [0., 10.0, 25., 40.]
A_CRUISE_MIN = -0.5
A_FORCE_DECEL_MIN = -1.2  # unresponsive driver, soft disable
CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]

LEAD_APPROACH_MIN_SPEED = 3.0
LEAD_APPROACH_MIN_CLOSING_SPEED = 0.6
LEAD_APPROACH_TTC_START = 22.0
LEAD_APPROACH_TTC_FULL = 7.0
LEAD_APPROACH_T_FOLLOW_BUFFER = 0.5
LEAD_APPROACH_MIN_DISTANCE = 12.0
LEAD_APPROACH_MIN_DISTANCE_MARGIN = 12.0
LEAD_APPROACH_DISTANCE_MARGIN_TIME = 8.0
LEAD_APPROACH_ACCEL_PENALTY_MIN = 0
LEAD_APPROACH_ACCEL_PENALTY_MAX = 100
LEAD_APPROACH_ACCEL_PENALTY_RATE = 0.10
LEAD_APPROACH_ACCEL_MAX_MIN = -100
LEAD_APPROACH_ACCEL_MAX_MAX = 200  # Off, matching ACCEL_MAX after conversion to m/s^2.
LEAD_APPROACH_ACCEL_MAX_RATE = 0.5  # m/s^2 per second when changing the setting live
LEAD_APPROACH_PENALTY_RAMP_IN = 1.0
LEAD_APPROACH_PENALTY_HOLD = 2.0
LEAD_APPROACH_PENALTY_RAMP_OUT = 2.0
LEAD_APPROACH_DISTANCE_FILTER_RC = 0.25
LEAD_APPROACH_V_REL_FILTER_RC = 0.25
LEAD_APPROACH_FILTER_RESET_DISTANCE = 10.0


def get_cruise_accel(v_cruise, v_ego, a_cruise_prev, a_target_prev, dt, a_min=A_CRUISE_MIN):
  target_accel = np.clip(v_cruise - v_ego, a_min, ACCEL_MAX)
  j_cruise = np.interp(v_ego, J_CRUISE_BP, J_CRUISE_VALS)
  target_accel = float(np.clip(target_accel, min(a_cruise_prev, a_target_prev) - j_cruise * dt, a_cruise_prev + j_cruise * dt))

  return target_accel


def is_lead_approach_detected(v_ego, radar_state, personality):
  if v_ego < LEAD_APPROACH_MIN_SPEED:
    return False

  t_follow = get_T_FOLLOW(personality)
  desired_distance = max(LEAD_APPROACH_MIN_DISTANCE, v_ego * (t_follow + LEAD_APPROACH_T_FOLLOW_BUFFER))

  # radarState also carries model-only leads on radarless cars, with lead.radar set to False.
  for lead in (radar_state.leadOne, radar_state.leadTwo):
    if not lead.present:
      continue

    closing_speed = -lead.vRel
    if closing_speed < LEAD_APPROACH_MIN_CLOSING_SPEED:
      continue

    ttc = lead.dRel / closing_speed if closing_speed > 0.0 else math.inf
    ttc_risk = float(np.interp(ttc, [LEAD_APPROACH_TTC_FULL, LEAD_APPROACH_TTC_START], [1.0, 0.0]))

    distance_margin = max(LEAD_APPROACH_MIN_DISTANCE_MARGIN, closing_speed * LEAD_APPROACH_DISTANCE_MARGIN_TIME)
    distance_error = lead.dRel - desired_distance
    distance_risk = float(np.interp(distance_error, [0.0, distance_margin], [1.0, 0.0]))

    risk = max(ttc_risk, distance_risk)
    if risk > 0.0:
      return True

  return False


class LeadApproachAccelPenalty:
  def __init__(self, dt, max_penalty, max_accel=ACCEL_MAX):
    self.dt = dt
    self.max_penalty = float(np.clip(max_penalty, 0.0, 1.0))
    self.target_max_penalty = self.max_penalty
    self.max_accel = float(np.clip(max_accel, LEAD_APPROACH_ACCEL_MAX_MIN / 100.0, LEAD_APPROACH_ACCEL_MAX_MAX / 100.0))
    self.target_max_accel = self.max_accel
    self.blend = 0.0
    self.hold_timer = 0.0

  @property
  def active(self):
    return self.blend > 0.0

  def reset(self):
    self.blend = 0.0
    self.hold_timer = 0.0

  def set_max_penalty(self, max_penalty):
    self.target_max_penalty = float(np.clip(max_penalty, 0.0, 1.0))

  def set_max_accel(self, max_accel):
    self.target_max_accel = float(np.clip(max_accel, LEAD_APPROACH_ACCEL_MAX_MIN / 100.0, LEAD_APPROACH_ACCEL_MAX_MAX / 100.0))

  def update(self, detected):
    max_penalty_step = LEAD_APPROACH_ACCEL_PENALTY_RATE * self.dt
    max_penalty_error = self.target_max_penalty - self.max_penalty
    self.max_penalty += float(np.clip(max_penalty_error, -max_penalty_step, max_penalty_step))

    max_accel_step = LEAD_APPROACH_ACCEL_MAX_RATE * self.dt
    self.max_accel += float(np.clip(self.target_max_accel - self.max_accel, -max_accel_step, max_accel_step))

    if detected:
      self.hold_timer = LEAD_APPROACH_PENALTY_HOLD
      penalty_requested = True
    else:
      penalty_requested = self.hold_timer > 0.0
      self.hold_timer = max(0.0, self.hold_timer - self.dt)

    ramp_time = LEAD_APPROACH_PENALTY_RAMP_IN if penalty_requested else LEAD_APPROACH_PENALTY_RAMP_OUT
    max_blend_step = self.dt / ramp_time
    blend_error = float(penalty_requested) - self.blend
    self.blend += float(np.clip(blend_error, -max_blend_step, max_blend_step))
    self.blend = float(np.clip(self.blend, 0.0, 1.0))
    return self.blend

  def apply(self, accel):
    penalized_accel = accel * (1.0 - self.max_penalty * self.blend) if accel > 0.0 else accel
    if self.max_accel >= LEAD_APPROACH_ACCEL_MAX_MAX / 100.0:
      return penalized_accel

    # Blend the cap from the original request, using the same approach timing as
    # the percentage reduction. The more restrictive request wins at every step.
    accel_cap = accel + self.blend * (self.max_accel - accel)
    return min(penalized_accel, accel_cap)


class LongitudinalPlanner(LongitudinalPlannerSP):
  def __init__(self, CP, CP_SP, init_v=0.0, init_a=0.0, dt=DT_MDL):
    self.CP = CP
    self.mpc = LongitudinalMpc(dt=dt)
    LongitudinalPlannerSP.__init__(self, self.CP, CP_SP, self.mpc)
    self.fcw = False
    self.params = Params()
    self.frame = -1
    self.dt = dt
    self.accel_boost = AccelBoost()
    self.curve_speed = CurveSpeed(dt)

    self.v_desired_filter = FirstOrderFilter(init_v, 2.0, self.dt)
    self.a_cruise = init_a
    self.output_a_target = init_a
    self.output_should_stop = False

    lead_approach_max_penalty = get_sanitize_int_param(
      "LeadApproachAccelPenalty", LEAD_APPROACH_ACCEL_PENALTY_MIN, LEAD_APPROACH_ACCEL_PENALTY_MAX, self.params
    ) / 100.0
    lead_approach_max_accel = get_sanitize_int_param(
      "LeadApproachAccelMax", LEAD_APPROACH_ACCEL_MAX_MIN, LEAD_APPROACH_ACCEL_MAX_MAX, self.params
    ) / 100.0
    self.lead_approach_accel_penalty = LeadApproachAccelPenalty(self.dt, lead_approach_max_penalty, lead_approach_max_accel)
    self.lead_approach_d_rel_filters = [FirstOrderFilter(0.0, LEAD_APPROACH_DISTANCE_FILTER_RC, self.dt, initialized=False) for _ in range(2)]
    self.lead_approach_v_rel_filters = [FirstOrderFilter(0.0, LEAD_APPROACH_V_REL_FILTER_RC, self.dt, initialized=False) for _ in range(2)]
    self.lead_approach_track_ids = [None, None]

    self.v_desired_trajectory = np.zeros(CONTROL_N)
    self.a_desired_trajectory = np.zeros(CONTROL_N)
    self.j_desired_trajectory = np.zeros(CONTROL_N)

  def get_filtered_lead_approach_radar_state(self, radar_state):
    filtered_leads = []
    for idx, lead in enumerate((radar_state.leadOne, radar_state.leadTwo)):
      d_rel_filter = self.lead_approach_d_rel_filters[idx]
      v_rel_filter = self.lead_approach_v_rel_filters[idx]

      if not lead.present:
        d_rel_filter.initialized = False
        v_rel_filter.initialized = False
        self.lead_approach_track_ids[idx] = None
        filtered_leads.append(SimpleNamespace(present=False, dRel=0.0, vRel=0.0))
        continue

      d_rel = max(0.0, float(lead.dRel))
      v_rel = float(lead.vRel)
      track_id = int(lead.radarTrackId)
      track_changed = self.lead_approach_track_ids[idx] != track_id and track_id >= 0
      distance_jump = d_rel_filter.initialized and abs(d_rel - d_rel_filter.x) > LEAD_APPROACH_FILTER_RESET_DISTANCE
      if track_changed or distance_jump:
        d_rel_filter.initialized = False
        v_rel_filter.initialized = False

      self.lead_approach_track_ids[idx] = track_id
      filtered_leads.append(SimpleNamespace(present=True, dRel=d_rel_filter.update(d_rel), vRel=v_rel_filter.update(v_rel)))

    return SimpleNamespace(leadOne=filtered_leads[0], leadTwo=filtered_leads[1])

  def update(self, sm):
    self.frame += 1
    LongitudinalPlannerSP.update(self, sm)

    if self.frame % int(PARAMS_UPDATE_PERIOD / self.dt) == 0:
      lead_approach_max_penalty = get_sanitize_int_param(
        "LeadApproachAccelPenalty", LEAD_APPROACH_ACCEL_PENALTY_MIN, LEAD_APPROACH_ACCEL_PENALTY_MAX, self.params
      ) / 100.0
      self.lead_approach_accel_penalty.set_max_penalty(lead_approach_max_penalty)
      lead_approach_max_accel = get_sanitize_int_param(
        "LeadApproachAccelMax", LEAD_APPROACH_ACCEL_MAX_MIN, LEAD_APPROACH_ACCEL_MAX_MAX, self.params
      ) / 100.0
      self.lead_approach_accel_penalty.set_max_accel(lead_approach_max_accel)

    v_ego = sm['carState'].vEgo
    personality = sm['selfdriveState'].personality
    v_cruise_kph = min(sm['carState'].vCruise, V_CRUISE_MAX)
    v_cruise = v_cruise_kph * CV.KPH_TO_MS
    a_cruise_min = A_CRUISE_MIN
    if sm['controlsState'].forceDecel:
      v_cruise = 0.0
      a_cruise_min = A_FORCE_DECEL_MIN

    long_control_off = sm['controlsState'].longControlState == LongCtrlState.off

    # Reset current state when not engaged, or user is controlling the speed
    reset_state = long_control_off if self.CP.openpilotLongitudinalControl else not sm['selfdriveState'].enabled
    # PCM cruise speed may be updated a few cycles later, check if initialized
    v_cruise_initialized = sm['carState'].vCruise != V_CRUISE_UNSET
    reset_state = reset_state or not v_cruise_initialized

    if reset_state:
      self.v_desired_filter.x = v_ego
      self.output_a_target = np.clip(sm['carState'].aEgo, ACCEL_MIN, ACCEL_MAX)
      self.a_cruise = self.output_a_target
      self.accel_boost.reset()
      self.curve_speed.reset()

    # Prevent divergence, smooth in current v_ego
    self.v_desired_filter.x = max(0.0, self.v_desired_filter.update(v_ego))

    # No change cost when user is controlling the speed, or when standstill
    prev_accel_constraint = not (reset_state or sm['carState'].standstill)

    # Get new v_cruise and a_target from Smart Cruise Control and Speed Limit Assist
    prev_output_a_target = self.output_a_target  # the cruise law's lower bound, before update_targets reseeds it
    v_cruise, self.output_a_target = LongitudinalPlannerSP.update_targets(self, sm, self.v_desired_filter.x, self.output_a_target, v_cruise)

    self.mpc.set_weights(prev_accel_constraint, personality=personality)
    if self.CP.openpilotLongitudinalControl:
      self.mpc.set_cur_state(self.v_desired_filter.x, self.output_a_target)
      self.mpc.update(sm['modelV2'], sm['radarState'], personality=personality)
    else:
      self.mpc.set_cur_state(v_ego, sm['carState'].aEgo)
      self.mpc.update(None, sm['radarState'], personality=personality)

    self.v_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.v_solution)
    self.a_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.a_solution)
    self.j_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC[:-1], self.mpc.j_solution)

    # TODO counter is only needed because radar is glitchy, remove once radar is gone
    self.fcw = self.mpc.crash_cnt > 2 and not sm['carState'].standstill
    if self.fcw:
      cloudlog.info("FCW triggered")

    # Save starting point for next iteration
    a_prev = self.output_a_target

    action_t =  self.CP.longitudinalActuatorDelay + DT_MDL
    output_a_target_mpc = get_accel_from_plan(self.v_desired_trajectory, self.a_desired_trajectory, CONTROL_N_T_IDX,
                                              action_t=action_t)
    output_should_stop_mpc = should_stop(v_ego, output_a_target_mpc)
    curve_offset = self.curve_speed.update(sm['modelV2'], sm['vehicleParameters'].roll)
    output_a_target_e2e = sm['modelV2'].action.desiredAcceleration + curve_offset
    output_should_stop_e2e = sm['modelV2'].action.shouldStop

    self.a_cruise = get_cruise_accel(v_cruise, self.v_desired_filter.x, self.a_cruise, prev_output_a_target, self.dt, a_cruise_min)
    cruise_should_stop = should_stop(v_ego, self.a_cruise)

    output_a_target_e2e = self.accel_boost.update(sm, output_a_target_e2e, curve_offset)

    candidates = [(output_a_target_mpc, self.mpc.source, output_should_stop_mpc),
                  (self.a_cruise, LongitudinalPlanSource.cruise, cruise_should_stop),
                  (output_a_target_e2e, LongitudinalPlanSource.e2e, output_should_stop_e2e)]

    output_a_target, self.mpc.source, _ = min(candidates, key=lambda c: c[0])
    self.output_should_stop = any(should_stop for _, _, should_stop in candidates)
    clipped_a_target = float(np.clip(output_a_target, ACCEL_MIN, ACCEL_MAX))

    lead_approach_radar_state = self.get_filtered_lead_approach_radar_state(sm['radarState'])
    lead_approach_detected = is_lead_approach_detected(
      v_ego, lead_approach_radar_state, sm['selfdriveState'].personality
    )
    if reset_state:
      self.lead_approach_accel_penalty.reset()
    else:
      self.lead_approach_accel_penalty.update(lead_approach_detected)

    self.output_a_target = self.lead_approach_accel_penalty.apply(clipped_a_target)
    self.lead_approach_active = self.lead_approach_accel_penalty.active

    self.v_desired_filter.x = self.v_desired_filter.x + self.dt * (self.output_a_target + a_prev) / 2.0

  def publish(self, sm, pm):
    plan_send = messaging.new_message('longitudinalPlan')

    plan_send.valid = sm.all_checks()

    longitudinalPlan = plan_send.longitudinalPlan
    longitudinalPlan.modelMonoTime = sm.logMonoTime['modelV2']
    longitudinalPlan.processingDelay = (plan_send.logMonoTime - sm.logMonoTime['modelV2']) / 1e9
    longitudinalPlan.solverExecutionTime = self.mpc.solve_time

    longitudinalPlan.speeds = self.v_desired_trajectory.tolist()
    longitudinalPlan.accels = self.a_desired_trajectory.tolist()
    longitudinalPlan.jerks = self.j_desired_trajectory.tolist()

    longitudinalPlan.hasLead = sm['radarState'].leadOne.present or sm['radarState'].leadTwo.present
    longitudinalPlan.longitudinalPlanSource = self.mpc.source
    longitudinalPlan.fcw = self.fcw

    longitudinalPlan.aTarget = float(self.output_a_target)
    longitudinalPlan.shouldStop = bool(self.output_should_stop)
    longitudinalPlan.allowBrake = True

    pm.send('longitudinalPlan', plan_send)

    self.publish_longitudinal_plan_sp(sm, pm)
