"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from openpilot.cereal import custom
from opendbc.car.structs import car
from opendbc.car import structs, apply_hysteresis
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.car.cruise import is_pcm_code  # BluePilot
from openpilot.sunnypilot.selfdrive.car.intelligent_cruise_button_management.helpers import get_minimum_set_speed, set_speed_target
from openpilot.sunnypilot.selfdrive.car.cruise_ext import CRUISE_BUTTON_TIMER, update_manual_button_timers

LongitudinalPlanSource = custom.LongitudinalPlanSP.LongitudinalPlanSource
State = custom.IntelligentCruiseButtonManagement.IntelligentCruiseButtonManagementState
SendButtonState = custom.IntelligentCruiseButtonManagement.SendButtonState

ALLOWED_SPEED_THRESHOLD = 1.8  # m/s, ~4 MPH
HYST_GAP = 0.0  # currently disabled; TODO-SP: might need to be brand-specific
INACTIVE_TIMER = 0.4
# BluePilot: for this long after cruise is enabled, don't raise the set speed more than
# ENGAGE_GUARD_MAX_INCREASE (cluster units) above the speed it was enabled at. The planner target can
# be briefly wrong right at engagement, and following it would ramp the set speed up within seconds.
ENGAGE_GUARD_TIME = 3.0  # secs.
ENGAGE_GUARD_MAX_INCREASE = 5


SEND_BUTTONS = {
  State.increasing: SendButtonState.increase,
  State.decreasing: SendButtonState.decrease,
}


class IntelligentCruiseButtonManagement:
  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP):
    self.CP = CP
    self.CP_SP = CP_SP

    self.v_target = 0
    self.v_cruise_cluster = 0
    self.v_cruise_min = 0
    self.cruise_button = SendButtonState.none
    self.state = State.inactive
    self.pre_active_timer = 0

    self.is_ready = False
    self.is_ready_prev = False
    self.v_target_ms_last = 0.0
    self.is_metric = False

    self.cruise_button_timers = CRUISE_BUTTON_TIMER

    # BluePilot: speed at the moment the PCM engaged, in cluster units (mph or km/h), for the engage guard
    self.initial_cruise_speed = 0
    self.cruise_enabled_prev = False
    self.engage_guard_timer = 0

  @property
  def v_cruise_equal(self) -> bool:
    return self.v_target == self.v_cruise_cluster

  def update_calculations(self, CS: car.CarState, LP_SP: custom.LongitudinalPlanSP) -> None:
    speed_conv = CV.MS_TO_KPH if self.is_metric else CV.MS_TO_MPH
    ms_conv = CV.KPH_TO_MS if self.is_metric else CV.MPH_TO_MS

    # BluePilot: track the PCM's own engagement. carControl.enabled lags it by a few frames, and
    # override/resume are temporary, so only the PCM dropping cruise ends an engagement.
    cruise_enabled = CS.cruiseState.available and CS.cruiseState.enabled
    if cruise_enabled and not self.cruise_enabled_prev:
      self.initial_cruise_speed = round(CS.vEgo * speed_conv)
      self.engage_guard_timer = int(ENGAGE_GUARD_TIME / DT_CTRL)
    elif not cruise_enabled:
      self.initial_cruise_speed = 0
      self.engage_guard_timer = 0
    else:
      self.engage_guard_timer = max(0, self.engage_guard_timer - 1)
    self.cruise_enabled_prev = cruise_enabled

    # BluePilot: under openpilot longitudinal a curve target does not move the cluster (see set_speed_target)
    v_target_ms = set_speed_target(CS, LP_SP) if self.CP.openpilotLongitudinalControl else LP_SP.vTarget
    # End BluePilot
    self.v_target_ms_last = apply_hysteresis(v_target_ms, self.v_target_ms_last, HYST_GAP * ms_conv)

    self.v_target = round(self.v_target_ms_last * speed_conv)
    self.v_cruise_min = get_minimum_set_speed(self.is_metric)
    self.v_cruise_cluster = round(CS.cruiseState.speedCluster * speed_conv)
    # BluePilot: an unset target (the 145 kph / 90 mph maximum) or a zero one holds the cluster set speed,
    # so ICBM never presses toward it
    if (self.v_target >= (145 if self.is_metric else 90) or self.v_target == 0) and self.v_cruise_cluster > 0:
      self.v_target = self.v_cruise_cluster
    # End BluePilot

    # BluePilot: a target of 0, or at the top of the range (an unset set speed is clipped to it),
    # is not something to chase. Hold the cluster where it is: no presses either way.
    MAX_REASONABLE_TARGET = 145 if self.is_metric else 90
    if self.v_target >= MAX_REASONABLE_TARGET or self.v_target == 0:
      self.v_target = self.v_cruise_cluster
    # BluePilot: nor is a cluster that shows no set speed: 0, or one of Ford's codes (is_pcm_code). Hold: no presses
    # either way until it shows a set speed again, including a raise already under way.
    if CS.cruiseState.speedCluster == 0 or is_pcm_code(CS):
      self.v_target = self.v_cruise_cluster

    # BluePilot: engage guard. For ENGAGE_GUARD_TIME after the PCM engages, the target is capped at
    # ENGAGE_GUARD_MAX_INCREASE above the engagement speed, every cycle. The cap never drops below the
    # current cluster speed, so the guard can't cause a decrease by itself.
    if self.engage_guard_timer > 0:
      self.v_target = min(self.v_target, max(self.initial_cruise_speed + ENGAGE_GUARD_MAX_INCREASE, self.v_cruise_cluster))

  def update_state_machine(self) -> custom.IntelligentCruiseButtonManagement.SendButtonState:
    self.pre_active_timer = max(0, self.pre_active_timer - 1)

    # HOLDING, ACCELERATING, DECELERATING, PRE_ACTIVE
    if self.state != State.inactive:
      if not self.is_ready:
        self.state = State.inactive

      else:
        # PRE_ACTIVE
        if self.state == State.preActive:
          if self.pre_active_timer <= 0:
            if self.v_cruise_equal:
              self.state = State.holding

            elif self.v_target > self.v_cruise_cluster:
              # BluePilot: never start raising from an unset cluster; wait for the driver's set speed
              self.state = State.holding if self.v_cruise_cluster == 0 else State.increasing

            elif self.v_target < self.v_cruise_cluster and self.v_cruise_cluster > self.v_cruise_min:
              self.state = State.decreasing

        # HOLDING
        elif self.state == State.holding:
          if not self.v_cruise_equal:
            self.state = State.preActive

        # ACCELERATING
        elif self.state == State.increasing:
          if self.v_target <= self.v_cruise_cluster:
            self.state = State.holding

        # DECELERATING
        elif self.state == State.decreasing:
          if self.v_target >= self.v_cruise_cluster or self.v_cruise_cluster <= self.v_cruise_min:
            self.state = State.holding

    # INACTIVE
    elif self.state == State.inactive:
      if self.is_ready and not self.is_ready_prev:
        self.pre_active_timer = int(INACTIVE_TIMER / DT_CTRL)
        self.state = State.preActive

    send_button = SEND_BUTTONS.get(self.state, SendButtonState.none)

    return send_button

  def update_readiness(self, CS: car.CarState, CC: car.CarControl) -> None:
    update_manual_button_timers(CS, self.cruise_button_timers)

    ready = CC.enabled and not CC.cruiseControl.override and not CC.cruiseControl.cancel and not CC.cruiseControl.resume
    button_pressed = any(self.cruise_button_timers[k] > 0 for k in self.cruise_button_timers)

    self.is_ready = ready and not button_pressed

  def run(self, CS: car.CarState, CC: car.CarControl, LP_SP: custom.LongitudinalPlanSP, is_metric: bool) -> None:
    if self.CP_SP.pcmCruiseSpeed:
      return

    self.is_metric = is_metric

    self.update_calculations(CS, LP_SP)
    self.update_readiness(CS, CC)

    self.cruise_button = self.update_state_machine()

    self.is_ready_prev = self.is_ready
