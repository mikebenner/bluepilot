"""
BluePilot: ICBM under openpilot longitudinal on Ford.

With ICBM on, openpilot owns the set speed (CP_SP.pcmCruiseSpeed False) even under openpilot
longitudinal, so Speed Limit Assist targets the limit itself instead of asking the driver to park
the cluster at 70/80 mph. Everything else keeps the stock gating.
"""
import math

import numpy as np
from openpilot.common.test import OpenpilotTestCase

from openpilot.cereal import custom
from opendbc.car.car_helpers import interfaces
from opendbc.car.ford.values import CAR as FORD
from opendbc.car.hyundai.values import CAR as HYUNDAI
from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.sunnypilot.selfdrive.car import interfaces as sunnypilot_interfaces
from openpilot.sunnypilot.selfdrive.car.intelligent_cruise_button_management.controller import IntelligentCruiseButtonManagement
from openpilot.sunnypilot.selfdrive.car.intelligent_cruise_button_management.helpers import icbm_with_op_long
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit import PCM_LONG_REQUIRED_MAX_SET_SPEED
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.common import Mode
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.speed_limit_assist import SpeedLimitAssist, ACTIVE_STATES
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP

SendButtonState = custom.IntelligentCruiseButtonManagement.SendButtonState
SpeedLimitAssistState = custom.LongitudinalPlanSP.SpeedLimit.AssistState


def _parametrize(names, values):
  """Run the test once per case, each as a subTest. Stacks: an outer one runs every case of the inner one."""
  keys = [n.strip() for n in names.split(",")]

  def wrap(fn):
    stacked = getattr(fn, "takes_cases", False)

    def test(self, _outer=None):   # a default, so OpenpilotTestCase does not read it as a fixture name
      for v in values:
        case = dict(_outer or {}, **dict(zip(keys, v if len(keys) > 1 else (v,), strict=True)))
        with self.subTest(**case):
          if stacked:
            fn(self, _outer=case)
          else:
            fn(self, **case)
    test.__name__ = fn.__name__
    test.__doc__ = fn.__doc__
    test.takes_cases = True
    return test
  return wrap


def _close(a: float, b: float) -> bool:
  return math.isclose(a, b, rel_tol=1e-6, abs_tol=1e-12)


def _stored_ms(limit_mph: float) -> float:
  """A limit as the cruise helper stores it (tenths of a km/h), which is what auto-confirm Speed Limit Assist targets."""
  return round(limit_mph * CV.MPH_TO_KPH, 1) * CV.KPH_TO_MS


def _setup(car_name, op_long: bool, icbm: bool):
  params = Params()
  # block=True: a put returns before the value is written otherwise, and the interface set-up below reads it
  params.put_bool("IntelligentCruiseButtonManagement", icbm, block=True)
  params.put("SpeedLimitMode", int(Mode.assist), block=True)
  params.put_bool("IsMetric", False, block=True)
  CarInterface = interfaces[car_name]
  CP = CarInterface.get_non_essential_params(car_name)
  CP_SP = CarInterface.get_non_essential_params_sp(CP, car_name)
  CI = CarInterface(CP, CP_SP)
  CI.CP.openpilotLongitudinalControl = op_long
  sunnypilot_interfaces.setup_interfaces(CI, params)
  return CI, params


class TestIcbmOpLong(OpenpilotTestCase):
  def tearDown(self):
    Params().remove("IntelligentCruiseButtonManagement")

  @_parametrize("car_name", [FORD.FORD_EXPEDITION_MK4, FORD.FORD_F_150_MK14, FORD.FORD_EXPLORER_MK6])
  def test_ford_op_long_with_icbm_owns_set_speed(self, car_name):
    CI, params = _setup(car_name, op_long=True, icbm=True)
    assert icbm_with_op_long(CI.CP)
    assert not CI.CP_SP.pcmCruiseSpeed
    assert params.get_bool("IntelligentCruiseButtonManagement")  # not cleaned up

  def test_ford_op_long_without_icbm_is_unchanged(self):
    CI, _ = _setup(FORD.FORD_EXPEDITION_MK4, op_long=True, icbm=False)
    assert CI.CP_SP.pcmCruiseSpeed
    assert SpeedLimitAssist(CI.CP, CI.CP_SP).pcm_op_long

  def test_ford_stock_long_with_icbm_is_unchanged(self):
    CI, _ = _setup(FORD.FORD_EXPEDITION_MK4, op_long=False, icbm=True)
    assert not CI.CP_SP.pcmCruiseSpeed

  def test_other_brand_op_long_still_drops_icbm(self):
    CI, params = _setup(HYUNDAI.HYUNDAI_SONATA, op_long=True, icbm=True)
    assert CI.CP_SP.intelligentCruiseButtonManagementAvailable and not icbm_with_op_long(CI.CP)
    assert CI.CP_SP.pcmCruiseSpeed
    assert not params.get_bool("IntelligentCruiseButtonManagement")

  def test_speed_limit_assist_targets_the_limit_not_70_80(self):
    CI, _ = _setup(FORD.FORD_EXPEDITION_MK4, op_long=True, icbm=True)
    sla = SpeedLimitAssist(CI.CP, CI.CP_SP)
    assert not sla.pcm_op_long
    for limit_mph in (25, 45, 65, 71.5):
      sla._has_speed_limit = True
      sla._speed_limit_final_last = limit_mph * CV.MPH_TO_MS
      sla.update_calculations(35 * CV.MPH_TO_MS)
      assert sla.target_set_speed_conv == round(limit_mph)
      assert sla.target_set_speed_conv not in [round(v * CV.MS_TO_MPH) for v in PCM_LONG_REQUIRED_MAX_SET_SPEED[False]]

  def test_speed_limit_assist_without_icbm_still_asks_for_70_80(self):
    CI, _ = _setup(FORD.FORD_EXPEDITION_MK4, op_long=True, icbm=False)
    sla = SpeedLimitAssist(CI.CP, CI.CP_SP)
    sla._has_speed_limit = True
    sla._speed_limit_final_last = 45 * CV.MPH_TO_MS
    sla.update_calculations(35 * CV.MPH_TO_MS)
    assert sla.target_set_speed_conv == 70

  def test_icbm_controller_runs_under_op_long(self):
    CI, _ = _setup(FORD.FORD_EXPEDITION_MK4, op_long=True, icbm=True)
    icbm = IntelligentCruiseButtonManagement(CI.CP, CI.CP_SP)
    assert not icbm.CP_SP.pcmCruiseSpeed  # run() returns early only when the PCM owns the set speed


class _Obj:
  def __init__(self, **kw):
    self.__dict__.update(kw)


def _cs(v_ego_mph, cluster_mph, set_mph=None):
  """set_mph: openpilot's own set speed (carState.vCruise), the cluster's when not given."""
  return _Obj(vEgo=v_ego_mph * CV.MPH_TO_MS, buttonEvents=[], vCruise=(cluster_mph if set_mph is None else set_mph) * CV.MPH_TO_KPH,
              cruiseState=_Obj(available=True, enabled=True, speedCluster=cluster_mph * CV.MPH_TO_MS))


def _plan(target_mph, source="cruise", assist_mph=None):
  """longitudinalPlanSP with this target and the source that set it; assist_mph: Speed Limit Assist active at that speed."""
  lp_sp = custom.LongitudinalPlanSP.new_message()
  lp_sp.vTarget = target_mph * CV.MPH_TO_MS
  lp_sp.longitudinalPlanSource = source
  if assist_mph is not None:
    lp_sp.speedLimit.assist.active = True
    lp_sp.speedLimit.assist.vTarget = assist_mph * CV.MPH_TO_MS
  return lp_sp


_CC = _Obj(enabled=True, cruiseControl=_Obj(override=False, cancel=False, resume=False))


class TestIcbmRaisesSetSpeed(OpenpilotTestCase):
  """The cluster set speed follows the planner target up, however far it is above the engagement speed,
  once the short guard right after engagement has passed."""

  def _run(self, v_ego_mph, cluster_mph, target_mph, frames=500):
    CI, _ = _setup(FORD.FORD_EXPEDITION_MK4, op_long=True, icbm=True)
    icbm = IntelligentCruiseButtonManagement(CI.CP, CI.CP_SP)
    lp_sp = _plan(target_mph)
    buttons = []
    for _ in range(frames):
      icbm.run(_cs(v_ego_mph, cluster_mph), _CC, lp_sp, False)
      buttons.append(icbm.cruise_button)
    return icbm, buttons

  @_parametrize("engage_mph, target_mph", [(25, 28), (25, 50), (25, 72), (45, 72)])
  def test_increase_not_capped_by_engagement_speed(self, engage_mph, target_mph):
    icbm, buttons = self._run(engage_mph, engage_mph, target_mph)
    assert icbm.v_target == target_mph
    assert buttons[-1] == SendButtonState.increase

  def _controller(self):
    from openpilot.sunnypilot.selfdrive.car.intelligent_cruise_button_management import controller
    CI, _ = _setup(FORD.FORD_EXPEDITION_MK4, op_long=True, icbm=True)
    return IntelligentCruiseButtonManagement(CI.CP, CI.CP_SP), int(controller.ENGAGE_GUARD_TIME * 100)

  @_parametrize("engage_mph, target_mph, capped_at", [(25, 28, 28), (25, 30, 30), (25, 31, 30), (25, 72, 30), (0, 40, 5)])
  def test_engage_guard_caps_the_target_then_lifts(self, engage_mph, target_mph, capped_at):
    icbm, guard_frames = self._controller()
    lp_sp = _plan(target_mph)
    cluster = max(engage_mph, 1)
    for _ in range(guard_frames - 1):
      icbm.run(_cs(engage_mph, cluster), _CC, lp_sp, False)
      assert icbm.v_target <= capped_at
    assert icbm.v_target == capped_at
    for _ in range(100):
      icbm.run(_cs(engage_mph, cluster), _CC, lp_sp, False)
    assert icbm.v_target == target_mph
    assert icbm.cruise_button == SendButtonState.increase

  def test_engage_guard_survives_carcontrol_enabling_late(self):
    # the PCM reports engaged before carControl.enabled follows; the guard must still be running after
    icbm, guard_frames = self._controller()
    lp_sp = _plan(72)
    cc_late = _Obj(enabled=False, cruiseControl=_Obj(override=False, cancel=False, resume=False))
    for _ in range(20):
      icbm.run(_cs(25, 25), cc_late, lp_sp, False)
      assert icbm.cruise_button == SendButtonState.none
    for _ in range(guard_frames - 30):
      icbm.run(_cs(25, 25), _CC, lp_sp, False)
      assert icbm.v_target == 30

  def test_engage_guard_holds_a_target_that_jumps_mid_ramp(self):
    icbm, _ = self._controller()
    for _ in range(100):
      icbm.run(_cs(25, 25), _CC, _plan(28), False)
    assert icbm.cruise_button == SendButtonState.increase
    for _ in range(50):
      icbm.run(_cs(25, 27), _CC, _plan(72), False)
      assert icbm.v_target == 30

  def test_engage_guard_never_lowers_a_higher_cluster(self):
    # resumed to a 65 mph set speed while doing 30: the guard must not walk the cluster down to 35
    icbm, guard_frames = self._controller()
    buttons = []
    for _ in range(guard_frames + 100):
      icbm.run(_cs(30, 65), _CC, _plan(65), False)
      buttons.append(icbm.cruise_button)
    assert set(buttons) == {SendButtonState.none}

  def test_engage_guard_survives_override_and_restarts_on_re_engage(self):
    icbm, guard_frames = self._controller()
    lp_sp = _plan(72)
    cc_override = _Obj(enabled=True, cruiseControl=_Obj(override=True, cancel=False, resume=False))
    for _ in range(50):
      icbm.run(_cs(25, 25), _CC, lp_sp, False)
    for _ in range(50):
      icbm.run(_cs(25, 25), cc_override, lp_sp, False)   # gas pedal: not an engagement change
      assert icbm.v_target == 30
    for _ in range(guard_frames):
      icbm.run(_cs(25, 25), _CC, lp_sp, False)
    assert icbm.v_target == 72
    off = _Obj(vEgo=25 * CV.MPH_TO_MS, buttonEvents=[], cruiseState=_Obj(available=True, enabled=False, speedCluster=25 * CV.MPH_TO_MS))
    for _ in range(10):
      icbm.run(off, _Obj(enabled=False, cruiseControl=_Obj(override=False, cancel=False, resume=False)), lp_sp, False)
    for _ in range(100):
      icbm.run(_cs(25, 25), _CC, lp_sp, False)
      assert icbm.v_target == 30

  def test_decrease(self):
    _, buttons = self._run(45, 45, 30)
    assert buttons[-1] == SendButtonState.decrease

  def test_hold_when_equal(self):
    _, buttons = self._run(45, 45, 45)
    assert set(buttons) == {SendButtonState.none}

  @_parametrize("bad_target_mph", [0, 90, 200])
  @_parametrize("engage_mph, cluster_mph", [(25, 25), (30, 70)])
  def test_invalid_target_holds_the_cluster(self, bad_target_mph, engage_mph, cluster_mph):
    # no presses either way: not up to a bogus target, and not down to the engagement speed
    icbm, buttons = self._run(engage_mph, cluster_mph, bad_target_mph)
    assert icbm.v_target == cluster_mph
    assert set(buttons) == {SendButtonState.none}

  def test_no_increase_from_unset_cluster(self):
    _, buttons = self._run(25, 0, 50)
    assert SendButtonState.increase not in buttons


class TestCurveTargetsLeaveTheClusterAlone(OpenpilotTestCase):
  """Under openpilot longitudinal the PCM's set speed is a ceiling, and openpilot slows for a curve with its own
  acceleration command. A Smart Cruise Control curve target walked the cluster 44 -> 29 -> 50 in 6 s on a drive."""

  def _buttons(self, plan, cluster_mph=50, set_mph=50, v_ego_mph=40, op_long=True, frames=500):
    CI, _ = _setup(FORD.FORD_EXPEDITION_MK4, op_long=op_long, icbm=True)
    icbm = IntelligentCruiseButtonManagement(CI.CP, CI.CP_SP)
    buttons = []
    for _ in range(frames):
      icbm.run(_cs(v_ego_mph, cluster_mph, set_mph), _CC, plan, False)
      buttons.append(icbm.cruise_button)
    return icbm, buttons

  @_parametrize("source", ["sccVision", "sccMap"])
  def test_a_curve_target_presses_nothing(self, source):
    icbm, buttons = self._buttons(_plan(29, source))
    assert icbm.v_target == 50
    assert set(buttons) == {SendButtonState.none}

  @_parametrize("source", ["sccVision", "sccMap"])
  def test_a_cluster_left_low_is_walked_back_to_the_set_speed_in_the_curve(self, source):
    icbm, buttons = self._buttons(_plan(29, source), cluster_mph=44)
    assert icbm.v_target == 50
    assert buttons[-1] == SendButtonState.increase and SendButtonState.decrease not in buttons

  def test_speed_limit_assist_still_moves_the_cluster_in_a_curve(self):
    icbm, buttons = self._buttons(_plan(29, "sccVision", assist_mph=45))
    assert icbm.v_target == 45
    assert buttons[-1] == SendButtonState.decrease

  def test_an_inactive_speed_limit_assist_target_is_ignored_in_a_curve(self):
    plan = _plan(29, "sccVision")
    plan.speedLimit.assist.vTarget = 35 * CV.MPH_TO_MS   # a target left from before, not active
    icbm, buttons = self._buttons(plan)
    assert icbm.v_target == 50
    assert set(buttons) == {SendButtonState.none}

  @_parametrize("source, target_mph", [("cruise", 42), ("speedLimitAssist", 35)])
  def test_the_set_speed_and_a_limit_move_the_cluster_as_before(self, source, target_mph):
    icbm, buttons = self._buttons(_plan(target_mph, source), set_mph=target_mph)
    assert icbm.v_target == target_mph
    assert buttons[-1] == SendButtonState.decrease

  def test_an_unset_set_speed_in_a_curve_holds_the_cluster(self):
    icbm, buttons = self._buttons(_plan(29, "sccVision"), set_mph=255 * CV.KPH_TO_MPH)
    assert icbm.v_target == 50
    assert set(buttons) == {SendButtonState.none}

  def test_entering_and_leaving_a_curve_presses_nothing_at_any_set_speed(self):
    """Real messages, as selfdrived reads them: the plan's target is a 32-bit float, and a set speed on a half
    (54.5 km/h, a 50 km/h sign plus 9%) rounded to 55 on the straight and 54 in the curve."""
    from opendbc.car.structs import car
    CI, _ = _setup(FORD.FORD_EXPEDITION_MK4, op_long=True, icbm=True)
    checked = 0
    for metric in (True, False):
      for set_kph in (t / 10 for t in range(330, 1300)):
        icbm = IntelligentCruiseButtonManagement(CI.CP, CI.CP_SP)
        icbm.is_metric = metric
        CS = car.CarState.new_message()
        CS.vCruise = set_kph
        CS.vEgo = CS.cruiseState.speed = CS.cruiseState.speedCluster = set_kph * CV.KPH_TO_MS
        CS.cruiseState.available = CS.cruiseState.enabled = True
        CS = CS.as_reader()
        straight = custom.LongitudinalPlanSP.new_message()
        straight.vTarget = CS.vCruise * CV.KPH_TO_MS   # as the planner computes its cruise target
        straight.longitudinalPlanSource = "cruise"
        curve = custom.LongitudinalPlanSP.new_message()
        curve.vTarget = 8.
        curve.longitudinalPlanSource = "sccVision"
        icbm.update_calculations(CS, straight.as_reader())
        icbm.engage_guard_timer = 0   # past the guard that follows engagement
        icbm.update_calculations(CS, straight.as_reader())
        on_the_straight = icbm.v_target
        icbm.update_calculations(CS, curve.as_reader())
        assert icbm.v_target == on_the_straight, (metric, set_kph, on_the_straight, icbm.v_target)
        assert on_the_straight == round(straight.as_reader().vTarget * (CV.MS_TO_KPH if metric else CV.MS_TO_MPH)), (metric, set_kph)
        checked += 1
    assert checked == 2 * 970

  def test_stock_acc_still_follows_a_curve_target(self):
    # there the car's own ACC drives to the cluster set speed, so the cluster has to come down for the curve
    icbm, buttons = self._buttons(_plan(29, "sccVision"), op_long=False)
    assert icbm.v_target == 29
    assert buttons[-1] == SendButtonState.decrease


class TestSpeedLimitAssistAutoConfirm(OpenpilotTestCase):
  """Ford + ICBM under openpilot longitudinal: the limit is applied with no +/- press, at any speed."""

  def _sla(self, icbm=True, car=FORD.FORD_EXPEDITION_MK4):
    CI, _ = _setup(car, op_long=True, icbm=icbm)
    sla = SpeedLimitAssist(CI.CP, CI.CP_SP)
    sla.enabled = True
    self.states = []
    return sla

  def _step(self, sla, limit_mph, set_mph, frames=40, engaged=True):
    limit = limit_mph * CV.MPH_TO_MS
    for _ in range(frames):
      sla.update(engaged, False, set_mph * CV.MPH_TO_MS, 0., set_mph * CV.MPH_TO_MS, limit, limit, limit_mph > 0, 0., EventsSP())
      sla.enabled = True  # params are re-read periodically; keep Assist mode on for the test
      self.states.append(sla.state)

  @_parametrize("limit_mph", [25, 35, 45, 65])
  def test_first_limit_applies_without_a_press(self, limit_mph):
    sla = self._sla()
    assert sla.auto_confirm
    self._step(sla, limit_mph, set_mph=30)
    assert sla.state in ACTIVE_STATES
    assert SpeedLimitAssistState.preActive not in self.states
    assert _close(sla.output_v_target, _stored_ms(limit_mph))

  def test_new_limit_below_50_applies_without_a_press(self):
    sla = self._sla()
    self._step(sla, 25, set_mph=25)
    self._step(sla, 45, set_mph=25)
    assert sla.state in ACTIVE_STATES
    assert SpeedLimitAssistState.preActive not in self.states
    assert _close(sla.output_v_target, _stored_ms(45))

  def test_manual_set_speed_change_holds_until_next_limit(self):
    sla = self._sla()
    self._step(sla, 45, set_mph=45)
    assert sla.state in ACTIVE_STATES
    self._step(sla, 45, set_mph=52)            # driver bumps the set speed
    assert sla.state == SpeedLimitAssistState.inactive
    self._step(sla, 45, set_mph=52, frames=200)  # same limit: the driver's choice stands
    assert sla.state == SpeedLimitAssistState.inactive
    self._step(sla, 35, set_mph=52)            # a new limit takes over again
    assert sla.state in ACTIVE_STATES
    assert SpeedLimitAssistState.preActive not in self.states

  def _activate(self, sla, limit_mph, set_mph):
    for _ in range(40):   # the 0.5 s guard after engaging, with margin
      if sla.state in ACTIVE_STATES:
        return
      self._step(sla, limit_mph, set_mph=set_mph, frames=1)
    assert sla.state in ACTIVE_STATES, self.states

  def _sample(self, sla, posted_mph, final_mph, has_limit, set_mph):
    """One planner sample with the resolver's current (posted) and retained (final) limits given separately."""
    sla.update(True, False, set_mph * CV.MPH_TO_MS, 0., set_mph * CV.MPH_TO_MS, posted_mph * CV.MPH_TO_MS,
               final_mph * CV.MPH_TO_MS, has_limit, 0., EventsSP())
    sla.enabled = True
    self.states.append(sla.state)

  def test_a_new_limit_on_the_sample_after_a_write_applies(self):
    # the sample after Speed Limit Assist's own write shows that write as a set speed change; a new limit arriving on
    # that same sample was marked as seen and lost, the state going inactive with the old limit as the target
    sla = self._sla()
    self._activate(sla, 66, set_mph=50)
    self._step(sla, 44, set_mph=66, frames=1)   # the 66 written, and a new 44 limit, on one sample
    assert sla.state in ACTIVE_STATES
    assert _close(sla.output_v_target, _stored_ms(44))
    self._step(sla, 44, set_mph=44)
    assert sla.state in ACTIVE_STATES

  def test_a_press_on_the_sample_a_limit_source_drops_out_holds(self):
    # the posted limit drops to 0 (the resolver keeps the last final limit) on the sample a driver's Set+ shows: the
    # driver's set speed holds, as on the base (no new limit to write)
    sla = self._sla()
    self._activate(sla, 55, set_mph=55)
    self._sample(sla, 55, 55, True, set_mph=55)
    self._sample(sla, 0, 55, True, set_mph=60)
    assert sla.state == SpeedLimitAssistState.inactive

  def test_a_limit_source_dropping_out_is_not_a_new_limit(self):
    # review 14 round 4: the posted limit drops to 0 (the resolver keeps the last final limit) some time after the
    # driver's change. That was read as a changed limit and the kept one written back over the driver's set speed
    for set_mph in (40, 70):   # lowered, or raised above the limit
      with self.subTest(set_mph=set_mph):
        sla = self._sla()
        self._activate(sla, 55, set_mph=55)
        self._step(sla, 55, set_mph=set_mph)
        assert sla.state == SpeedLimitAssistState.inactive
        self.states = []
        for _ in range(40):
          self._sample(sla, 0, 55, True, set_mph=set_mph)
        assert set(self.states) == {SpeedLimitAssistState.inactive}
        self._sample(sla, 45, 45, True, set_mph=set_mph)   # a limit read after that is confirmed as any new one
        assert sla.state in ACTIVE_STATES

  def test_setting_the_limit_by_hand_confirms_nothing(self):
    # reviews 16 and 17: with auto-confirm a set speed on the limit is the driver's own, and only a limit newly posted
    # brings Speed Limit Assist back (matching needed the set speed the helper's write shows, which can round the other way)
    sla = self._sla()
    self._inactive_with_no_limit_posted(sla, 55, set_mph=40)
    for _ in range(200):
      self._sample(sla, 0, 55, True, set_mph=55)
    assert sla.state == SpeedLimitAssistState.inactive
    self._sample(sla, 45, 45, True, set_mph=55)
    assert sla.state in ACTIVE_STATES

  def test_without_auto_confirm_setting_the_limit_by_hand_confirms_it(self):
    # ICBM on the car's own ACC: from inactive, the set speed brought to the limit confirms it, as on the base
    CI, _ = _setup(FORD.FORD_EXPEDITION_MK4, op_long=False, icbm=True)
    sla = SpeedLimitAssist(CI.CP, CI.CP_SP)
    sla.enabled = True
    self.states = []
    for _ in range(400):   # past the prompt for the limit, unanswered
      self._sample(sla, 55, 55, True, set_mph=40)
    assert sla.state == SpeedLimitAssistState.inactive
    self._sample(sla, 55, 55, True, set_mph=55)
    assert sla.state in ACTIVE_STATES

  def test_a_press_on_the_sample_a_new_limit_arrives_holds(self):
    # a driver's Set- and a new, higher limit on one sample: the driver's set speed holds, as on the base
    sla = self._sla()
    self._activate(sla, 44, set_mph=44)
    self._sample(sla, 44, 44, True, set_mph=44)
    self._sample(sla, 71, 71, True, set_mph=43)
    assert sla.state == SpeedLimitAssistState.inactive

  def _samples_to_leave_disabled(self, sla, change_at, unset_until=0):
    """Engaged under a 66 mph limit, openpilot's target unset for the first unset_until samples (reading 145 km/h, as
    the planner flags it) and 50 mph after, changing to 49 on sample change_at (None: never): samples until Speed Limit
    Assist leaves its disabled state."""
    for i in range(40):
      sla.v_cruise_unset = i < unset_until
      set_mph = 145 * CV.KPH_TO_MPH if i < unset_until else 49 if change_at is not None and i >= change_at else 50
      self._sample(sla, 60, 66, True, set_mph=set_mph)
      if sla.state != SpeedLimitAssistState.disabled:
        return i
    return None

  def test_the_guard_keeps_its_timing_for_an_engage_that_begins_unset(self):
    # the set speed showing at the engage: a change in the 0.5 s after it restarts the guard, as on the base. The
    # target unset at the engage and taking the PCM's set speed two samples later, then a press: neither restarts it,
    # which is the timing the base has there (its target stays unset and reads the same on every sample)
    quiet = self._samples_to_leave_disabled(self._sla(), None)
    assert quiet is not None
    assert self._samples_to_leave_disabled(self._sla(), 3) == quiet + 3
    assert self._samples_to_leave_disabled(self._sla(), None, unset_until=2) == quiet
    assert self._samples_to_leave_disabled(self._sla(), 5, unset_until=2) == quiet

  def test_the_planner_tells_speed_limit_assist_the_target_is_unset(self):
    # through LongitudinalPlannerSP.update_targets: an unset target (255 km/h) and a real 145 km/h one read the same
    # after the planner's clip; only the first is an engage that begins unset
    from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlannerSP
    CI, _ = _setup(FORD.FORD_EXPEDITION_MK4, op_long=True, icbm=True)
    for v_cruise_cluster, unset in ((255., True), (145., False)):
      planner = LongitudinalPlannerSP(CI.CP, CI.CP_SP, None)
      planner.sla.enabled = True
      planner.scc.update = lambda *a, **k: None
      planner.resolver.update = lambda *a, **k: None
      planner.resolver.distance = 0.
      sm = {"carState": _Obj(vCruiseCluster=v_cruise_cluster), "carControl": _Obj(enabled=True, cruiseControl=_Obj(override=False))}
      planner.update_targets(sm, 20., 0., 20.)
      assert planner.sla.v_cruise_unset is unset
      assert planner.sla.engaged_unset is unset

  def test_a_new_lower_limit_on_the_sample_of_a_press_applies(self):
    # a driver's Set- and a new limit under the set speed it now shows, on one sample: the limit is applied (active,
    # the helper writes it); a higher one does not override the press (test_a_press_on_the_sample_a_new_limit_arrives_holds)
    sla = self._sla()
    self._activate(sla, 82.5, set_mph=62)
    self._sample(sla, 75, 82.5, True, set_mph=83)     # its own write showing
    assert sla.state in ACTIVE_STATES
    self._sample(sla, 50, 55, True, set_mph=80)       # a Set- repeat and a 50 mph sign together
    assert sla.state in ACTIVE_STATES
    assert _close(sla.output_v_target, _stored_ms(55))

  def _inactive_with_no_limit_posted(self, sla, limit_mph, set_mph):
    """The driver has changed the set speed (inactive), and the posted limit has since dropped out."""
    self._activate(sla, limit_mph, set_mph=limit_mph)
    self._step(sla, limit_mph, set_mph=set_mph)
    assert sla.state == SpeedLimitAssistState.inactive
    for _ in range(40):
      self._sample(sla, 0, limit_mph, True, set_mph=set_mph)
    assert sla.state == SpeedLimitAssistState.inactive

  def test_a_limit_newly_posted_is_applied_whatever_the_set_speed_did_on_that_sample(self):
    # Reviews 14 (rounds 5 and 6) and 15 tried to let a driver's press win when it shows on the very sample a limit
    # is newly posted. Every rule that told a press from the other things that move the set speed (the PCM's set
    # speed at an engage, this state machine's own write showing late, a unit change) misread one of them, with the
    # limit lost or a press overridden as the result. So there is no such rule: from inactive a limit newly posted is
    # applied, as on the base, whatever the set speed did on that sample. The driver's next press holds
    cases = (("the set speed steady", 54, 65), ("a Set-", 53, 65), ("a Set+", 55, 65), ("a Set- and a lower limit", 53, 35),
             ("a press to the limit itself", 65, 65), ("a press to the last limit as stored", 50, 65))
    for name, set_mph, limit_mph in cases:
      for posted_before in (0, 50):   # the limit gone before that, or still posted
        with self.subTest(name=name, posted_before=posted_before):
          sla = self._sla()
          if posted_before:
            self._activate(sla, 50, set_mph=50)
            self._step(sla, 50, set_mph=54)
            assert sla.state == SpeedLimitAssistState.inactive
          else:
            self._inactive_with_no_limit_posted(sla, 50, set_mph=54)
          self._sample(sla, limit_mph, limit_mph, True, set_mph=set_mph)
          assert sla.state in ACTIVE_STATES
          assert _close(sla.output_v_target, _stored_ms(limit_mph))

  def test_the_limit_from_before_posted_again_is_applied(self):
    # review 14 round 6, Codex: 35, then none, and the driver selects 55; the 35 is posted again on the sample of a
    # Set- to 54. The limit kept from before never changed through that, and the 35 is still a limit newly posted
    sla = self._sla()
    self._activate(sla, 35, set_mph=35)
    for _ in range(40):
      self._sample(sla, 0, 35, True, set_mph=35)
    assert sla.state in ACTIVE_STATES
    for _ in range(40):
      self._sample(sla, 0, 35, True, set_mph=55)
    assert sla.state == SpeedLimitAssistState.inactive
    self._sample(sla, 35, 35, True, set_mph=54)
    assert sla.state in ACTIVE_STATES
    assert _close(sla.output_v_target, _stored_ms(35))

  def test_a_press_after_a_newly_posted_limit_is_the_drivers(self):
    sla = self._sla()
    self._inactive_with_no_limit_posted(sla, 50, set_mph=54)
    self._sample(sla, 65, 65, True, set_mph=53)   # a Set- on the sample the 65 is posted: the 65 is applied
    assert sla.state in ACTIVE_STATES
    self._sample(sla, 65, 65, True, set_mph=65)   # its write shows
    assert sla.state in ACTIVE_STATES
    self._step(sla, 65, set_mph=64)               # and the next Set- is the driver's, for as long as the 65 stands
    assert sla.state == SpeedLimitAssistState.inactive
    self._step(sla, 65, set_mph=64, frames=200)
    assert sla.state == SpeedLimitAssistState.inactive

  def test_a_limit_that_comes_back_with_no_press_is_confirmed(self):
    for limit_mph in (65, 50):   # another limit, or the one from before
      with self.subTest(limit_mph=limit_mph):
        sla = self._sla()
        self._inactive_with_no_limit_posted(sla, 50, set_mph=54)
        self._sample(sla, limit_mph, limit_mph, True, set_mph=54)
        assert sla.state in ACTIVE_STATES
        assert _close(sla.output_v_target, _stored_ms(limit_mph))

  def test_the_first_limit_with_the_pcms_set_speed_arriving_is_applied(self):
    # review 14 round 6, Codex: after an engage with openpilot's target unset (145 km/h after the planner's clip) and
    # no limit, the PCM's 40 becomes the target on the sample the first limit is read
    sla = self._sla()
    for _ in range(20):
      sla.v_cruise_unset = True
      self._sample(sla, 0, 0, False, set_mph=145 * CV.KPH_TO_MPH)
    assert sla.state == SpeedLimitAssistState.inactive
    sla.v_cruise_unset = False
    self._sample(sla, 50, 50, True, set_mph=40)
    assert sla.state in ACTIVE_STATES
    assert _close(sla.output_v_target, _stored_ms(50))

  def test_a_limit_under_the_minimum_then_a_new_one_applies(self):
    # a 15 mph posted limit (16.5 final) is written as openpilot's 20 mph minimum; a new 35 (38.5) on the sample that
    # write shows is applied
    sla = self._sla()
    self._activate(sla, 16.5, set_mph=25)
    self._sample(sla, 38.5 / 1.1, 38.5, True, set_mph=20)
    assert sla.state in ACTIVE_STATES
    assert _close(sla.output_v_target, _stored_ms(38.5))

  def test_no_limit_means_not_active(self):
    sla = self._sla()
    self._step(sla, 0, set_mph=40)
    assert sla.state not in ACTIVE_STATES

  def test_disengaged_means_disabled(self):
    sla = self._sla()
    self._step(sla, 45, set_mph=45)
    self._step(sla, 45, set_mph=45, engaged=False, frames=2)
    assert sla.state == SpeedLimitAssistState.disabled

  def test_without_icbm_nothing_is_auto_confirmed(self):
    sla = self._sla(icbm=False)
    assert not sla.auto_confirm and sla.pcm_op_long
    self._step(sla, 45, set_mph=35)
    assert sla.state not in ACTIVE_STATES      # still waits for the 70/80 confirmation

  def test_without_openpilot_longitudinal_a_changed_limit_still_asks_for_a_press(self):
    # ICBM on the car's own ACC: the same state machine with no auto-confirm. From inactive a changed limit, one that
    # went away included, goes to the prompt as before
    for posted_mph in (45, 0):
      with self.subTest(posted_mph=posted_mph):
        CI, _ = _setup(FORD.FORD_EXPEDITION_MK4, op_long=False, icbm=True)
        sla = SpeedLimitAssist(CI.CP, CI.CP_SP)
        sla.enabled = True
        self.states = []
        assert not sla.auto_confirm and not sla.pcm_op_long
        for _ in range(400):   # past the prompt for the first limit, unanswered
          self._sample(sla, 55, 55, True, set_mph=40)
        assert sla.state == SpeedLimitAssistState.inactive
        self._sample(sla, posted_mph, posted_mph or 55, True, set_mph=40)
        assert sla.state == SpeedLimitAssistState.preActive

  def test_a_set_speed_either_side_of_a_half_mph_limit_confirms_nothing(self):
    # review 16, Codex 1: a 75 mph sign plus 10% is 82.49999 as the plan's Float32 and shows as 83 once written. With
    # auto-confirm neither 82 nor 83 set by hand brings the limit back; a limit newly posted does
    final = float(np.float32(82.5 * CV.MPH_TO_MS)) / CV.MPH_TO_MS
    sla = self._sla()
    for _ in range(40):
      self._sample(sla, 75, final, True, set_mph=83)
    assert sla.state in ACTIVE_STATES
    for set_mph in (82, 83, 82):
      for _ in range(100):
        self._sample(sla, 75, final, True, set_mph=set_mph)
      assert sla.state == SpeedLimitAssistState.inactive
    self._sample(sla, 65, 71.5, True, set_mph=82)
    assert sla.state in ACTIVE_STATES

  def test_without_auto_confirm_the_limit_is_confirmed_as_before(self):
    # ICBM on the car's own ACC: the prompt is answered by the limit in whole units (82 for 82.49999), as on the base
    final = float(np.float32(82.5 * CV.MPH_TO_MS)) / CV.MPH_TO_MS
    CI, _ = _setup(FORD.FORD_EXPEDITION_MK4, op_long=False, icbm=True)
    sla = SpeedLimitAssist(CI.CP, CI.CP_SP)
    sla.enabled = True
    self.states = []
    assert not sla.auto_confirm
    for _ in range(40):
      self._sample(sla, 75, final, True, set_mph=70)
    assert sla.state == SpeedLimitAssistState.preActive
    self._sample(sla, 75, final, True, set_mph=82)
    assert sla.state in ACTIVE_STATES

  def test_other_brand_is_not_auto_confirmed(self):
    assert not self._sla(car=HYUNDAI.HYUNDAI_SONATA).auto_confirm


class TestSignToClusterChain(OpenpilotTestCase):
  """Cruise helper + Speed Limit Assist + ICBM stepped together the way card, plannerd and selfdrived run
  them, with a simulated Ford cluster that moves 1 mph per button press."""

  def _drive(self, limits_mph, engage_mph=30, seconds_per_limit=12, switch_after_write=False):
    from opendbc.car.structs import car
    from openpilot.selfdrive.car.cruise import VCruiseHelper, V_CRUISE_INITIAL
    CI, _ = _setup(FORD.FORD_EXPEDITION_MK4, op_long=True, icbm=True)
    helper = VCruiseHelper(CI.CP, CI.CP_SP)
    sla = SpeedLimitAssist(CI.CP, CI.CP_SP)
    sla.enabled = True
    icbm = IntelligentCruiseButtonManagement(CI.CP, CI.CP_SP)

    cluster_mph = engage_mph   # the PCM's own setpoint, as shown on the cluster
    enabled_prev = False
    log = []
    schedule = list(limits_mph)
    written = False
    for i, limit_mph in enumerate(schedule):
      limit = limit_mph * CV.MPH_TO_MS
      for frame in range(seconds_per_limit * 100):
        # switch_after_write: the first limit lasts only until openpilot's set speed shows its write, and the next one
        # arrives on the planner sample after that
        if switch_after_write and i == 0 and written and frame % 5 == 0:
          break
        CS = car.CarState.new_message()
        CS.vEgo = engage_mph * CV.MPH_TO_MS
        CS.cruiseState.available = True
        CS.cruiseState.enabled = True
        CS.cruiseState.speed = cluster_mph * CV.MPH_TO_MS
        CS.cruiseState.speedCluster = cluster_mph * CV.MPH_TO_MS

        # plannerd (20 Hz): Speed Limit Assist sees openpilot's own set speed
        if frame % 5 == 0:
          v_cruise_ms = min(helper.v_cruise_cluster_kph, 145) * CV.KPH_TO_MS
          sla.v_cruise_unset = helper.v_cruise_cluster_kph > 145   # as the planner sets it
          sla.update(True, False, CS.vEgo, 0., v_cruise_ms, limit, limit, True, 0., EventsSP())
          sla.enabled = True
          lp_sp = custom.LongitudinalPlanSP.new_message()
          lp_sp.speedLimit.resolver.speedLimitValid = True
          lp_sp.speedLimit.resolver.speedLimitFinalLast = limit
          lp_sp.speedLimit.assist.state = sla.state
          lp_sp.vTarget = float(min(helper.v_cruise_kph * CV.KPH_TO_MS, sla.output_v_target))

        # card (100 Hz)
        helper.update_speed_limit_assist(False, lp_sp)
        helper.update_v_cruise(CS, True, False)
        written = written or round(helper.v_cruise_cluster_kph * CV.KPH_TO_MPH) == round(limit_mph)
        if not enabled_prev:
          helper.initialize_v_cruise(CS, V_CRUISE_INITIAL)
        enabled_prev = True

        # selfdrived (100 Hz) -> car controller -> PCM: one press moves the cluster 1 mph, at most 10 Hz
        icbm.run(CS, _CC, lp_sp, False)
        if frame % 10 == 0:
          if icbm.cruise_button == SendButtonState.increase:
            cluster_mph += 1
          elif icbm.cruise_button == SendButtonState.decrease:
            cluster_mph -= 1
      log.append((limit_mph, round(helper.v_cruise_kph * CV.KPH_TO_MPH), cluster_mph, sla.state))
    return log

  def test_a_limit_change_right_after_a_write_reaches_the_cluster(self):
    # the posted limit changes on the planner sample right after openpilot's set speed first shows Speed Limit Assist's
    # write: the new limit is still applied and the truck's cluster is walked to it
    log = self._drive([66, 44], engage_mph=50, seconds_per_limit=12, switch_after_write=True)
    assert log[-1][1:3] == (44, 44), log[-1]

  def test_cluster_follows_each_limit_with_no_driver_input(self):
    log = self._drive([45, 65, 25, 35])
    for limit_mph, set_speed_mph, cluster_mph, state in log:
      assert state in ACTIVE_STATES, log
      assert set_speed_mph == limit_mph, log    # openpilot's set speed is the limit, not 70/80
      assert cluster_mph == limit_mph, log      # and the truck's cluster was walked to it


class TestMinimumSetSpeedUnits(OpenpilotTestCase):
  def test_imperial_minimum_is_20_mph_in_kph(self):
    from openpilot.selfdrive.car.cruise import VCruiseHelper
    CI, _ = _setup(FORD.FORD_EXPEDITION_MK4, op_long=True, icbm=True)
    helper = VCruiseHelper(CI.CP, CI.CP_SP)
    helper.get_minimum_set_speed(False)
    assert _close(helper.v_cruise_min, 20 * CV.MPH_TO_KPH)
    helper.get_minimum_set_speed(True)
    assert helper.v_cruise_min == 30
