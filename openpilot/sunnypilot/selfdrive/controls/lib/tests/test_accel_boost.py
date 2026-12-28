"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from itertools import pairwise
from types import SimpleNamespace

from opendbc.car.ford.interface import CarInterface
from opendbc.car.ford.values import CAR
from openpilot.bluepilot.selfdrive.controls.personality_bp import GAP_ORDER, next_closer
from openpilot.cereal import log
from openpilot.common.parameterized import parameterized
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.selfdrive.test.longitudinal_maneuvers.maneuver import Maneuver

from openpilot.sunnypilot import PARAMS_UPDATE_PERIOD
from openpilot.sunnypilot.selfdrive.controls.lib.accel_boost import AccelBoostSP, ACCEL_BOOST_BUILD, ACCEL_BOOST_MAX, MODEL_SLOWS, \
  MODEL_SLOWS_CLEAR, MODEL_BEND, MODEL_BEND_CLEAR, MODEL_BEND_HOLD, get_bend_lat_accel, get_boost_max

ACCEL_BOOST_BUILD_STEP = ACCEL_BOOST_BUILD * DT_MDL


def make_sm(brake_prob=0.05, gas_prob=0.3, lat_accel=0.0, v_ego=30.0, personality=0, enabled=True, should_stop=False,
            lat_ahead=0.0, lat_ahead_t=3.0, plan_t=None, plan_z=None, plan_v=None):
  """lat_ahead: the model's planned lateral accel around lat_ahead_t s (straight elsewhere); plan_*: the arrays as given"""
  meta = SimpleNamespace(disengagePredictions=SimpleNamespace(brakePressProbs=[0.0, brake_prob, 0.0, 0.0, 0.0, 0.0],
                                                              gasPressProbs=[0.0, gas_prob, 0.0, 0.0, 0.0, 0.0]))
  action = SimpleNamespace(shouldStop=should_stop, desiredCurvature=lat_accel / v_ego ** 2)
  ts = [10.0 * (i / 32) ** 2 for i in range(33)]
  z = [lat_ahead / v_ego if abs(t - lat_ahead_t) < 0.3 else 0.0 for t in ts]
  ori = SimpleNamespace(t=ts if plan_t is None else plan_t, z=z if plan_z is None else plan_z)
  vel = SimpleNamespace(x=[v_ego] * 33 if plan_v is None else plan_v)
  return {'modelV2': SimpleNamespace(meta=meta, action=action, orientationRate=ori, velocity=vel), 'carState': SimpleNamespace(vEgo=v_ego),
          'selfdriveState': SimpleNamespace(enabled=enabled, personality=personality)}


def settle(sm, frames=100, request=0.0):
  boost = AccelBoostSP()
  for _ in range(frames):
    boost.update(sm, request, 0.0)
  return boost.total_boost


class TestAccelBoostSP(OpenpilotTestCase):
  @parameterized.expand([(0, 0), (1, 1), (2, 2), (3, 0), (4, 0)])
  def test_personality_max(self, personality, like):
    assert abs(settle(make_sm(personality=personality)) - ACCEL_BOOST_MAX[like]) < 1e-6

  def test_every_personality_has_a_maximum(self):
    """The distance button steps through all of them; one without a maximum stops plannerd."""
    for value in log.LongitudinalPersonality.schema.enumerants.values():
      assert get_boost_max(value) in ACCEL_BOOST_MAX

  def test_the_distance_button_never_stops_the_planner(self):
    """The real planner on an Expedition with the boost on, one press after another from Aggressive until all were chosen."""
    Params().put_bool("AccelBoostSP", True, block=True)
    CP = CarInterface.get_params(CAR.FORD_EXPEDITION_MK4, {bus: {} for bus in range(8)}, [], True, False, False)
    CP_SP = CarInterface.get_non_essential_params_sp(CP, CAR.FORD_EXPEDITION_MK4)
    assert CP.openpilotLongitudinalControl
    planner = LongitudinalPlanner(CP, CP_SP, init_v=25.0)
    drive = Maneuver("cruising", duration=1.0, initial_speed=25.0, cruise_values=[30.0, 30.0])
    drive.track = SimpleNamespace(update=lambda *a: None, get_RadarState=lambda prob: {})
    personality, seen = int(log.LongitudinalPersonality.aggressive), []
    for _ in GAP_ORDER:
      for _ in range(20):
        sm = drive._make_messages(0)
        sm['selfdriveState'] = log.SelfdriveState(personality=personality, enabled=True)
        model = sm['modelV2']
        model.meta.disengagePredictions.brakePressProbs = [0.05] * 6
        model.meta.disengagePredictions.gasPressProbs = [0.3] * 6
        model.orientationRate.t = model.velocity.t = [10.0 * (i / 32) ** 2 for i in range(33)]
        model.orientationRate.z = [0.0001] * 33
        model.velocity.x = [25.0] * 33
        planner.update(sm)
      assert isinstance(planner.accel_boost, AccelBoostSP)
      seen.append(personality)
      personality = next_closer(personality)
    assert sorted(seen) == sorted(GAP_ORDER)

  def test_brake_gate_closes(self):
    assert settle(make_sm(brake_prob=0.5)) == 0.0

  def test_gas_reopens(self):
    assert abs(settle(make_sm(brake_prob=0.5, gas_prob=0.9)) - ACCEL_BOOST_MAX[0]) < 1e-6

  def test_should_stop(self):
    assert settle(make_sm(gas_prob=0.9, should_stop=True)) == 0.0

  @parameterized.expand([(1.5, 1.0), (2.0, 0.5), (2.5, 0.0), (-2.0, 0.5)])
  def test_curve_fade(self, lat_accel, scale):
    assert abs(settle(make_sm(lat_accel=lat_accel)) - scale * ACCEL_BOOST_MAX[0]) < 1e-6

  def test_low_speed(self):
    assert settle(make_sm(v_ego=0.5)) == 0.0

  def test_disabled_resets(self):
    boost = AccelBoostSP()
    for _ in range(100):
      boost.update(make_sm(), 0.0, 0.0)
    assert boost.update(make_sm(enabled=False), 0.0, 0.0) == 0.0
    assert boost.boost == 0.0 and boost.total_boost == 0.0

  def test_reset(self):
    boost = AccelBoostSP()
    for _ in range(100):
      boost.update(make_sm(), 0.0, 0.0)
    boost.reset()
    assert boost.boost == 0.0 and boost.total_boost == 0.0

  def test_build_and_release_rates(self):
    boost = AccelBoostSP()
    boost.update(make_sm(), 0.0, 0.0)
    assert abs(boost.total_boost - 0.01) < 1e-6
    for _ in range(100):
      boost.update(make_sm(), 0.0, 0.0)
    boost.update(make_sm(brake_prob=0.5), 0.0, 0.0)
    assert abs(boost.total_boost - (ACCEL_BOOST_MAX[0] - 0.05)) < 1e-6

  # Truck: upstream's curve slowdown is a negative offset already in the model target; the boost must not undo it
  def test_no_boost_while_slowing_for_a_curve_ahead(self):
    boost = AccelBoostSP()
    sm = make_sm()
    for _ in range(100):
      boost.update(sm, 0.07, 0.0)
    assert abs(boost.total_boost - ACCEL_BOOST_MAX[0]) < 1e-6
    # the first frame with an offset: a warmed-up boost is gone at once, the slowdown goes out unchanged
    assert boost.update(sm, 0.07 - 0.25, -0.25) == 0.07 - 0.25
    assert boost.boost == 0.0 and boost.total_boost == 0.0
    assert boost.update(sm, 0.07 - 0.5, -0.5) == 0.07 - 0.5

  def test_boost_builds_again_after_the_curve_offset(self):
    boost = AccelBoostSP()
    sm = make_sm()
    for _ in range(100):
      boost.update(sm, 0.0, 0.0)
    boost.update(sm, -0.5, -0.5)
    hold = round(MODEL_BEND_HOLD / DT_MDL)   # upstream's curve slowdown is a bend: the bend gate's hold runs from it
    for _ in range(hold - 1):
      boost.update(sm, 0.0, 0.0)
    assert boost.total_boost == 0.0
    boost.update(sm, 0.0, 0.0)
    assert abs(boost.total_boost - 0.01) < 1e-6   # then from zero, at the build rate

  # Truck: the model's own request to slow, however gentle, goes out unchanged
  @parameterized.expand([(-0.06,), (-0.1,), (-0.19,), (-0.5,)])
  def test_no_boost_while_the_model_asks_to_slow(self, request):
    assert settle(make_sm(), request=request) == 0.0

  def test_boost_holds_just_above_the_threshold(self):
    assert abs(settle(make_sm(), request=MODEL_SLOWS + 0.01) - ACCEL_BOOST_MAX[0]) < 1e-6

  def test_gentle_slowdown_goes_out_unchanged(self):
    boost = AccelBoostSP()
    sm = make_sm()
    for _ in range(100):
      boost.update(sm, 0.07, 0.0)
    assert abs(boost.total_boost - ACCEL_BOOST_MAX[0]) < 1e-6
    outs = [boost.update(sm, -0.1, 0.0) for _ in range(40)]
    # the smoothed request takes 8 frames to pass the threshold, then the boost goes at its release rate
    assert all(abs(outs[k] - (-0.1 + ACCEL_BOOST_MAX[0])) < 1e-6 for k in range(7))
    assert all(b - a <= 1e-9 for a, b in pairwise(outs))
    assert all(a - b <= 1.0 * DT_MDL + 1e-9 for a, b in pairwise(outs))
    assert outs[-1] == -0.1 and boost.boost == 0.0

  def test_a_one_frame_blip_does_not_drop_the_boost(self):
    boost = AccelBoostSP()
    sm = make_sm()
    for _ in range(100):
      boost.update(sm, 0.0, 0.0)
    boost.update(sm, -0.3, 0.0)
    assert abs(boost.boost - ACCEL_BOOST_MAX[0]) < 1e-6
    boost.update(sm, 0.0, 0.0)
    assert abs(boost.total_boost - ACCEL_BOOST_MAX[0]) < 1e-6

  def test_a_single_deep_spike_from_zero_costs_the_boost_for_a_moment(self):
    boost = AccelBoostSP()
    sm = make_sm()
    for _ in range(100):
      boost.update(sm, 0.0, 0.0)
    boost.update(sm, -0.7, 0.0)
    lows = [boost.boost]
    for _ in range(60):
      boost.update(sm, 0.0, 0.0)
      lows.append(boost.boost)
    assert min(lows) == 0.0   # under the line until the smoothed request is back above MODEL_SLOWS_CLEAR
    assert abs(lows[-1] - ACCEL_BOOST_MAX[0]) < 1e-6   # and back at the build rate within 3 s

  def test_a_single_deep_spike_while_speeding_up_keeps_the_boost(self):
    boost = AccelBoostSP()
    sm = make_sm()
    for _ in range(100):
      boost.update(sm, 0.1, 0.0)
    boost.update(sm, -0.9, 0.0)
    assert abs(boost.boost - ACCEL_BOOST_MAX[0]) < 1e-6

  def test_the_gate_opens_again_only_above_the_clear_line(self):
    boost = AccelBoostSP()
    sm = make_sm()
    for _ in range(100):
      boost.update(sm, -0.1, 0.0)
    assert boost.model_slows and boost.boost == 0.0
    for _ in range(100):
      boost.update(sm, (MODEL_SLOWS + MODEL_SLOWS_CLEAR) / 2, 0.0)   # between the two lines: stays closed
    assert boost.model_slows and boost.boost == 0.0
    for _ in range(100):
      boost.update(sm, MODEL_SLOWS_CLEAR + 0.01, 0.0)
    assert not boost.model_slows and abs(boost.boost - ACCEL_BOOST_MAX[0]) < 1e-6

  def test_a_request_that_is_not_a_number_does_not_stick(self):
    boost = AccelBoostSP()
    sm = make_sm()
    for _ in range(100):
      boost.update(sm, 0.1, 0.0)
    out = boost.update(sm, float('nan'), 0.0)
    assert out != out and boost.boost == 0.0   # passed through unchanged, the boost reset
    outs = [boost.update(sm, -0.1, 0.0) for _ in range(100)]
    assert outs[0] == -0.1 and outs[-1] == -0.1   # the first good frame restarts the smoothing

  def test_a_predicted_gas_press_does_not_reopen_while_the_model_asks_to_slow(self):
    assert settle(make_sm(brake_prob=0.5, gas_prob=0.9), request=-0.1) == 0.0

  def test_boost_builds_again_once_the_model_stops_asking_to_slow(self):
    boost = AccelBoostSP()
    sm = make_sm()
    for _ in range(100):
      boost.update(sm, -0.2, 0.0)
    assert boost.boost == 0.0
    outs = [boost.update(sm, 0.0, 0.0) for _ in range(150)]
    assert outs[0] == 0.0   # the smoothed request is still below the threshold
    assert all(0.0 <= b - a <= ACCEL_BOOST_BUILD_STEP + 1e-9 for a, b in pairwise(outs))
    assert abs(outs[-1] - ACCEL_BOOST_MAX[0]) < 1e-6

  def test_reset_restarts_the_smoothing(self):
    boost = AccelBoostSP()
    sm = make_sm()
    for _ in range(100):
      boost.update(sm, -0.5, 0.0)
    boost.reset()
    for _ in range(round(MODEL_BEND_HOLD / DT_MDL)):   # the bend hold a reset starts
      boost.update(sm, 0.0, 0.0)
    assert not boost.model_slows   # the smoothing started from 0.0, not from the old -0.5
    assert abs(boost.total_boost - 0.01) < 1e-6

  def test_a_bend_in_the_plan_closes_the_gate(self):
    assert settle(make_sm(lat_ahead=MODEL_BEND)) == 0.0
    assert settle(make_sm(lat_ahead=MODEL_BEND, lat_ahead_t=5.8)) == 0.0

  def test_a_bend_only_past_the_horizon_does_not(self):
    assert abs(settle(make_sm(lat_ahead=2.0, lat_ahead_t=8.0)) - ACCEL_BOOST_MAX[0]) < 1e-6

  def test_just_under_the_line_does_not(self):
    assert abs(settle(make_sm(lat_ahead=MODEL_BEND - 0.01)) - ACCEL_BOOST_MAX[0]) < 1e-6

  def test_the_gate_opens_after_the_hold(self):
    boost = AccelBoostSP()
    for _ in range(50):
      boost.update(make_sm(lat_ahead=1.2), 0.0, 0.0)
    assert boost.model_bend and boost.boost == 0.0
    hold = round(MODEL_BEND_HOLD / DT_MDL)
    for _ in range(hold - 1):
      boost.update(make_sm(), 0.0, 0.0)
    assert boost.model_bend and boost.boost == 0.0
    boost.update(make_sm(), 0.0, 0.0)
    assert not boost.model_bend
    assert abs(boost.boost - ACCEL_BOOST_BUILD_STEP) < 1e-9   # builds again at the build rate

  def test_a_frame_between_the_lines_starts_the_hold_again(self):
    boost = AccelBoostSP()
    for _ in range(50):
      boost.update(make_sm(lat_ahead=1.2), 0.0, 0.0)
    hold = round(MODEL_BEND_HOLD / DT_MDL)
    for _ in range(hold - 5):
      boost.update(make_sm(), 0.0, 0.0)
    boost.update(make_sm(lat_ahead=(MODEL_BEND + MODEL_BEND_CLEAR) / 2), 0.0, 0.0)
    for _ in range(hold - 1):
      boost.update(make_sm(), 0.0, 0.0)
    assert boost.model_bend
    boost.update(make_sm(), 0.0, 0.0)
    assert not boost.model_bend

  def test_a_bend_releases_a_built_boost_at_the_release_rate(self):
    boost = AccelBoostSP()
    for _ in range(100):
      boost.update(make_sm(), 0.0, 0.0)
    outs = [boost.update(make_sm(lat_ahead=1.0), 0.1, 0.0) for _ in range(10)]
    assert all(a - b <= 1.0 * DT_MDL + 1e-9 for a, b in pairwise(outs))
    assert abs(outs[-1] - 0.1) < 1e-9

  def test_a_predicted_gas_press_does_not_reopen_in_a_bend(self):
    assert settle(make_sm(brake_prob=0.5, gas_prob=0.9, lat_ahead=1.0)) == 0.0

  def test_a_reset_starts_the_bend_hold_again(self):
    boost = AccelBoostSP()
    for _ in range(30):
      boost.update(make_sm(lat_ahead=1.2), 0.0, 0.0)
    boost.update(make_sm(lat_ahead=0.7), 0.0, 0.0)
    boost.update(make_sm(enabled=False), 0.0, 0.0)   # a moment disengaged, or any reset, inside the bend
    for _ in range(50):
      boost.update(make_sm(lat_ahead=0.7), 0.0, 0.0)   # still between the lines: stays closed
    assert boost.model_bend and boost.boost == 0.0
    hold = round(MODEL_BEND_HOLD / DT_MDL)
    for _ in range(hold - 1):
      boost.update(make_sm(), 0.0, 0.0)
    assert boost.boost == 0.0
    boost.update(make_sm(), 0.0, 0.0)
    assert abs(boost.boost - ACCEL_BOOST_BUILD_STEP) < 1e-9

  @parameterized.expand([([0.0, float('nan')], [0.0, 0.1], [20.0, 20.0]), ([0.0, 3.0], [0.0, 0.1], [20.0]), ([0.0], [0.0], [20.0]),
                         ([0.0, 3.0], [0.0, 0.0], [20.0, 20.0])])
  def test_a_partial_or_misaligned_plan_is_not_a_clear_one(self, t, z, v):
    assert get_bend_lat_accel(make_sm(plan_t=t, plan_z=z, plan_v=v)['modelV2']) == float('inf')

  @parameterized.expand([('brake',), ('gas',), ('curvature',)])
  def test_a_probability_or_curvature_that_is_not_a_number_is_a_reset(self, which):
    sm = make_sm()
    if which == 'curvature':
      sm['modelV2'].action.desiredCurvature = float('nan')
    else:
      getattr(sm['modelV2'].meta.disengagePredictions, which + 'PressProbs')[1] = float('nan')
    boost = AccelBoostSP()
    out = boost.update(sm, 0.1, 0.0)
    assert out == 0.1 and boost.boost == 0.0 and boost.model_bend

  @parameterized.expand([([], [], []), ([0.0, 1.0], [float('nan'), 0.0], [30.0, 30.0]), ([0.0], [0.0], [float('inf')])])
  def test_a_missing_or_broken_plan_closes_the_gate(self, t, z, v):
    assert get_bend_lat_accel(make_sm(plan_t=t, plan_z=z, plan_v=v)['modelV2']) == float('inf')
    assert settle(make_sm(plan_t=t, plan_z=z, plan_v=v)) == 0.0

  def test_a_lane_change_on_a_straight_keeps_the_boost(self):
    assert abs(settle(make_sm(lat_ahead=0.7, lat_ahead_t=2.0)) - ACCEL_BOOST_MAX[0]) < 1e-6

  def test_the_slows_gate_still_works_with_it(self):
    assert settle(make_sm(), request=-0.1) == 0.0
    assert settle(make_sm(should_stop=True, lat_ahead=1.0)) == 0.0

  def test_after_upstreams_curve_slowdown_a_gentle_bend_still_keeps_the_gate_closed(self):
    boost = AccelBoostSP()
    for _ in range(100):
      boost.update(make_sm(), 0.0, 0.0)
    for _ in range(20):
      boost.update(make_sm(lat_ahead=1.5), -0.3, -0.3)
    for _ in range(100):   # the offset is gone but the plan still shows 0.7: between the lines, the hold keeps restarting
      boost.update(make_sm(lat_ahead=0.7), 0.0, 0.0)
    assert boost.model_bend and boost.boost == 0.0

  def test_param_switch(self):
    params = Params()
    boost = AccelBoostSP()
    params.put_bool("AccelBoostSP", True, block=True)
    assert boost.update_params() and boost.enabled
    for _ in range(100):
      boost.update(make_sm(), 0.0, 0.0)
    params.put_bool("AccelBoostSP", False, block=True)
    for _ in range(int(PARAMS_UPDATE_PERIOD / DT_MDL) - 1):
      assert not boost.update_params()
    assert boost.update_params() and not boost.enabled
    assert boost.boost == 0.0 and boost.total_boost == 0.0
