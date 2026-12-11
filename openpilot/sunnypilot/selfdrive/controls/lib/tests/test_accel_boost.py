"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from types import SimpleNamespace

from openpilot.common.parameterized import parameterized
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.common.test import OpenpilotTestCase

from openpilot.sunnypilot import PARAMS_UPDATE_PERIOD
from openpilot.sunnypilot.selfdrive.controls.lib.accel_boost import AccelBoostSP, ACCEL_BOOST_BUILD, ACCEL_BOOST_MAX, MODEL_SLOWS, \
  MODEL_SLOWS_CLEAR

ACCEL_BOOST_BUILD_STEP = ACCEL_BOOST_BUILD * DT_MDL


def make_sm(brake_prob=0.05, gas_prob=0.3, lat_accel=0.0, v_ego=30.0, personality=0, enabled=True, should_stop=False):
  meta = SimpleNamespace(disengagePredictions=SimpleNamespace(brakePressProbs=[0.0, brake_prob, 0.0, 0.0, 0.0, 0.0],
                                                              gasPressProbs=[0.0, gas_prob, 0.0, 0.0, 0.0, 0.0]))
  action = SimpleNamespace(shouldStop=should_stop, desiredCurvature=lat_accel / v_ego ** 2)
  return {'modelV2': SimpleNamespace(meta=meta, action=action), 'carState': SimpleNamespace(vEgo=v_ego),
          'selfdriveState': SimpleNamespace(enabled=enabled, personality=personality)}


def settle(sm, frames=100, request=0.0):
  boost = AccelBoostSP()
  for _ in range(frames):
    boost.update(sm, request, 0.0)
  return boost.total_boost


class TestAccelBoostSP(OpenpilotTestCase):
  @parameterized.expand([(0,), (1,), (2,)])
  def test_personality_max(self, personality):
    assert abs(settle(make_sm(personality=personality)) - ACCEL_BOOST_MAX[personality]) < 1e-6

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
    boost.update(sm, 0.0, 0.0)
    assert abs(boost.total_boost - 0.01) < 1e-6   # from zero, at the build rate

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
    assert all(b - a <= 1e-9 for a, b in zip(outs, outs[1:], strict=False))
    assert all(a - b <= 1.0 * DT_MDL + 1e-9 for a, b in zip(outs, outs[1:], strict=False))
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
    assert all(0.0 <= b - a <= ACCEL_BOOST_BUILD_STEP + 1e-9 for a, b in zip(outs, outs[1:], strict=False))
    assert abs(outs[-1] - ACCEL_BOOST_MAX[0]) < 1e-6

  def test_reset_restarts_the_smoothing(self):
    boost = AccelBoostSP()
    sm = make_sm()
    for _ in range(100):
      boost.update(sm, -0.5, 0.0)
    boost.reset()
    boost.update(sm, 0.0, 0.0)   # starts from this frame's request, not from the old -0.5
    assert abs(boost.total_boost - 0.01) < 1e-6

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
