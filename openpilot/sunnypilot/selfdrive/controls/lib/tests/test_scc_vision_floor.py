"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import math
from types import SimpleNamespace

import numpy as np

from openpilot.common.parameterized import parameterized
from openpilot.common.realtime import DT_MDL
from openpilot.common.test import OpenpilotTestCase

from openpilot.selfdrive.controls.lib.longitudinal_planner import A_CRUISE_MIN, J_CRUISE_BP, J_CRUISE_VALS, get_cruise_accel
from openpilot.selfdrive.test.longitudinal_maneuvers.maneuver import Maneuver
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control import MIN_V
from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_planner import A_SCC_VISION_MIN, LongitudinalPlannerSP, \
  LongitudinalPlanSource

V_EGO = 33.0  # m/s, about 74 mph


def make_planner(source=LongitudinalPlanSource.sccVision, active=True, a_target=-1.0, v_target=22.0, openpilot_longitudinal=True):
  vision = SimpleNamespace(is_active=active, output_a_target=a_target, output_v_target=v_target)
  return SimpleNamespace(source=source, scc=SimpleNamespace(vision=vision), openpilot_longitudinal=openpilot_longitudinal)


def floor(planner, v_ego=V_EGO) -> float:
  return min(A_CRUISE_MIN, LongitudinalPlannerSP.get_cruise_accel_min(planner, v_ego))


def run(a_min, steps=200, v_cruise=V_EGO - 10.0, a0=0.0):
  a_cruise, out = a0, []
  for _ in range(steps):
    a_cruise = get_cruise_accel(v_cruise, V_EGO, a_cruise, a_cruise, DT_MDL, a_min)
    out.append(a_cruise)
  return np.array(out)


class BendManeuver(Maneuver):
  """The real planner on an open road at its set speed, with Smart Cruise Control vision's outputs given (its own
  controller has its own tests): slow for a bend from 2 s on."""
  def __init__(self, a_target: float, v_target: float = 22.0, source_active: bool = True):
    super().__init__("bend", duration=8., initial_speed=V_EGO, cruise_values=[V_EGO, V_EGO], lead_relevancy=False)
    self.a_target, self.v_target, self.source_active = a_target, v_target, source_active

  def _step(self, i):
    vision = self.planner.scc.vision
    if i == 0:
      self.planner.scc.update = lambda *args, **kwargs: None
    bend = self.t[i] >= 2.
    vision.is_active = bend and self.source_active
    vision.output_v_target = self.v_target if bend else 255.
    vision.output_a_target = self.a_target if bend else 0.
    super()._step(i)


class TestCruiseAccelMin(OpenpilotTestCase):
  def test_default_floor_unchanged(self):
    a_default = a_given = 0.
    for _ in range(200):
      a_default = get_cruise_accel(V_EGO - 10., V_EGO, a_default, a_default, DT_MDL)
      a_given = get_cruise_accel(V_EGO - 10., V_EGO, a_given, a_given, DT_MDL, A_CRUISE_MIN)
      self.assertEqual(a_default, a_given)
    self.assertAlmostEqual(a_default, A_CRUISE_MIN)

  @parameterized.expand([(-1.0,), (-1.2,)])
  def test_lower_floor_reached_within_the_jerk_limit(self, a_min):
    out = run(a_min)
    self.assertAlmostEqual(out[-1], a_min)
    j = np.interp(V_EGO, J_CRUISE_BP, J_CRUISE_VALS)
    self.assertGreaterEqual(np.diff(out, prepend=0.).min(), -j * DT_MDL - 1e-9)

  def test_floor_rises_within_the_jerk_limit(self):
    out = run(A_CRUISE_MIN, steps=40, a0=-1.0)
    j = np.interp(V_EGO, J_CRUISE_BP, J_CRUISE_VALS)
    self.assertLessEqual(np.diff(out, prepend=-1.0).max(), j * DT_MDL + 1e-9)
    self.assertAlmostEqual(out[-1], A_CRUISE_MIN)


class TestSccVisionFloor(OpenpilotTestCase):
  @parameterized.expand([(-1.0, -1.0), (-0.7, -0.7), (-0.3, A_CRUISE_MIN), (0.5, A_CRUISE_MIN), (-5.0, A_SCC_VISION_MIN)])
  def test_vision_sets_the_floor(self, a_target, expected):
    self.assertAlmostEqual(floor(make_planner(a_target=a_target)), expected)

  @parameterized.expand([(LongitudinalPlanSource.cruise,), (LongitudinalPlanSource.sccMap,), (LongitudinalPlanSource.speedLimitAssist,)])
  def test_a_lower_target_of_another_source_keeps_visions_floor(self, source):
    self.assertAlmostEqual(floor(make_planner(source, a_target=-1.0)), -1.0)

  @parameterized.expand([(33.0, A_CRUISE_MIN), (32.2, -0.8), (40.0, A_CRUISE_MIN)])
  def test_no_firmer_than_visions_own_speed_target_asks(self, v_target, expected):
    self.assertAlmostEqual(floor(make_planner(a_target=-1.0, v_target=v_target)), expected)

  def test_the_cars_own_cruise_keeps_a_cruise_min(self):
    self.assertEqual(LongitudinalPlannerSP.get_cruise_accel_min(make_planner(openpilot_longitudinal=False), V_EGO), math.inf)

  def test_under_the_minimum_speed_keeps_a_cruise_min(self):
    self.assertEqual(LongitudinalPlannerSP.get_cruise_accel_min(make_planner(v_target=1.), MIN_V), math.inf)
    self.assertAlmostEqual(LongitudinalPlannerSP.get_cruise_accel_min(make_planner(v_target=1.), MIN_V + 0.1), -1.0)

  def test_inactive_vision_keeps_a_cruise_min(self):
    self.assertEqual(LongitudinalPlannerSP.get_cruise_accel_min(make_planner(active=False), V_EGO), math.inf)

  @parameterized.expand([(math.nan, 22.), (math.inf, 22.), (-math.inf, 22.), (-1., math.nan), (-1., math.inf), (-1., -math.inf)])
  def test_not_a_number_keeps_a_cruise_min(self, a_target, v_target):
    self.assertEqual(floor(make_planner(a_target=a_target, v_target=v_target)), A_CRUISE_MIN)

  # through LongitudinalPlanner.update itself
  def test_the_planner_brakes_to_visions_own_ask(self):
    maneuver = BendManeuver(a_target=-1.0)
    maneuver.evaluate()
    self.assertAlmostEqual(maneuver.a_ego.min(), -1.0, places=2)

  def test_the_planner_keeps_the_floor_when_vision_asks_less(self):
    maneuver = BendManeuver(a_target=-0.3)
    maneuver.evaluate()
    self.assertAlmostEqual(maneuver.a_ego.min(), A_CRUISE_MIN, places=2)

  def test_the_planner_keeps_the_floor_when_vision_is_not_active(self):
    maneuver = BendManeuver(a_target=-1.0, source_active=False)
    maneuver.evaluate()
    self.assertAlmostEqual(maneuver.a_ego.min(), A_CRUISE_MIN, places=2)

  def test_lowering_the_set_speed_in_the_bend_does_not_brake_less(self):
    # 22 m/s for the bend from 2 s; the set speed goes under that at 4 s and becomes the target picked
    maneuver = BendManeuver(a_target=-1.0)
    maneuver.v_cruise = np.where(maneuver.t < 4., V_EGO, 20.)
    maneuver.evaluate()
    after = maneuver.a_ego[(maneuver.t > 4.2) & (maneuver.t < 7.5)]
    self.assertAlmostEqual(after.max(), -1.0, places=2)

  def test_a_lower_set_speed_alone_keeps_the_floor(self):
    maneuver = Maneuver("set speed", duration=8., initial_speed=V_EGO, lead_relevancy=False,
                        breakpoints=[0., 2., 2.05, 8.], cruise_values=[V_EGO, V_EGO, 22., 22.])
    maneuver.evaluate()
    self.assertAlmostEqual(maneuver.a_ego.min(), A_CRUISE_MIN, places=2)


class TestForceDecel(OpenpilotTestCase):
  """openpilot #39574: an unresponsive driver's stop is not held to the gentle cruise floor."""
  def test_stops_from_highway_speed_in_under_400_m(self):
    maneuver = Maneuver("force decel", duration=40., initial_speed=29., cruise_values=[29., 29.], lead_relevancy=False, force_decel=True)
    valid, _ = maneuver.evaluate()
    self.assertTrue(valid)
    self.assertLess(maneuver.v_ego[-1], 0.1)
    self.assertLess(maneuver.x_ego[-1], 400.)   # about 850 m at -0.5
    self.assertGreaterEqual(maneuver.a_ego.min(), -1.2 - 1e-6)
