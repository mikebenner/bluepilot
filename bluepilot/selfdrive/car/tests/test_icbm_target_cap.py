"""ICBM's target cap: an unset or zero target holds the cluster set speed instead of pressing toward it."""
import unittest

from opendbc.car.structs import car
from openpilot.cereal import custom
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_CTRL
from openpilot.sunnypilot.selfdrive.car.intelligent_cruise_button_management.controller import IntelligentCruiseButtonManagement, ENGAGE_GUARD_TIME


def icbm_target(target_kph: float, cluster: float, is_metric: bool, frames: int = 1) -> int:
  """ICBM's target in display units for a planner target in kph and a cluster set speed in display units, after
  `frames` passes with the same inputs."""
  unit = CV.KPH_TO_MS if is_metric else CV.MPH_TO_MS
  icbm = IntelligentCruiseButtonManagement(car.CarParams(), custom.CarParamsSP(pcmCruiseSpeed=False))
  CS = car.CarState(cruiseState={"available": True, "enabled": True, "speedCluster": cluster * unit})
  for _ in range(frames):
    icbm.run(CS, car.CarControl(enabled=True), custom.LongitudinalPlanSP(vTarget=target_kph * CV.KPH_TO_MS), is_metric)
  return icbm.v_target


# expedition-sp: this branch also carries the truck's engage guard (controller.py): for ENGAGE_GUARD_TIME after the
# PCM engages, the target is capped near the engagement speed. A valid target passes through once that has run out.
PAST_ENGAGE_GUARD = round((ENGAGE_GUARD_TIME + 0.5) / DT_CTRL)


class TestIcbmTargetCap(unittest.TestCase):
  def test_unset_target_holds_cluster(self):
    # the 255 kph unset value and the 145 kph maximum, imperial and metric
    for target_kph in (255., 145.):
      self.assertEqual(icbm_target(target_kph, 35, is_metric=False), 35)
      self.assertEqual(icbm_target(target_kph, 60, is_metric=True), 60)

  def test_zero_target_holds_cluster(self):
    self.assertEqual(icbm_target(0., 35, is_metric=False), 35)
    self.assertEqual(icbm_target(0., 60, is_metric=True), 60)

  def test_valid_target_passes_through(self):
    self.assertEqual(icbm_target(50 * CV.MPH_TO_KPH, 35, is_metric=False, frames=PAST_ENGAGE_GUARD), 50)
    self.assertEqual(icbm_target(89 * CV.MPH_TO_KPH, 35, is_metric=False, frames=PAST_ENGAGE_GUARD), 89)
    self.assertEqual(icbm_target(80., 60, is_metric=True, frames=PAST_ENGAGE_GUARD), 80)
    self.assertEqual(icbm_target(144., 60, is_metric=True, frames=PAST_ENGAGE_GUARD), 144)

  def test_engage_guard_holds_a_valid_target_at_first(self):
    # expedition-sp: on the first frame of an engagement the target stays at the cluster set speed
    self.assertEqual(icbm_target(50 * CV.MPH_TO_KPH, 35, is_metric=False), 35)

  def test_no_cluster_speed_holds_at_zero(self):
    # expedition-sp: 7.1 alone leaves an unset target as it is when the truck shows no set speed (158 mph here).
    # The truck's own rule comes first on this branch: an unset target is never chased, so it holds the cluster's 0.
    self.assertEqual(icbm_target(255., 0, is_metric=False), 0)


if __name__ == "__main__":
  unittest.main()
