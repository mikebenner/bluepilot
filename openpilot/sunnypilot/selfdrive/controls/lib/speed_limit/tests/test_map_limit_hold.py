"""Truck: the map's speed limit is kept for a distance after the map stops giving one (MAP_LIMIT_HOLD_DISTANCE)."""
import time
import unittest
from types import SimpleNamespace

from openpilot.cereal import custom
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.common import Policy
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.speed_limit_resolver import SpeedLimitResolver, MAP_LIMIT_HOLD_DISTANCE

SpeedLimitSource = custom.LongitudinalPlanSP.SpeedLimit.Source
MPH = CV.MPH_TO_MS
V_EGO = 30.  # m/s


class Messages(dict):
  """The messages the resolver reads, with the map's and the camera's limit settable in mph (0 = none)."""
  def __init__(self, map_mph: float, camera_mph: float):
    gps = SimpleNamespace(unixTimestampMillis=time.monotonic() * 1e3)
    super().__init__(carStateSP=SimpleNamespace(speedLimit=0.), gpsLocation=gps, gpsLocationExternal=gps,
                     liveMapDataSP=SimpleNamespace(speedLimit=0., speedLimitValid=False, speedLimitAhead=0., speedLimitAheadValid=False,
                                                   speedLimitAheadDistance=0.))
    self.map(map_mph)
    self.camera(camera_mph)

  def map(self, mph: float) -> None:
    self['liveMapDataSP'].speedLimit, self['liveMapDataSP'].speedLimitValid = mph * MPH, mph > 0

  def camera(self, mph: float) -> None:
    self['carStateSP'].speedLimit = mph * MPH


def make_resolver(policy: Policy = Policy.map_data_priority) -> SpeedLimitResolver:
  resolver = SpeedLimitResolver()
  resolver.update_params = lambda: None  # the settings stay as set here
  resolver.policy = policy
  return resolver


def drive(resolver: SpeedLimitResolver, sm: Messages, meters: float, v_ego: float = V_EGO) -> list[tuple[float, object]]:
  """Updates the resolver over this distance; returns (limit in mph, source) of every update."""
  out = []
  for _ in range(round(meters / (v_ego * DT_MDL))):
    resolver.update(v_ego, sm)
    out.append((round(resolver.speed_limit / MPH, 3), resolver.source))
  return out


class TestMapLimitHold(unittest.TestCase):
  def test_a_gap_in_the_map_keeps_the_map_limit(self):
    resolver, sm = make_resolver(), Messages(map_mph=65, camera_mph=55)
    resolver.update(V_EGO, sm)
    sm.map(0)
    assert set(drive(resolver, sm, 800)) == {(65., SpeedLimitSource.map)}
    sm.map(65)
    assert set(drive(resolver, sm, 100)) == {(65., SpeedLimitSource.map)}

  def test_the_hold_ends_after_its_distance(self):
    resolver, sm = make_resolver(), Messages(map_mph=65, camera_mph=55)
    resolver.update(V_EGO, sm)
    sm.map(0)
    assert set(drive(resolver, sm, MAP_LIMIT_HOLD_DISTANCE - 5)) == {(65., SpeedLimitSource.map)}
    assert drive(resolver, sm, 10)[-1] == (55., SpeedLimitSource.car)
    assert set(drive(resolver, sm, 500)) == {(55., SpeedLimitSource.car)}

  def test_a_limit_the_camera_reads_in_the_gap_ends_the_hold(self):
    resolver, sm = make_resolver(), Messages(map_mph=65, camera_mph=55)
    resolver.update(V_EGO, sm)
    sm.map(0)
    drive(resolver, sm, 200)
    sm.camera(45)
    assert drive(resolver, sm, 2)[0] == (45., SpeedLimitSource.car)
    sm.camera(55)  # and the hold does not come back
    assert set(drive(resolver, sm, 100)) == {(55., SpeedLimitSource.car)}

  def test_the_camera_going_blank_does_not_end_the_hold(self):
    resolver, sm = make_resolver(), Messages(map_mph=65, camera_mph=55)
    resolver.update(V_EGO, sm)
    sm.map(0)
    sm.camera(0)
    assert set(drive(resolver, sm, 300)) == {(65., SpeedLimitSource.map)}
    sm.camera(55)  # the limit it had before, not a new one
    assert set(drive(resolver, sm, 300)) == {(65., SpeedLimitSource.map)}

  def test_a_first_camera_limit_in_the_gap_ends_the_hold(self):
    resolver, sm = make_resolver(), Messages(map_mph=65, camera_mph=0)
    resolver.update(V_EGO, sm)
    sm.map(0)
    assert set(drive(resolver, sm, 300)) == {(65., SpeedLimitSource.map)}
    sm.camera(65)
    assert drive(resolver, sm, 2)[0] == (65., SpeedLimitSource.car)

  def test_the_camera_limit_when_the_map_went_away_is_the_one_compared(self):
    resolver, sm = make_resolver(), Messages(map_mph=65, camera_mph=55)
    resolver.update(V_EGO, sm)
    sm.camera(45)  # read while the map still had its limit
    drive(resolver, sm, 50)
    sm.map(0)
    assert set(drive(resolver, sm, 300)) == {(65., SpeedLimitSource.map)}

  def test_nothing_is_held_before_the_map_has_given_a_limit(self):
    resolver, sm = make_resolver(), Messages(map_mph=0, camera_mph=55)
    assert set(drive(resolver, sm, 100)) == {(55., SpeedLimitSource.car)}

  def test_standing_still_does_not_use_up_the_hold(self):
    resolver, sm = make_resolver(), Messages(map_mph=40, camera_mph=35)
    resolver.update(V_EGO, sm)
    sm.map(0)
    drive(resolver, sm, MAP_LIMIT_HOLD_DISTANCE - 50)
    for _ in range(2000):
      resolver.update(0., sm)
    assert (round(resolver.speed_limit / MPH, 3), resolver.source) == (40., SpeedLimitSource.map)

  def test_each_gap_gets_the_whole_distance(self):
    resolver, sm = make_resolver(), Messages(map_mph=40, camera_mph=35)
    resolver.update(V_EGO, sm)
    for _ in range(3):
      sm.map(0)
      assert set(drive(resolver, sm, MAP_LIMIT_HOLD_DISTANCE - 50)) == {(40., SpeedLimitSource.map)}
      sm.map(40)
      drive(resolver, sm, 10)

  def test_map_only_has_no_limit_after_the_hold(self):
    resolver, sm = make_resolver(Policy.map_data_only), Messages(map_mph=65, camera_mph=55)
    resolver.update(V_EGO, sm)
    sm.map(0)
    assert set(drive(resolver, sm, MAP_LIMIT_HOLD_DISTANCE - 5)) == {(65., SpeedLimitSource.map)}
    assert drive(resolver, sm, 10)[-1] == (0., SpeedLimitSource.none)

  def test_camera_first_is_not_changed_by_the_hold(self):
    resolver, sm = make_resolver(Policy.car_state_priority), Messages(map_mph=65, camera_mph=55)
    resolver.update(V_EGO, sm)
    sm.map(0)
    assert set(drive(resolver, sm, 300)) == {(55., SpeedLimitSource.car)}

  def test_a_map_that_keeps_its_limit_is_read_as_before(self):
    resolver, sm = make_resolver(), Messages(map_mph=65, camera_mph=55)
    assert set(drive(resolver, sm, 300)) == {(65., SpeedLimitSource.map)}
    sm.map(45)
    assert set(drive(resolver, sm, 300)) == {(45., SpeedLimitSource.map)}
