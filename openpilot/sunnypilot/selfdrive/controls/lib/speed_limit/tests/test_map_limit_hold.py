"""Truck: with the map first, the map's speed limit is carried into a stretch where the map gives none
(SpeedLimitResolver._hold_map_limit)."""
import time
import unittest
from types import SimpleNamespace

from openpilot.cereal import custom
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit import speed_limit_resolver
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.common import Policy
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.speed_limit_resolver import SpeedLimitResolver, MAP_LIMIT_HOLD_DISTANCE, \
                                                                                         MAP_LIMIT_HOLD_MIN_STOOD, MAP_LIMIT_HOLD_CAMERA_OLD

SpeedLimitSource = custom.LongitudinalPlanSP.SpeedLimit.Source
MPH = CV.MPH_TO_MS
V_EGO = 30.  # m/s
SETTLED = 400.  # m: longer than the map's limit must have stood and than the camera's must have been overridden
MAP, CAR, NONE = SpeedLimitSource.map, SpeedLimitSource.car, SpeedLimitSource.none


class Messages(dict):
  """The messages the resolver reads, with the map's and the camera's limit settable in mph (0 = none), and the model
  frame time the planner's SubMaster carries."""
  def __init__(self, map_mph: float, camera_mph: float, frame_times: bool = True):
    gps = SimpleNamespace(unixTimestampMillis=time.monotonic() * 1e3)
    super().__init__(carStateSP=SimpleNamespace(speedLimit=0.), gpsLocation=gps, gpsLocationExternal=gps,
                     liveMapDataSP=SimpleNamespace(speedLimit=0., speedLimitValid=False, speedLimitAhead=0., speedLimitAheadValid=False,
                                                   speedLimitAheadDistance=0.))
    if frame_times:
      self.logMonoTime = {'modelV2': 0}
    self.map(map_mph)
    self.camera(camera_mph)

  def map(self, mph: float) -> None:
    self['liveMapDataSP'].speedLimit, self['liveMapDataSP'].speedLimitValid = mph * MPH, mph > 0

  def map_ahead(self, mph: float, meters: float) -> None:
    m = self['liveMapDataSP']
    m.speedLimitAhead, m.speedLimitAheadValid, m.speedLimitAheadDistance = mph * MPH, mph > 0, meters

  def camera(self, mph: float) -> None:
    self['carStateSP'].speedLimit = mph * MPH

  def tick(self, dt: float) -> None:
    if hasattr(self, 'logMonoTime'):
      self.logMonoTime['modelV2'] += int(dt * 1e9)


def make_resolver(policy: Policy = Policy.map_data_priority) -> SpeedLimitResolver:
  resolver = SpeedLimitResolver()
  resolver.update_params = lambda: None  # the settings stay as set here
  resolver.policy = policy
  return resolver


def drive(resolver: SpeedLimitResolver, sm: Messages, meters: float, v_ego: float = V_EGO, dt: float = DT_MDL) -> list[tuple[float, object]]:
  """Updates the resolver over this distance, one update per dt; returns (limit in mph, source) of every update."""
  out = []
  for _ in range(round(meters / (v_ego * dt))):
    sm.tick(dt)
    resolver.update(v_ego, sm)
    out.append((round(resolver.speed_limit / MPH, 3), resolver.source))
  return out


def settled(map_mph: float = 65, camera_mph: float = 55, policy: Policy = Policy.map_data_priority, **kwargs) -> tuple[SpeedLimitResolver, Messages]:
  """A resolver that has driven long enough on these two limits for the map's to be carried and the camera's to be old."""
  resolver, sm = make_resolver(policy), Messages(map_mph, camera_mph, **kwargs)
  drive(resolver, sm, SETTLED)
  return resolver, sm


class TestMapLimitHold(unittest.TestCase):
  def test_a_gap_in_the_map_keeps_the_map_limit(self):
    resolver, sm = settled()
    sm.map(0)
    assert set(drive(resolver, sm, MAP_LIMIT_HOLD_DISTANCE - 20)) == {(65., MAP)}
    sm.map(65)
    assert set(drive(resolver, sm, 100)) == {(65., MAP)}

  def test_the_hold_ends_after_its_distance(self):
    resolver, sm = settled()
    sm.map(0)
    assert set(drive(resolver, sm, MAP_LIMIT_HOLD_DISTANCE - 5)) == {(65., MAP)}
    assert drive(resolver, sm, 10)[-1] == (55., CAR)
    assert set(drive(resolver, sm, 500)) == {(55., CAR)}

  def test_a_limit_the_camera_reads_in_the_gap_ends_the_hold(self):
    resolver, sm = settled()
    sm.map(0)
    assert set(drive(resolver, sm, 200)) == {(65., MAP)}
    sm.camera(45)
    assert drive(resolver, sm, 2)[0] == (45., CAR)
    sm.camera(55)  # and the hold does not come back
    assert set(drive(resolver, sm, 100)) == {(55., CAR)}

  def test_a_limit_the_camera_read_shortly_before_the_gap_is_used_at_once(self):
    # review 14, Codex 1: a sign confirmed just before the map goes away is the newest thing known
    for before_the_gap in (5., 60., MAP_LIMIT_HOLD_CAMERA_OLD - 10):
      with self.subTest(before_the_gap=before_the_gap):
        resolver, sm = settled(camera_mph=0)
        sm.camera(60)  # near enough to the map's that only its age decides
        assert set(drive(resolver, sm, before_the_gap)) == {(65., MAP)}
        sm.map(0)
        assert set(drive(resolver, sm, 500)) == {(60., CAR)}

  def test_a_camera_limit_the_map_was_preferred_over_for_long_enough_is_old(self):
    resolver, sm = settled(camera_mph=0)
    sm.camera(60)  # near enough to the map's that only its age decides
    drive(resolver, sm, MAP_LIMIT_HOLD_CAMERA_OLD + 10)
    sm.map(0)
    assert set(drive(resolver, sm, 500)) == {(65., MAP)}

  def test_an_old_camera_limit_far_below_the_maps_is_used_at_once(self):
    # an exit ramp: the camera has read the ramp's sign while the map still gives the road just left
    resolver, sm = settled(map_mph=65, camera_mph=25)
    sm.map(0)
    assert set(drive(resolver, sm, 300)) == {(25., CAR)}
    for camera_mph, source in ((50, CAR), (55, MAP), (70, MAP)):  # 10 mph below is still held; above is the lower limit held
      with self.subTest(camera_mph=camera_mph):
        resolver, sm = settled(map_mph=65, camera_mph=camera_mph)
        sm.map(0)
        assert set(drive(resolver, sm, 300)) == {(float(camera_mph if source == CAR else 65), source)}

  def test_a_hold_that_runs_out_with_the_camera_blank_makes_up_no_limit(self):
    # review 14 round 2, Codex 1: a limit handed over at the end of a hold is a limit change with no sign behind it,
    # and Speed Limit Assist acts on a change (it wrote 60.5 mph over a set speed the driver had lowered to 40).
    # So the last limit stays the map's, as it does without the hold when the camera has nothing (Codex 2, round 1).
    resolver, sm = settled()
    sm.map(0)
    assert set(drive(resolver, sm, 50)) == {(65., MAP)}
    sm.camera(0)
    changes = []
    for _ in range(round((MAP_LIMIT_HOLD_DISTANCE + 2000) / (V_EGO * DT_MDL))):
      sm.tick(DT_MDL)
      resolver.update(V_EGO, sm)
      state = (round(resolver.speed_limit / MPH, 3), resolver.source, round(resolver.speed_limit_final_last / MPH, 3))
      if not changes or changes[-1] != state:
        changes.append(state)
    final_last = changes[0][2]
    assert changes == [(65., MAP, final_last), (0., NONE, final_last)]

  def test_a_hold_that_runs_out_with_no_camera_limit_at_all_keeps_the_maps_as_the_last(self):
    resolver, sm = settled(camera_mph=0)
    sm.map(0)
    out = drive(resolver, sm, MAP_LIMIT_HOLD_DISTANCE + 500)
    assert {o for o in out if o[0] > 0} == {(65., MAP)} and out[-1] == (0., NONE)
    assert round(resolver.speed_limit_last / MPH, 3) == 65.

  def test_a_camera_limit_read_while_the_map_gave_none_is_not_old(self):
    # the map was not preferred over it for those meters: they do not count
    resolver, sm = settled(camera_mph=0)
    sm.map(0)
    drive(resolver, sm, MAP_LIMIT_HOLD_DISTANCE + 50)  # the hold runs out
    sm.camera(60)
    assert set(drive(resolver, sm, 2 * MAP_LIMIT_HOLD_CAMERA_OLD)) == {(60., CAR)}
    sm.map(65)
    assert set(drive(resolver, sm, 50)) == {(65., MAP)}
    sm.map(0)
    assert set(drive(resolver, sm, 300)) == {(60., CAR)}

  def test_a_map_limit_that_only_just_appeared_is_not_carried(self):
    # review 14, Codex 1: the map gives another value for a moment, then nothing
    resolver, sm = settled(map_mph=40, camera_mph=40)
    sm.map(60)
    assert set(drive(resolver, sm, MAP_LIMIT_HOLD_MIN_STOOD - 10)) == {(60., MAP)}
    sm.map(0)
    assert set(drive(resolver, sm, 300)) == {(40., CAR)}

  def test_a_gap_that_was_not_carried_to_its_end_starts_the_counts_again(self):
    # review 14 round 2, Codex 3: 20 m of the map after 3 km on the camera is not a limit that has stood
    resolver, sm = settled()
    sm.map(0)
    out = drive(resolver, sm, 3200)
    assert out[0] == (65., MAP) and out[-1] == (55., CAR)
    sm.map(65)
    assert set(drive(resolver, sm, 20)) == {(65., MAP)}
    sm.map(0)
    assert set(drive(resolver, sm, 450)) == {(55., CAR)}
    sm.map(65)  # and once it has stood, with the camera's limit old again, it is carried as before
    drive(resolver, sm, SETTLED)
    sm.map(0)
    assert set(drive(resolver, sm, 300)) == {(65., MAP)}

  def test_a_frame_time_that_goes_back_adds_no_distance_twice(self):
    # review 14 round 2, Codex: one frame with an earlier time, and the next one on time again
    resolver, sm = settled()
    sm.map(0)
    drive(resolver, sm, MAP_LIMIT_HOLD_DISTANCE - 10)
    for dt in (-0.5, 0.5 + DT_MDL):
      sm.tick(dt)
      resolver.update(V_EGO, sm)
    assert (round(resolver.speed_limit / MPH, 3), resolver.source) == (65., MAP)
    assert drive(resolver, sm, 20)[-1] == (55., CAR)

  def test_a_map_limit_that_comes_back_the_same_has_stood_all_along(self):
    resolver, sm = settled(map_mph=40, camera_mph=35)
    for _ in range(3):  # gaps one after another, with the map back for a moment in between
      sm.map(0)
      assert set(drive(resolver, sm, MAP_LIMIT_HOLD_DISTANCE - 50)) == {(40., MAP)}
      sm.map(40)
      assert set(drive(resolver, sm, 10)) == {(40., MAP)}

  def test_the_camera_going_blank_does_not_end_the_hold(self):
    resolver, sm = settled()
    sm.map(0)
    sm.camera(0)
    assert set(drive(resolver, sm, 300)) == {(65., MAP)}

  def test_the_camera_showing_a_limit_again_ends_the_hold(self):
    resolver, sm = settled()
    sm.map(0)
    sm.camera(0)
    drive(resolver, sm, 300)
    sm.camera(55)  # blank to a number is a sign read, whatever the number
    assert set(drive(resolver, sm, 300)) == {(55., CAR)}

  def test_with_no_camera_limit_the_map_limit_is_carried(self):
    resolver, sm = settled(camera_mph=0)
    sm.map(0)
    assert set(drive(resolver, sm, 300)) == {(65., MAP)}
    sm.camera(65)
    assert drive(resolver, sm, 2)[0] == (65., CAR)

  def test_nothing_is_held_before_the_map_has_given_a_limit(self):
    resolver, sm = make_resolver(), Messages(map_mph=0, camera_mph=55)
    assert set(drive(resolver, sm, 600)) == {(55., CAR)}

  def test_standing_still_does_not_use_up_the_hold(self):
    resolver, sm = settled(map_mph=40, camera_mph=35)
    sm.map(0)
    drive(resolver, sm, MAP_LIMIT_HOLD_DISTANCE - 50)
    for _ in range(2000):
      sm.tick(DT_MDL)
      resolver.update(0., sm)
    assert (round(resolver.speed_limit / MPH, 3), resolver.source) == (40., MAP)

  def test_model_frames_the_planner_missed_count_their_distance(self):
    # review 14, Codex 4: one update per two model frames
    resolver, sm = settled()
    sm.map(0)
    assert set(drive(resolver, sm, MAP_LIMIT_HOLD_DISTANCE - 10, dt=2 * DT_MDL)) == {(65., MAP)}
    assert drive(resolver, sm, 20, dt=2 * DT_MDL)[-1] == (55., CAR)

  def test_without_frame_times_an_update_is_one_model_frame(self):
    resolver, sm = settled(frame_times=False)
    sm.map(0)
    assert set(drive(resolver, sm, MAP_LIMIT_HOLD_DISTANCE - 5)) == {(65., MAP)}
    assert drive(resolver, sm, 10)[-1] == (55., CAR)

  def test_a_break_in_the_model_frames_forgets_the_hold(self):
    resolver, sm = settled()
    sm.map(0)
    assert set(drive(resolver, sm, 100)) == {(65., MAP)}
    sm.tick(2.)
    assert set(drive(resolver, sm, 300)) == {(55., CAR)}
    sm.map(65)  # and the map's limit has to stand again before it is carried
    drive(resolver, sm, MAP_LIMIT_HOLD_MIN_STOOD - 10)
    sm.map(0)
    assert set(drive(resolver, sm, 100)) == {(55., CAR)}

  def test_a_limit_ahead_that_the_map_applies_early_is_not_carried(self):
    # review 14, Codex: the map's solution can be the next limit, with a distance to it
    resolver, sm = settled()
    sm.map_ahead(25, 30.)
    resolver.update(V_EGO, sm)
    assert (round(resolver.speed_limit / MPH, 3), resolver.source, resolver.distance > 0) == (25., MAP, True)
    sm.map(0)
    sm.map_ahead(0, 0.)
    assert set(drive(resolver, sm, 300)) == {(55., CAR)}

  def test_a_map_that_keeps_its_limit_is_read_as_before(self):
    resolver, sm = make_resolver(), Messages(map_mph=65, camera_mph=55)
    assert set(drive(resolver, sm, 300)) == {(65., MAP)}
    sm.map(45)
    assert set(drive(resolver, sm, 300)) == {(45., MAP)}


class TestOtherPolicies(unittest.TestCase):
  """review 14, Codex 3 and Grok 2: only map first is changed. Every other policy gives what it gave without the hold,
  which a hold distance below zero switches off."""
  def outputs(self, policy: Policy, hold: bool) -> list[tuple[float, object]]:
    distance = speed_limit_resolver.MAP_LIMIT_HOLD_DISTANCE
    speed_limit_resolver.MAP_LIMIT_HOLD_DISTANCE = distance if hold else -1.
    try:
      resolver, sm = settled(policy=policy)
      out = []
      for map_mph, camera_mph in ((0, 55), (0, 0), (65, 0), (0, 0), (0, 45), (65, 45), (0, 45), (0, 0)):
        sm.map(map_mph)
        sm.camera(camera_mph)
        out += drive(resolver, sm, 150)
      return out
    finally:
      speed_limit_resolver.MAP_LIMIT_HOLD_DISTANCE = distance

  def test_the_switch_these_tests_use_works(self):
    with_hold, without = self.outputs(Policy.map_data_priority, True), self.outputs(Policy.map_data_priority, False)
    assert with_hold != without
    assert without[0] == (55., CAR) and with_hold[0] == (65., MAP)

  def test_other_policies_are_as_without_the_hold(self):
    for policy in (Policy.car_state_only, Policy.map_data_only, Policy.car_state_priority, Policy.combined):
      with self.subTest(policy=policy):
        assert self.outputs(policy, True) == self.outputs(policy, False)

  def test_camera_first_with_both_blank_has_no_limit(self):
    resolver, sm = settled(policy=Policy.car_state_priority)
    sm.map(0)
    sm.camera(0)
    assert set(drive(resolver, sm, 300)) == {(0., NONE)}

  def test_a_policy_change_forgets_the_hold(self):
    resolver, sm = settled()
    sm.map(0)
    assert set(drive(resolver, sm, 100)) == {(65., MAP)}
    resolver.policy = Policy.map_data_only
    assert set(drive(resolver, sm, 100)) == {(0., NONE)}
    resolver.policy = Policy.map_data_priority
    assert set(drive(resolver, sm, 100)) == {(55., CAR)}
