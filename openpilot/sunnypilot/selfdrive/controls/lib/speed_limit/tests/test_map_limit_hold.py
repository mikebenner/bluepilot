"""Truck: with the map first, the map's speed limit is carried into a stretch where the map gives none
(SpeedLimitResolver._hold_map_limit)."""
import time
import unittest
from types import SimpleNamespace
from typing import cast
from unittest import mock

import openpilot.cereal.messaging as messaging
from openpilot.cereal import custom
from opendbc.car.car_helpers import interfaces
from opendbc.car.ford.values import CAR as FORD
from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.selfdrive.car import interfaces as sunnypilot_interfaces
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.common import Mode, Policy
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.speed_limit_assist import SpeedLimitAssist, ACTIVE_STATES
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.speed_limit_resolver import SpeedLimitResolver, MAP_LIMIT_HOLD_MIN_STOOD, \
                                                                                         MAP_LIMIT_HOLD_CAMERA_OLD
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP

SpeedLimitSource = custom.LongitudinalPlanSP.SpeedLimit.Source
MPH = CV.MPH_TO_MS
V_EGO = 30.  # m/s
SETTLED = 400.  # m: longer than the map's limit must have stood and than the camera's must have been overridden
MAP, CAR, NONE = SpeedLimitSource.map, SpeedLimitSource.car, SpeedLimitSource.none
AssistState = custom.LongitudinalPlanSP.SpeedLimit.AssistState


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


def update(resolver: SpeedLimitResolver, sm: Messages, v_ego: float = V_EGO, dt: float = DT_MDL) -> None:
  """One update of the resolver, on a model frame dt after the last one."""
  sm.tick(dt)
  resolver.update(v_ego, cast(messaging.SubMaster, sm))


def drive(resolver: SpeedLimitResolver, sm: Messages, meters: float, v_ego: float = V_EGO, dt: float = DT_MDL) -> list[tuple[float, object]]:
  """Updates the resolver over this distance, one update per dt; returns (limit in mph, source) of every update."""
  out = []
  for _ in range(round(meters / (v_ego * dt))):
    update(resolver, sm, v_ego, dt)
    out.append((round(resolver.speed_limit / MPH, 3), resolver.source))
  return out


def settled(map_mph: float = 65, camera_mph: float = 55, policy: Policy = Policy.map_data_priority, **kwargs) -> tuple[SpeedLimitResolver, Messages]:
  """A resolver that has driven long enough on these two limits for the map's to be carried and the camera's to be old."""
  resolver, sm = make_resolver(policy), Messages(map_mph, camera_mph, **kwargs)
  drive(resolver, sm, SETTLED)
  return resolver, sm


LONG_GAP = 5000.  # m: far past any distance the hold once had
ONE_FRAME = V_EGO * DT_MDL  # m: one update
KPH_40 = 40 * CV.KPH_TO_MS / MPH  # 40 km/h in mph: 24.855, 0.065 m/s under 25 mph


class TestMapLimitHold(unittest.TestCase):
  def test_a_gap_in_the_map_keeps_the_map_limit(self):
    resolver, sm = settled()
    sm.map(0)
    assert set(drive(resolver, sm, 480)) == {(65., MAP)}
    sm.map(65)
    assert set(drive(resolver, sm, 100)) == {(65., MAP)}

  def test_nothing_but_a_reading_ends_the_hold(self):
    # review 14 rounds 2 and 3: a hold that ended after a distance changed the limit with no sign and no map data
    # behind it (65 -> 55 with the camera's old limit still showing, 65 -> none with the camera blank)
    for camera_mph in (55, 0):
      with self.subTest(camera_mph=camera_mph):
        resolver, sm = settled()
        sm.map(0)
        assert set(drive(resolver, sm, 50)) == {(65., MAP)}
        sm.camera(camera_mph)
        assert set(drive(resolver, sm, LONG_GAP)) == {(65., MAP)}
        assert round(resolver.speed_limit_last / MPH, 3) == 65.
        sm.map(65)
        assert set(drive(resolver, sm, 100)) == {(65., MAP)}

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

  def test_a_limit_the_camera_reads_on_the_update_the_gap_begins_is_used_at_once(self):
    for camera_mph in (60, 65):  # a new sign, even one that says what the map said
      with self.subTest(camera_mph=camera_mph):
        resolver, sm = settled()
        sm.map(0)
        sm.camera(camera_mph)
        assert set(drive(resolver, sm, 500)) == {(float(camera_mph), CAR)}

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

  def test_a_camera_limit_read_while_the_map_gave_none_is_not_old(self):
    # the map was not preferred over it for those meters: they do not count
    resolver, sm = settled(camera_mph=0)
    sm.map(0)
    assert set(drive(resolver, sm, 100)) == {(65., MAP)}
    sm.camera(60)
    assert set(drive(resolver, sm, 2 * MAP_LIMIT_HOLD_CAMERA_OLD)) == {(60., CAR)}
    sm.map(65)
    assert set(drive(resolver, sm, MAP_LIMIT_HOLD_MIN_STOOD + 50)) == {(65., MAP)}  # stood long enough, preferred too briefly
    sm.map(0)
    assert set(drive(resolver, sm, 300)) == {(60., CAR)}

  def test_a_map_limit_that_only_just_appeared_is_not_carried(self):
    # review 14, Codex 1: the map gives another value for a moment, then nothing
    resolver, sm = settled(map_mph=40, camera_mph=40)
    sm.map(45)  # near enough to the camera's old limit that only the distance it has stood decides
    assert set(drive(resolver, sm, MAP_LIMIT_HOLD_MIN_STOOD - 10)) == {(45., MAP)}
    sm.map(0)
    assert set(drive(resolver, sm, 300)) == {(40., CAR)}
    sm.map(45)  # the same limit once it has stood
    drive(resolver, sm, SETTLED)
    sm.map(0)
    assert set(drive(resolver, sm, 300)) == {(45., MAP)}

  def test_a_gap_the_camera_ended_starts_the_counts_again(self):
    # review 14 round 2, Codex 3: 20 m of the map after 3 km on the camera is not a limit that has stood
    resolver, sm = settled()
    sm.map(0)
    assert set(drive(resolver, sm, 100)) == {(65., MAP)}
    sm.camera(60)
    assert set(drive(resolver, sm, 3000)) == {(60., CAR)}
    sm.map(65)
    assert set(drive(resolver, sm, 20)) == {(65., MAP)}
    sm.map(0)
    assert set(drive(resolver, sm, 450)) == {(60., CAR)}
    sm.map(65)  # and once it has stood, with the camera's limit old again, it is carried as before
    drive(resolver, sm, SETTLED)
    sm.map(0)
    assert set(drive(resolver, sm, 300)) == {(65., MAP)}

  def test_a_gap_that_was_not_carried_starts_the_counts_again(self):
    resolver, sm = settled(map_mph=65, camera_mph=25)  # the exit ramp: not carried
    sm.map(0)
    assert set(drive(resolver, sm, 300)) == {(25., CAR)}
    sm.camera(0)  # with no camera limit only the distance the map's limit has stood decides
    assert set(drive(resolver, sm, 300)) == {(0., NONE)}
    sm.map(65)
    assert set(drive(resolver, sm, 20)) == {(65., MAP)}
    sm.map(0)
    assert set(drive(resolver, sm, 300)) == {(0., NONE)}

  def test_a_camera_limit_used_in_a_gap_is_counted_from_zero_after_it(self):
    # the map was preferred over it for 150 m before the gap and 150 m after: not 200 m in one piece
    resolver, sm = settled(camera_mph=0)
    sm.camera(60)
    assert set(drive(resolver, sm, MAP_LIMIT_HOLD_CAMERA_OLD - 50)) == {(65., MAP)}
    sm.map(0)
    assert set(drive(resolver, sm, 300)) == {(60., CAR)}
    sm.map(65)
    assert set(drive(resolver, sm, MAP_LIMIT_HOLD_CAMERA_OLD - 50)) == {(65., MAP)}
    sm.map(0)
    assert set(drive(resolver, sm, 300)) == {(60., CAR)}

  def test_the_number_carried_is_the_maps_last_one_exactly(self):
    # review 14 round 4, Codex 2: 25 mph, then 40 km/h (24.855 mph) from the map and the camera alike. Carrying the
    # 25 was a limit change at the gap's first update with no reading behind it
    resolver, sm = settled(map_mph=25, camera_mph=25)
    sm.map(KPH_40)
    sm.camera(KPH_40)
    before = set(drive(resolver, sm, SETTLED))
    assert before == {(round(KPH_40, 3), MAP)}
    sm.map(0)
    assert set(drive(resolver, sm, 300)) == before

  def test_a_map_number_a_hair_off_the_last_is_another_limit(self):
    # one rule for both sources: 40 km/h after 25 mph has stood only as long as it has been given
    resolver, sm = settled(map_mph=25, camera_mph=25)
    sm.map(KPH_40)
    assert set(drive(resolver, sm, MAP_LIMIT_HOLD_MIN_STOOD - 10)) == {(round(KPH_40, 3), MAP)}
    sm.map(0)
    assert set(drive(resolver, sm, 300)) == {(25., CAR)}

  def test_any_other_number_from_the_camera_is_a_reading(self):
    # review 14 round 4, Codex 2: 40 km/h read in the gap after an old 25 mph is 0.065 m/s away and a sign all the same
    resolver, sm = settled(map_mph=35, camera_mph=25)
    sm.map(0)
    assert set(drive(resolver, sm, 100)) == {(35., MAP)}
    sm.camera(KPH_40)
    assert set(drive(resolver, sm, 300)) == {(round(KPH_40, 3), CAR)}

  def test_the_way_to_a_number_first_seen_does_not_count_for_it(self):
    # review 14 round 4, Codex 3: 0.9 s without an update (18 m at 20 m/s), and on the next one a new number. Those
    # 18 m were driven with the old one
    resolver, sm = settled(map_mph=60, camera_mph=55)
    sm.map(65)
    update(resolver, sm, v_ego=20., dt=0.9)
    drive(resolver, sm, MAP_LIMIT_HOLD_MIN_STOOD - 15, v_ego=20.)
    sm.map(0)
    assert set(drive(resolver, sm, 300)) == {(55., CAR)}

    resolver, sm = settled(camera_mph=0)
    sm.camera(60)
    update(resolver, sm, v_ego=20., dt=0.9)
    drive(resolver, sm, MAP_LIMIT_HOLD_CAMERA_OLD - 15, v_ego=20.)
    sm.map(0)
    assert set(drive(resolver, sm, 300)) == {(60., CAR)}

  def test_a_frame_time_that_goes_back_adds_no_distance_twice(self):
    # review 14 round 2, Codex: one frame with an earlier time, and the next one on time again
    resolver, sm = settled(map_mph=40, camera_mph=40)
    sm.map(45)
    drive(resolver, sm, MAP_LIMIT_HOLD_MIN_STOOD - 10)
    for dt in (-0.5, 0.5 + DT_MDL):  # 1.5 m driven; counted from the earlier time it would be 16.5 m, and the limit carried
      update(resolver, sm, dt=dt)
    sm.map(0)
    assert set(drive(resolver, sm, 300)) == {(40., CAR)}

  def test_a_map_limit_that_comes_back_the_same_has_stood_all_along(self):
    resolver, sm = settled(map_mph=40, camera_mph=35)
    for _ in range(3):  # gaps one after another, with the map back for a moment in between
      sm.map(0)
      assert set(drive(resolver, sm, 450)) == {(40., MAP)}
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

  def test_standing_still_counts_no_distance(self):
    resolver, sm = settled(map_mph=40, camera_mph=40)
    sm.map(45)
    for _ in range(2000):  # 100 s with the map's new limit, none of it driven
      update(resolver, sm, v_ego=0.)
    sm.map(0)
    assert set(drive(resolver, sm, 300)) == {(40., CAR)}

  def test_model_frames_the_planner_missed_count_their_distance(self):
    # review 14, Codex 4: one update per two model frames
    resolver, sm = settled(camera_mph=0)
    sm.camera(60)
    drive(resolver, sm, MAP_LIMIT_HOLD_CAMERA_OLD + 10, dt=2 * DT_MDL)  # 70 updates: 105 m at one frame each
    sm.map(0)
    assert set(drive(resolver, sm, 300)) == {(65., MAP)}

  def test_without_frame_times_an_update_is_one_model_frame(self):
    for updates, limit in ((MAP_LIMIT_HOLD_CAMERA_OLD - 10) / (V_EGO * DT_MDL), (60., CAR)), ((MAP_LIMIT_HOLD_CAMERA_OLD + 10) / (V_EGO * DT_MDL), (65., MAP)):
      with self.subTest(updates=updates):
        resolver, sm = settled(camera_mph=0, frame_times=False)
        sm.camera(60)
        for _ in range(round(updates)):
          update(resolver, sm)
        sm.map(0)
        assert set(drive(resolver, sm, 300)) == {limit}

  def test_a_break_in_the_model_frames_starts_the_counts_again(self):
    resolver, sm = settled()
    sm.tick(2.)
    assert set(drive(resolver, sm, MAP_LIMIT_HOLD_MIN_STOOD - 10)) == {(65., MAP)}
    sm.map(0)
    assert set(drive(resolver, sm, 300)) == {(55., CAR)}

  def test_a_break_in_the_model_frames_ends_no_hold(self):
    # a break is no reading either: ending the hold on one would be a limit change with nothing behind it
    resolver, sm = settled()
    sm.map(0)
    assert set(drive(resolver, sm, 100)) == {(65., MAP)}
    sm.tick(2.)
    assert set(drive(resolver, sm, 300)) == {(65., MAP)}

  def test_a_limit_ahead_that_the_map_applies_early_is_not_carried(self):
    # review 14, Codex: the map's solution can be the next limit, with a distance to it
    resolver, sm = settled()
    sm.map_ahead(25, 30.)
    assert set(drive(resolver, sm, MAP_LIMIT_HOLD_MIN_STOOD + 50)) == {(25., MAP)}  # long enough to count as having stood
    assert resolver.distance > 0
    sm.map(0)
    sm.map_ahead(0, 0.)
    assert set(drive(resolver, sm, 300)) == {(55., CAR)}

  def test_a_map_that_keeps_its_limit_is_read_as_before(self):
    resolver, sm = make_resolver(), Messages(map_mph=65, camera_mph=55)
    assert set(drive(resolver, sm, 300)) == {(65., MAP)}
    sm.map(45)
    assert set(drive(resolver, sm, 300)) == {(45., MAP)}


def without_the_hold():
  return mock.patch.object(SpeedLimitResolver, '_hold_map_limit', lambda self, sm: None)


class TestOtherPolicies(unittest.TestCase):
  """review 14, Codex 3 and Grok 2: only map first is changed. Every other policy gives what it gave without the hold."""
  def outputs(self, policy: Policy, hold: bool) -> list[tuple[float, object]]:
    with mock.patch.object(SpeedLimitResolver, '_hold_map_limit', SpeedLimitResolver._hold_map_limit) if hold else without_the_hold():
      resolver, sm = settled(policy=policy)
      out = []
      for map_mph, camera_mph in ((0, 55), (0, 0), (65, 0), (0, 0), (0, 45), (65, 45), (0, 45), (0, 0)):
        sm.map(map_mph)
        sm.camera(camera_mph)
        out += drive(resolver, sm, 150)
      return out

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


class TestTheDriversSetSpeedInAGap(OpenpilotTestCase):
  """review 14 rounds 2 and 3, both reviewers: the resolver feeding the truck's Speed Limit Assist (a Ford with the
  car's own buttons pressed for it under openpilot longitudinal: a changed limit is confirmed with no press). A set
  speed the driver lowers while the map's limit is carried stays the driver's until a limit is read."""
  def setUp(self):
    params = Params()
    params.put_bool("IntelligentCruiseButtonManagement", True, block=True)
    params.put("SpeedLimitMode", int(Mode.assist), block=True)
    params.put_bool("IsMetric", False, block=True)
    car = FORD.FORD_EXPEDITION_MK4
    CP = interfaces[car].get_non_essential_params(car)
    CI = interfaces[car](CP, interfaces[car].get_non_essential_params_sp(CP, car))
    CI.CP.openpilotLongitudinalControl = True
    sunnypilot_interfaces.setup_interfaces(CI, params)
    self.sla = SpeedLimitAssist(CI.CP, CI.CP_SP)
    self.sla.enabled = True
    assert self.sla.auto_confirm

  def tearDown(self):
    Params().remove("IntelligentCruiseButtonManagement")

  def drive(self, resolver: SpeedLimitResolver, sm: Messages, meters: float, set_mph: float) -> set:
    """The planner's two calls, once per model frame; returns every state Speed Limit Assist was in."""
    states = set()
    for _ in range(round(meters / (V_EGO * DT_MDL))):
      update(resolver, sm)
      self.sla.update(True, False, V_EGO, 0., set_mph * MPH, resolver.speed_limit, resolver.speed_limit_final_last,
                      resolver.speed_limit_valid or resolver.speed_limit_last_valid, resolver.distance, EventsSP())
      self.sla.enabled = True  # the settings are read again now and then: speed limit assist stays on
      states.add(self.sla.state)
    return states

  def lowered_in_a_gap(self, camera_mph: float) -> tuple[SpeedLimitResolver, Messages]:
    resolver, sm = settled()
    self.drive(resolver, sm, 60, set_mph=65)
    assert self.sla.state in ACTIVE_STATES
    sm.map(0)
    sm.camera(camera_mph)
    assert self.drive(resolver, sm, 30, set_mph=65) <= set(ACTIVE_STATES)
    self.drive(resolver, sm, 30, set_mph=40)  # the driver lowers the set speed
    assert self.sla.state == AssistState.inactive
    return resolver, sm

  def test_a_lowered_set_speed_stays_through_the_gap(self):
    for camera_mph in (55, 0):
      with self.subTest(camera_mph=camera_mph):
        self.setUp()   # a fresh engage: a set speed back on the limit no longer makes it active again
        resolver, sm = self.lowered_in_a_gap(camera_mph)
        assert self.drive(resolver, sm, LONG_GAP, set_mph=40) == {AssistState.inactive}
        sm.map(65)  # the map back with the limit it had: nothing new
        assert self.drive(resolver, sm, 300, set_mph=40) == {AssistState.inactive}

  def test_a_source_setting_that_leaves_no_limit_keeps_the_lowered_set_speed(self):
    # review 14 round 4, both reviewers: the driver changes the source setting while the map's limit is carried, and
    # the new setting has no limit to give. The limit going away is not a limit to confirm
    for camera_mph, policy in ((0, Policy.map_data_only), (0, Policy.car_state_priority), (0, Policy.combined), (55, Policy.map_data_only)):
      with self.subTest(camera_mph=camera_mph, policy=policy):
        resolver, sm = self.lowered_in_a_gap(camera_mph)
        resolver.policy = policy
        assert self.drive(resolver, sm, 300, set_mph=40) == {AssistState.inactive}
        assert resolver.speed_limit == 0.

  def test_both_sources_going_blank_keeps_the_lowered_set_speed_without_the_hold_too(self):
    # the same rule where the hold has no part: on the base the kept limit was written back at such a blank
    with without_the_hold():
      resolver, sm = settled(map_mph=0)
      self.drive(resolver, sm, 60, set_mph=55)
      self.drive(resolver, sm, 30, set_mph=40)
      assert self.sla.state == AssistState.inactive
      sm.camera(0)
      assert self.drive(resolver, sm, 300, set_mph=40) == {AssistState.inactive}

  def test_the_camera_reading_the_carried_limit_and_losing_it_keeps_the_lowered_set_speed(self):
    # review 14 round 7, Codex (route 95's source sequence): the map's 65 is carried, the driver selects 40, the
    # camera newly shows 65 and goes blank a few seconds on. Neither is a new limit: the number in force never
    # changed, and then it went away
    for press_at_the_blank in (False, True):
      with self.subTest(press_at_the_blank=press_at_the_blank):
        resolver, sm = self.lowered_in_a_gap(55)
        sm.camera(65)
        assert self.drive(resolver, sm, 80, set_mph=40) == {AssistState.inactive}
        sm.camera(0)
        assert self.drive(resolver, sm, ONE_FRAME, set_mph=39 if press_at_the_blank else 40) == {AssistState.inactive}
        assert resolver.speed_limit == 0.
        assert self.drive(resolver, sm, 300, set_mph=39 if press_at_the_blank else 40) == {AssistState.inactive}

  def test_a_sign_with_the_limit_in_force_is_not_a_new_limit_in_a_gap_as_on_the_map(self):
    # review 14 round 7, Codex: the map's 35 in force, the driver up at 55, and the camera reads a 35. With the map
    # giving its limit that changes nothing, on the base as now; with the map's limit carried through a gap it is the
    # same. (Without the hold no limit is in force in the gap, and that sign is the first one read.)
    for in_a_gap in (False, True):
      with self.subTest(in_a_gap=in_a_gap):
        self.setUp()   # a fresh engage: a set speed back on the limit no longer makes it active again
        resolver, sm = settled(map_mph=35, camera_mph=0)
        self.drive(resolver, sm, 60, set_mph=35)
        assert self.sla.state in ACTIVE_STATES
        if in_a_gap:
          sm.map(0)
          self.drive(resolver, sm, 30, set_mph=35)
        self.drive(resolver, sm, 30, set_mph=55)
        assert self.sla.state == AssistState.inactive
        sm.camera(35)
        assert self.drive(resolver, sm, 300, set_mph=55) == {AssistState.inactive}
        assert round(resolver.speed_limit / MPH, 3) == 35.

  def test_a_higher_sign_in_the_gap_is_applied_with_a_press_on_its_sample_or_without(self):
    # review 14 round 7, Codex: the map's 65 carried over an old camera 55, the driver down at 60, and the camera
    # first shows 70, on the sample of a Set- or not. A limit newly posted is applied in a gap as outside one
    for press in (True, False):
      with self.subTest(press=press):
        resolver, sm = settled()
        self.drive(resolver, sm, 60, set_mph=65)
        sm.map(0)
        self.drive(resolver, sm, 30, set_mph=65)
        self.drive(resolver, sm, 30, set_mph=60)
        assert self.sla.state == AssistState.inactive
        sm.camera(70)
        assert self.drive(resolver, sm, ONE_FRAME, set_mph=59 if press else 60) <= set(ACTIVE_STATES)

  def test_a_source_setting_that_gives_another_limit_is_a_new_limit(self):
    # the driver chooses the camera first while it shows 55 and the map's 65 is carried: the limit in force changes
    # by that choice, and a changed limit is confirmed
    resolver, sm = self.lowered_in_a_gap(55)
    resolver.policy = Policy.car_state_priority
    self.drive(resolver, sm, 30, set_mph=40)
    assert self.sla.state in ACTIVE_STATES and round(resolver.speed_limit / MPH, 3) == 55.

  def test_a_limit_read_in_the_gap_is_confirmed_as_any_new_limit(self):
    resolver, sm = self.lowered_in_a_gap(55)
    self.drive(resolver, sm, 600, set_mph=40)
    sm.camera(45)
    self.drive(resolver, sm, 30, set_mph=40)
    assert self.sla.state in ACTIVE_STATES

  def test_without_the_hold_the_map_coming_back_takes_the_set_speed(self):
    # what the hold replaces: the gap and its end are both limit changes there, and the second one is confirmed
    with without_the_hold():
      resolver, sm = settled()
      self.drive(resolver, sm, 60, set_mph=65)
      sm.map(0)
      self.drive(resolver, sm, 30, set_mph=65)
      self.drive(resolver, sm, 30, set_mph=40)
      assert self.sla.state == AssistState.inactive
      sm.map(65)
      self.drive(resolver, sm, 30, set_mph=40)
      assert self.sla.state in ACTIVE_STATES
