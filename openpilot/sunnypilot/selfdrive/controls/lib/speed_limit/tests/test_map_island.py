"""A lower map limit on a stretch mapd says is short (SpeedLimitResolver._map_island). Replays the two misreads of
route b8 (2026-12-11) at the values mapd sent, one message per second."""
import datetime
import unittest

from openpilot.common.constants import CV
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.common import Policy
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.speed_limit_resolver import MAP_ISLAND_MAX_LENGTH
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.tests.test_map_limit_hold import (
  ACTIVE_STATES, AssistState, MPH, TestTheDriversSetSpeedInAGap, drive, settled)

KPH = CV.KPH_TO_MS / MPH  # 1 km/h in mph


def on_the_car(resolver_sm):
  """The GPS fix stamped in Unix time, as on the device: the resolver's age and distance-since-fix arithmetic (time
  since boot minus Unix time) then never applies a limit ahead early (sunnypilot PR #2086 fixes that). The hold's tests
  stamp it in time since boot, where the limit ahead is applied."""
  resolver, sm = resolver_sm
  sm['gpsLocation'].unixTimestampMillis = datetime.datetime.now(datetime.UTC).timestamp() * 1e3  # wall clock, as the device's fix
  return resolver, sm


def seconds(resolver, sm, s: float, mph: float) -> set:
  return {round(v, 2) for v, _ in drive(resolver, sm, s * mph * MPH, v_ego=mph * MPH)}


class TestMapIsland(unittest.TestCase):
  def test_b8_misread_1_65_read_as_54_for_a_second_then_a_gap(self):
    resolver, sm = on_the_car(settled(map_mph=65, camera_mph=65))
    sm.map_ahead(54, 93)
    assert seconds(resolver, sm, 5, 74) == {65.}   # announced ahead: nothing changes (the clock bug, or too far)
    sm.map(54)
    sm.map_ahead(65, 10)
    assert seconds(resolver, sm, 1, 74) == {65.}
    sm.map(0)
    sm.map_ahead(65, 23)
    assert seconds(resolver, sm, 1, 74) == {65.}   # the hold carries the 65 it saw all along
    sm.map(65)
    sm.map_ahead(0, 0)
    assert seconds(resolver, sm, 10, 73) == {65.}

  def test_b8_misread_2_50_mph_tagged_50_kmh_for_nine_seconds(self):
    resolver, sm = on_the_car(settled(map_mph=50, camera_mph=50))
    sm.map(50 * KPH)
    sm.map_ahead(50, 133)
    assert seconds(resolver, sm, 9, 46) == {50.}
    sm.map(50)
    sm.map_ahead(0, 0)
    assert seconds(resolver, sm, 10, 40) == {50.}

  def test_a_drop_with_nothing_ahead_is_used_at_once(self):   # b8 10636.6, 65 -> 40; 8667.6, 70 -> 65
    resolver, sm = on_the_car(settled(map_mph=65, camera_mph=65))
    sm.map(40)
    assert seconds(resolver, sm, 1 / 20, 37) == {40.}

  def test_a_drop_whose_end_is_further_than_the_island_length_is_used_at_once(self):
    resolver, sm = on_the_car(settled(map_mph=65, camera_mph=65))
    sm.map(45)
    sm.map_ahead(65, MAP_ISLAND_MAX_LENGTH + 1)
    assert seconds(resolver, sm, 1 / 20, 60) == {45.}

  def test_a_drop_to_a_limit_with_a_lower_one_ahead_is_used_at_once(self):
    resolver, sm = on_the_car(settled(map_mph=65, camera_mph=65))
    sm.map(55)
    sm.map_ahead(45, 100)
    assert seconds(resolver, sm, 1 / 20, 60) == {55.}

  def test_a_camera_showing_a_lower_limit_at_the_drop_makes_it_real(self):
    resolver, sm = on_the_car(settled(map_mph=65, camera_mph=45))
    sm.map(45)
    sm.map_ahead(65, 100)
    assert seconds(resolver, sm, 1 / 20, 60) == {45.}

  def test_a_sign_read_on_the_stretch_ends_it(self):
    resolver, sm = on_the_car(settled(map_mph=65, camera_mph=65))
    sm.map(45)
    sm.map_ahead(65, 150)
    assert seconds(resolver, sm, 2, 60) == {65.}
    sm.camera(45)
    assert seconds(resolver, sm, 1 / 20, 60) == {45.}

  def test_a_stretch_longer_than_the_map_said_is_a_real_limit(self):
    resolver, sm = on_the_car(settled(map_mph=65, camera_mph=0))
    sm.map(45)
    sm.map_ahead(65, 150)
    out = [v for v, _ in drive(resolver, sm, 2 * MAP_ISLAND_MAX_LENGTH, v_ego=20.)]
    kept = sum(v == 65. for v in out) * 20. * 0.05
    assert out[-1] == 45. and 1.5 * MAP_ISLAND_MAX_LENGTH - 2 <= kept <= 1.5 * MAP_ISLAND_MAX_LENGTH + 2, kept

  def test_another_map_limit_on_the_stretch_is_used(self):
    resolver, sm = on_the_car(settled(map_mph=65, camera_mph=0))
    sm.map(45)
    sm.map_ahead(65, 150)
    seconds(resolver, sm, 1, 60)
    sm.map(35)
    sm.map_ahead(0, 0)
    assert seconds(resolver, sm, 1 / 20, 60) == {35.}

  def test_a_short_higher_stretch_is_used_as_before(self):   # only drops are kept back (b8 10775.6: 40 -> 45 for 1 s)
    resolver, sm = on_the_car(settled(map_mph=40, camera_mph=40))
    sm.map(45)
    sm.map_ahead(40, 50)
    assert seconds(resolver, sm, 1 / 20, 40) == {45.}

  def test_with_the_limit_ahead_applied_early_the_island_is_not_seen(self):
    # the gap left with sunnypilot PR #2086 (here: the fix stamped in time since boot): mapd announced the 54 at 93 m,
    # it is applied before the car reaches it, and the island only shows once the car is on it
    resolver, sm = settled(map_mph=65, camera_mph=65)
    sm.map_ahead(54, 93)
    assert 54. in seconds(resolver, sm, 1, 74)

  def test_every_policy_reads_the_map_the_same(self):
    for policy in (Policy.map_data_only, Policy.combined, Policy.car_state_priority):
      with self.subTest(policy=policy):
        resolver, sm = on_the_car(settled(map_mph=50, camera_mph=0, policy=policy))
        sm.map(50 * KPH)
        sm.map_ahead(50, 133)
        assert seconds(resolver, sm, 5, 46) == {50.}


class TestTheDriversSetSpeedOnAShortStretch(TestTheDriversSetSpeedInAGap):
  """b8 1187.6: the driver's 75 with Speed Limit Assist inactive; the 54 for a second made it active and 75 became 72."""
  def test_a_short_stretch_does_not_take_the_drivers_set_speed(self):
    resolver, sm = on_the_car(settled(map_mph=65, camera_mph=65))
    self.drive(resolver, sm, 60, set_mph=72)
    assert self.sla.state in ACTIVE_STATES
    self.drive(resolver, sm, 60, set_mph=75)   # the driver's own
    assert self.sla.state == AssistState.inactive
    sm.map(54)
    sm.map_ahead(65, 10)
    assert self.drive(resolver, sm, 33, set_mph=75) == {AssistState.inactive}
    sm.map(0)
    assert self.drive(resolver, sm, 33, set_mph=75) == {AssistState.inactive}
    sm.map(65)
    sm.map_ahead(0, 0)
    assert self.drive(resolver, sm, 300, set_mph=75) == {AssistState.inactive}

  def test_without_the_island_rule_the_drivers_set_speed_is_taken(self):   # what the build on the car does
    from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit import speed_limit_resolver as m
    old, m.MAP_ISLAND_MAX_LENGTH = m.MAP_ISLAND_MAX_LENGTH, 0.
    try:
      resolver, sm = on_the_car(settled(map_mph=65, camera_mph=65))
      self.drive(resolver, sm, 60, set_mph=72)
      self.drive(resolver, sm, 60, set_mph=75)
      assert self.sla.state == AssistState.inactive
      sm.map(54)
      sm.map_ahead(65, 10)
      assert self.drive(resolver, sm, 33, set_mph=75) <= set(ACTIVE_STATES)
    finally:
      m.MAP_ISLAND_MAX_LENGTH = old

  # the inherited tests run again here unchanged


class TestMapIslandEdges(unittest.TestCase):
  """The study's edge cases (2026-12-12): distances, gaps, a blank camera, units."""

  def test_the_announced_end_must_be_within_the_island_length(self):
    resolver, sm = on_the_car(settled(map_mph=65, camera_mph=65))
    sm.map(45)
    sm.map_ahead(65, MAP_ISLAND_MAX_LENGTH)
    assert seconds(resolver, sm, 1, 60) == {65.}
    resolver, sm = on_the_car(settled(map_mph=65, camera_mph=65))
    sm.map(45)
    sm.map_ahead(65, MAP_ISLAND_MAX_LENGTH + 1)
    assert seconds(resolver, sm, 1 / 20, 60) == {45.}

  def test_gaps_on_the_stretch_do_not_restart_its_cap(self):
    resolver, sm = on_the_car(settled(map_mph=65, camera_mph=0))
    out = []
    for _ in range(10):   # B for 4 s, a 1 s gap, B again, the end always announced within the length
      sm.map(45)
      sm.map_ahead(65, 150)
      out += [v for v, _ in drive(resolver, sm, 4 * 60 * MPH, v_ego=60 * MPH)]
      sm.map(0)
      out += [v for v, _ in drive(resolver, sm, 1 * 60 * MPH, v_ego=60 * MPH)]
    kept_on_b = sum(v == 65. for v in out) * 60 * MPH * 0.05 - 9 * 60 * MPH   # less the carried gaps (1 s each)
    assert out[-1] == 45. and kept_on_b <= 1.5 * MAP_ISLAND_MAX_LENGTH + 30, kept_on_b

  def test_a_limit_carried_through_a_gap_is_still_the_one_in_force(self):
    resolver, sm = on_the_car(settled(map_mph=65, camera_mph=0))
    sm.map(0)
    assert seconds(resolver, sm, 5, 60) == {65.}   # the hold carries it
    sm.map(45)
    sm.map_ahead(65, 120)
    assert seconds(resolver, sm, 2, 60) == {65.}

  def test_a_gap_not_carried_forgets_the_limit_before(self):
    resolver, sm = on_the_car(settled(map_mph=65, camera_mph=0, policy=Policy.car_state_priority))
    sm.map(0)
    seconds(resolver, sm, 120, 40)   # 2 km with no limit, nothing carrying one
    sm.map(35)
    sm.map_ahead(65, 150)
    assert seconds(resolver, sm, 1 / 20, 35) == {35.}

  def test_a_blank_or_confirming_camera_keeps_the_stretch_and_a_lower_reading_ends_it(self):
    resolver, sm = on_the_car(settled(map_mph=65, camera_mph=65))
    sm.map(54)
    sm.map_ahead(65, 100)
    assert seconds(resolver, sm, 1, 60) == {65.}
    sm.camera(0)
    assert seconds(resolver, sm, 1, 60) == {65.}
    sm.camera(65)   # a sign confirming the limit kept is not a reading against it
    assert seconds(resolver, sm, 1, 60) == {65.}
    sm.camera(54)
    assert seconds(resolver, sm, 1 / 20, 60) == {54.}

  def test_the_limit_ahead_in_other_units_counts_as_the_one_before(self):
    resolver, sm = on_the_car(settled(map_mph=50, camera_mph=50))
    sm.map(50 * KPH)
    sm.map_ahead(80 * KPH, 133)   # 80 km/h (49.7 mph) after a 50 mph road
    assert seconds(resolver, sm, 3, 46) == {50.}

  def test_a_camera_already_showing_the_lower_limit_makes_it_real(self):
    resolver, sm = on_the_car(settled(map_mph=45, camera_mph=40))
    sm.map(40)
    sm.map_ahead(45, 120)
    assert seconds(resolver, sm, 1 / 20, 40) == {40.}

  def test_a_short_dip_with_a_higher_limit_after_is_held_then_the_new_limit_used(self):
    resolver, sm = on_the_car(settled(map_mph=45, camera_mph=0))
    sm.map(40)
    sm.map_ahead(50, 100)
    assert seconds(resolver, sm, 3, 40) == {45.}
    sm.map(50)
    sm.map_ahead(0, 0)
    assert seconds(resolver, sm, 1 / 20, 45) == {50.}

  def test_one_stretch_after_another_does_not_restart_the_cap(self):
    resolver, sm = on_the_car(settled(map_mph=65, camera_mph=0))
    sm.map(45)
    sm.map_ahead(65, 150)
    out = [v for v, _ in drive(resolver, sm, 250, v_ego=20.)]
    sm.map(40)
    sm.map_ahead(65, 180)
    out += [v for v, _ in drive(resolver, sm, 400, v_ego=20.)]
    kept = sum(v == 65. for v in out) * 20. * 0.05
    assert out[-1] == 40. and kept <= 1.5 * MAP_ISLAND_MAX_LENGTH + 2, kept

  def test_frames_the_planner_missed_count_as_driven(self):
    resolver, sm = on_the_car(settled(map_mph=65, camera_mph=0, frame_times=True))
    sm.map(45)
    sm.map_ahead(65, 150)
    out = [v for v, _ in drive(resolver, sm, 2 * MAP_ISLAND_MAX_LENGTH, v_ego=20., dt=0.1)]   # every other frame
    kept = sum(v == 65. for v in out) * 20. * 0.1
    assert out[-1] == 45. and kept <= 1.5 * MAP_ISLAND_MAX_LENGTH + 4, kept

  def test_a_gap_the_hold_does_not_carry_forgets_the_limit_before_even_for_one_update(self):
    resolver, sm = on_the_car(settled(map_mph=65, camera_mph=0, policy=Policy.car_state_priority))
    sm.map(0)
    drive(resolver, sm, 20. * 0.05, v_ego=20.)   # one update
    sm.map(45)
    sm.map_ahead(65, 150)
    assert seconds(resolver, sm, 1 / 20, 45) == {45.}

  def test_a_sign_during_a_map_gap_that_confirms_or_raises_the_limit_keeps_the_stretch(self):
    for camera in (65, 70):
      resolver, sm = on_the_car(settled(map_mph=65, camera_mph=0))
      sm.map(45)
      sm.map_ahead(65, 100)
      assert seconds(resolver, sm, 1, 60) == {65.}
      sm.map(0)
      sm.camera(camera)
      seconds(resolver, sm, 1 / 20, 60)
      sm.map(45)
      sm.map_ahead(65, 100)
      assert 45. not in seconds(resolver, sm, 1, 60), camera

  def test_through_a_long_gap_the_hold_carries_and_b_on_return_is_used_at_once(self):
    resolver, sm = on_the_car(settled(map_mph=65, camera_mph=0))
    sm.map(45)
    sm.map_ahead(65, 150)
    drive(resolver, sm, 200, v_ego=20.)
    sm.map(0)
    sm.map_ahead(0, 0)
    assert {v for v, _ in drive(resolver, sm, 800, v_ego=20.)} == {65.}   # nothing new read: nothing changes
    sm.map(45)
    sm.map_ahead(65, 150)
    assert seconds(resolver, sm, 1 / 20, 45) == {45.}   # the cap, counted across the gap, applies on the reading

  def test_a_long_break_in_the_frames_counts_in_full(self):
    resolver, sm = on_the_car(settled(map_mph=65, camera_mph=0, frame_times=True))
    sm.map(45)
    sm.map_ahead(65, 150)
    drive(resolver, sm, 20., v_ego=20.)
    out = drive(resolver, sm, 400., v_ego=20., dt=20.)   # one update 20 s (400 m) later
    assert out[-1][0] == 45.

  def test_a_sign_in_the_other_units_gives_the_same_answer_before_and_after_the_start(self):
    sign = 80 * KPH   # 80 km/h on a 50 mph road: 49.7 mph, not a lower limit
    resolver, sm = on_the_car(settled(map_mph=50, camera_mph=sign))
    sm.map(35)
    sm.map_ahead(50, 120)
    at_start = seconds(resolver, sm, 1, 40)
    resolver, sm = on_the_car(settled(map_mph=50, camera_mph=0))
    sm.map(35)
    sm.map_ahead(50, 120)
    seconds(resolver, sm, 1 / 20, 40)
    sm.camera(sign)
    after = seconds(resolver, sm, 1, 40)
    assert at_start == after == {50.}

  def test_a_limit_that_was_not_in_force_is_not_kept(self):
    resolver, sm = on_the_car(settled(map_mph=65, camera_mph=45, policy=Policy.car_state_priority))   # the camera's 45 in force
    sm.camera(0)
    sm.map(45)
    sm.map_ahead(65, 120)
    assert seconds(resolver, sm, 1, 45) == {45.}


class TestTheIslandAndTheDriversSetSpeed(TestTheDriversSetSpeedInAGap):
  """review round 2 (Codex, blocking at 83bf0402d): the island's cap running out in a map gap must not look to Speed
  Limit Assist like a new limit and undo a set speed the driver lowered in that gap."""
  def lowered_after_an_island(self, map_mph: float, camera_mph: float, low_mph: float, low_meters: float):
    resolver, sm = on_the_car(settled(map_mph=map_mph, camera_mph=camera_mph))
    self.drive(resolver, sm, 60, set_mph=map_mph)
    sm.map(low_mph)
    sm.map_ahead(map_mph, 150)
    self.drive(resolver, sm, low_meters, set_mph=map_mph)
    sm.map(0)
    sm.map_ahead(0, 0)
    self.drive(resolver, sm, 30, set_mph=map_mph)
    self.drive(resolver, sm, 30, set_mph=low_mph - 5)  # the driver lowers the set speed in the gap
    assert self.sla.state == AssistState.inactive
    return resolver, sm

  def test_a_short_island_then_a_long_gap_keeps_the_drivers_set_speed(self):
    resolver, sm = self.lowered_after_an_island(40, 45, 25, 20)
    assert self.drive(resolver, sm, 600, set_mph=30) == {AssistState.inactive}

  def test_a_long_island_then_a_long_gap_keeps_the_drivers_set_speed(self):
    resolver, sm = self.lowered_after_an_island(65, 65, 45, 140)
    assert self.drive(resolver, sm, 600, set_mph=40) == {AssistState.inactive}
