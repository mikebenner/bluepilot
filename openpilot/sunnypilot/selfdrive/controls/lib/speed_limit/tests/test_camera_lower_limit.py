"""Truck, map first: a newer, lower camera reading is the limit where the map's is 55 mph or less
(SpeedLimitResolver._camera_lower_newer). Replays the c6 and c8 cases (2026-12-14) at the values logged."""
import unittest
from unittest import mock

from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.common import OffsetType, Policy
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.speed_limit_resolver import SpeedLimitResolver
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.tests.test_map_island import KPH, on_the_car, seconds
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.tests.test_map_limit_hold import (
  ACTIVE_STATES, CAR, MAP, MPH, NONE, ONE_FRAME, AssistState, TestTheDriversSetSpeedInAGap, drive, settled)


def without_the_rule():
  return mock.patch.object(SpeedLimitResolver, '_camera_lower_newer', lambda self: False)


def sources(resolver, sm, s: float, mph: float) -> set:
  return set(drive(resolver, sm, s * mph * MPH, v_ego=mph * MPH))


class TestCameraLowerLimit(unittest.TestCase):
  def test_c8_bookmark_a_30_read_in_a_mapped_40(self):
    resolver, sm = on_the_car(settled(map_mph=40, camera_mph=40))   # the camera agreed with the map's 40 (542.0)
    sm.camera(30)   # reliable at 799.1
    assert sources(resolver, sm, 54, 31) == {(30., CAR)}   # to 853.7: the map's 40 all the way
    sm.map(50)   # the map's 50 at 853.7 is newer than the 30
    assert sources(resolver, sm, 11, 40) == {(50., MAP)}
    sm.camera(45)   # reliable at 865.4, newer than the map's 50
    assert sources(resolver, sm, 50, 54) == {(45., CAR)}

  def test_c6_836_a_45_read_in_a_mapped_50(self):
    resolver, sm = on_the_car(settled(map_mph=50, camera_mph=50))
    sm.camera(45)
    assert sources(resolver, sm, 57, 35) == {(45., CAR)}

  def test_the_archive_pairs_under_the_cap(self):   # engaged map / camera pairs of the archive at 55 mph or less
    for map_mph, camera_mph in ((40, 30), (50, 45), (40, 35), (45, 40), (35, 30), (55, 50)):
      with self.subTest(map_mph=map_mph, camera_mph=camera_mph):
        resolver, sm = on_the_car(settled(map_mph=map_mph, camera_mph=0))
        sm.camera(camera_mph)
        assert sources(resolver, sm, 10, map_mph) == {(float(camera_mph), CAR)}

  def test_a_trucks_55_on_a_freeway_is_ignored(self):   # 65/55: 15 engaged stretches in the archive, none flagged
    for map_mph in (65, 60, 70, 56):
      with self.subTest(map_mph=map_mph):
        resolver, sm = on_the_car(settled(map_mph=map_mph, camera_mph=map_mph))
        sm.camera(55)
        assert sources(resolver, sm, 60, 65) == {(float(map_mph), MAP)}

  def test_a_map_limit_in_kmh_over_55_mph_is_over_the_cap(self):
    resolver, sm = on_the_car(settled(map_mph=90 * KPH, camera_mph=0))   # 90 km/h: 55.9 mph
    sm.camera(45)
    assert sources(resolver, sm, 10, 50) == {(round(90 * KPH, 3), MAP)}

  def test_the_cameras_5_is_ignored(self):
    # c6 131-197: the 5 was read before the map's 45 appeared, so it is older; and a 5 read after it is no reading
    resolver, sm = on_the_car(settled(map_mph=0, camera_mph=5))
    sm.map(45)
    assert sources(resolver, sm, 5, 30) == {(45., MAP)}
    sm.camera(0)
    seconds(resolver, sm, 1, 30)
    sm.camera(5)
    assert sources(resolver, sm, 5, 30) == {(45., MAP)}
    for camera_mph in (15, 19):   # under the floor
      sm.camera(camera_mph)
      assert sources(resolver, sm, 2, 30) == {(45., MAP)}, camera_mph

  def test_a_5_read_while_a_lower_reading_stands_does_not_end_it(self):
    resolver, sm = on_the_car(settled(map_mph=40, camera_mph=40))
    sm.camera(30)
    assert sources(resolver, sm, 5, 30) == {(30., CAR)}
    sm.camera(5)
    assert sources(resolver, sm, 5, 30) == {(30., CAR)}
    sm.camera(30)
    assert sources(resolver, sm, 5, 30) == {(30., CAR)}

  def test_a_reading_on_the_update_the_map_changes_is_not_newer(self):
    resolver, sm = on_the_car(settled(map_mph=45, camera_mph=45))
    sm.map(40)
    sm.camera(30)
    assert sources(resolver, sm, 5, 35) == {(40., MAP)}

  def test_a_reading_older_than_the_maps_limit_is_not_used(self):   # map first as before
    resolver, sm = on_the_car(settled(map_mph=45, camera_mph=0))
    sm.camera(30)
    seconds(resolver, sm, 1, 35)
    sm.map(40)
    assert sources(resolver, sm, 20, 35) == {(40., MAP)}

  def test_a_reading_not_under_the_maps_limit_is_not_used(self):
    for camera_mph in (40, 45, 40 * 1.609 * KPH):   # the same, higher, or the same in other units (64 km/h)
      with self.subTest(camera_mph=camera_mph):
        resolver, sm = on_the_car(settled(map_mph=40, camera_mph=0))
        sm.camera(camera_mph)
        assert sources(resolver, sm, 5, 35) == {(40., MAP)}


class TestCameraLowerLimitEnds(unittest.TestCase):
  """Only a reading ends it: the map's limit changing, or the camera reading another limit."""
  def lower(self):
    resolver, sm = on_the_car(settled(map_mph=40, camera_mph=40))
    sm.camera(30)
    assert sources(resolver, sm, 2, 30) == {(30., CAR)}
    return resolver, sm

  def test_the_camera_going_blank_keeps_it(self):
    resolver, sm = self.lower()
    sm.camera(0)
    assert sources(resolver, sm, 120, 30) == {(30., CAR)}
    sm.camera(30)   # the same sign again
    assert sources(resolver, sm, 5, 30) == {(30., CAR)}

  def test_the_map_giving_another_limit_ends_it(self):
    for map_mph in (35, 45, 50, 25):
      with self.subTest(map_mph=map_mph):
        resolver, sm = self.lower()
        sm.map(map_mph)
        assert sources(resolver, sm, 30, 30) == {(float(map_mph), MAP)}   # 400 m: a real change, not a flicker
        sm.map(40)   # the map's 40 again is newer than the 30
        assert sources(resolver, sm, 5, 30) == {(40., MAP)}

  def test_the_camera_reading_another_limit_ends_it_or_replaces_it(self):
    for camera_mph, expected in ((40, (40., MAP)), (45, (40., MAP)), (35, (35., CAR)), (25, (25., CAR))):
      with self.subTest(camera_mph=camera_mph):
        resolver, sm = self.lower()
        sm.camera(camera_mph)
        assert sources(resolver, sm, 5, 30) == {expected}
        sm.camera(0)   # and a blank after it keeps what it gave
        assert sources(resolver, sm, 5, 30) == {expected}

  def test_a_gap_in_the_map_keeps_it(self):
    for camera_mph in (30, 0):
      with self.subTest(camera_mph=camera_mph):
        resolver, sm = self.lower()
        seconds(resolver, sm, 30, 30)   # the hold's distances
        sm.camera(camera_mph)
        sm.map(0)
        assert sources(resolver, sm, 60, 30) == {(30., CAR)}
        sm.map(40)   # back with the limit it had: nothing new
        assert sources(resolver, sm, 30, 30) == {(30., CAR)}

  def test_a_gap_not_carried_with_the_camera_showing_it_gives_the_same(self):
    resolver, sm = on_the_car(settled(map_mph=40, camera_mph=40))
    sm.camera(30)
    seconds(resolver, sm, 1, 30)
    sm.map(0)   # the camera read 30 m before the gap: the hold does not carry the map's 40
    assert sources(resolver, sm, 20, 30) == {(30., CAR)}
    sm.map(40)
    assert sources(resolver, sm, 20, 30) == {(30., CAR)}

  def test_a_reading_in_a_gap_is_newer_than_the_maps_limit_before_it(self):
    resolver, sm = on_the_car(settled(map_mph=40, camera_mph=40))
    sm.map(0)
    seconds(resolver, sm, 5, 30)
    sm.camera(30)
    assert sources(resolver, sm, 5, 30) == {(30., CAR)}   # as without the rule: the camera ends the hold
    sm.map(40)
    assert sources(resolver, sm, 20, 30) == {(30., CAR)}

  def test_a_map_flicker_up_and_back_keeps_it(self):   # review: b8 10775.6 pattern, 40 -> 45 -> 40
    for flicker in (45, 35):
      with self.subTest(flicker=flicker):
        resolver, sm = self.lower()
        sm.map(flicker)
        seconds(resolver, sm, 1, 30)
        sm.map(40)
        assert sources(resolver, sm, 20, 30) == {(30., CAR)}

  def test_a_new_map_limit_that_stays_ends_it(self):
    resolver, sm = self.lower()
    sm.map(45)
    seconds(resolver, sm, 60, 30)   # 800 m: a real change
    sm.map(40)
    assert sources(resolver, sm, 10, 30) == {(40., MAP)}

  def test_after_a_long_gap_not_carried_the_map_limit_is_a_new_road(self):   # review: a side street's sign
    resolver, sm = on_the_car(settled(map_mph=40, camera_mph=40))
    sm.map(0)
    seconds(resolver, sm, 5, 30)
    sm.camera(25)   # the side street's sign ends the hold
    assert sources(resolver, sm, 70, 30) == {(25., CAR)}   # about 1 km with no map limit
    sm.map(40)   # another road the map gives 40, as before the gap
    assert sources(resolver, sm, 20, 30) == {(40., MAP)}

  def test_a_limit_ahead_applied_early_does_not_erase_it(self):   # review: once the resolver's clock fix lands
    resolver, sm = settled(map_mph=40, camera_mph=40)   # GPS fix in time since boot: the limit ahead is applied early
    sm.camera(30)
    assert sources(resolver, sm, 2, 30) == {(30., CAR)}
    sm.map_ahead(25, 50)
    seconds(resolver, sm, 1, 30)
    sm.map_ahead(0, 0)
    assert sources(resolver, sm, 10, 30) == {(30., CAR)}

  def test_a_policy_change_forgets_it(self):
    resolver, sm = self.lower()
    resolver.policy = Policy.map_data_only
    assert sources(resolver, sm, 2, 30) == {(40., MAP)}
    resolver.policy = Policy.map_data_priority   # the 30 is not newer than a map limit first seen now
    assert sources(resolver, sm, 2, 30) == {(40., MAP)}


  def test_a_blank_then_the_same_sign_after_the_map_rose_is_not_new(self):   # review: fix 2
    resolver, sm = self.lower()
    sm.map(50)
    assert sources(resolver, sm, 2, 30) == {(50., MAP)}
    sm.camera(0)
    assert sources(resolver, sm, 2, 30) == {(50., MAP)}
    sm.camera(30)   # the old 30 showing again is not a new sign
    assert sources(resolver, sm, 5, 30) == {(50., MAP)}

  def test_a_misread_under_the_floor_then_the_same_sign_is_not_new(self):
    resolver, sm = self.lower()
    sm.map(50)
    sm.camera(5)
    assert sources(resolver, sm, 2, 30) == {(50., MAP)}
    sm.camera(30)
    assert sources(resolver, sm, 5, 30) == {(50., MAP)}

  def test_a_map_island_inside_it_does_not_end_it(self):   # review: fix 1
    resolver, sm = self.lower()
    sm.map(25)
    sm.map_ahead(40, 100)   # a short stretch the island guard keeps at the limit in force, the camera's 30
    assert 40. not in {v for v, _ in sources(resolver, sm, 3, 30)}
    sm.map(40)
    sm.map_ahead(0, 0)   # the map back to its 40: not a new map limit
    assert sources(resolver, sm, 10, 30) == {(30., CAR)}

  def test_a_trucks_45_under_a_mapped_55_applies(self):   # a known gap: the camera flags no plates
    resolver, sm = on_the_car(settled(map_mph=55, camera_mph=55))
    sm.camera(45)
    assert sources(resolver, sm, 5, 50) == {(45., CAR)}


class TestOtherPoliciesAndGuards(unittest.TestCase):
  """Every other policy gives what it gave before. The hold and the island guard give what they gave where the camera
  reads nothing newer and lower (their own tests run with the rule in place)."""
  STEPS = ((40, 40), (40, 30), (40, 0), (0, 0), (40, 0), (50, 0), (50, 45), (50, 5), (0, 5), (65, 55), (65, 0), (0, 0))

  def outputs(self, policy: Policy, rule: bool) -> list:
    with mock.patch.object(SpeedLimitResolver, '_camera_lower_newer', SpeedLimitResolver._camera_lower_newer) if rule else without_the_rule():
      resolver, sm = on_the_car(settled(map_mph=40, camera_mph=40, policy=policy))
      out = []
      for map_mph, camera_mph in self.STEPS:
        sm.map(map_mph)
        sm.camera(camera_mph)
        out += drive(resolver, sm, 150)
      return out

  def test_the_switch_these_tests_use_works(self):
    assert self.outputs(Policy.map_data_priority, True) != self.outputs(Policy.map_data_priority, False)

  def test_other_policies_are_as_without_the_rule(self):
    for policy in (Policy.car_state_only, Policy.map_data_only, Policy.car_state_priority, Policy.combined):
      with self.subTest(policy=policy):
        assert self.outputs(policy, True) == self.outputs(policy, False)

  def test_map_first_differs_only_where_the_rule_says(self):
    with_rule, without = self.outputs(Policy.map_data_priority, True), self.outputs(Policy.map_data_priority, False)
    per_step = round(150 / (30. * 0.05))
    differs = {i // per_step for i, (a, b) in enumerate(zip(with_rule, without, strict=True)) if a != b}
    # the 30, its blank, the gap the hold carries and the map's 40 back after it; the 45 under the map's newer 50 and the
    # 5 after it. Not the 55 under the 65, and not the 5 in a gap (the camera's in a gap, as before)
    assert differs == {1, 2, 3, 4, 6, 7}, differs
    assert [with_rule[i * per_step + per_step - 1] for i in sorted(differs)] == [(30., CAR)] * 4 + [(45., CAR)] * 2

  def test_no_limit_stays_no_limit(self):
    resolver, sm = on_the_car(settled(map_mph=0, camera_mph=0))
    assert sources(resolver, sm, 5, 30) == {(0., NONE)}

  def test_the_island_guard_keeps_a_short_drop_with_the_camera_confirming(self):
    resolver, sm = on_the_car(settled(map_mph=50, camera_mph=50))
    sm.map(35)
    sm.map_ahead(50, 120)
    assert sources(resolver, sm, 3, 45) == {(50., MAP)}
    sm.camera(40)   # a sign read on the stretch ends it, as before: the map's 35, which came first
    assert sources(resolver, sm, 1 / 20, 45) == {(35., MAP)}

  def test_the_island_guard_and_hold_as_without_the_rule_where_the_camera_reads_nothing_lower(self):
    def run():
      resolver, sm = on_the_car(settled(map_mph=50, camera_mph=50))
      out = []
      for map_mph, ahead, camera_mph in ((35, (50, 120), 50), (50, (0, 0), 50), (0, (0, 0), 50), (0, (0, 0), 0),
                                         (50, (0, 0), 0), (40, (0, 0), 0), (40, (0, 0), 45), (0, (0, 0), 45)):
        sm.map(map_mph)
        sm.map_ahead(*ahead)
        sm.camera(camera_mph)
        out += drive(resolver, sm, 150)
      return out
    with_rule = run()
    with without_the_rule():
      assert run() == with_rule


class TestTheDriversSetSpeedWithACameraLimit(TestTheDriversSetSpeedInAGap):
  """Speed Limit Assist on the newer, lower camera reading (Ford, auto-confirm). It is a newly posted limit, taken as any
  other; nothing but a reading changes the limit after it, so a set speed the driver chooses stays his."""
  def lower(self, set_mph: float = 44):
    resolver, sm = on_the_car(settled(map_mph=40, camera_mph=40))
    resolver.offset_type, resolver.offset_value = OffsetType.percentage, 10
    self.drive(resolver, sm, 60, set_mph=44)
    assert self.sla.state in ACTIVE_STATES and round(self.sla.output_v_target / MPH) == 44
    sm.camera(30)
    return resolver, sm

  def test_c8_bookmark_the_set_speed_follows_the_30(self):
    resolver, sm = self.lower()
    assert self.drive(resolver, sm, ONE_FRAME, set_mph=44) <= set(ACTIVE_STATES)
    assert round(self.sla.output_v_target / MPH) == 33   # ICBM's Set- presses go to 33
    assert self.drive(resolver, sm, 300, set_mph=33) <= set(ACTIVE_STATES)

  def test_on_the_car_today_the_set_speed_stays_44(self):
    with without_the_rule():
      resolver, sm = self.lower()
      self.drive(resolver, sm, 300, set_mph=44)
      assert round(self.sla.output_v_target / MPH) == 44

  def test_a_set_speed_the_driver_lowers_stays_through_a_blank_and_a_gap(self):
    resolver, sm = self.lower()
    self.drive(resolver, sm, 60, set_mph=33)
    self.drive(resolver, sm, 30, set_mph=28)   # the driver's Set-
    assert self.sla.state == AssistState.inactive
    sm.camera(0)
    assert self.drive(resolver, sm, 600, set_mph=28) == {AssistState.inactive}
    sm.map(0)
    assert self.drive(resolver, sm, 600, set_mph=28) == {AssistState.inactive}
    sm.map(40)   # the map back with the limit it had
    assert self.drive(resolver, sm, 300, set_mph=28) == {AssistState.inactive}
    assert round(resolver.speed_limit / MPH, 3) == 30.

  def test_a_set_speed_the_driver_raises_stays_too(self):
    resolver, sm = self.lower()
    self.drive(resolver, sm, 60, set_mph=33)
    self.drive(resolver, sm, 30, set_mph=40)   # the driver's Set+ over the camera's 30
    sm.camera(0)
    sm.map(0)
    assert self.drive(resolver, sm, 300, set_mph=40) == {AssistState.inactive}
    sm.map(40)
    assert self.drive(resolver, sm, 300, set_mph=40) == {AssistState.inactive}

  def test_a_new_reading_after_the_drivers_change_takes_over_as_any_new_limit(self):
    resolver, sm = self.lower()
    self.drive(resolver, sm, 60, set_mph=33)
    self.drive(resolver, sm, 30, set_mph=28)
    sm.map(50)   # the map's new limit: as without the rule
    self.drive(resolver, sm, 30, set_mph=28)
    assert self.sla.state in ACTIVE_STATES and round(self.sla.output_v_target / MPH) == 55

  def test_a_driver_already_under_the_new_limit_is_taken_to_it(self):
    # a newly posted limit takes over from the driver's set speed (sla-limit-went-away), lower or higher: the 30 read
    # with the driver at 28 under the map's 40 brings it to 33, as a map limit newly posted would
    resolver, sm = on_the_car(settled(map_mph=40, camera_mph=40))
    resolver.offset_type, resolver.offset_value = OffsetType.percentage, 10
    self.drive(resolver, sm, 60, set_mph=44)
    self.drive(resolver, sm, 30, set_mph=28)
    assert self.sla.state == AssistState.inactive
    sm.camera(30)
    self.drive(resolver, sm, 30, set_mph=28)
    assert self.sla.state in ACTIVE_STATES and round(self.sla.output_v_target / MPH) == 33

  def test_a_map_island_inside_it_does_not_raise_the_drivers_set_speed(self):   # review: fix 1
    resolver, sm = self.lower()
    self.drive(resolver, sm, 60, set_mph=33)
    self.drive(resolver, sm, 30, set_mph=28)   # the driver's Set-
    assert self.sla.state == AssistState.inactive
    sm.map(25)
    sm.map_ahead(40, 100)
    self.drive(resolver, sm, 100, set_mph=28)
    sm.map(40)
    sm.map_ahead(0, 0)
    assert self.drive(resolver, sm, 300, set_mph=28) == {AssistState.inactive}
    assert round(resolver.speed_limit / MPH, 3) == 30.

  def test_a_trucks_55_does_not_touch_the_set_speed(self):
    resolver, sm = on_the_car(settled(map_mph=65, camera_mph=65))
    resolver.offset_type, resolver.offset_value = OffsetType.percentage, 10
    self.drive(resolver, sm, 60, set_mph=72)
    sm.camera(55)
    assert self.drive(resolver, sm, 600, set_mph=72) <= set(ACTIVE_STATES)
    assert round(self.sla.output_v_target / MPH) == 72

  # the inherited tests run again here unchanged


class TestReviewRound1(unittest.TestCase):
  """review round 1 (Codex gpt-6.3-astra, Grok 4.7 at 39821bbfc): each case as the reviewer reproduced it"""
  def test_a_20_as_the_message_carries_it_is_a_reading(self):   # Codex B1, Grok 7: CarStateSP.speedLimit is a Float32
    import numpy as np
    for first in (0, 30):
      with self.subTest(first=first):
        resolver, sm = on_the_car(settled(map_mph=40, camera_mph=40))
        if first:
          sm.camera(first)
          drive(resolver, sm, 50, v_ego=13.)
        sm['carStateSP'].speedLimit = float(np.float32(20 * MPH))
        assert {v for v, _ in drive(resolver, sm, 50, v_ego=13.)} == {20.}

  def test_a_short_stretch_between_the_reading_and_the_map_keeps_the_reading(self):   # Codex S1, Grok 1 (third case)
    resolver, sm = on_the_car(settled(map_mph=40, camera_mph=40))
    sm.camera(30)
    drive(resolver, sm, 100, v_ego=13.)
    sm.camera(0)
    sm.map(35)
    sm.map_ahead(40, 100)
    assert sources(resolver, sm, 1, 30) == {(30., CAR)}
    sm.map(40)
    sm.map_ahead(0, 0)
    assert sources(resolver, sm, 5, 30) == {(30., CAR)}

  def test_a_sign_read_with_a_map_change_does_not_bring_back_the_old_reading(self):   # Codex S2
    resolver, sm = on_the_car(settled(map_mph=40, camera_mph=40))
    sm.camera(30)
    drive(resolver, sm, 50, v_ego=13.)
    sm.map(45)
    sm.camera(40)
    drive(resolver, sm, 13, v_ego=13.)
    sm.map(40)
    assert sources(resolver, sm, 30, 30) == {(40., MAP)}

  def test_two_map_steps_and_back_keep_the_reading(self):   # Codex S3, Grok 2
    resolver, sm = on_the_car(settled(map_mph=40, camera_mph=40))
    sm.camera(30)
    drive(resolver, sm, 50, v_ego=13.)
    for step in (45, 35, 50):
      sm.map(step)
      drive(resolver, sm, 10, v_ego=13.)
    sm.map(40)
    assert sources(resolver, sm, 10, 30) == {(30., CAR)}

  def test_missed_frames_count_toward_a_gap_not_carried(self):   # Codex S5, Grok 3
    resolver, sm = on_the_car(settled(map_mph=40, camera_mph=40, frame_times=True))
    sm.camera(30)
    drive(resolver, sm, 20, v_ego=15.)
    sm.map(0)
    drive(resolver, sm, 400, v_ego=15., dt=0.1)   # every other frame: 400 m driven
    sm.map(40)
    assert drive(resolver, sm, 1, v_ego=15.)[-1] == (40., MAP)   # a new road: the 30 is not brought back

  def test_a_limit_ahead_applied_early_does_not_count_as_the_current_map_limit(self):   # Codex S6, Grok 5
    resolver, sm = settled(map_mph=65, camera_mph=65)   # the fix stamped in time since boot: the limit ahead applies
    sm.camera(40)
    sm.map_ahead(55, 50)
    out = sources(resolver, sm, 2, 60)
    assert all(src != CAR for _, src in out), out   # the map's current 65 is over the cap: the 40 is not used


class TestReviewRound2(unittest.TestCase):
  """review round 2 (Codex at ca89d6070, blocking): the short-stretch rule only for a dip between a reading in force and
  the map's limit, announced back"""
  def test_a_sign_that_confirms_the_maps_drop_and_ends_the_island_goes_with_the_map(self):
    resolver, sm = on_the_car(settled(map_mph=50, camera_mph=0))
    sm.camera(50)
    drive(resolver, sm, 15 * 45 * MPH, v_ego=45 * MPH)
    sm.map(35)
    sm.map_ahead(50, 120)
    drive(resolver, sm, 60, v_ego=20.)
    sm.camera(35)
    drive(resolver, sm, 1, v_ego=20.)
    for d in range(60, 0, -10):
      sm.map_ahead(50, d)
      drive(resolver, sm, 10, v_ego=20.)
    sm.map(50)
    sm.map_ahead(0, 0)
    assert sources(resolver, sm, 90, 45) == {(50., MAP)}   # the map's own 50 again: newer than the 35

  def test_a_rise_in_the_map_with_a_higher_limit_ahead_is_the_maps(self):
    resolver, sm = on_the_car(settled(map_mph=45, camera_mph=45))
    sm.camera(35)
    drive(resolver, sm, 300, v_ego=20.)
    sm.map(60)
    out = set()
    for d in range(180, 0, -10):
      sm.map_ahead(65, d)
      out |= set(drive(resolver, sm, 10, v_ego=20.))
    assert out == {(60., MAP)}, out
