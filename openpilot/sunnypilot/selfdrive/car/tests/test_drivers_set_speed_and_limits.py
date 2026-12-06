"""The driver's set speed against Speed Limit Assist on the truck (a Ford with ICBM under openpilot longitudinal, where
a limit is applied with no press to confirm it): a set speed the driver chose stays until a limit is newly posted.

The real cruise helper, Speed Limit Assist and ICBM, stepped as card, plannerd and selfdrived run them (Truck, from
test_unset_target_seed), with the truck's 10% offset on the limit and the resolver's habit of keeping the last limit
when none is posted. The state machine alone is covered in test_icbm_op_long.py. Reviews 14 and 15.
"""
import unittest

import numpy as np

from openpilot.cereal import custom
from openpilot.common.constants import CV
from openpilot.sunnypilot.selfdrive.car.tests.test_unset_target_seed import LATE, ButtonType, Truck

AssistState = custom.LongitudinalPlanSP.SpeedLimit.AssistState
ACTIVE = (AssistState.active, AssistState.adapting)
SET_PLUS, SET_MINUS = ButtonType.accelCruise, ButtonType.decelCruise


def posted(mph: float) -> float:
  """A posted limit as the car's Float32 speed limit field carries it, in mph."""
  return float(np.float32(mph * CV.MPH_TO_MS)) / CV.MPH_TO_MS


def assist_state(truck: Truck):
  assert truck.sla is not None
  return truck.sla.state


class TestDriversSetSpeedAndLimits(unittest.TestCase):
  def engaged(self, shown=50, plan_delay=1, metric=False) -> Truck:
    truck = Truck(real_sla=True, metric=metric)
    truck.offset, truck.keeps_limit, truck.plan_delay = 1.1, True, plan_delay
    self.shown = truck.run_pcm(shown, 400)
    return truck

  def settle(self, truck: Truck, frames=800, late=LATE) -> None:
    """Time passes, ICBM walking the PCM's set speed (`shown`) to openpilot's."""
    truck.sent.clear()
    self.shown = truck.run_pcm(self.shown, frames, late=late)

  def tap(self, truck: Truck, button, limit=None) -> None:
    """One tap by the driver, which the PCM counts on its own display as well. With `limit`, that limit is posted so
    that the planner's sample which first shows the tap is also the first to show the limit."""
    while truck.frame % 5 != 1:
      truck.step(self.shown)
    after = self.shown + (1 if button == SET_PLUS else -1)
    truck.tap(button, after, self.shown)
    self.shown = after
    if limit is not None:
      truck.limit = limit

  def assert_holds(self, truck: Truck, mph: int) -> None:
    """The driver's set speed stood through the last settle: openpilot's and the PCM's are it, and ICBM pressed nothing."""
    self.assertEqual((truck.target, self.shown, assist_state(truck)), (mph, mph, AssistState.inactive))
    self.assertFalse(truck.increased or truck.decreased)

  def assert_applied(self, truck: Truck, mph: int) -> None:
    self.assertEqual((truck.target, self.shown), (mph, mph))
    self.assertTrue(assist_state(truck) in ACTIVE)

  def test_the_limit_going_away_leaves_the_drivers_set_speed(self):
    # on the base the kept 55 was written back, with nothing read
    for button, mph in ((SET_MINUS, 54), (SET_PLUS, 56)):
      with self.subTest(mph=mph):
        truck = self.engaged()
        truck.limit = 50
        self.settle(truck)
        self.assert_applied(truck, 55)
        self.tap(truck, button)
        self.settle(truck)
        self.assert_holds(truck, mph)
        truck.limit = 0
        self.settle(truck, 3000)
        self.assert_holds(truck, mph)
        truck.limit = 45   # the next limit read is applied as any new one
        self.settle(truck)
        self.assert_applied(truck, 50)

  def test_the_limit_going_away_on_the_sample_of_a_press_leaves_the_press(self):
    truck = self.engaged()
    truck.limit = 50
    self.settle(truck)
    self.tap(truck, SET_MINUS)
    self.settle(truck)
    self.tap(truck, SET_MINUS, limit=0)
    self.settle(truck, 3000)
    self.assert_holds(truck, 53)

  def test_a_higher_limit_on_the_sample_of_a_press_is_applied_and_the_next_press_holds(self):
    # reviews 14 (rounds 5 to 7) and 15: no rule lets a press win against a limit newly posted on its own sample.
    # The limit is applied, as on the base from this state, and the driver's next press holds against it
    for gone_first in (True, False):
      with self.subTest(gone_first=gone_first):
        truck = self.engaged()
        truck.limit = 50
        self.settle(truck)
        self.tap(truck, SET_MINUS)
        self.settle(truck)
        if gone_first:
          truck.limit = 0
          self.settle(truck)
        self.tap(truck, SET_MINUS, limit=65)
        self.settle(truck, 3000)
        self.assert_applied(truck, 72)
        self.tap(truck, SET_MINUS)
        self.settle(truck, 3000)
        self.assert_holds(truck, 71)

  def test_a_set_minus_back_onto_the_last_limit_with_a_higher_limit_on_its_sample(self):
    # review 15, Codex 1: 55 applied, the driver one up at 56, the limit gone, and a Set- back to 55 on the sample a
    # 65 is first posted. The 65 is applied, as it is whatever the press landed on, and the next press holds
    truck = self.engaged()
    truck.limit = 50
    self.settle(truck)
    self.assert_applied(truck, 55)
    self.tap(truck, SET_PLUS)
    self.settle(truck)
    truck.limit = 0
    self.settle(truck, 3000)
    self.assert_holds(truck, 56)
    self.tap(truck, SET_MINUS, limit=65)
    self.settle(truck, 3000)
    self.assert_applied(truck, 72)
    self.tap(truck, SET_MINUS)
    self.settle(truck, 3000)
    self.assert_holds(truck, 71)

  def test_a_higher_limit_with_no_press_is_applied(self):
    truck = self.engaged()
    truck.limit = 50
    self.settle(truck)
    self.tap(truck, SET_MINUS)
    self.settle(truck)
    truck.limit = 0
    self.settle(truck)
    truck.limit = 65
    self.settle(truck, 3000)
    self.assert_applied(truck, 72)

  def test_the_same_limit_posted_again_under_a_press_is_applied(self):
    # review 14 round 6, Codex: 35, then none, the driver three taps up, and the 35 posted again on the sample of a
    # Set-. The first attempt at this left the set speed where the press put it
    truck = self.engaged(shown=35)
    truck.limit = 35
    self.settle(truck)
    self.assert_applied(truck, 39)
    truck.limit = 0
    self.settle(truck)
    for _ in range(3):
      self.tap(truck, SET_PLUS)
      self.settle(truck, 100)
    self.assert_holds(truck, 42)
    self.tap(truck, SET_MINUS, limit=35)
    self.settle(truck, 3000)
    self.assert_applied(truck, 39)

  def test_the_pcms_set_speed_arriving_with_the_first_limit_is_no_press(self):
    # review 14 round 6, Codex: an engage with no limit, and the PCM's set speed showing only after the guard
    # (frame 70). The planner's sample at frame 75 is the first to show openpilot's target with a value, and the
    # first to show a limit
    late = 70
    truck = Truck(real_sla=True)
    truck.offset, truck.keeps_limit = 1.1, True
    truck.run(40, late + 1, late=late)
    self.assertEqual((truck.target, assist_state(truck)), (40, AssistState.inactive))
    truck.limit = 50
    self.shown = 40
    self.settle(truck, 3000, late=late)
    self.assert_applied(truck, 55)

  def test_a_write_reaching_the_set_speed_late_with_a_new_limit_is_no_press(self):
    # review 14 round 6, Codex: the plan takes 60 ms to reach the helper. A 45 is read while the driver's Set- is
    # down, the release shows first (54, and this state inactive), then the write of the 45 does, on the sample a
    # 65 is read. Nobody pressed against the 65
    truck = self.engaged(plan_delay=6)
    truck.limit = 50
    self.settle(truck)
    self.assert_applied(truck, 55)
    while truck.frame % 5 != 2:
      truck.step(55)
    truck.step(55, SET_MINUS, True)
    truck.run(55, 5)
    truck.limit = 45
    truck.run(55, 4)
    truck.step(54, SET_MINUS, False)
    truck.run(54, 3)
    self.assertEqual((truck.target, assist_state(truck)), (54, AssistState.inactive))
    truck.limit = 65
    self.shown = 54
    self.settle(truck, 3000)
    self.assert_applied(truck, 72)

  def test_the_minimum_set_speed_holds_and_a_new_limit_is_applied_from_it(self):
    # review 14 rounds 5 and 7, Codex; review 15, Grok 2: a 10 mph limit is stored as openpilot's 20 mph minimum
    truck = self.engaged(shown=25)
    truck.limit = 10
    self.settle(truck)
    self.assert_applied(truck, 20)
    self.tap(truck, SET_PLUS)
    self.settle(truck, 100)
    self.tap(truck, SET_MINUS)
    self.settle(truck)
    self.assert_holds(truck, 20)
    truck.limit = 0
    self.settle(truck)
    self.assert_holds(truck, 20)
    self.tap(truck, SET_PLUS, limit=45)   # and a limit newly posted is applied from there as from anywhere
    self.settle(truck, 3000)
    self.assert_applied(truck, 50)

  def test_a_set_minus_from_a_limit_shown_rounded_up_holds(self):
    # review 16, Codex 1: a 75 or 25 mph sign plus 10% is 82.5 or 27.5, read as 82.49999 or 27.49999 and shown as 83 or
    # 28 once written. The tap to 82 (27) read as the driver setting the limit, and the limit was written back over
    # every Set- tap; a held Set- still got through. The others are the signs whose limit rounds the same both ways
    for sign, shows in ((75, 83), (25, 28), (35, 39), (65, 72), (45, 50), (80, 88)):
      with self.subTest(sign=sign):
        truck = self.engaged()
        truck.limit = posted(sign)
        self.settle(truck)
        self.assert_applied(truck, shows)
        for down in (1, 2, 3):
          self.tap(truck, SET_MINUS)
          self.settle(truck, 600)
          self.assert_holds(truck, shows - down)

  def test_setting_the_limit_by_hand_holds_as_the_drivers_set_speed(self):
    # Set+ back onto the limit as it shows is the driver's own set speed: no write, and the next Set- holds too
    for sign, shows in ((75, 83), (25, 28), (65, 72)):
      with self.subTest(sign=sign):
        truck = self.engaged()
        truck.limit = posted(sign)
        self.settle(truck)
        self.assert_applied(truck, shows)
        for mph in (shows - 1, shows, shows - 1):
          self.tap(truck, SET_PLUS if mph == shows else SET_MINUS)
          self.settle(truck, 600)
          self.assert_holds(truck, mph)

  def test_presses_after_a_limit_shown_rounded_up_won_its_sample_hold(self):
    # review 16, Codex 1 as reported: 55 applied, one up at 56, the camera blank, a Set- on the sample a 75 is first
    # posted (the limit is applied: 83), then four more Set- taps, each of which was put back to 83
    truck = self.engaged()
    truck.limit = posted(50)
    self.settle(truck)
    self.tap(truck, SET_PLUS)
    self.settle(truck)
    truck.limit = 0
    self.settle(truck, 3000)
    self.assert_holds(truck, 56)
    self.tap(truck, SET_MINUS, limit=posted(75))
    self.settle(truck, 3000)
    self.assert_applied(truck, 83)
    for mph in (82, 81, 80, 79):
      self.tap(truck, SET_MINUS)
      self.settle(truck, 800)
      self.assert_holds(truck, mph)

  def test_the_minimum_set_speed_does_not_confirm_a_limit_under_it(self):
    # a 15 mph sign (16.5) is written as the 20 mph minimum; a driver who comes back down to 20 has not set the limit
    truck = self.engaged(shown=25)
    truck.limit = posted(15)
    self.settle(truck)
    self.assert_applied(truck, 20)
    self.tap(truck, SET_PLUS)
    self.settle(truck, 600)
    self.assert_holds(truck, 21)
    self.tap(truck, SET_MINUS)
    self.settle(truck, 600)
    self.assert_holds(truck, 20)

  def test_taps_hold_where_the_written_limit_rounds_the_other_way(self):
    # review 17, Codex 1 and 2: an 85 km/h sign with a 7% offset shown in mph (90.95 km/h: the planner's value stores as
    # 90.9, the plan's Float32 as 91.0), a 35 km/h sign with 7% in km/h (37.45), and with 10% (38.5, which the helper
    # stores exactly and ICBM reads as just over). Each tap holds; none is put back by a write
    cases = (
      (False, 1.07, float(np.float32(85 * CV.KPH_TO_MS)) / CV.MPH_TO_MS, 57, (SET_MINUS,) * 4),
      (True, 1.07, 35., 37, (SET_PLUS,) * 4),
      (True, 1.10, 35., 39, (SET_PLUS, SET_MINUS, SET_MINUS)),
    )
    for metric, offset, sign, shows, taps in cases:
      with self.subTest(metric=metric, offset=offset):
        truck = self.engaged(shown=80 if metric else 50, metric=metric)
        truck.offset = offset
        truck.limit = sign
        self.settle(truck)
        self.assertEqual(self.shown, shows)
        for button in taps:
          # the cluster, the state and ICBM's presses: openpilot's own set speed can sit on a half km/h here (38.5),
          # which `target` rounds to the even number
          want = int(self.shown) + (1 if button == SET_PLUS else -1)
          self.tap(truck, button)
          self.settle(truck, 700)
          self.assertEqual((self.shown, assist_state(truck)), (want, AssistState.inactive))
          self.assertFalse(truck.increased or truck.decreased)
