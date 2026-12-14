"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import numpy as np

from openpilot.common.realtime import DT_MDL
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.modeld_v2.blendful import Blendful
from openpilot.sunnypilot.modeld_v2.constants import ModelConstants

X = np.array(ModelConstants.X_IDXS)
BUILD, RELEASE = 0.5, 2.0


def frame(center=0.0, plan=0.0, k=0.0, probs=(0.9, 0.9), stds=(0.1, 0.1), width=3.5):
  road = k * X ** 2 / 2
  lines = np.zeros((1, 4, 33, 2))
  lane_stds = np.ones((1, 4, 33, 2))
  for i, off in enumerate((-1.5 * width, -width / 2, width / 2, 1.5 * width)):
    lines[0, i, :, 0] = road + center + off
  lane_stds[0, 1, :, 0], lane_stds[0, 2, :, 0] = stds
  lane_probs = np.zeros((1, 8))
  lane_probs[0, 3], lane_probs[0, 5] = probs
  path = np.zeros((1, 33, 3))
  path[0, :, 0] = X
  path[0, :, 1] = road + plan * np.clip(X / 10, 0, 1)
  return {'lane_lines': lines, 'lane_lines_stds': lane_stds, 'lane_lines_prob': lane_probs, 'plan': path}


def drive(bf, seconds, v=20.0, k=0.0, **kw):
  out = [bf.update(frame(k=k, **kw), v, True, k) for _ in range(int(seconds / DT_MDL))]
  return np.array(out) * v ** 2  # m/s^2


class TestBlendful(OpenpilotTestCase):
  def setup_method(self):
    self.bf = Blendful()

  def test_centered_adds_nothing(self):
    push = drive(self.bf, 5.0)
    assert self.bf.trust > 0.9
    assert np.abs(push).max() < 1e-3

  def test_pulls_toward_lane_center(self):
    push = drive(self.bf, 5.0, center=0.5)
    assert push[-1] > 0.02  # + y side, where the lane center is
    assert self.bf.trust > 0.9
    assert np.all(np.diff(push) <= BUILD * DT_MDL + 1e-9)

  def test_flipping_sides_builds_slowly(self):
    k = 0.002  # 0.8 m/s^2 at 20 m/s
    drive(self.bf, 5.0, k=k, center=0.5)
    push = drive(self.bf, 5.0, k=k, center=-0.5)
    rate = np.diff(push) / DT_MDL
    assert push[-1] < 0
    assert np.all(rate >= -RELEASE - 1e-6)
    assert np.all(rate[push[:-1] <= 0] >= -BUILD - 1e-6)  # once past zero it builds
    crossing = push[1:][(push[:-1] > 0) & (push[1:] <= 0)]
    assert len(crossing) and np.all(crossing >= -BUILD * DT_MDL - 1e-9)

  def test_weak_lines_drive_laneless(self):
    clear = drive(Blendful(), 5.0, center=0.5)[-1]
    faint = Blendful()
    push = drive(faint, 5.0, center=0.5, probs=(0.1, 0.1))
    assert faint.trust < 0.25 and abs(push[-1]) < 0.25 * clear  # faint lines = trust and push scale down
    blurry = Blendful()
    push = drive(blurry, 5.0, center=0.5, stds=(0.8, 0.8))
    assert blurry.trust == 0.0 and np.abs(push).max() < 1e-6  # lines too uncertain = laneless

  def test_lone_line_holds_through_a_blink_in_a_curve(self):
    k, v = 1 / 20, 6.0
    drive(self.bf, 6.0, v=v, k=k, plan=0.4, probs=(0.9, 0.05))
    before = self.bf.trust
    drive(self.bf, 0.25, v=v, k=k, plan=0.4, probs=(0.1, 0.05), stds=(1.0, 0.1))
    bottom = self.bf.trust
    drive(self.bf, 2.0, v=v, k=k, plan=0.4, probs=(0.9, 0.05))
    assert before > 0.5
    assert bottom > 0.5 * before  # keeps latched through flicker
    assert self.bf.trust > 0.85 * before

  def test_lone_line_in_a_narrow_lane_stays_centered(self):
    k = 0.002  # 0.8 m/s^2 at 20 m/s: one line has full weight
    drive(self.bf, 5.0, k=k, width=2.5)
    push = drive(self.bf, 5.0, k=k, width=2.5, probs=(0.05, 0.9))
    assert self.bf.trust > 0.8
    assert np.abs(push).max() < 0.01

  def test_lone_line_does_not_use_the_last_roads_wider_lane(self):
    k = 0.002
    drive(self.bf, 5.0, k=k, width=3.5)
    push = drive(self.bf, 5.0, k=k, width=2.8, probs=(0.9, 0.05))
    assert self.bf.trust > 0.8
    assert np.abs(push).max() < 0.05  # while the drawn width settles; 0.35 if the learned one were kept
    assert np.abs(push[-20:]).max() < 0.005

  def test_lone_line_keeps_the_learned_width_when_the_other_is_drawn_too_far_out(self):
    k = 0.002
    drive(self.bf, 5.0, k=k, width=3.0)
    drive(self.bf, 3.0, k=k, width=3.0, probs=(0.9, 0.05))
    # the left line stays at -1.5 m, the faint right one jumps from 1.5 to 2.8 m
    push = drive(self.bf, 5.0, k=k, width=4.3, center=0.65, probs=(0.9, 0.05))
    assert self.bf.trust > 0.8
    assert np.abs(push).max() < 0.06  # only the faint line's own small weight; 0.4 if its width were used

  def test_lone_line_does_not_use_the_last_roads_narrower_lane(self):
    k = 0.002
    drive(self.bf, 30.0, k=k, width=2.4)
    push = drive(self.bf, 5.0, k=k, width=2.8, probs=(0.9, 0.05))
    assert self.bf.trust > 0.8
    assert np.abs(push).max() < 0.02

  def test_width_in_use_is_the_one_shown(self):
    drive(self.bf, 5.0, width=3.5)
    drive(self.bf, 5.0, width=2.6, probs=(0.9, 0.05))
    assert abs(self.bf.width - 2.6) < 1e-3
    assert self.bf.lane_width.x > 3.4  # still the learned one

  def test_lone_line_keeps_the_learned_width_when_the_other_is_drawn_on_top_of_it(self):  # a fork, a faded edge
    k = 0.002
    drive(self.bf, 5.0, k=k, width=3.5)
    for gap in (1.5, 0.0, -1.0):  # the left line stays put, the faint right one collapses onto it or crosses
      push = drive(self.bf, 3.0, k=k, width=gap, center=(gap - 3.5) / 2, probs=(0.9, 0.05))
      assert abs(self.bf.width - self.bf.lane_width.x) < 0.01
      assert abs(push[-1]) < 0.2  # only the faint line's own small weight; over 0.35 if its width were used

  def test_lone_line_aim_does_not_follow_a_flickering_line(self):
    k = 0.002
    drive(self.bf, 5.0, k=k, width=3.5)
    widths = []
    for i in range(200):
      width = 2.6 if i % 2 else 3.6
      self.bf.update(frame(k=k, width=width, center=(width - 3.5) / 2, probs=(0.9, 0.05)), 20.0, True, k)
      widths.append(self.bf.width)
    assert np.abs(np.diff(widths[100:])).max() < 0.1  # 0.9 m from frame to frame unfiltered

  def test_lone_line_keeps_the_learned_width_when_the_other_does_not_run_along_it(self):  # a gore, no line at all
    for k in (0.002, -0.002):
      self.bf = Blendful()
      drive(self.bf, 6.0, k=k)
      f = frame(k=k, probs=(0.9, 0.0), stds=(0.1, 0.8))
      f['lane_lines'][0, 2, :, 0] = 0.0
      push = np.array([self.bf.update(f, 20.0, True, k) for _ in range(100)]) * 400
      assert abs(self.bf.width - self.bf.lane_width.x) < 0.01
      assert np.abs(push).max() < 0.02

  def test_lone_line_lets_go_of_a_narrow_width_fast(self):
    k = 0.002
    drive(self.bf, 5.0, k=k, width=3.5)
    drive(self.bf, 5.0, k=k, width=2.6, center=-0.45, probs=(0.9, 0.05))
    assert abs(self.bf.width - 2.6) < 0.01
    drive(self.bf, 0.3, k=k, width=3.5, probs=(0.9, 0.05))
    assert self.bf.width > 3.3

  def test_yields_as_before_when_two_lines_close_in_under_a_swerve(self):  # review round 1
    k = 0.00015
    drive(self.bf, 10.0, k=k)
    for x in np.r_[np.linspace(0.0, 1.0, 40), np.ones(40)]:
      f = frame(k=k, plan=0.16 * x, center=-0.25 * x, width=3.5 - 1.1 * x, stds=(0.19, 0.08))
      push = self.bf.update(f, 20.0, True, k) * 400
    assert self.bf.going_around
    assert self.bf.trust < 0.05
    assert abs(push) < 0.02

  def test_a_line_that_is_not_a_number_does_not_stay(self):
    drive(self.bf, 5.0)
    f = frame(probs=(0.9, 0.05))
    f['lane_lines'][0, 2, :, 0] = np.nan
    assert self.bf.update(f, 20.0, True, 0.0) == 0.0
    push = drive(self.bf, 3.0, center=0.5)
    assert np.all(np.isfinite(push)) and push[-1] > 0.0

  def test_yields_when_the_hidden_line_is_drawn_toward_the_swerve(self):
    # a cyclist hides the right edge: it is drawn 0.5 m closer while the model plans 0.5 m to the left, away from it
    drive(self.bf, 20.0)
    push = drive(self.bf, 5.0, width=3.0, center=-0.25, plan=-0.5, probs=(0.9, 0.05))
    assert self.bf.going_around
    assert self.bf.trust < 0.1
    assert push.max() < 0.05  # never pulls back toward the cyclist

  def test_yields_when_the_model_goes_around(self):
    drive(self.bf, 6.0)
    push = drive(self.bf, 3.0, plan=0.8)
    assert self.bf.going_around
    assert self.bf.trust < 0.05
    assert abs(push[-1]) < 0.01

  def test_fit_does_not_grow_while_trust_falls(self):
    drive(self.bf, 5.0, center=0.3)
    for i in range(40):
      dk, trust = self.bf.dk, self.bf.trust
      p = 0.9 - 0.02 * i
      self.bf.update(frame(center=0.3, plan=-0.02 * i, probs=(p, p)), 20.0, True, 0.0)
      if self.bf.trust < trust:
        assert abs(self.bf.dk) <= abs(dk) + 1e-12

  def test_toggle_off_returns_zero_and_resets(self):
    drive(self.bf, 5.0, center=0.5)
    assert self.bf.curvature != 0.0
    assert self.bf.update(frame(center=0.5), 20.0, True, 0.0, enabled=False) == 0.0
    assert self.bf.curvature == 0.0 and self.bf.trust == 0.0

  def test_fades_below_min_speed(self):
    drive(self.bf, 5.0, v=10.0, center=0.5)
    start = self.bf.curvature
    out = np.array([self.bf.update(frame(center=0.5), 4.0, True, 0.0) for _ in range(100)])
    assert self.bf.trust == 0.0
    assert abs(out[0]) < abs(start)
    assert abs(out[-1]) < 1e-6
