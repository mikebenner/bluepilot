"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from pathlib import Path

from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.selfdrive.controls.controlsd_ext import ControlsExt
from opendbc.bluepilot_lateral.core.values_ext import BP_LATERAL_PARAMS
from opendbc.bluepilot_lateral.params.manifest import params_keys_lines

PARAMS_KEYS_H = Path(__file__).resolve().parents[4] / "common" / "params_keys.h"


def _published(params) -> dict[str, bytes]:
  ext = ControlsExt.__new__(ControlsExt)  # read_lateral_params only needs params and the log set
  ext.params = params
  ext._bp_unknown_keys_logged = set()
  return {e["key"]: e["value"] for e in ext.read_lateral_params()}


class _Written:
  """Params with some keys written. Writes inside the test's isolated params directory did not
  persist on a device, so written values are layered over Params instead of put()."""
  def __init__(self, params: Params, **written):
    self._params, self._written = params, written

  def get(self, key, return_default=False):
    return self._written[key] if key in self._written else self._params.get(key, return_default=return_default)


class TestReadLateralParams(OpenpilotTestCase):
  """BluePilot (#6): the Ford lateral gets the value the settings UI shows, including for a param
  that was never written on the device."""

  def setup_method(self):
    self.params = Params()
    for key in BP_LATERAL_PARAMS:
      self.params.remove(key)

  def test_unset_keys_publish_the_registry_default(self):
    published = _published(self.params)
    self.assertEqual(set(published), set(BP_LATERAL_PARAMS))
    self.assertEqual(published["enable_human_turn_detection_curv"], b"1")
    self.assertEqual(published["LC_PID_gain_UI_curv"], b"1.0")

  def test_decided_defaults(self):
    self.assertTrue(self.params.get("enable_human_turn_detection_curv", return_default=True))
    self.assertEqual(self.params.get("LC_PID_gain_UI_curv", return_default=True), 1.0)

  def test_written_value_wins(self):
    published = _published(_Written(self.params, LC_PID_gain_UI_curv=2.5, enable_human_turn_detection_curv=False))
    self.assertEqual(published["LC_PID_gain_UI_curv"], b"2.5")
    self.assertEqual(published["enable_human_turn_detection_curv"], b"0")


def _bluepilot_block(text: str) -> set[str]:
  """The entries under params_keys.h's BluePilot comment, up to the next blank line or the map's end."""
  lines = text.splitlines()
  start = next(i for i, line in enumerate(lines) if line.strip().startswith("// BluePilot Ford lateral control"))
  block = set()
  for line in lines[start + 1:]:
    entry = line.strip()
    if not entry or entry == "};":
      break
    if entry.startswith("{"):
      block.add(" ".join(entry.split()))
  return block


class TestParamsKeysMatchManifest(OpenpilotTestCase):
  """BluePilot's params_keys.h entries are the library manifest's, both ways: every setting registered
  with its type and default, and nothing the manifest dropped."""

  def test_block_matches_manifest(self):
    block = _bluepilot_block(PARAMS_KEYS_H.read_text())
    manifest = {" ".join(line.split()) for line in params_keys_lines()}
    self.assertEqual(block, manifest, "paste the lines `python -m opendbc.bluepilot_lateral.params.manifest` prints")


class TestPublishedParams(OpenpilotTestCase):
  def _ext(self, params):
    ext = ControlsExt.__new__(ControlsExt)
    ext.params = params
    ext._bp_unknown_keys_logged = set()
    return ext

  def test_publishes_what_read_lateral_params_returns(self):
    published = {e["key"]: e["value"] for e in self._ext(Params()).published_params()}
    self.assertTrue(set(BP_LATERAL_PARAMS) <= set(published))

  def test_reads_are_cached_between_refreshes(self):
    calls = []

    class Counting(_Written):
      def get(self, key, return_default=False):
        calls.append(key)
        return super().get(key, return_default=return_default)

    ext = self._ext(Counting(Params()))
    first = ext.published_params()
    n = len(calls)
    for _ in range(20):
      self.assertIs(ext.published_params(), first)
    self.assertEqual(len(calls), n)
    ext._bp_params_cache_time -= 1.0
    ext.published_params()
    self.assertEqual(len(calls), 2 * n)

  def test_long_settings_reach_the_car_code(self):
    from opendbc.sunnypilot.car.ford.bluepilot.longitudinal_ext import BPX_LONG_PARAMS
    from opendbc.sunnypilot.car.ford.bluepilot.published import published_bool
    from openpilot.cereal import custom
    CC_SP = custom.CarControlSP.new_message()
    CC_SP.params = self._ext(Params()).published_params()
    self.assertFalse(published_bool(CC_SP, "disable_BP_long_UI", BPX_LONG_PARAMS))
    CC_SP = custom.CarControlSP.new_message()
    CC_SP.params = self._ext(_Written(Params(), disable_BP_long_UI=True)).published_params()
    self.assertTrue(published_bool(CC_SP, "disable_BP_long_UI", BPX_LONG_PARAMS))
    self.assertFalse(published_bool(CC_SP, "disable_downhill_comp_UI", BPX_LONG_PARAMS))

  def test_hands_free_cluster_setting_reaches_the_car_code(self):
    from opendbc.sunnypilot.car.ford.bluepilot.hud_ext import HUD_PARAMS
    from opendbc.sunnypilot.car.ford.bluepilot.published import published_bool
    from openpilot.cereal import custom
    CC_SP = custom.CarControlSP.new_message()
    CC_SP.params = self._ext(_Written(Params(), send_hands_free_cluster_msg=True)).published_params()
    self.assertTrue(published_bool(CC_SP, "send_hands_free_cluster_msg", HUD_PARAMS))

  def test_wheel_vibration_setting_reaches_the_car_code(self):
    from opendbc.sunnypilot.car.ford.bluepilot.wheel_alert_ext import WHEEL_ALERT_PARAMS
    from opendbc.sunnypilot.car.ford.bluepilot.published import published_bool
    from openpilot.cereal import custom
    CC_SP = custom.CarControlSP.new_message()
    CC_SP.params = self._ext(Params()).published_params()
    self.assertFalse(published_bool(CC_SP, "send_wheel_vibration_alerts", WHEEL_ALERT_PARAMS))
    CC_SP = custom.CarControlSP.new_message()
    CC_SP.params = self._ext(_Written(Params(), send_wheel_vibration_alerts=True)).published_params()
    self.assertTrue(published_bool(CC_SP, "send_wheel_vibration_alerts", WHEEL_ALERT_PARAMS))


class TestHudAudibleAlert(OpenpilotTestCase):
  def test_every_selfdrive_sound_can_be_assigned_to_car_control(self):
    """The real message types, as controlsd uses them: a reader on one side, a builder on the other."""
    import openpilot.cereal.messaging as messaging
    from openpilot.cereal import log
    from opendbc.car import structs
    car_sounds = set(structs.CarControl.HUDControl.AudibleAlert.schema.enumerants)
    for name in log.SelfdriveState.AudibleAlert.schema.enumerants:
      ss = messaging.new_message('selfdriveState')
      ss.selfdriveState.alertSound = name
      CC = structs.CarControl.new_message()
      CC.hudControl.audibleAlert = ControlsExt.hud_audible_alert(ss.as_reader().selfdriveState.alertSound)
      expected = "warningImmediate" if name.startswith("warningImmediate") else (name if name in car_sounds else "none")
      self.assertEqual(str(CC.hudControl.audibleAlert), expected)

  def test_only_the_sounds_the_car_has_no_use_for_become_none(self):
    """A sound renamed on one side must not drop out silently: the names that map to none are listed here."""
    import openpilot.cereal.messaging as messaging
    from openpilot.cereal import log
    dropped = set()
    for name in log.SelfdriveState.AudibleAlert.schema.enumerants:
      ss = messaging.new_message('selfdriveState')
      ss.selfdriveState.alertSound = name
      if ControlsExt.hud_audible_alert(ss.as_reader().selfdriveState.alertSound) == "none":
        dropped.add(name)
    self.assertEqual(dropped, {"none", "preAlert", "complete"})

  def test_both_immediate_warnings_are_the_cars_critical_wheel_alert(self):
    """A controls mismatch and a distracted driver's last warning: high vibration and the cluster's chime."""
    import openpilot.cereal.messaging as messaging
    from opendbc.car import structs
    from opendbc.sunnypilot.car.ford.bluepilot import wheel_alert_ext
    for name in ("warningImmediateSystem", "warningImmediateUser", "warningSoft"):
      with self.subTest(sound=name):
        ss = messaging.new_message('selfdriveState')
        ss.selfdriveState.alertSound = name
        CC = structs.CarControl.new_message()
        CC.hudControl.visualAlert = "steerRequired"
        CC.hudControl.audibleAlert = ControlsExt.hud_audible_alert(ss.as_reader().selfdriveState.alertSound)
        level, _ = wheel_alert_ext.wanted(CC.hudControl.as_reader())
        self.assertEqual(level, wheel_alert_ext.CRITICAL)

  def test_a_number_without_a_name_becomes_none(self):
    """Seen in a real drive log: reading such a value's name raises RuntimeError("Member was null")."""
    import openpilot.cereal.messaging as messaging
    for raw in (12, 200, 65535):
      ss = messaging.new_message('selfdriveState')
      ss.selfdriveState.alertSound = raw
      self.assertEqual(ControlsExt.hud_audible_alert(ss.as_reader().selfdriveState.alertSound), "none")
