"""Report Firmware Status in the comma four's Vehicle panel: shown for Fords only; slide to confirm, send off the UI
thread, then a dialog with the outcome. No window: fonts and textures are stubbed, and nothing is sent."""
# Truck: BluePilot #408/#524's test file without its comma 3X class (TestFwStatusButton), whose button is not ported.
# Its setUp moved into the comma four class; the comma four test bodies are upstream's, unchanged.
from unittest import mock

import raylib_nb as rl

from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.system.ui.lib.application import gui_app


class TestFwStatusButtonMici(OpenpilotTestCase):
  """The comma four button in its Vehicle panel: a big button, a slide-to-confirm, then a dialog."""

  def setUp(self):
    from openpilot.selfdrive.ui.ui_state import ui_state
    self.ui_state = ui_state
    self.pushed = []
    for patch in (mock.patch.object(gui_app, "font", return_value=rl.Font()),
                  mock.patch.object(gui_app, "texture", return_value=rl.Texture()),
                  mock.patch.object(gui_app, "push_widget", side_effect=self.pushed.append),
                  mock.patch.object(ui_state, "params", Params()),
                  mock.patch.object(ui_state, "update_params"),
                  # Truck: the truck's guard keeps every press's outcome (report.save_last); a test writes none
                  mock.patch("openpilot.bluepilot.system.fw_status.report.save_last"),
                  mock.patch("raylib_nb.get_time", return_value=0.0)):
      patch.start()
      self.addCleanup(patch.stop)

  def _layout(self, brand):
    from opendbc.car.structs import car
    from openpilot.selfdrive.ui.bp.mici.layouts.settings.vehicle_mici import VehicleLayoutMici
    CP = None
    if brand is not None:
      CP = car.CarParams.new_message()
      CP.brand = brand
    self.CP = CP
    patch = mock.patch.object(self.ui_state, "CP", CP)
    patch.start()
    self.addCleanup(patch.stop)
    return VehicleLayoutMici()

  def test_in_the_vehicle_section_for_fords_only(self):
    for brand, shown in (("ford", True), ("toyota", False), (None, False)):
      with self.subTest(brand=brand):
        layout = self._layout(brand)
        self.assertTrue(layout.fw_report_btn in layout._scroller._items, "Firmware report button is missing from Vehicle")
        self.assertEqual(layout.fw_report_btn.is_visible, shown)

  def test_confirm_sends_on_a_thread_then_shows_the_outcome(self):
    from openpilot.selfdrive.ui.mici.widgets.dialog import BigDialog
    layout = self._layout("ford")
    with mock.patch("openpilot.bluepilot.system.fw_status.report.report_now", return_value=(True, "Sent. Thank you!")) as report_now:
      layout._report_fw_status()
      confirm = self.pushed.pop()
      layout.fw_report_btn._long_press_callback()  # holding the button says what's sent
      details = " ".join(c.value for c in self.pushed.pop()._scroller._items)
      self.assertTrue("first 12 characters of the VIN" in details, details)
      confirm._confirm_callback()
      self.assertFalse(layout.fw_report_btn.enabled)  # busy while sending
      layout._fw_report_thread.join(5)
      layout._check_fw_report_done()
    report_now.assert_called_once()
    self.assertIsNone(layout._fw_report_thread)
    self.assertTrue(layout.fw_report_btn.enabled)
    self.assertIsInstance(self.pushed.pop(), BigDialog)

  def test_a_failed_send_shows_why(self):
    from openpilot.selfdrive.ui.mici.widgets.dialog import SettingDescriptionDialog
    layout = self._layout("ford")
    message = "Not sent: no internet (ConnectionError). Press Report again when the device is online."
    with mock.patch("openpilot.bluepilot.system.fw_status.report.report_now", return_value=(False, message)):
      layout._report_fw_status()
      self.pushed.pop()._confirm_callback()
      layout._fw_report_thread.join(5)
      layout._check_fw_report_done()
    self.assertIsInstance(self.pushed.pop(), SettingDescriptionDialog)

  def test_cancel_sends_nothing(self):
    layout = self._layout("ford")
    with mock.patch("openpilot.bluepilot.system.fw_status.report.report_now") as report_now:
      layout._report_fw_status()
      self.pushed.pop()  # backed out of the slider: its callback never runs
    self.assertIsNone(layout._fw_report_thread)
    report_now.assert_not_called()

  # Truck: not upstream's. The slide goes through the truck's guard (fw_status/truck_guard.py).
  def test_a_slide_without_the_steering_numbers_sends_nothing(self):
    from opendbc.car.structs import car
    from openpilot.bluepilot.system.fw_status import report, truck_guard
    msg = car.CarParams.new_message()
    msg.brand = "ford"
    msg.carFw = [{"ecu": "eps", "fwVersion": b"ML3V-14D003-BD", "address": 0x730, "brand": "mazda", "request": [b"\x22\xf1\x88"]}]
    Params().put("CarParams", msg.to_bytes())  # this boot's answers: the strategy alone, as the truck's logs hold today
    layout = self._layout("ford")
    with mock.patch("requests.post") as post, mock.patch.object(report, "_build_info", return_value={}), \
         mock.patch.object(report, "save_last") as save_last:
      post.return_value.status_code = 200
      layout._report_fw_status()
      self.pushed.pop()._confirm_callback()
      layout._fw_report_thread.join(5)
    post.assert_not_called()
    self.assertEqual(layout._fw_report_result, (False, truck_guard.NO_NUMBERS))
    save_last.assert_called_once_with(False, truck_guard.NO_NUMBERS)  # the refusal is kept for a later look over SSH

  # Truck: not upstream's. A report that may have arrived is not called "not sent" on the button or the page.
  def test_an_unconfirmed_send_is_not_called_not_sent(self):
    from openpilot.selfdrive.ui.bp.mici.layouts.settings import vehicle_mici
    cases = {"Not sent: no internet (ReadTimeout). Press Report again when the device is online.": "not confirmed",
             "Not sent: the server answered 503. Press Report again later.": "not confirmed",
             "Not sent: no internet (ConnectionError). Press Report again when the device is online.": "not sent"}
    for upstreams, heading in cases.items():
      with self.subTest(upstreams=upstreams):
        layout = self._layout("ford")
        with mock.patch.object(vehicle_mici.fw_status_truck_guard, "_press",
                               side_effect=lambda params, post, text=upstreams:
                                 (False, vehicle_mici.fw_status_truck_guard.unconfirmed(text) or text)), \
             mock.patch.object(vehicle_mici, "SettingDescriptionDialog") as dialog:
          layout._report_fw_status()
          self.pushed.pop()._confirm_callback()
          layout._fw_report_thread.join(5)
          layout._check_fw_report_done()
        self.assertEqual(dialog.call_args.args[0], heading)
        self.assertEqual(dialog.call_args.args[1].startswith("Not confirmed"), heading == "not confirmed")
