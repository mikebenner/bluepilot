"""expedition-sp: crash reporting is off on this branch even though it is a BluePilot build."""
import unittest
from unittest import mock

from openpilot.common import bluepilot
from openpilot.common.bluepilot import CrashReporting


class TestCrashReportingSwitch(unittest.TestCase):
  def test_off_by_default_on_this_branch(self):
    self.assertFalse(bluepilot.CRASH_REPORTING)

  def test_nothing_loads_or_starts_while_it_is_off(self):
    with mock.patch.object(bluepilot, "is_bluepilot", return_value=True), \
         mock.patch.object(bluepilot.importlib, "import_module") as import_module:
      reporting = CrashReporting()
      self.assertFalse(reporting.init("SELFDRIVE"))
      self.assertFalse(reporting.capture_exception())
      import_module.assert_not_called()

  def test_loads_once_switched_on(self):
    with mock.patch.object(bluepilot, "is_bluepilot", return_value=True), \
         mock.patch.object(bluepilot, "CRASH_REPORTING", True), \
         mock.patch.object(bluepilot.importlib, "import_module") as import_module:
      CrashReporting().init("SELFDRIVE")
      import_module.assert_called_once_with("openpilot.bluepilot.system.sentry")


if __name__ == "__main__":
  unittest.main()
