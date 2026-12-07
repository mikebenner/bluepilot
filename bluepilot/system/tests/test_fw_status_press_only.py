"""Truck: Report Firmware Status sends only when the comma four's slider is confirmed, with crash reporting off."""
# Truck: not upstream's. The owner approved a send on a press and nothing else, so a later merge that adds a second
# sender (a process, a timer, another button, a call at start-up) has to fail here before it reaches the truck.
import ast
import subprocess
import sys
import unittest

from openpilot.common import bluepilot
from openpilot.common.basedir import BASEDIR

REPORT = "bluepilot/system/fw_status/report.py"
BUTTON = "openpilot/selfdrive/ui/bp/mici/layouts/settings/vehicle_mici.py"
GUARD = "bluepilot/system/fw_status/truck_guard.py"  # the truck's refusal of a report without the steering numbers
PACKAGE = {"bluepilot/system/fw_status/__init__.py", REPORT, GUARD}
# every file that may name the report: the package, the one button, and their tests
ALLOWED = PACKAGE | {
  BUTTON,
  "bluepilot/system/tests/test_fw_status_press_only.py",
  "bluepilot/system/tests/test_fw_status_report.py",
  "bluepilot/system/tests/test_fw_status_truck_guard.py",
  "openpilot/selfdrive/ui/bp/tests/test_fw_status_button.py",
}
# how many calls of each function a file may hold: one send, made by report_now, which the guard alone calls, which
# the button alone calls
CALLS = {
  REPORT: {"send": 1, "report_now": 0},
  GUARD: {"send": 0, "report_now": 1},
  BUTTON: {"send": 0, "report_now": 1},
}


def git(*args: str) -> set[str]:
  return set(subprocess.check_output(["git", *args], cwd=BASEDIR, text=True).split("\0")) - {""}


def calls(path: str) -> dict[str, int]:
  """How often each function name is called in a file, as a bare name or as an attribute."""
  with open(f"{BASEDIR}/{path}") as f:
    tree = ast.parse(f.read())
  out: dict[str, int] = {}
  for node in ast.walk(tree):
    if isinstance(node, ast.Call):
      name = node.func.id if isinstance(node.func, ast.Name) else getattr(node.func, "attr", "")
      out[name] = out.get(name, 0) + 1
  return out


class TestFwStatusPressOnly(unittest.TestCase):
  def test_crash_reporting_stays_off(self):
    self.assertFalse(bluepilot.CRASH_REPORTING)

  def test_only_the_button_and_its_tests_name_the_report(self):
    # tracked or not, any text file: a process list, a script and a service file count as much as Python
    naming = git("grep", "-z", "-l", "-I", "--untracked", "-e", "fw_status")
    self.assertEqual(naming - ALLOWED, set(), "a file outside the button and its tests names the firmware report")

  def test_the_package_holds_the_report_and_its_guard_alone(self):
    # a module inside the package can import the report without naming the package
    files = git("ls-files", "-z", "--cached", "--others", "--exclude-standard", "--", "bluepilot/system/fw_status")
    self.assertEqual(files, PACKAGE)
    with open(f"{BASEDIR}/bluepilot/system/fw_status/__init__.py") as f:
      self.assertEqual(f.read(), "", "importing the package must run nothing")

  def test_one_send_and_one_caller(self):
    for path, expected in CALLS.items():
      found = calls(path)
      for name, count in expected.items():
        with self.subTest(file=path, call=name):
          self.assertEqual(found.get(name, 0), count)

  def test_importing_the_report_and_its_guard_starts_nothing(self):
    code = "; ".join([
      "import sys, threading",
      "import openpilot.bluepilot.system.fw_status.report, openpilot.bluepilot.system.fw_status.truck_guard",
      "assert 'sentry_sdk' not in sys.modules, 'crash client loaded'",
      "assert 'openpilot.bluepilot.system.sentry' not in sys.modules, 'crash reporting loaded'",
      "assert threading.active_count() == 1, 'a thread was started'",
    ])
    done = subprocess.run([sys.executable, "-c", code], cwd=BASEDIR, capture_output=True, text=True)
    self.assertEqual(done.returncode, 0, done.stderr[-500:])


if __name__ == "__main__":
  unittest.main()
