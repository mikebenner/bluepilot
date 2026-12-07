"""Truck: Report Firmware Status sends nothing when the steering module's data file or calibration is missing.

Not upstream's. The report exists to carry the steering module's three part numbers (report.py). On this truck the
module does not answer every query that starts with tester present, as the two new reads (F10A, F124) do, and
CarParamsCache keeps the first query's answers until the device reboots. Upstream's report_now would then send the
dongle ID and the 12 VIN characters with two empty numbers, and say "Sent". Through this guard that press sends
nothing and says what to do. Every other case is upstream's report_now, unchanged.
"""
from openpilot.bluepilot.system.fw_status import report

NO_NUMBERS = ("Not sent: the steering module didn't answer all of its part numbers on this start. " +
              "Reboot the device, turn the car on, then report again.")


class _ReadOnce:
  """The params with CarParams read once, so that what the guard checked is what report_now sends."""
  def __init__(self, params):
    self._params = params
    self._car_params = params.get("CarParams")

  def get(self, key):
    return self._car_params if key == "CarParams" else self._params.get(key)


def numbers_missing(CP) -> bool:
  """True for a car upstream would report (report.blocker) whose steering data file or calibration is empty."""
  if report.blocker(CP) is not None:
    return False  # upstream's own refusals keep their text
  pscm = report.pscm_numbers(list(CP.carFw))
  return not (pscm["dataFile"] and pscm["calibration"])


def report_now(params=None, post=None) -> tuple[bool, str]:
  """The button's work on the truck: upstream's report_now, unless the report would lack those numbers."""
  try:
    if params is None:
      from openpilot.common.params import Params
      params = Params()
    params = _ReadOnce(params)
    refuse = numbers_missing(report.load_car_params(params))
  except Exception as e:  # can't tell what would be sent: send nothing
    try:
      from openpilot.common.swaglog import cloudlog
      cloudlog.exception("Truck: firmware status guard failed")
    except Exception:
      pass
    return False, f"Not sent: {type(e).__name__}. Press Report again later."
  if refuse:
    return False, NO_NUMBERS
  return report.report_now(params, post=post)
