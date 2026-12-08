"""Truck: Report Firmware Status sends nothing when one of the steering module's three part numbers is missing.

Not upstream's. The report exists to carry the steering module's three part numbers (report.py). On this truck the
module does not answer every query that starts with tester present, as the two new reads (F10A, F124) do, and
CarParamsCache keeps the first query's answers until the device reboots. Upstream's report_now would then send the
dongle ID and the 12 VIN characters with two empty numbers, and say "Sent". Through this guard that press sends
nothing and says what to do. Every other case is upstream's report_now, with three additions that send nothing more:
a redirect from the server is not followed,
where upstream says "Not sent" although the report may be on the server, the text says so, and every press leaves
its outcome in upstream's last.json, a refused one included.
"""
import re

from openpilot.bluepilot.system.fw_status import report

NO_NUMBERS = ("Not sent: the steering module didn't answer all of its part numbers on this start. " +
              "Reboot the device, turn the car on, then report again.")
UNCONFIRMED = "Not confirmed: {}. The report may have arrived; pressing Report again may send it a second time."
# Upstream's send (report.py) gives the guard a text and nothing else: the class name of what the post raised, or the
# status the server answered. These are the ones after which the report may be on the server all the same: the
# connection opened and no answer came in time, an answer that began and was cut short or could not be decoded (the
# server answers only after it has the report), and a 5xx, which a gateway gives after it took the report. Every
# other name keeps upstream's "Not sent". ConnectTimeout: the connection never opened. ConnectionError: requests
# raises it for a failed name lookup, a refused connection and no route, and also for a connection dropped after the
# report went up; the name does not tell those apart, so that last case still reads "Not sent".
_AFTER_THE_UPLOAD = {
  "ReadTimeout": "no answer came in time",
  "ChunkedEncodingError": "the server's answer was cut short",
  "ContentDecodingError": "the server's answer could not be read",
}
_RAISED = re.compile(r"Not sent: no internet \((\w+)\)\. Press Report again when the device is online\.")
_SERVER_ERROR = re.compile(r"Not sent: the server answered (5\d\d)\. Press Report again later\.")


class _ReadOnce:
  """The params with CarParams read once, so that what the guard checked is what report_now sends."""
  def __init__(self, params):
    self._params = params
    self._car_params = params.get("CarParams")

  def get(self, key):
    return self._car_params if key == "CarParams" else self._params.get(key)


def numbers_missing(CP) -> bool:
  """True for a car upstream would report (report.blocker) with a steering part number missing: strategy, data file
  or calibration."""
  if report.blocker(CP) is not None:
    return False  # upstream's own refusals keep their text
  pscm = report.pscm_numbers(list(CP.carFw))
  return not (pscm["strategy"] and pscm["dataFile"] and pscm["calibration"])


def unconfirmed(message: str) -> str | None:
  """What to show in place of one of upstream's "Not sent" texts when the report may have arrived, else None."""
  if (raised := _RAISED.fullmatch(message)) is not None and raised.group(1) in _AFTER_THE_UPLOAD:
    return UNCONFIRMED.format(f"{_AFTER_THE_UPLOAD[raised.group(1)]} ({raised.group(1)})")
  if (answered := _SERVER_ERROR.fullmatch(message)) is not None:
    return UNCONFIRMED.format(f"the server answered {answered.group(1)}")
  return None


def heading(message: str) -> str:
  """The short word the button and the outcome page show over a failed press's text."""
  return "not confirmed" if message.startswith("Not confirmed") else "not sent"


def _press(params, post) -> tuple[bool, str]:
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
  if post is None:
    # A redirect is not followed. requests would post the report again to wherever a 307 or 308 points, and after a
    # 301, 302 or 303 it fetches the new page and upstream reads that page's 200 as "Sent". Not followed, the answer
    # reaches upstream as its status: "Not sent: the server answered 302".
    import functools
    import requests
    post = functools.partial(requests.post, allow_redirects=False)
  sent, message = report.report_now(params, post=post)
  if not sent:
    message = unconfirmed(message) or message
  return sent, message


def report_now(params=None, post=None) -> tuple[bool, str]:
  """The button's work on the truck: upstream's report_now, unless the report would lack a steering part number.
  Whatever the press ends in is kept with upstream's save_last, which upstream itself calls only after a send."""
  sent, message = _press(params, post)
  report.save_last(sent, message)
  return sent, message
