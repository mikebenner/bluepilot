"""Truck: a press sends nothing when one of the steering module's three part numbers is missing, says when a report
may have arrived without an answer, and leaves its outcome on the device."""
# Truck: not upstream's. Upstream's report_now sends such a report (dongle ID and 12 VIN characters included) and
# says "Sent"; on the truck the numbers can be missing for a whole boot (fw_status/truck_guard.py).
import io
import json
import os
import tempfile
import unittest
from unittest import mock

import requests
import requests.adapters
from opendbc.car.structs import car

from openpilot.bluepilot.system.fw_status import report, truck_guard

PAD = b"\x00" * 10
STRATEGY = (0xF188, b"ML3V-14D003-BD")
DATA_FILE = (0xF10A, b"ML34-14D007-ABC")
CALIBRATION = (0xF124, b"ML34-14D004-BF")
ALL_THREE = [STRATEGY, DATA_FILE, CALIBRATION]


def car_params(steering, brand="ford") -> bytes:
  """CarParams as card writes it: another module's number, then the steering module's answers given. The part
  numbers are the ones upstream's test_fw_status_report.py uses."""
  msg = car.CarParams.new_message()
  msg.brand = brand
  msg.carFingerprint = "FORD_EXPEDITION_MK4"
  fws = [{"ecu": "abs", "fwVersion": b"ML34-2D053-EB" + PAD, "address": 0x760, "subAddress": 0, "brand": "mazda",
          "request": [b"\x22\xf1\x88"]}]
  for did, number in steering:
    fws.append({"ecu": "eps", "fwVersion": number + PAD, "address": 0x730, "subAddress": 0, "brand": "ford",
                "request": [b"\x3e\x00", b"\x22" + did.to_bytes(2, "big")]})
  msg.carFw = fws
  return msg.to_bytes()


class FakeParams:
  def __init__(self, *car_params_reads):
    self.car_params_reads = list(car_params_reads)  # one per read; the last one repeats
    self.reads = []

  def get(self, key):
    self.reads.append(key)
    if key == "CarParams":
      return self.car_params_reads.pop(0) if len(self.car_params_reads) > 1 else self.car_params_reads[0]
    return {"DongleId": "abc123"}.get(key)


class Response:
  def __init__(self, status_code):
    self.status_code = status_code


class TestTruckGuard(unittest.TestCase):
  def setUp(self):
    tmp = tempfile.TemporaryDirectory()
    self.addCleanup(tmp.cleanup)
    self.last = os.path.join(tmp.name, "last.json")
    for name, value in (("LAST_STATUS_PATH", self.last),
                        ("_build_info", lambda: {"version": "", "branch": "", "commit": "", "device": ""})):
      self.addCleanup(setattr, report, name, getattr(report, name))
      setattr(report, name, value)
    self.posted = []
    self.answer: int | Exception = 200  # what the stand-in post does once the body is in: a status, or it raises

  def post(self, url, data, headers, timeout):
    self.posted.append(data)
    if isinstance(self.answer, Exception):
      raise self.answer
    return Response(self.answer)

  def sent_report(self) -> dict:
    return json.loads(json.loads(self.posted[0].split(b"\n")[2])["extra"]["fw_status"])

  def recorded(self) -> tuple[bool, str] | None:
    """The outcome the press left in last.json (then removed, for the next sub-case), None when it left no file."""
    if not os.path.exists(self.last):
      return None
    with open(self.last) as f:
      last = json.load(f)
    os.remove(self.last)
    return last["sent"], last["message"]

  def test_a_missing_number_sends_nothing_and_says_what_to_do(self):
    cases = {
      "the truck today: the strategy alone": [STRATEGY],
      "no steering answer at all": [],
      "no calibration": [STRATEGY, DATA_FILE],
      "no data file": [STRATEGY, CALIBRATION],
      "no strategy": [DATA_FILE, CALIBRATION],
      "a strategy answer that is not a part number": [(0xF188, b"\xff" * 14), DATA_FILE, CALIBRATION],
    }
    for name, steering in cases.items():
      with self.subTest(name):
        sent, message = truck_guard.report_now(FakeParams(car_params(steering)), post=self.post)
        self.assertFalse(sent)
        self.assertEqual(message, truck_guard.NO_NUMBERS)
        self.assertTrue("Reboot the device" in message, message)
        self.assertEqual(self.posted, [])
        self.assertEqual(self.recorded(), (False, truck_guard.NO_NUMBERS))  # for a later look over SSH

  def test_all_three_numbers_send_once(self):
    sent, message = truck_guard.report_now(FakeParams(car_params(ALL_THREE)), post=self.post)
    self.assertTrue(sent, message)
    self.assertEqual(len(self.posted), 1)
    self.assertEqual(self.sent_report()["pscm"],
                     {"strategy": "ML3V-14D003-BD", "dataFile": "ML34-14D007-ABC", "calibration": "ML34-14D004-BF"})
    self.assertEqual(self.recorded(), (True, "Sent. Thank you!"))

  def test_upstreams_refusals_keep_their_text(self):
    sent, message = truck_guard.report_now(FakeParams(None), post=self.post)
    self.assertEqual((sent, message), (False, report.blocker(None)))
    sent, message = truck_guard.report_now(FakeParams(car_params([], brand="toyota")), post=self.post)
    self.assertEqual((sent, message), (False, "This car isn't a Ford."))
    self.assertEqual(self.posted, [])

  def test_what_was_checked_is_what_is_sent(self):
    # CarParams rewritten between the guard and the send: the send must not read it again
    params = FakeParams(car_params(ALL_THREE), car_params([STRATEGY]))
    sent, message = truck_guard.report_now(params, post=self.post)
    self.assertTrue(sent, message)
    self.assertEqual(params.reads.count("CarParams"), 1)
    self.assertEqual(self.sent_report()["pscm"]["dataFile"], "ML34-14D007-ABC")

  def test_a_guard_that_cannot_tell_sends_nothing(self):
    sent, message = truck_guard.report_now(FakeParams(b"not a CarParams"), post=self.post)
    self.assertFalse(sent)
    self.assertTrue(message.startswith("Not sent"), message)
    self.assertEqual(self.posted, [])

  def test_a_read_timeout_says_the_report_may_have_arrived(self):
    # the body went up and no answer came within the timeout: the server may hold the report
    self.answer = requests.exceptions.ReadTimeout()
    sent, message = truck_guard.report_now(FakeParams(car_params(ALL_THREE)), post=self.post)
    self.assertFalse(sent)
    self.assertEqual(len(self.posted), 1)
    self.assertFalse(message.startswith("Not sent"), message)
    self.assertFalse("no internet" in message, message)
    self.assertTrue("no answer came in time" in message and "may have arrived" in message, message)
    self.assertEqual(self.recorded(), (False, message))

  def test_an_answer_cut_short_says_the_report_may_have_arrived(self):
    # the server answers only once it has the body: an answer that began and broke off leaves the report with it
    for error in (requests.exceptions.ChunkedEncodingError(), requests.exceptions.ContentDecodingError()):
      with self.subTest(error=type(error).__name__):
        self.posted.clear()
        self.answer = error
        sent, message = truck_guard.report_now(FakeParams(car_params(ALL_THREE)), post=self.post)
        self.assertFalse(sent)
        self.assertEqual(len(self.posted), 1)
        self.assertTrue(message.startswith("Not confirmed"), message)
        self.assertFalse("no internet" in message, message)
        self.assertTrue(type(error).__name__ in message and "may have arrived" in message, message)
        self.assertEqual(self.recorded(), (False, message))

  def test_a_redirect_is_not_followed(self):
    # the real requests.post over a stand-in connection: the report goes to the developers' server once and to no
    # other place, and a page reached by a redirect does not count as "Sent"
    for status in (301, 302, 303, 307, 308):
      with self.subTest(status=status):
        went_to = []

        def answer(adapter, request, went_to=went_to, status=status, **kwargs):
          went_to.append((request.method, request.url))
          r = requests.Response()
          r.status_code = status if len(went_to) == 1 else 200
          r.headers["Location"] = "https://elsewhere.invalid/landing"
          r.url, r.request, r.raw = request.url, request, io.BytesIO()
          r._content, r._content_consumed = b"", True
          return r

        with mock.patch.object(requests.adapters.HTTPAdapter, "send", answer):
          sent, message = truck_guard.report_now(FakeParams(car_params(ALL_THREE)))
        self.assertEqual(len(went_to), 1, went_to)
        self.assertEqual(went_to[0][0], "POST")
        self.assertFalse("elsewhere" in went_to[0][1])
        self.assertEqual((sent, message), (False, f"Not sent: the server answered {status}. Press Report again later."))
        self.assertEqual(self.recorded(), (False, message))

  def test_the_heading_follows_the_text(self):
    self.assertEqual(truck_guard.heading(truck_guard.UNCONFIRMED.format("no answer came in time (ReadTimeout)")),
                     "not confirmed")
    for message in (truck_guard.NO_NUMBERS, "Not sent: the server answered 403. Press Report again later.",
                    "Not sent: no internet (ConnectionError). Press Report again when the device is online."):
      with self.subTest(message=message):
        self.assertEqual(truck_guard.heading(message), "not sent")

  def test_a_server_error_says_the_report_may_have_arrived(self):
    # a gateway can answer 5xx after it took the body and passed it on
    for status in (500, 502, 503, 504):
      with self.subTest(status=status):
        self.posted.clear()
        self.answer = status
        sent, message = truck_guard.report_now(FakeParams(car_params(ALL_THREE)), post=self.post)
        self.assertFalse(sent)
        self.assertEqual(len(self.posted), 1)
        self.assertFalse(message.startswith("Not sent"), message)
        self.assertTrue(f"the server answered {status}" in message and "may have arrived" in message, message)
        self.assertEqual(self.recorded(), (False, message))

  def test_a_connection_that_never_opened_stays_not_sent(self):
    # requests raises ConnectionError for a failed name lookup, a refused connection and no route, and
    # ConnectTimeout when the connection did not open in time: nothing went up, upstream's text holds
    for error in (requests.exceptions.ConnectionError(), requests.exceptions.ConnectTimeout()):
      with self.subTest(error=type(error).__name__):
        self.answer = error
        sent, message = truck_guard.report_now(FakeParams(car_params(ALL_THREE)), post=self.post)
        self.assertEqual((sent, message), (False, f"Not sent: no internet ({type(error).__name__}). " +
                                                  "Press Report again when the device is online."))
        self.assertEqual(self.recorded(), (False, message))

  def test_a_refusal_by_the_server_stays_not_sent(self):
    for status in (400, 403, 429):
      with self.subTest(status=status):
        self.answer = status
        sent, message = truck_guard.report_now(FakeParams(car_params(ALL_THREE)), post=self.post)
        self.assertEqual((sent, message), (False, f"Not sent: the server answered {status}. Press Report again later."))

  def test_a_press_that_sends_nothing_leaves_its_outcome_on_the_device(self):
    # upstream keeps the outcome of a send only (report.py report_now); on the truck every press is kept
    cases = {
      "no car since the device started": (None, report.blocker(None)),
      "not a Ford": (car_params(ALL_THREE, brand="toyota"), "This car isn't a Ford."),
      "bytes the guard cannot read": (b"not a CarParams", "Not sent: ValueError. Press Report again later."),
    }
    for name, (raw, text) in cases.items():
      with self.subTest(name):
        self.assertEqual(truck_guard.report_now(FakeParams(raw), post=self.post), (False, text))
        self.assertEqual(self.posted, [])
        self.assertEqual(self.recorded(), (False, text))
        self.assertEqual(report.last_text(self.last), "")  # recorded() removed it: nothing carries over


if __name__ == "__main__":
  unittest.main()
