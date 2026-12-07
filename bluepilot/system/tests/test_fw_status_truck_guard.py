"""Truck: a press sends nothing when the steering module's data file or calibration number is missing."""
# Truck: not upstream's. Upstream's report_now sends such a report (dongle ID and 12 VIN characters included) and
# says "Sent"; on the truck the numbers can be missing for a whole boot (fw_status/truck_guard.py).
import json
import os
import tempfile
import unittest

from opendbc.car.structs import car

from openpilot.bluepilot.system.fw_status import report, truck_guard

PAD = b"\x00" * 10
STRATEGY = (0xF188, b"ML3V-14D003-BD")
DATA_FILE = (0xF10A, b"ML34-14D007-ABC")
CALIBRATION = (0xF124, b"ML34-14D004-BF")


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
  status_code = 200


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

  def post(self, url, data, headers, timeout):
    self.posted.append(data)
    return Response()

  def sent_report(self) -> dict:
    return json.loads(json.loads(self.posted[0].split(b"\n")[2])["extra"]["fw_status"])

  def test_a_missing_number_sends_nothing_and_says_what_to_do(self):
    cases = {
      "the truck today: the strategy alone": [STRATEGY],
      "no steering answer at all": [],
      "no calibration": [STRATEGY, DATA_FILE],
      "no data file": [STRATEGY, CALIBRATION],
    }
    for name, steering in cases.items():
      with self.subTest(name):
        sent, message = truck_guard.report_now(FakeParams(car_params(steering)), post=self.post)
        self.assertFalse(sent)
        self.assertEqual(message, truck_guard.NO_NUMBERS)
        self.assertTrue("Reboot the device" in message, message)
        self.assertEqual(self.posted, [])
        self.assertFalse(os.path.exists(self.last))

  def test_all_three_numbers_send_once(self):
    sent, message = truck_guard.report_now(FakeParams(car_params([STRATEGY, DATA_FILE, CALIBRATION])), post=self.post)
    self.assertTrue(sent, message)
    self.assertEqual(len(self.posted), 1)
    self.assertEqual(self.sent_report()["pscm"],
                     {"strategy": "ML3V-14D003-BD", "dataFile": "ML34-14D007-ABC", "calibration": "ML34-14D004-BF"})

  def test_upstreams_refusals_keep_their_text(self):
    sent, message = truck_guard.report_now(FakeParams(None), post=self.post)
    self.assertEqual((sent, message), (False, report.blocker(None)))
    sent, message = truck_guard.report_now(FakeParams(car_params([], brand="toyota")), post=self.post)
    self.assertEqual((sent, message), (False, "This car isn't a Ford."))
    self.assertEqual(self.posted, [])

  def test_what_was_checked_is_what_is_sent(self):
    # CarParams rewritten between the guard and the send: the send must not read it again
    params = FakeParams(car_params([STRATEGY, DATA_FILE, CALIBRATION]), car_params([STRATEGY]))
    sent, message = truck_guard.report_now(params, post=self.post)
    self.assertTrue(sent, message)
    self.assertEqual(params.reads.count("CarParams"), 1)
    self.assertEqual(self.sent_report()["pscm"]["dataFile"], "ML34-14D007-ABC")

  def test_a_guard_that_cannot_tell_sends_nothing(self):
    sent, message = truck_guard.report_now(FakeParams(b"not a CarParams"), post=self.post)
    self.assertFalse(sent)
    self.assertTrue(message.startswith("Not sent"), message)
    self.assertEqual(self.posted, [])


if __name__ == "__main__":
  unittest.main()
