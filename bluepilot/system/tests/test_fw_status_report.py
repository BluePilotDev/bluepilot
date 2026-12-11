"""Report Firmware Status: what is read from CarParams, what is sent, and what the driver is told."""
import json
import os
import tempfile
import unittest

from opendbc.car.structs import CarParams

from openpilot.bluepilot.system.fw_status import report

Ecu = CarParams.Ecu
PAD = b"\x00" * 10


def fw(ecu, addr, did, version, logging=True, sub=0):
  return CarParams.CarFw(ecu=ecu, fwVersion=version, address=addr, subAddress=sub, brand="ford", logging=logging,
                         request=[b"\x3e\x00", b"\x22" + did.to_bytes(2, "big")])


def car_params(car_fw, brand="ford", vin="1FTFW1E80MFA12345"):
  CP = CarParams()
  CP.brand = brand
  CP.carFingerprint = "FORD_F_150_MK14"
  CP.carVin = vin
  CP.carFw = car_fw
  return CP


F150_FW = [
  fw(Ecu.eps, 0x730, 0xF188, b"ML3V-14D003-BD" + PAD, logging=False),
  fw(Ecu.abs, 0x760, 0xF188, b"ML34-2D053-EB" + PAD, logging=False),
  fw(Ecu.eps, 0x730, 0xDE00, b"\x01\x02\x03\x04"),  # an As-Built block: not a part number
  fw(Ecu.eps, 0x730, 0xF188, b"ML3V-14D003-BD" + PAD),  # asked again at the end of the query
  fw(Ecu.eps, 0x730, 0xF10A, b"ML34-14D007-ABC" + PAD),
  fw(Ecu.eps, 0x730, 0xF124, b"ML34-14D004-BF" + PAD),
]


class FakeParams:
  def __init__(self, values):
    self.values = values

  def get(self, key):
    return self.values.get(key)


class Response:
  def __init__(self, status_code):
    self.status_code = status_code


class TestReadingCarParams(unittest.TestCase):
  def test_part_number_from_a_padded_answer(self):
    self.assertEqual(report.part_number(b"ML3V-14D003-BD\x00\x00"), "ML3V-14D003-BD")
    self.assertEqual(report.part_number(b"\x01\x02"), "")
    self.assertEqual(report.part_number(None), "")

  def test_reads_part_numbers_as_the_steering_table_does(self):
    from opendbc.bluepilot_lateral.core import strategy
    self.assertEqual(report._PART_NUMBER.pattern, strategy._PART_NUMBER.pattern)

  def test_the_steering_modules_three_numbers(self):
    self.assertEqual(report.pscm_numbers(F150_FW),
                     {"strategy": "ML3V-14D003-BD", "dataFile": "ML34-14D007-ABC", "calibration": "ML34-14D004-BF"})

  def test_a_module_that_did_not_answer_reports_empty(self):
    self.assertEqual(report.pscm_numbers(F150_FW[:2]), {"strategy": "ML3V-14D003-BD", "dataFile": "", "calibration": ""})

  def test_other_modules_once_each_and_no_as_built(self):
    modules = report.module_numbers(F150_FW)
    self.assertEqual([(m["address"], m["did"], m["partNumber"]) for m in modules], [
      ("0x730", "F188", "ML3V-14D003-BD"), ("0x760", "F188", "ML34-2D053-EB"),
      ("0x730", "F10A", "ML34-14D007-ABC"), ("0x730", "F124", "ML34-14D004-BF")])

  def test_vin_keeps_12_characters_and_drops_the_serial(self):
    self.assertEqual(report.vin_prefix("1FTFW1E80MFA12345"), "1FTFW1E80MFA")
    self.assertEqual(report.vin_prefix("0" * 17), "")
    self.assertEqual(report.vin_prefix("short"), "")

  def test_blocker(self):
    self.assertIn("Turn the car on", report.blocker(None))
    self.assertEqual(report.blocker(car_params([], brand="toyota")), "This car isn't a Ford.")
    self.assertIsNone(report.blocker(car_params([])))

  def test_report_has_no_full_vin(self):
    r = report.build_report(car_params(F150_FW), "abc123", {"version": "7.1.0", "branch": "bp-7.1", "commit": "deadbeef"})
    self.assertEqual(r["vinPrefix"], "1FTFW1E80MFA")
    self.assertNotIn("12345", json.dumps(r))
    self.assertEqual(r["dongleId"], "abc123")
    self.assertEqual(r["fingerprint"], "FORD_F_150_MK14")


class TestSending(unittest.TestCase):
  def setUp(self):
    self.report = report.build_report(car_params(F150_FW), "abc123", {"version": "7.1.0", "branch": "bp-7.1",
                                                                     "commit": "0123456789abcdef"})

  def test_envelope(self):
    header, item, body, rest = report.build_envelope(self.report, event_id="a" * 32).split(b"\n")
    self.assertEqual(rest, b"")
    self.assertEqual(json.loads(header)["event_id"], "a" * 32)
    self.assertEqual(json.loads(item)["length"], len(body))
    event = json.loads(body)
    self.assertEqual(json.loads(event["extra"]["fw_status"]), self.report)
    self.assertEqual(event["tags"]["pscm_strategy"], "ML3V-14D003-BD")
    self.assertEqual(event["tags"]["dongle_id"], "abc123")
    self.assertEqual(event["tags"]["commit"], "0123456789ab")
    self.assertEqual(event["fingerprint"], ["fw-status", "FORD_F_150_MK14", "ML3V-14D003-BD", "ML34-14D007-ABC"])
    self.assertNotIn("vin", json.dumps(event["tags"]).lower())

  def test_send_posts_to_the_dsns_project(self):
    calls = []

    def post(url, data, headers, timeout):
      calls.append((url, headers, timeout))
      return Response(200)
    self.assertEqual(report.send(self.report, dsn="https://k3y@glitchtip.example/2", post=post), (True, "Sent. Thank you!"))
    url, headers, timeout = calls[0]
    self.assertEqual(url, "https://glitchtip.example/api/2/envelope/")
    self.assertIn("sentry_key=k3y", headers["X-Sentry-Auth"])
    self.assertEqual(timeout, report.TIMEOUT_S)

  def test_no_internet_says_press_again(self):
    def post(*args, **kwargs):
      raise ConnectionError("no route")
    sent, message = report.send(self.report, post=post)
    self.assertFalse(sent)
    self.assertIn("no internet", message)
    self.assertIn("again", message)

  def test_a_server_error_is_not_sent(self):
    sent, message = report.send(self.report, post=lambda *a, **k: Response(503))
    self.assertFalse(sent)
    self.assertIn("503", message)


class TestReportNow(unittest.TestCase):
  def setUp(self):
    self.tmp = tempfile.TemporaryDirectory()
    self.addCleanup(self.tmp.cleanup)
    self.last = os.path.join(self.tmp.name, "last.json")
    orig = report.LAST_STATUS_PATH
    report.LAST_STATUS_PATH = self.last
    self.addCleanup(setattr, report, "LAST_STATUS_PATH", orig)

  def test_no_car_params_this_boot(self):
    sent, message = report.report_now(FakeParams({}), post=lambda *a, **k: Response(200))
    self.assertFalse(sent)
    self.assertIn("Turn the car on", message)

  def test_sends_this_boots_car_params(self):
    from opendbc.car.structs import car
    msg = car.CarParams.new_message()
    msg.brand = "ford"
    msg.carFingerprint = "FORD_F_150_MK14"
    msg.carVin = "1FTFW1E80MFA12345"
    msg.carFw = [{"ecu": "eps", "fwVersion": b"ML3V-14D003-BD" + PAD, "address": 0x730, "subAddress": 0, "brand": "ford",
                  "request": [b"\x3e\x00", b"\x22\xf1\x88"]}]
    posted = []

    def post(url, data, headers, timeout):
      posted.append(data)
      return Response(200)
    sent, message = report.report_now(FakeParams({"CarParams": msg.to_bytes(), "DongleId": "abc123"}), post=post)
    self.assertTrue(sent, message)
    event = json.loads(posted[0].split(b"\n")[2])
    sent_report = json.loads(event["extra"]["fw_status"])
    self.assertEqual(sent_report["pscm"]["strategy"], "ML3V-14D003-BD")
    self.assertEqual(sent_report["vinPrefix"], "1FTFW1E80MFA")
    self.assertIn("Sent", report.last_text(self.last))


if __name__ == "__main__":
  unittest.main()
