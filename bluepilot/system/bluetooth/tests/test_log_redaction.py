import unittest
from unittest.mock import Mock

from bluepilot.system.bluetooth.log_redaction import device_identifiers, redact


class TestLogRedaction(unittest.TestCase):
  def test_locations_vins_and_dongle_ids_are_removed(self):
    cases = {
      '{"latitude": 12.345678, "longitude": -45.678901, "speed": 12}': '{"latitude": <location>, "longitude": <location>, "speed": 12}',
      "fix at 12.345678, -45.678901 accuracy 4": "fix at <location> accuracy 4",
      "position=[42.3, -83.0] done": "position=<location> done",
      "car VIN 1ABCD23EFGH456789 matched": "car VIN <vin> matched",
      "vin: 1ABCD23EFGH456789": "vin: <vin>",
      "uploading 0123456789abcdef|2026-01-01--10-00-00--3/qlog": "uploading <dongle-id>|2026-01-01--10-00-00--3/qlog",
      "dongle_id=0123456789abcdef registered": "dongle_id=<dongle-id> registered",
      'ssid: "Home Network"': "ssid: <wifi-name>",
      "peer 00:11:22:AA:BB:CC connected": "peer <mac> connected",
      "Authorization: Bearer abc.def-ghi": "Authorization: Bearer <secret>",
      "token=abcdef123 sent": "token=<secret> sent",
      "mail owner@example.com": "mail <email>",
    }
    for raw, expected in cases.items():
      with self.subTest(raw=raw):
        self.assertEqual(redact(raw), expected)

  def test_ordinary_diagnostics_are_kept(self):
    for text in ("commit 0123456789abcdef0123 on bp-dev", "serial8250: ttyMSM0 at MMIO", "cpu 42.5 temp 61.25",
                 "ADDRESSESFORTHEWIN has no digits", "[<ffffffc0080a1234>] kernel frame"):
      with self.subTest(text=text):
        self.assertEqual(redact(text), text)

  def test_known_device_identifiers_are_removed_anywhere(self):
    def get(key):
      if key == "HardwareSerial":
        raise KeyError(key)  # stands in for UnknownKeyName on a build without the key
      return {"DongleId": b"feedfacecafe1234"}.get(key)

    params = Mock()
    params.get.side_effect = get
    identifiers = device_identifiers(params)
    self.assertEqual(identifiers, ("feedfacecafe1234",))
    self.assertEqual(redact("id=feedfacecafe1234 ok", identifiers), "id=<dongle-id> ok")


if __name__ == "__main__":
  unittest.main()
