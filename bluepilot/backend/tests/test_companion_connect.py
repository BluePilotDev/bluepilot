"""The route's comma connect page, offered while the comma is paired to an account there."""
import unittest

from openpilot.common.params import UnknownKeyName

from bluepilot.backend.companion import comma_connect_url

DONGLE = "0123456789abcdef"


class FakeParams:
  def __init__(self, **values):
    self.values = values

  def get(self, key):
    if key not in self.values:
      raise UnknownKeyName(key)
    return self.values[key]


class TestCommaConnectUrl(unittest.TestCase):
  def test_a_paired_comma_links_each_route_name_connect_knows(self):
    params = FakeParams(DongleId=DONGLE, PrimeType=0)
    for route in ("0000002a--e1f5b2d4c3", "2026-01-01--10-20-30"):
      with self.subTest(route=route):
        self.assertEqual(comma_connect_url(params, route), f"https://connect.comma.ai/{DONGLE}/{route}")
    self.assertEqual(comma_connect_url(FakeParams(DongleId=DONGLE.encode(), PrimeType="3"), "0000002a--e1f5b2d4c3"),
                     f"https://connect.comma.ai/{DONGLE}/0000002a--e1f5b2d4c3")

  def test_no_link_while_unpaired_unknown_or_unregistered(self):
    route = "0000002a--e1f5b2d4c3"
    for params in (FakeParams(DongleId=DONGLE, PrimeType=-1), FakeParams(DongleId=DONGLE, PrimeType=-2),
                   FakeParams(DongleId=DONGLE, PrimeType=None), FakeParams(DongleId=DONGLE, PrimeType="paired"),
                   FakeParams(DongleId="UnregisteredDevice", PrimeType=0), FakeParams(DongleId=None, PrimeType=0),
                   FakeParams(PrimeType=0)):
      with self.subTest(values=params.values):
        self.assertIsNone(comma_connect_url(params, route))

  def test_no_link_for_a_name_connect_would_not_know(self):
    params = FakeParams(DongleId=DONGLE, PrimeType=0)
    for route in ("../0000002a--e1f5b2d4c3", "0000002a--e1f5b2d4c3/x", "route--0", ""):
      with self.subTest(route=route):
        self.assertIsNone(comma_connect_url(params, route))


if __name__ == "__main__":
  unittest.main()
