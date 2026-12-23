import json
from pathlib import Path
import random
import struct
import tempfile
import time
import unittest
from unittest.mock import patch
import zlib

from bluepilot.system.bluetooth import dbc_lookup as dbc
from bluepilot.system.bluetooth import dbc_brand


class TestLookup(unittest.TestCase):
  def setUp(self):
    self.root = Path(self.enterContext(tempfile.TemporaryDirectory()))
    self.enterContext(patch.object(dbc, "ROOT", self.root))
    self.targets = frozenset({(0x123, 8)})

  def test_live_manufacturer_only_uses_current_car_params(self):
    from opendbc.car.structs import car

    with patch("openpilot.common.params.Params") as params:
      get = params.return_value.get
      for raw in (None, b"bad", car.CarParams(brand="ford", carFingerprint="MOCK").to_bytes(),
                  car.CarParams(brand="unknown", carFingerprint="SAMPLE").to_bytes()):
        get.return_value = raw
        self.assertEqual(dbc_brand.current(), "")
      get.return_value = car.CarParams(brand="ford", carFingerprint="SAMPLE").to_bytes()
      self.assertEqual(dbc_brand.current(), "ford")
      self.assertTrue(all(args.args == ("CarParams",) for args in get.call_args_list))

  def test_nested_files_comments_extended_ids_and_unrelated_data(self):
    first = self.root / "brand"
    first.mkdir()
    (first / "ford_one.dbc").write_text('CM_ SG_ 291 A "Rear window";\nBO_ 291 Defrost: 8 ECU\n SG_ A : 5|1@1+ (1,0) [0|1] "" ECU\n'
                                   + 'BO_ 292 Other: 8 ECU\n SG_ Ignore : 0|1@1+ (1,0) [0|1] "" ECU\n'
                                   + 'VAL_ 291 A 0 "Off" 1 "On";\nCM_ BO_ 292 "Ignored";\nSIG_VALTYPE_ 291 A : 0;\n')
    (self.root / "FORD_two.DBC").write_text('BO_ 2147483939 Another: 8 ECU\nCM_ BO_ 2147483939 "Also matches";')
    (self.root / "ford_wrong.dbc").write_text("BO_ 291 Wrong: 7 ECU")
    (self.root / "ford_skip.dbc").symlink_to(first / "ford_one.dbc")
    (self.root / "loop").symlink_to(self.root)
    (self.root / "note.txt").write_text("BO_ 291 Skip: 8 ECU")
    result = json.loads(zlib.decompress(dbc.search("ford", self.targets)))
    self.assertEqual((result["files"], result["skipped"], result["truncated"]), (3, 1, False))
    files = dict(result["sources"])
    self.assertEqual(set(files), {"brand/ford_one.dbc", "FORD_two.DBC"})
    self.assertEqual(files["FORD_two.DBC"], 'BO_ 2147483939 Another: 8 ECU\nCM_ BO_ 2147483939 "Also matches";')
    text = files["brand/ford_one.dbc"]
    self.assertNotIn("Ignore", text)
    self.assertEqual(text.splitlines(), [
      "BO_ 291 Defrost: 8 ECU", 'SG_ A : 5|1@1+ (1,0) [0|1] "" ECU', 'CM_ SG_ 291 A "Rear window";',
      'VAL_ 291 A 0 "Off" 1 "On";', "SIG_VALTYPE_ 291 A : 0;",
    ])

  def test_other_manufacturers_are_never_opened_even_for_identical_ids(self):
    for name in ("FORD_CADS.dbc", "ford_lincoln_base_pt.dbc", "generator/ford/_shared.dbc", "honda_civic.dbc",
                 "generator/toyota/ford_bad.dbc", "fordish.dbc", "other_ford.dbc", "ESR.dbc", "ford/tesla_bad.dbc"):
      path = self.root / name
      path.parent.mkdir(exist_ok=True, parents=True)
      path.write_text("BO_ 291 X: 8 E")
    with patch.object(dbc, "_read", wraps=dbc._read) as read:
      result = json.loads(zlib.decompress(dbc.search("ford", self.targets)))
      self.assertEqual(result["brand"], "ford")
      self.assertEqual(read.call_count, 3)
      self.assertEqual(set(dict(result["sources"])), {"FORD_CADS.dbc", "ford_lincoln_base_pt.dbc", "generator/ford/_shared.dbc"})
      for brand in ("", "mock", "for", "unknown"):
        with self.assertRaises(ValueError):
          dbc.search(brand, self.targets)
      self.assertEqual(read.call_count, 3)

  def test_limits_and_empty_catalog(self):
    (self.root / "ford_test.dbc").write_text("BO_ 291 X: 8 E\n" + " " * 128)
    with patch.object(dbc, "MAX_FILE", 64):
      result = json.loads(zlib.decompress(dbc.search("ford", self.targets)))
      self.assertEqual(result["skipped"], 1)
      self.assertEqual(result["sources"], [])
    with patch.object(dbc, "MAX_RAW", 260):
      self.assertTrue(json.loads(zlib.decompress(dbc.search("ford", self.targets)))["truncated"])
    with self.assertRaises(ValueError):
      dbc.search("ford", frozenset())

  def test_async_pages_have_bounded_size_and_cannot_cross_queries(self):
    row = random.Random(9).randbytes(2048).hex()
    (self.root / "ford_one.dbc").write_text('BO_ 291 One: 8 ECU\nCM_ BO_ 291 "' + row + '";')
    lookup = dbc.Lookup()
    self.assertEqual(lookup.page(3, 484, "ford", self.targets), dbc.failure(3, 484))
    data = bytearray()
    for _ in range(100):
      packet = lookup.page(3, len(data), "ford", self.targets)
      self.assertLessEqual(len(packet), 496)
      identifier, offset, total = struct.unpack(">III", packet[:12])
      self.assertEqual((identifier, offset), (3, len(data)))
      if not total:
        time.sleep(.01)
        continue
      data.extend(packet[12:])
      if len(data) == total:
        break
    self.assertGreater(len(data), dbc.CHUNK)
    self.assertEqual(json.loads(zlib.decompress(data))["sources"], [["ford_one.dbc", f'BO_ 291 One: 8 ECU\nCM_ BO_ 291 "{row}";']])
    self.assertEqual(lookup.page(3, 484, "ford", frozenset({(123, 8)})), dbc.failure(3, 484))
    self.assertEqual(lookup.page(3, 484, "toyota", self.targets), dbc.failure(3, 484))
    self.assertEqual(lookup.page(3, 7, "ford", self.targets), dbc.failure(3, 7))
