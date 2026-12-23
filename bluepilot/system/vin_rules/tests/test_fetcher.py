import json
import tempfile
import unittest
from datetime import datetime
from pathlib import Path
from unittest import mock

import requests

from openpilot.bluepilot.system.vin_rules import fetcher
from opendbc.sunnypilot.car.ford.fingerprints_ext import VIN_RULES_BUNDLED, VIN_RULES_NAME

BASELINE = json.loads(VIN_RULES_BUNDLED.read_text())


def rules(revision: int, drop: str | None = None) -> dict:
  data = json.loads(json.dumps(BASELINE))
  data["revision"] = revision
  if drop:
    del data["platforms"][drop]
  return data


def response(data=None, status: int = 200, text: str | None = None) -> mock.Mock:
  r = mock.Mock(status_code=status, content=(text if text is not None else json.dumps(data)).encode())
  r.json.side_effect = lambda: json.loads(r.content)
  r.raise_for_status.side_effect = requests.HTTPError(str(status)) if status >= 400 else None
  return r


class TestFetchOnce(unittest.TestCase):
  def setUp(self):
    self.dir = Path(tempfile.mkdtemp())
    self.target = self.dir / VIN_RULES_NAME
    self.target.write_text(json.dumps(rules(1)))

  def fetch(self, **kw):
    with mock.patch.object(fetcher.requests, "get", **kw):
      return fetcher.fetch_once("http://unused", self.dir)

  def test_newer_revision_is_written(self):
    self.assertEqual(self.fetch(return_value=response(rules(2, drop="FORD_EDGE_MK2"))), fetcher.UPDATED)
    written = json.loads(self.target.read_text())
    self.assertEqual(written["revision"], 2)
    self.assertNotIn("FORD_EDGE_MK2", written["platforms"])
    self.assertEqual([p.name for p in self.dir.iterdir()], [VIN_RULES_NAME])

  def test_same_or_older_revision_is_current(self):
    for revision in (1, 0):
      with self.subTest(revision=revision):
        before = self.target.read_text()
        self.assertEqual(self.fetch(return_value=response(rules(revision, drop="FORD_EDGE_MK2"))), fetcher.CURRENT)
        self.assertEqual(self.target.read_text(), before)

  def test_missing_runtime_file_is_written(self):
    self.target.unlink()
    self.assertEqual(self.fetch(return_value=response(rules(1))), fetcher.UPDATED)
    self.assertEqual(json.loads(self.target.read_text())["revision"], 1)

  def test_bad_downloads_leave_the_file_alone(self):
    bad_code = rules(9)
    bad_code["platforms"]["FORD_EDGE_MK2"]["vds"] = ["pk4"]
    cases = {"not json": response(text="<html>"), "wrong schema": response({**rules(9), "schema": 2}),
             "malformed code": response(bad_code), "no revision": response({k: v for k, v in rules(9).items() if k != "revision"}),
             "not an object": response(text="[1, 2]"), "500": response(status=500)}
    for name, bad in cases.items():
      with self.subTest(name):
        before = self.target.read_text()
        self.assertEqual(self.fetch(return_value=bad), fetcher.FAILED)
        self.assertEqual(self.target.read_text(), before)

  def test_nothing_published_is_current(self):
    before = self.target.read_text()
    self.assertEqual(self.fetch(return_value=response(status=404)), fetcher.CURRENT)
    self.assertEqual(self.target.read_text(), before)

  def test_network_errors_fail(self):
    for exc in (requests.ConnectionError, requests.Timeout):
      with self.subTest(exc=exc.__name__):
        self.assertEqual(self.fetch(side_effect=exc("offline")), fetcher.FAILED)

  def test_unwritable_directory_fails(self):
    with mock.patch.object(fetcher.requests, "get", return_value=response(rules(2))):
      self.assertEqual(fetcher.fetch_once("http://unused", self.dir / "no_parent" / "vin_rules"), fetcher.FAILED)

  def test_missing_directory_is_created(self):
    with mock.patch.object(fetcher.requests, "get", return_value=response(rules(2))):
      self.assertEqual(fetcher.fetch_once("http://unused", self.dir / "vin_rules"), fetcher.UPDATED)


class TestSchedule(unittest.TestCase):
  def setUp(self):
    self.dir = Path(tempfile.mkdtemp())

  def test_due(self):
    self.assertTrue(fetcher.due(self.dir))
    (self.dir / fetcher.CHECKED).touch()
    self.assertFalse(fetcher.due(self.dir))
    now = datetime.now().timestamp()
    self.assertFalse(fetcher.due(self.dir, now + fetcher.INTERVAL - 60))
    self.assertTrue(fetcher.due(self.dir, now + fetcher.INTERVAL + 60))
    fetcher.request_refresh(self.dir)
    self.assertTrue(fetcher.due(self.dir))

  def test_check_bookkeeping(self):
    fetcher.request_refresh(self.dir)
    with mock.patch.object(fetcher, "fetch_once", return_value=fetcher.FAILED):
      self.assertEqual(fetcher.check("http://unused", self.dir), fetcher.FAILED)
    self.assertTrue((self.dir / fetcher.REFRESH).exists())
    self.assertFalse((self.dir / fetcher.CHECKED).exists())
    for status in (fetcher.UPDATED, fetcher.CURRENT):
      with self.subTest(status=status), mock.patch.object(fetcher, "fetch_once", return_value=status):
        fetcher.request_refresh(self.dir)
        fetcher.check("http://unused", self.dir)
        self.assertFalse((self.dir / fetcher.REFRESH).exists())
        self.assertTrue((self.dir / fetcher.CHECKED).exists())
        (self.dir / fetcher.CHECKED).unlink()


class TestLiveDownload(unittest.TestCase):
  """The real URL (BP_VIN_RULES_TEST_URL overrides it); skipped without a network or before the file is on that branch."""
  def test_download_validates_and_installs(self):
    import os
    url = os.getenv("BP_VIN_RULES_TEST_URL", fetcher.URL)
    directory = Path(tempfile.mkdtemp())
    try:
      status = requests.head(url, timeout=5).status_code
    except requests.RequestException:
      self.skipTest("no network")
    if status != 200:
      self.skipTest(f"{url} answers {status}: the file is not on that branch yet")
    self.assertEqual(fetcher.check(url, directory), fetcher.UPDATED)
    self.assertEqual(fetcher.check(url, directory), fetcher.CURRENT)


if __name__ == "__main__":
  unittest.main()
