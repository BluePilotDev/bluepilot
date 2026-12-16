import os
import tempfile
import time
import unittest
from datetime import datetime
from pathlib import Path
from unittest.mock import patch

from bluepilot.backend.companion import recording_index


class TestRouteTime(unittest.TestCase):
  def test_a_route_time_carries_the_comma_offset(self):
    with tempfile.TemporaryDirectory() as temp, patch.dict(os.environ, {"TZ": "UTC"}):
      time.tzset()
      self.addCleanup(time.tzset)
      root = Path(temp)
      (root / "2026-12-14--15-51-00--0").mkdir()
      counter = root / "0000002a--0123456789--0"
      counter.mkdir()
      stamp = datetime(2026, 12, 14, 16, 5).timestamp()
      os.utime(counter, (stamp, stamp))
      routes = {route["baseName"]: route["timestamp"] for route in recording_index(root)}
    time.tzset()
    self.assertEqual(routes["2026-12-14--15-51-00"], "2026-12-14T15:51:00+00:00")
    self.assertEqual(routes["0000002a--0123456789"], "2026-12-14T16:05:00+00:00")


if __name__ == "__main__":
  unittest.main()
