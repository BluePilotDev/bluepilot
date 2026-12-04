import hashlib
import tempfile
import unittest
from pathlib import Path
from unittest import mock

from openpilot.cereal import custom
from openpilot.sunnypilot.models import helpers

DATA = b"hand compiled model"
CATALOG = [custom.ModelManagerSP.ModelBundle(ref="abc", internalName="OTHER")]


def bundle(ref: str, sha256: str = hashlib.sha256(DATA).hexdigest()):
  return custom.ModelManagerSP.ModelBundle(ref=ref, internalName="FT", minimumSelectorVersion=helpers.REQUIRED_JSON_VERSION,
                                           models=[{"artifact": {"fileName": "ft.pkl", "downloadUri": {"sha256": sha256}}}])


class TestCustomBundle(unittest.TestCase):
  def setUp(self):
    tmp = tempfile.TemporaryDirectory()
    self.addCleanup(tmp.cleanup)
    self.root = Path(tmp.name)
    (self.root / "ft.pkl").write_bytes(DATA)
    patcher = mock.patch.object(helpers.Paths, "model_root", return_value=str(self.root))
    patcher.start()
    self.addCleanup(patcher.stop)

  def test_unlisted_bundle_is_reset(self):
    self.assertTrue(helpers._bundle_needs_reset(bundle("deadbeef"), CATALOG))

  def test_custom_bundle_is_kept(self):
    self.assertFalse(helpers._bundle_needs_reset(bundle("cust:ft2"), CATALOG))

  def test_custom_bundle_still_needs_its_file(self):
    self.assertTrue(helpers._bundle_needs_reset(bundle("cust:ft2", sha256="0" * 64), CATALOG))
    (self.root / "ft.pkl").unlink()
    self.assertTrue(helpers._bundle_needs_reset(bundle("cust:ft2"), CATALOG))


if __name__ == "__main__":
  unittest.main()
