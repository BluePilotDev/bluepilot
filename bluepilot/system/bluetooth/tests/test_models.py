import json
import time
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest.mock import MagicMock, patch

from openpilot.sunnypilot.models.fetcher import get_cached_bundles
from openpilot.sunnypilot.models.helpers import ACTIVE_BUNDLE_KEYS, REQUIRED_JSON_VERSION
from openpilot.sunnypilot.models.model_name import DEFAULT_MODEL

from bluepilot.system.bluetooth import model_details
from bluepilot.system.bluetooth.models import DOWNLOAD_REF, ModelCatalog


def bundle(ref, *, index=1, folder="Road models", big=False):
  return {"index": index, "short_name": ref, "display_name": ref.title(), "generation": 1, "environment": "development",
          "minimum_selector_version": REQUIRED_JSON_VERSION, "overrides": {"folder": folder}, "ref": ref,
          "is_big": big, "models": []}


class TestModelCatalog(unittest.TestCase):
  class Store(dict):
    def get_bool(self, key):
      return bool(self.get(key))

    def put(self, key, value, block):
      assert block
      self[key] = value

    def remove(self, key):
      del self[key]

  def setUp(self):
    self.params = self.Store({
      "ModelManager_ModelsCache": {"bundles": [bundle("small-a"), bundle("small-b", index=2)]},
      "ModelManager_ModelsCache_Chestnut": {"jetlink": True, "bundles": [bundle("big-a", big=True)]},
      "ModelManager_Favs": "small-b;big-a",
      "ModelManager_LastSyncTime": 17,
      "ModelManager_LastSyncTime_Chestnut": 23,
    })
    self.catalog = ModelCatalog(self.params)

  def test_uses_model_manager_compatibility_groups_and_favorites(self):
    unsupported = bundle("old-model", index=4)
    unsupported["minimum_selector_version"] = REQUIRED_JSON_VERSION + 1
    self.params["ModelManager_ModelsCache"]["bundles"].append(unsupported)
    with patch("bluepilot.system.bluetooth.models.PAGE_SIZE", 2):
      first = self.catalog.page("qcom", 0)
      second = self.catalog.page("qcom", first["nextOffset"])
    self.assertEqual([model["name"] for model in [*first["items"], *second["items"]]],
                     [DEFAULT_MODEL, "Small-B", "Small-A"])
    self.assertEqual(first["items"][1]["group"], "Road models")
    self.assertTrue(first["items"][1]["favorite"])
    self.assertIsNone(second["nextOffset"])
    self.assertEqual(self.catalog.status()["slots"]["big"]["origin"], "JetLink")

  def test_stale_handles_never_select_a_different_model_after_refresh(self):
    previous = self.catalog.page("qcom", 0)["items"][1]
    self.params["ModelManager_ModelsCache"]["bundles"] = [bundle("replacement")]
    new = self.catalog.page("qcom", 0)["items"][1]
    self.assertNotEqual(previous["handle"], new["handle"])
    with self.assertRaises(ValueError):
      self.catalog.select(previous["handle"], lambda: True)
    self.assertNotIn(DOWNLOAD_REF, self.params)
    self.catalog.select(new["handle"], lambda: True)
    self.assertEqual(self.params[DOWNLOAD_REF], "replacement")
    self.assertTrue(self.catalog.status()["busy"])
    with self.assertRaises(PermissionError):
      self.catalog.refresh("qcom", lambda: True)

  def test_parked_gate_controls_defaults_and_refresh(self):
    first = self.catalog.page("qcom", 0)
    default = first["items"][0]["handle"]
    custom = first["items"][1]["handle"]
    self.params[ACTIVE_BUNDLE_KEYS["qcom"]] = {"minimumSelectorVersion": REQUIRED_JSON_VERSION, "displayName": "Small-B", "ref": "small-b"}
    self.assertEqual(self.catalog.status()["slots"]["small"]["selectedHandle"], custom)
    with self.assertRaises(PermissionError):
      self.catalog.select(default, lambda: False)
    self.assertIn(ACTIVE_BUNDLE_KEYS["qcom"], self.params)
    self.catalog.select(default, lambda: True)
    self.assertNotIn(ACTIVE_BUNDLE_KEYS["qcom"], self.params)
    self.assertEqual(self.catalog.status()["slots"]["small"]["selectedHandle"], default)
    self.catalog.refresh("qcom", lambda: True)
    self.assertEqual(self.params["ModelManager_LastSyncTime"], 0)
    self.assertEqual(self.params["ModelManager_LastSyncTime_Chestnut"], 23)

  def test_rejects_a_big_model_from_stale_hardware_or_an_ambiguous_ref(self):
    big = self.catalog.page("chestnut", 0)["items"][1]["handle"]
    with patch("bluepilot.system.bluetooth.models.lists_jetlink", return_value=False), self.assertRaises(ValueError):
      self.catalog.select(big, lambda: True)
    with patch("bluepilot.system.bluetooth.models.lists_jetlink", return_value=True):
      self.params["ModelManager_ModelsCache"]["bundles"].append(bundle("big-a"))
      with self.assertRaises(ValueError):
        self.catalog.select(big, lambda: True)
      self.params["ModelManager_ModelsCache"]["bundles"].pop()
      self.catalog.select(big, lambda: True)
    self.assertEqual(self.params[DOWNLOAD_REF], "big-a")

  @staticmethod
  def artifact(name, digest):
    url = "https://huggingface.co/datasets/sunnypilot/sunnypilot_models_v1/resolve/main/models/recompiled1/" + name
    return {"type": "vision", "artifact": {"file_name": name, "download_uri": {"url": url, "sha256": digest}}}

  def test_sizes_deduplicate_and_do_not_count_preallocated_or_unrelated_files(self):
    item = self.params["ModelManager_ModelsCache"]["bundles"][1]
    item["models"] = [self.artifact("a", "abc"), self.artifact("a", "abc"), self.artifact("b", "def")]
    item["build_time"] = "2026-12-01T01:02:03Z"
    selected = self.catalog.page("qcom", 0)["items"][1]
    self.assertEqual(selected["details"]["files"], 2)
    self.assertEqual(selected["details"]["builtAt"], item["build_time"])
    with (TemporaryDirectory() as root, patch.object(model_details.Paths, "model_root", return_value=root),
          patch.object(model_details, "_index", return_value={"abc": 3, "def": 5})):
      def size():
        return self.catalog.sizes("qcom")["items"][0]

      Path(root, "a").write_bytes(b"123")
      self.assertEqual(size(), {"bytes": 8, "missing": 5, "state": None, "handle": selected["handle"]})
      Path(root, "b").write_bytes(b"12345")
      Path(root, "b.download").touch()
      self.assertEqual(size()["state"], "partial")
      self.assertIsNone(size()["missing"])
      Path(root, "b.download").unlink()
      self.assertEqual(size()["state"], "present")
      self.assertEqual(size()["missing"], 0)
      Path(root, "a").unlink()
      Path(root, "a").symlink_to(Path(root, "b"))
      self.assertIsNone(model_details._local("a")[0])
      self.assertIsNone(model_details._local("../a")[0])

  def test_size_lookup_is_optional_and_never_sends_a_catalog_url(self):
    item = self.params["ModelManager_ModelsCache"]["bundles"][0]
    item["models"] = [self.artifact("a", "abc")]
    self.catalog.page("qcom", 0)
    with (patch.object(model_details, "_index", return_value=None) as lookup,
          patch.object(model_details, "_local", return_value=(None, False))):
      data = self.catalog.sizes("qcom")
      self.assertTrue(data["pending"])
      self.assertIsNone(data["items"][0]["bytes"])
      lookup.assert_called_once_with("recompiled1")
      item["models"][0]["artifact"]["download_uri"]["url"] = "https://example.invalid/other"
      self.assertFalse(self.catalog.sizes("qcom")["pending"])
      lookup.assert_called_once()

  def test_jetlink_uses_index_and_live_fetch_separately(self):
    self.catalog.page("chestnut", 0)
    with (TemporaryDirectory() as root, patch.object(model_details.Paths, "model_root", return_value=root),
          patch.object(model_details.jetlink_adapter, "model_state", return_value="ready")):
      index = Path(root, "jetlink", "index.json")
      index.parent.mkdir()
      index.write_text(json.dumps({"models": [{"ref": "big-a", "size": 5000}]}))
      row = self.catalog.sizes("chestnut")["items"][0]
      self.assertEqual((row["bytes"], row["state"], row["missing"]), (5000, "ready", 0))
      index.write_text("invalid")
      self.assertIsNone(self.catalog.sizes("chestnut")["items"][0]["bytes"])
    status = SimpleNamespace(fetch={"state": "downloading", "name": "Big", "got": 1500, "total": 5000, "speed": 500})
    self.assertIsNone(model_details.jetlink_transfer(status, "Other"))
    data = model_details.jetlink_transfer(status, "Big")
    self.assertEqual((data["percent"], data["speed"], data["eta"]), (30, 500, 7))
    status.fetch["state"] = "offline"
    self.assertEqual(model_details.jetlink_transfer(status, "Big")["speed"], 0)

  def test_metadata_reads_only_bounded_directory_responses_and_caches_failures(self):
    with (patch.object(model_details.requests, "get") as get, patch.dict(model_details._indexes, clear=True)):
      response = get.return_value.__enter__.return_value
      response.status_code = 200
      response.iter_content.return_value = [b'[{"size":123,"lfs":{"oid":"a"}},{"size":true,"lfs":{"oid":"b"}},null]']
      self.assertEqual(model_details._fetch_sizes("recompiled1"), {"a": 123})
      self.assertFalse(get.call_args.kwargs["allow_redirects"])
      self.assertTrue(get.call_args.kwargs["stream"])
      response.iter_content.return_value = [b" " * (2**20 + 1)]
      self.assertEqual(model_details._fetch_sizes("recompiled1"), {})
      get.side_effect = OSError("offline")
      model_details._load("recompiled1")
      self.assertEqual(model_details._index("recompiled1"), {})
      self.assertEqual(get.call_count, 3)

  def test_fresh_matching_manager_transfer_is_distinct_from_busy_or_stale(self):
    self.params["ModelManager_ModelsCache"]["bundles"][1]["models"] = [self.artifact("a", "abc")]
    handle = self.catalog.page("qcom", 0)["items"][1]["handle"]
    self.catalog.select(handle, lambda: True)
    model = get_cached_bundles(self.params, "qcom")[1]
    progress = model.models[0].artifact.downloadProgress
    progress.status, progress.progress, progress.speed, progress.eta = "downloading", 53.5, 12_000_000, 4
    sm = MagicMock()
    sm.logMonoTime = {"modelManagerSP": time.monotonic_ns()}
    sm.__getitem__.return_value = SimpleNamespace(selectedBundle=model)
    with patch("bluepilot.system.bluetooth.models.messaging.SubMaster", return_value=sm):
      result = self.catalog.status()["transfer"]
      self.assertEqual((result["handle"], result["percent"], result["speed"], result["eta"]), (handle, 53, 12_000_000, 4))
      progress.status = "verifying"
      self.assertEqual(self.catalog.status()["transfer"]["speed"], 0)
      sm.logMonoTime["modelManagerSP"] -= 5_000_000_000
      self.assertIsNone(self.catalog.status()["transfer"])
      sm.logMonoTime["modelManagerSP"] = time.monotonic_ns()
      self.params[DOWNLOAD_REF] = "some-other-ref"
      self.assertIsNone(self.catalog.status()["transfer"])
      del self.params[DOWNLOAD_REF]
      progress.status = model.status = "failed"
      self.assertEqual(self.catalog.status()["transfer"]["phase"], "failed")
      self.catalog.select(handle, lambda: True)
      self.assertIsNone(self.catalog.status()["transfer"])
