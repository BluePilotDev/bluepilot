import unittest
from unittest.mock import patch

from openpilot.sunnypilot.models.model_name import DEFAULT_MODEL
from openpilot.sunnypilot.models.helpers import ACTIVE_BUNDLE_KEYS, REQUIRED_JSON_VERSION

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
