"""The portal's settings page reads flags and categories from params_keys.h; backup → restore is lossless (#288)."""
import datetime
import importlib.util
import json
import os
import sys
import tempfile
import unittest
from unittest import mock

from openpilot.common.params import Params, ParamKeyType

from bluepilot.backend.params import params_manager


def backup_keys_in_header():
  return sorted(key for key, flags in params_manager._load_param_attributes_cache().items()
                if "BACKUP" in flags and key not in params_manager.NOT_BACKED_UP)


def non_default_value(params, key):
  """A value of the param's declared type that differs from its default."""
  t = params.get_type(key)
  default = params.get_default_value(key)
  if t == ParamKeyType.BOOL:
    return not default
  if t == ParamKeyType.INT:
    return (default or 0) + 7
  if t == ParamKeyType.FLOAT:
    return (default or 0.0) + 0.25
  if t == ParamKeyType.STRING:
    return f"restored {key}"
  if t == ParamKeyType.JSON:
    return {"key": key, "list": [1, 2.5, "three"], "nested": {"on": True}}
  if t == ParamKeyType.TIME:
    return datetime.datetime(2026, 11, 26, 8, 30, 15)
  if t == ParamKeyType.BYTES:
    return b"\x00\xff\x10 " + key.encode()
  raise AssertionError(f"{key}: unhandled type {t!r}")


def changed(value):
  """Another value of the same type."""
  if isinstance(value, bool):
    return not value
  if isinstance(value, dict):
    return {"changed": True}
  return value + type(value)(1) if isinstance(value, (int, float)) else value + value[:1]


class ParamsTestCase(unittest.TestCase):
  def setUp(self):
    tmp = tempfile.TemporaryDirectory(ignore_cleanup_errors=True)  # Params may still be writing in the background
    self.addCleanup(tmp.cleanup)
    patcher = mock.patch.dict(os.environ, {"PARAMS_ROOT": tmp.name})
    patcher.start()
    self.addCleanup(patcher.stop)
    self.params = Params()
    self.assertTrue(self.params.get_param_path().startswith(tmp.name))


class TestFileFallbackBackup(unittest.TestCase):
  def test_round_trip_when_native_params_is_unavailable(self):
    spec = importlib.util.spec_from_file_location("portal_params_file_fallback", params_manager.__file__)
    assert spec is not None and spec.loader is not None
    fallback = importlib.util.module_from_spec(spec)
    with mock.patch.dict(sys.modules, {"openpilot.common.params": None}):
      spec.loader.exec_module(fallback)

    with tempfile.TemporaryDirectory() as source, tempfile.TemporaryDirectory() as destination:
      original, restored = fallback.Params(source), fallback.Params(destination)
      by_type = {}
      for key in fallback.backup_param_keys():
        by_type.setdefault(original.get_type(key), key)
      values = {
        "bool": True, "int": 17, "float": 12.3, "string": "trip setting",
        "json": {"items": [1, True]}, "time": datetime.datetime(2026, 12, 5), "bytes": b"\x00\x01",
      }
      expected = {key: values[param_type] for param_type, key in by_type.items() if param_type in values}
      self.assertGreater(len(expected), 4)
      for key, value in expected.items():
        self.assertEqual(original.put(key, value, block=True), 0)
      exported = json.loads(json.dumps(fallback.export_backup_params(original)))
      self.assertEqual(exported.keys(), expected.keys())
      result = fallback.restore_backup_params(exported, restored, onroad=False)
      self.assertTrue(result["success"], result["failed"])
      self.assertEqual({key: restored.get(key) for key in expected}, expected)


class TestAttributesFromHeader(unittest.TestCase):
  def test_known_param_has_its_header_flags(self):
    attributes = params_manager._load_param_attributes_cache()
    self.assertIn("PERSISTENT", attributes.get("IsMetric", []))
    self.assertIn("BACKUP", attributes.get("IsMetric", []))


class TestBackupRoundTrip(ParamsTestCase):
  def test_every_backup_param_survives_export_and_restore(self):
    keys = backup_keys_in_header()
    self.assertGreater(len(keys), 100)
    expected = {key: non_default_value(self.params, key) for key in keys}
    for key, value in expected.items():
      self.params.put(key, value, block=True)

    # the page saves the export as a JSON file and posts it back
    exported = json.loads(json.dumps(params_manager.export_backup_params(self.params)))
    self.assertEqual(sorted(exported), keys)

    # change every setting after the export: half get another value, half are removed
    for i, (key, value) in enumerate(expected.items()):
      if i % 2:
        self.params.remove(key)
      else:
        self.params.put(key, changed(value), block=True)
      self.assertNotEqual(self.params.get(key), value, key)

    result = params_manager.restore_backup_params(exported, self.params, onroad=False)
    self.assertEqual(result["failed"], [])
    self.assertEqual(result["skipped"], [])
    self.assertEqual(sorted(result["restored"]), keys)
    for key, value in expected.items():
      restored = self.params.get(key)
      self.assertEqual(restored, value, key)
      self.assertIs(type(restored), type(value), key)


class TestRestoreRules(ParamsTestCase):
  def test_restore_is_refused_onroad(self):
    result = params_manager.restore_backup_params({"IsMetric": True}, self.params, onroad=True)
    self.assertFalse(result["success"])
    self.assertIn("driving", result["error"])
    self.assertIsNone(self.params.get("IsMetric"))

  def test_param_without_backup_flag_is_skipped(self):
    self.assertNotIn("BACKUP", params_manager._load_param_attributes_cache()["BPUIDebugLog"])
    result = params_manager.restore_backup_params({"BPUIDebugLog": True}, self.params, onroad=False)
    self.assertEqual(result["skipped"], ["BPUIDebugLog"])
    self.assertIsNone(self.params.get("BPUIDebugLog"))

  def test_unknown_name_is_reported_and_the_rest_restored(self):
    backup = {"NoSuchParamFromBP7": 1, "IsMetric": True, "custom_path_offset_curv": 0.3}
    result = params_manager.restore_backup_params(backup, self.params, onroad=False)
    self.assertEqual(result["skipped"], ["NoSuchParamFromBP7"])
    self.assertEqual(sorted(result["restored"]), ["IsMetric", "custom_path_offset_curv"])
    self.assertIs(self.params.get("IsMetric"), True)
    self.assertEqual(self.params.get("custom_path_offset_curv"), 0.3)

  def test_value_of_the_wrong_type_fails_alone(self):
    result = params_manager.restore_backup_params({"IsMetric": "yes", "FordPrefLateralControl": 1}, self.params, onroad=False)
    self.assertEqual([f["param"] for f in result["failed"]], ["IsMetric"])
    self.assertEqual(result["restored"], ["FordPrefLateralControl"])
    self.assertIsNone(self.params.get("IsMetric"))

  def test_whole_number_float_from_the_browser_is_restored_as_float(self):
    # JavaScript writes 2.0 as 2
    params_manager.restore_backup_params({"custom_path_offset_curv": 2}, self.params, onroad=False)
    restored = self.params.get("custom_path_offset_curv")
    self.assertEqual(restored, 2.0)
    self.assertIs(type(restored), float)

  def test_model_caches_are_neither_exported_nor_restored(self):
    # the model downloader trusts the URLs and hashes in these caches, so a backup must not supply them
    caches = ("ModelManager_ModelsCache", "ModelManager_ModelsCache_Chestnut")
    for key in caches:
      self.assertTrue("BACKUP" in params_manager._load_param_attributes_cache()[key], key)
      self.params.put(key, {"bundles": []}, block=True)
    self.assertFalse(set(caches) & set(params_manager.export_backup_params(self.params)))
    for key in caches:
      self.params.remove(key)
    backup = {key: json.dumps({"bundles": [{"url": "https://example.invalid/model"}]}) for key in caches}
    result = params_manager.restore_backup_params(backup, self.params, onroad=False)
    self.assertEqual(sorted(result["skipped"]), sorted(caches))
    for key in caches:
      self.assertIsNone(self.params.get(key))

  def test_a_write_that_does_not_land_is_reported_failed(self):
    # Params.put drops the native write's error (a full disk, say): a restored value is read back
    with mock.patch.object(self.params, "put"):  # the write goes nowhere
      result = params_manager.restore_backup_params({"IsMetric": True}, self.params, onroad=False)
    self.assertEqual(result["restored"], [])
    self.assertEqual([f["param"] for f in result["failed"]], ["IsMetric"])
    self.assertFalse(result["success"])


class TestOnroadStateIsReadOnly(ParamsTestCase):
  def test_the_portal_cannot_write_isoffroad(self):
    # the portal's onroad lockout (restore included) reads IsOffroad, which only the manager may set
    result = params_manager.set_param_value("IsOffroad", True, self.params)
    self.assertFalse(result["success"])
    self.assertIsNone(self.params.get("IsOffroad"))


class TestCategory(unittest.TestCase):
  def test_bluepilot_block_markers_are_in_the_header(self):
    # a renamed marker would silently put every BluePilot param under "System"
    header = params_manager.PARAMS_KEYS_H.read_text()
    for marker in ("// BluePilot Ford lateral control:", "// BluePilot (BPx): BluePilot's own settings"):
      self.assertIn(marker, header)

  def test_bluepilot_params_are_bluepilot(self):
    # first of the lateral block, first of the BPx block, last in the list
    for key in ("FordPrefLateralControl", "ShowBlindspotOverlay", "BPHideOnroadBorder", "WifiFavoriteSSID"):
      self.assertEqual(params_manager.categorize_param(key), "BluePilot", key)

  def test_upstream_params_are_system(self):
    # IsMetric is upstream; TorqueParamsOverrideLatAccelFactor is the line just above the BluePilot blocks
    for key in ("IsMetric", "TorqueParamsOverrideLatAccelFactor"):
      self.assertEqual(params_manager.categorize_param(key), "System", key)


if __name__ == "__main__":
  unittest.main()
