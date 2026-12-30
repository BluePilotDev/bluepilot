from collections import defaultdict
from typing import cast
from unittest import mock

import openpilot.cereal.messaging as messaging
from openpilot.cereal import custom
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.selfdrive.car.interfaces import initialize_params
from openpilot.sunnypilot.selfdrive.controls.controlsd_ext import ControlsExt

SETTINGS = ("disable_BP_long_UI", "disable_downhill_comp_UI", "send_hands_free_cluster_msg", "BPLaneChangeCluster")
DEFAULT_ON = ("BPLaneChangeCluster",)


class _SM(dict):
  seen = defaultdict(bool)
  recv_frame = defaultdict(int)  # state_control_ext re-reads the leads when radarState's frame moves


class _Written:
  """Params with some keys written, layered over Params."""
  def __init__(self, params: Params, **written):
    self._params, self._written = params, written

  def get(self, key, return_default=False):
    return self._written[key] if key in self._written else self._params.get(key, return_default=return_default)


def _published(params, bluepilot: bool) -> dict[str, bytes]:
  """CarControlSP.params as controlsd_ext builds it for a Ford (lateralInputsRequired)."""
  ext = ControlsExt.__new__(ControlsExt)  # state_control_ext needs only these
  ext.params = params
  ext._bp_unknown_keys_logged = set()
  ext._lead_frame, ext._leads = -1, ({}, {})
  ext.CP_SP = custom.CarParamsSP.new_message(lateralInputsRequired=True)
  sm = _SM({s: getattr(messaging.new_message(s), s) for s in ('radarState', 'selfdriveStateSP', 'modelV2', 'vehicleParameters')})
  sm['pandaStates'] = messaging.new_message('pandaStates', 0).pandaStates
  with mock.patch("openpilot.common.bluepilot.is_bluepilot", return_value=bluepilot):
    CC_SP = ext.state_control_ext(cast(messaging.SubMaster, sm))
  return {p.key: p.value for p in CC_SP.params}


class TestBluePilotSettingsPublished(OpenpilotTestCase):
  """The longitudinal and cluster settings the Ford car code on bp-full reads from CarControlSP.params."""

  def setup_method(self):
    self.params = Params()
    for key in SETTINGS:
      self.params.remove(key)

  def test_ford_longitudinal_startup_settings(self):
    self.assertIn({"ford_firmware_long": False}, initialize_params(self.params))
    startup = initialize_params(_Written(self.params, ford_firmware_long=True, disable_BP_long_UI=True))
    self.assertIn({"ford_firmware_long": True}, startup)
    self.assertIn({"disable_BP_long_UI": True}, startup)
    with mock.patch("openpilot.sunnypilot.selfdrive.car.interfaces.is_bluepilot", return_value=False):
      self.assertNotIn({"ford_firmware_long": False}, initialize_params(self.params))

  def test_never_set_publishes_the_default(self):
    published = _published(self.params, bluepilot=True)
    for key in SETTINGS:
      self.assertEqual(published[key], b"1" if key in DEFAULT_ON else b"0", key)

  def test_menu_value_is_published(self):
    for key in SETTINGS:
      self.assertEqual(_published(_Written(self.params, **{key: True}), bluepilot=True)[key], b"1", key)

  def test_not_published_when_not_bluepilot(self):
    published = _published(self.params, bluepilot=False)
    for key in SETTINGS:
      self.assertNotIn(key, published)
    from opendbc.bluepilot_lateral.classic.values import BP_LATERAL_PARAMS
    self.assertEqual(set(published), set(BP_LATERAL_PARAMS))  # BluePilot's own lateral's tuning still is


class TestWithoutBpxCarCode(OpenpilotTestCase):
  def test_missing_car_code_publishes_nothing(self):
    import sys
    from unittest import mock
    from openpilot.sunnypilot.selfdrive.controls.controlsd_ext import ControlsExt
    ext = ControlsExt.__new__(ControlsExt)
    with mock.patch("openpilot.common.bluepilot.is_bluepilot", return_value=True), \
         mock.patch.dict(sys.modules, {"opendbc.sunnypilot.car.ford.bluepilot.hud_ext": None}):
      assert ext.read_bpx_params() == []


class TestPublishedSettingsAreCached(OpenpilotTestCase):
  def test_bpx_settings_are_cached_with_the_lateral_ones(self):
    calls = []

    class Counting(_Written):
      def get(self, key, return_default=False):
        calls.append(key)
        return super().get(key, return_default=return_default)

    ext = ControlsExt.__new__(ControlsExt)
    ext.params = cast(Params, Counting(Params()))
    ext._bp_unknown_keys_logged = set()
    with mock.patch("openpilot.common.bluepilot.is_bluepilot", return_value=True):
      first = ext.published_params()
      keys = {e["key"] for e in first}
      for key in SETTINGS:
        self.assertTrue(key in keys, key)
      reads = len(calls)
      for _ in range(20):  # 20 more frames: nothing is read again
        self.assertIs(ext.published_params(), first)
      self.assertEqual(len(calls), reads)
      ext._bp_params_cache_time -= 1.0  # past the refresh period: everything is read once more
      ext.published_params()
      self.assertEqual(len(calls), 2 * reads)


class TestBlinkerHoldPublished(OpenpilotTestCase):
  """BPLaneChangeBlinkerHold reaches the Ford car code (turn_request.py); off until the driver turns it on."""

  def setup_method(self):
    self.params = Params()
    self.params.remove("BPLaneChangeBlinkerHold")

  def test_default_off(self):
    self.assertEqual(_published(self.params, bluepilot=True)["BPLaneChangeBlinkerHold"], b"0")

  def test_menu_on_is_published(self):
    self.assertEqual(_published(_Written(self.params, BPLaneChangeBlinkerHold=True), bluepilot=True)["BPLaneChangeBlinkerHold"], b"1")
