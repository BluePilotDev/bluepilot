from collections import defaultdict
from unittest import mock

import openpilot.cereal.messaging as messaging
from opendbc.car import structs
from openpilot.cereal import custom, log
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.selfdrive.controls.controlsd_ext import ControlsExt

SETTINGS = ("disable_BP_long_UI", "disable_downhill_comp_UI", "send_hands_free_cluster_msg", "BPLaneChangeCluster",
            "send_wheel_vibration_alerts", "send_cluster_alert_chime")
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
    CC_SP = ext.state_control_ext(sm)
  return {p.key: p.value for p in CC_SP.params}


class TestBluePilotSettingsPublished(OpenpilotTestCase):
  """The longitudinal and cluster settings the Ford car code on bp-full reads from CarControlSP.params."""

  def setup_method(self):
    self.params = Params()
    for key in SETTINGS:
      self.params.remove(key)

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
    ext.params = Counting(Params())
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


class TestHudAudibleAlert(OpenpilotTestCase):
  """hudControl.audibleAlert carries the alert's sound to the Ford car code while the wheel shakes or the dash chimes for alerts."""

  def _ext(self, on: bool, key="send_wheel_vibration_alerts"):
    ext = ControlsExt.__new__(ControlsExt)
    ext.params = _Written(Params(), **{key: on})
    ext._bp_unknown_keys_logged = set()
    with mock.patch("openpilot.common.bluepilot.is_bluepilot", return_value=True):
      ext.published_params()
    return ext

  @staticmethod
  def _sound(name):
    ss = messaging.new_message('selfdriveState')
    ss.selfdriveState.alertSound = name
    return ss.as_reader().selfdriveState.alertSound

  def test_every_sound_can_be_assigned(self):
    """The real message types, as controlsd uses them. A sound renamed on one side must not drop out silently, so the
    ones that become none are listed."""
    ext, dropped = self._ext(True), set()
    for name in log.SelfdriveState.AudibleAlert.schema.enumerants:
      with self.subTest(sound=name):
        CC = structs.CarControl.new_message()
        CC.hudControl.audibleAlert = ext.hud_audible_alert(self._sound(name))
        got = str(CC.hudControl.audibleAlert)
        if got == "none":
          dropped.add(name)
        else:
          self.assertEqual(got, "warningImmediate" if name.startswith("warningImmediate") else name)
    self.assertEqual(dropped, {"none", "preAlert", "complete"})

  def test_the_lane_departure_setting_is_published_too(self):
    """wheel_alert_ext.py shakes the wheel for a departure only with openpilot's own lane departure warnings on."""
    for on in (True, False):
      published = _published(_Written(Params(), IsLdwEnabled=on), bluepilot=True)
      self.assertEqual(published["IsLdwEnabled"], b"1" if on else b"0")

  def test_the_chime_alone_gets_the_sound_too(self):
    self.assertEqual(self._ext(True, "send_cluster_alert_chime").hud_audible_alert(self._sound("warningSoft")), "warningSoft")

  def test_none_with_both_settings_off(self):
    for ext in (self._ext(False), ControlsExt.__new__(ControlsExt)):  # and on a car that reads no settings
      for name in log.SelfdriveState.AudibleAlert.schema.enumerants:
        self.assertEqual(ext.hud_audible_alert(self._sound(name)), "none")

  def test_a_number_without_a_name_is_none(self):
    ext = self._ext(True)
    for raw in (12, 200, 65535):
      self.assertEqual(ext.hud_audible_alert(self._sound(raw)), "none")

  def test_warning_sounds_are_the_cars_critical_alert(self):
    from opendbc.sunnypilot.car.ford.bluepilot import wheel_alert_ext
    ext = self._ext(True)
    for name, level in (("warningImmediateSystem", wheel_alert_ext.CRITICAL), ("warningImmediateUser", wheel_alert_ext.CRITICAL),
                        ("warningSoft", wheel_alert_ext.CRITICAL), ("promptRepeat", wheel_alert_ext.TAKE_CONTROL)):
      with self.subTest(sound=name):
        CC = structs.CarControl.new_message()
        CC.hudControl.visualAlert = "steerRequired"
        CC.hudControl.audibleAlert = ext.hud_audible_alert(self._sound(name))
        self.assertEqual(wheel_alert_ext.wanted(CC.hudControl.as_reader())[0], level)
