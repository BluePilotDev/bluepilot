"""A car start with A-ICBM, on the real Ford car code: a TRON Maverick (stock ICBM unavailable) and a 2022-24 one."""
import json
import os
import tempfile
import time
from copy import copy
from pathlib import Path

from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.ford.values import CAR, FordSafetyFlags
from opendbc.safety.tests.libsafety import libsafety_py
from openpilot.cereal import custom, messaging
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.sunnypilot.selfdrive.car.interfaces import setup_interfaces
from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlannerSP
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.common import Mode as SpeedLimitMode
from bluepilot.aicbm.links import build_083_tx_payload
from bluepilot.aicbm.panda_bridge import AicbmPandaBridge, write_panda_tx_request
from bluepilot.backend.companion_settings import Context, passes

TRON = CAR.FORD_MAVERICK_MK1_5
STOCK_ICBM = CAR.FORD_MAVERICK_MK1
STEERING_DATA = 0x083
SETTINGS_UI = Path(__file__).resolve().parents[3] / "openpilot/sunnypilot/sunnylink/settings_ui.json"
SCC = ("SmartCruiseControlVision", "SmartCruiseControlMap")


class TestAicbmCarStart(OpenpilotTestCase):
  def setUp(self):
    self.params = Params()

  def start(self, platform, aicbm: bool, icbm: bool = True, software: bool = True):
    for key in (*SCC, "CustomAccIncrementsEnabled"):
      self.params.put_bool(key, True, block=True)
    self.params.put("SpeedLimitMode", int(SpeedLimitMode.assist), block=True)
    self.params.put("AicbmTransport", int(software), block=True)  # 1: Software (Panda), 0: Hardware (USB CAN)
    self.params.put_bool("AicbmEnabled", aicbm, block=True)
    self.params.put_bool("IntelligentCruiseButtonManagement", icbm, block=True)
    car_interface = interfaces[platform]
    fingerprint = gen_empty_fingerprint()
    if platform == TRON:
      fingerprint[2][0x3d6] = 16  # the 16-byte camera message that puts the panda in its TRON rules
    CP = car_interface.get_params(platform, fingerprint, [], False, False, False)
    CP_SP = car_interface.get_params_sp(CP, platform, fingerprint, [], False, False, False)
    CP.openpilotLongitudinalControl = False
    CI = car_interface(CP, CP_SP)
    setup_interfaces(CI, self.params)
    return CI, AicbmPandaBridge.from_car(CI.CP, CI.CP_SP, self.params)

  def presses(self, CI, bridge) -> int:
    """Steering_Data_FD1 frames the car code sends while the controller asks stock ICBM for Set+."""
    msg = custom.CarControlSP.new_message()
    msg.intelligentCruiseButtonManagement.sendButton = "increase"
    CI.update([])  # the car state the controller copies stock values from
    CC = structs.CarControl()
    CC.enabled = True
    sent = 0
    for _ in range(20):
      _, can_sends = CI.apply(CC.as_reader(), bridge.filter_stock_icbm(msg.as_reader()), 0)
      sent += sum(m[0] == STEERING_DATA for m in can_sends)
    return sent

  def test_tron_gets_curve_targets_but_no_stock_icbm_presses(self):
    CI, bridge = self.start(TRON, aicbm=True)
    self.assertFalse(CI.CP_SP.intelligentCruiseButtonManagementAvailable)
    self.assertTrue(all(self.params.get_bool(k) for k in SCC))  # all the planner needs to publish curve targets
    # stock ICBM's other half stays off with it: openpilot's own set speed, its press increments, Speed Limit Assist
    self.assertTrue(CI.CP_SP.pcmCruiseSpeed)
    self.assertFalse(self.params.get_bool("CustomAccIncrementsEnabled"))
    self.assertEqual(self.params.get("SpeedLimitMode"), int(SpeedLimitMode.warning))
    self.assertEqual(self.presses(CI, bridge), 0)

  def test_tron_software_transport_presses_only_when_chosen_and_the_panda_allows_it(self):
    for software in (True, False):
      with self.subTest(software=software), tempfile.TemporaryDirectory() as tmp:
        CI, bridge = self.start(TRON, aicbm=True, software=software)
        self.assertEqual(bridge.panda_tx_active, software)
        bridge.path = os.path.join(tmp, "tx.json")
        payload = build_083_tx_payload(bytes.fromhex("00e0000002980000"), "set_dec")
        self.assertTrue(write_panda_tx_request(bridge.path, 1, "set_dec", payload, time.monotonic()))
        frames = bridge.extend_can_sends([], controls_allowed=True, cruise_engaged=True)
        self.assertEqual([(m.address, m.src) for m in frames], [(STEERING_DATA, 0), (STEERING_DATA, 2)] if software else [])
        # the panda's own rules for this car: allowed while controls are, refused otherwise
        cfg = CI.CP.safetyConfigs[-1]
        self.assertTrue(cfg.safetyParam & FordSafetyFlags.TRON.value)
        safety = libsafety_py.libsafety
        safety.set_current_safety_param_sp(CI.CP_SP.safetyParam)
        self.assertEqual(safety.set_safety_hooks(cfg.safetyModel.raw, cfg.safetyParam), 0)
        safety.init_tests()
        for controls_allowed in (True, False):
          safety.set_controls_allowed(controls_allowed)
          for m in frames:
            self.assertEqual(bool(safety.safety_tx_hook(libsafety_py.make_CANPacket(m.address, m.src, m.dat))), controls_allowed)

  def test_tron_without_aicbm_is_unchanged(self):
    CI, _ = self.start(TRON, aicbm=False)
    self.assertTrue(CI.CP_SP.pcmCruiseSpeed)
    self.assertFalse(any(self.params.get_bool(k) for k in SCC))

  def test_a_new_users_first_start_slows_for_curves(self):
    """Only the switch is on; Vision was cleared at an earlier start without A-ICBM. Then the driver turns Vision off."""
    for platform in (TRON, STOCK_ICBM):
      with self.subTest(platform=platform):
        CI, _ = self.start(platform, aicbm=False, icbm=False)
        self.assertFalse(self.params.get_bool("SmartCruiseControlVision"))
        self.params.put_bool("AicbmEnabled", True, block=True)
        setup_interfaces(CI, self.params)
        self.assertTrue(self.params.get_bool("SmartCruiseControlVision"))
        self.assertFalse(self.params.get_bool("SmartCruiseControlMap"))
        self.params.put_bool("SmartCruiseControlVision", False, block=True)
        setup_interfaces(CI, self.params)
        self.assertFalse(self.params.get_bool("SmartCruiseControlVision"))

  def test_only_one_of_icbm_and_aicbm_runs(self):
    for icbm in (True, False):
      for aicbm in (True, False):
        with self.subTest(icbm=icbm, aicbm=aicbm):
          CI, bridge = self.start(STOCK_ICBM, aicbm=aicbm, icbm=icbm)
          icbm_runs = icbm and not aicbm  # with both on, A-ICBM wins
          self.assertTrue(CI.CP_SP.intelligentCruiseButtonManagementAvailable)
          self.assertEqual(self.params.get_bool("IntelligentCruiseButtonManagement"), icbm_runs)
          self.assertEqual(CI.CP_SP.pcmCruiseSpeed, not icbm_runs)
          self.assertEqual(bridge.aicbm_active, aicbm)
          self.assertEqual(self.presses(CI, bridge) > 0, icbm_runs)
          self.assertEqual(all(self.params.get_bool(k) for k in SCC), icbm or aicbm)

  def test_ui_turns_icbm_off_while_aicbm_is_on(self):
    for aicbm in (True, False):
      with self.subTest(aicbm=aicbm):
        CI, _ = self.start(STOCK_ICBM, aicbm=aicbm)
        self.params.put_bool("IntelligentCruiseButtonManagement", True, block=True)
        state = copy(ui_state)
        state.params, state.CP, state.CP_SP, state.has_longitudinal_control = self.params, CI.CP, CI.CP_SP, False
        state.has_icbm = True
        state._enforce_constraints()
        self.assertEqual((state.has_icbm, state.has_aicbm), (not aicbm, aicbm))
        self.assertEqual(self.params.get_bool("IntelligentCruiseButtonManagement"), not aicbm)

  def test_settings_gray_each_one_out_while_the_other_is_on(self):
    cruise = next(p for p in json.loads(SETTINGS_UI.read_text())["panels"] if p["id"] == "cruise")
    items = {i["key"]: i for i in cruise["sections"][0]["items"]}

    def usable(key, icbm, aicbm, available=True):
      params = {"IntelligentCruiseButtonManagement": icbm, "AicbmEnabled": aicbm}
      caps = {"brand": "ford", "has_longitudinal_control": False, "icbm_available": available}
      ctx = Context(params=None, capabilities=caps, offroad=True, car_seen=True, values=params)
      return all(passes(r, ctx) for r in items[key]["enablement"])

    for icbm, aicbm, icbm_usable, aicbm_usable in ((False, False, True, True), (True, False, True, False),
                                                   (False, True, False, True), (True, True, False, True)):
      with self.subTest(icbm=icbm, aicbm=aicbm):
        self.assertEqual(usable("IntelligentCruiseButtonManagement", icbm, aicbm), icbm_usable)
        self.assertEqual(usable("AicbmEnabled", icbm, aicbm), aicbm_usable)
    # a leftover ICBM param on a TRON Ford, where its toggle is hidden, must not lock A-ICBM
    self.assertTrue(usable("AicbmEnabled", True, False, available=False))

  def test_ui_keeps_the_smart_cruise_settings_on_tron(self):
    for aicbm in (True, False):
      with self.subTest(aicbm=aicbm):
        CI, _ = self.start(TRON, aicbm=aicbm)
        for key in (*SCC, "CustomAccIncrementsEnabled"):
          self.params.put_bool(key, True, block=True)
        state = copy(ui_state)
        state.params, state.CP, state.CP_SP, state.has_longitudinal_control = self.params, CI.CP, CI.CP_SP, False
        state.has_icbm = False
        state._enforce_constraints()
        self.assertEqual(all(self.params.get_bool(k) for k in SCC), aicbm)
        self.assertFalse(self.params.get_bool("CustomAccIncrementsEnabled"))

  def test_planner_publishes_curve_targets_on_tron_with_aicbm(self):
    for aicbm in (True, False):
      with self.subTest(aicbm=aicbm):
        CI, _ = self.start(TRON, aicbm=aicbm)
        planner = LongitudinalPlannerSP(CI.CP, CI.CP_SP, None)
        v_ego = 25.0
        services = ("carState", "carControl", "carStateSP", "liveMapDataSP", "modelV2", "controlsState", planner.scc.map.gps_location_service)
        sm = {s: getattr(messaging.new_message(s), s) for s in services}
        sm["carState"].vCruiseCluster = v_ego * 3.6
        sm["carControl"].enabled = True  # longActive stays False on stock ACC
        sm["modelV2"].velocity.x = [v_ego] * 33
        sm["modelV2"].orientationRate.z = [0.16] * 33  # 4 m/s^2 at this speed: a sharp bend ahead
        for _ in range(5):
          planner.update_targets(sm, v_ego, 0.0, v_ego)
        self.assertEqual(planner.scc.vision.is_active, aicbm)
        self.assertEqual(planner.scc.vision.output_v_target < v_ego, aicbm)
