"""A car start with A-ICBM, on the real Ford car code: a TRON Maverick (stock ICBM unavailable) and a 2022-24 one."""
from copy import copy

from opendbc.car import structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.ford.values import CAR
from openpilot.cereal import custom
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.sunnypilot.selfdrive.car.interfaces import setup_interfaces
from bluepilot.acbm.panda_bridge import AcbmPandaBridge

TRON = CAR.FORD_MAVERICK_MK1_5
STOCK_ICBM = CAR.FORD_MAVERICK_MK1
STEERING_DATA = 0x083
SCC = ("SmartCruiseControlVision", "SmartCruiseControlMap")


class TestAcbmCarStart(OpenpilotTestCase):
  def setUp(self):
    self.params = Params()

  def start(self, platform, acbm: bool, icbm: bool = True):
    for key in (*SCC, "ShowAdvancedControls"):
      self.params.put_bool(key, True, block=True)
    self.params.put("AcbmTransport", 1, block=True)  # the panda transport, which must stay off on TRON
    self.params.put_bool("AcbmEnabled", acbm, block=True)
    self.params.put_bool("IntelligentCruiseButtonManagement", icbm, block=True)
    car_interface = interfaces[platform]
    CP = car_interface.get_non_essential_params(platform)
    CP_SP = car_interface.get_non_essential_params_sp(CP, platform)
    CP.openpilotLongitudinalControl = False
    CI = car_interface(CP, CP_SP)
    setup_interfaces(CI, self.params)
    return CI, AcbmPandaBridge.from_car(CI.CP, CI.CP_SP, self.params)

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

  def test_tron_gets_curve_targets_but_no_panda_presses(self):
    CI, bridge = self.start(TRON, acbm=True)
    self.assertFalse(CI.CP_SP.intelligentCruiseButtonManagementAvailable)
    self.assertFalse(CI.CP_SP.pcmCruiseSpeed)  # the planner publishes curve targets
    self.assertTrue(all(self.params.get_bool(k) for k in SCC))
    self.assertFalse(bridge.panda_tx_active)
    self.assertEqual(self.presses(CI, bridge), 0)

  def test_tron_without_acbm_is_unchanged(self):
    CI, _ = self.start(TRON, acbm=False)
    self.assertTrue(CI.CP_SP.pcmCruiseSpeed)
    self.assertFalse(any(self.params.get_bool(k) for k in SCC))

  def test_stock_icbm_car_keeps_its_own_switch(self):
    for icbm in (True, False):
      with self.subTest(icbm=icbm):
        CI, bridge = self.start(STOCK_ICBM, acbm=True, icbm=icbm)
        self.assertTrue(CI.CP_SP.intelligentCruiseButtonManagementAvailable)
        self.assertEqual(self.presses(CI, bridge) > 0, icbm)

  def test_ui_keeps_the_smart_cruise_settings_on_tron(self):
    for acbm in (True, False):
      with self.subTest(acbm=acbm):
        CI, _ = self.start(TRON, acbm=acbm)
        for key in SCC:
          self.params.put_bool(key, True, block=True)
        state = copy(ui_state)
        state.params, state.CP, state.CP_SP, state.has_longitudinal_control = self.params, CI.CP, CI.CP_SP, False
        state.has_icbm = False
        state._enforce_constraints()
        self.assertEqual(all(self.params.get_bool(k) for k in SCC), acbm)
