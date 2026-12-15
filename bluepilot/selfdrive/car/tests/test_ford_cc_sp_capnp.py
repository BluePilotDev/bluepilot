"""BluePilot: the Ford car code on bp-full reads CarControlSP straight from the capnp message.

card used to hand CI.apply a dataclass converted from the message (convert_carControlSP); upstream deleted the
conversion and now hands it the message itself. Each test builds CarControlSP with controlsd_ext as controlsd does,
then drives two Ford car interfaces on the same CAN: one gets the message, the other the old conversion of it. Every
frame they send must be equal, and the settings, the lead, the per-frame inputs and the ICBM press must reach the car
code (a test changes each one and sees the frames change)."""
import math
from collections import defaultdict
from typing import cast
from unittest import mock

import openpilot.cereal.messaging as messaging
from openpilot.cereal import custom
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.selfdrive.controls.controlsd_ext import ControlsExt
from opendbc.can import CANPacker
from opendbc.car import structs
from opendbc.car.can_definitions import CanData
from opendbc.car.car_helpers import interfaces
from opendbc.car.ford.values import CAR
from opendbc.bluepilot_lateral.tests.harness import F150_2021, car_params
from opendbc.bluepilot_lateral.hosts.sunnypilot.safety_param import init_ford_lateral_sp

STEPS = 300
SETTINGS = ("disable_BP_long_UI", "FordPrefLateralControl")


def convert_carControlSP(struct) -> structs.CarControlSP:
  """card's conversion before upstream removed it (bp-dev before this sync, openpilot/selfdrive/car/helpers.py)."""
  def remove_deprecated(s: dict) -> dict:
    return {k: v for k, v in s.items() if not k.endswith('DEPRECATED')}

  d = struct.to_dict()
  out = structs.CarControlSP(**remove_deprecated({k: v for k, v in d.items() if not isinstance(k, dict)}))
  out.mads = structs.ModularAssistiveDrivingSystem(**remove_deprecated(d.get('mads', {})))
  out.params = [structs.CarControlSP.Param(**remove_deprecated(p)) for p in d.get('params', [])]
  out.leadOne = structs.LeadData(**remove_deprecated(d.get('leadOne', {})))
  out.leadTwo = structs.LeadData(**remove_deprecated(d.get('leadTwo', {})))
  out.intelligentCruiseButtonManagement = structs.IntelligentCruiseButtonManagement(
    **remove_deprecated(d.get('intelligentCruiseButtonManagement', {})))
  out.lateralInputs = structs.LateralInputs(**remove_deprecated(d.get('lateralInputs', {})))
  return out


class _SM(dict):
  recv_frame = defaultdict(int)
  seen = defaultdict(lambda: True)
  valid = defaultdict(lambda: True)
  alive = defaultdict(lambda: True)


class _Written:
  def __init__(self, params: Params, written: dict):
    self._params, self._written = params, written

  def get(self, key, return_default=False):
    return self._written[key] if key in self._written else self._params.get(key, return_default=return_default)


def _sm(step: int, lead: bool, button: str, path_curv: float) -> messaging.SubMaster:
  model = messaging.new_message('modelV2').modelV2
  t = [10.0 * (i / 32) ** 2 for i in range(33)]
  curv = path_curv * math.sin(step / 40)
  model.position.x = [20. * ti for ti in t]
  model.position.y = [0.5 * curv * (20. * ti) ** 2 for ti in t]
  model.orientationRate.z = [curv * 20.] * 33
  model.init('laneLines', 4)
  for i, y in enumerate((-5.4, -1.8, 1.8, 5.4)):
    model.laneLines[i].x = [20. * ti for ti in t]
    model.laneLines[i].y = [y + 0.5 * curv * (20. * ti) ** 2 for ti in t]
  model.laneLineProbs = [0.2, 0.9, 0.9, 0.2]
  model.laneLineStds = [0.5, 0.1, 0.1, 0.5]
  vp = messaging.new_message('vehicleParameters').vehicleParameters
  vp.steerRatio, vp.stiffnessFactor = 17., 1.
  radar = messaging.new_message('radarState').radarState
  radar.leadOne.present = lead
  radar.leadOne.dRel, radar.leadOne.vRel, radar.leadOne.vLead = 25., -3., 17.
  sd = messaging.new_message('selfdriveStateSP').selfdriveStateSP
  sd.intelligentCruiseButtonManagement.sendButton = button
  if button == "increase":
    sd.intelligentCruiseButtonManagement.state = "increasing"
  sd.mads.enabled = True
  sm = _SM(modelV2=model, vehicleParameters=vp, radarState=radar, selfdriveStateSP=sd,
           lateralDelay=messaging.new_message('lateralDelay').lateralDelay)
  ps = messaging.new_message('pandaStates', 1).pandaStates
  ps[0].controlsAllowed = True
  ps[0].safetyModel = structs.CarParams.SafetyModel.ford
  sm['pandaStates'] = ps
  sm.recv_frame['radarState'] = step
  return cast(messaging.SubMaster, sm)


class _Drive:
  """A Ford car interface fed the CAN of a steady drive at 25 m/s (56 mph: above 50 mph BP longitudinal brakes only
  for a lead)."""
  def __init__(self, firmware: bool, stock_acc: bool):
    self.CP = car_params(CAR.FORD_F_150_MK14, F150_2021)
    self.CP.openpilotLongitudinalControl = not stock_acc
    CI = interfaces[CAR.FORD_F_150_MK14]
    self.CP_SP = CI.get_non_essential_params_sp(self.CP, CAR.FORD_F_150_MK14)
    self.CP_SP.intelligentCruiseButtonManagementAvailable = True
    init_ford_lateral_sp(self.CP, self.CP_SP, {"FordPrefFirmwareLateral": "1" if firmware else "0"})
    self.CI = CI(self.CP, self.CP_SP)
    self.packer = CANPacker("ford_lincoln_base_pt")
    self.counter = 0

  def step(self, t: int, CC, CC_SP) -> list:
    v = 25.
    msgs = [
      self.packer.make_can_msg("EngBrakeData", 0, {"CcStat_D_Actl": 5}),  # PCM cruise engaged
      self.packer.make_can_msg("BrakeSysFeatures", 0, {"Veh_V_ActlBrk": v * 3.6, "VehVActlBrk_D_Qf": 3,
                                                       "VehVActlBrk_No_Cnt": self.counter % 16}),
      self.packer.make_can_msg("EngVehicleSpThrottle2", 0, {"Veh_V_ActlEng": v * 3.6, "VehVActlEng_D_Qf": 3}),
      self.packer.make_can_msg("Yaw_Data_FD1", 0, {"VehYaw_W_Actl": -0.04, "VehYawWActl_D_Qf": 3,
                                                   "VehRollYaw_No_Cnt": self.counter % 256}),
      self.packer.make_can_msg("Lane_Assist_Data3_FD1", 0, {"LatCtlSte_D_Stat": 2, "LatCtlCpblty_D_Stat": 1}),
      self.packer.make_can_msg("BrakeSnData_3", 0, {"VehYawComp_W_Actl": math.degrees(-0.04)}),
    ]
    self.counter += 1
    self.CI.update([(t, [CanData(a, d, b) for a, d, b in msgs])])
    _, sends = self.CI.apply(CC, CC_SP, t)
    return sorted(sends)


def _ext(params) -> ControlsExt:
  ext = ControlsExt.__new__(ControlsExt)  # state_control_ext needs only these
  ext.params = params
  ext._bp_unknown_keys_logged = set()
  ext._lead_frame, ext._leads = -1, ({}, {})
  ext.CP_SP = custom.CarParamsSP.new_message(lateralInputsRequired=True)
  return ext


def _frames(firmware: bool, written: dict, lead=True, button="none", path_curv=0.004, convert=False, stock_acc=False) -> list:
  """Every frame a Ford sends over STEPS steps, CarControlSP from controlsd_ext; convert: the old dataclass path."""
  ext = _ext(_Written(Params(), written))
  drive = _Drive(firmware, stock_acc)
  out = []
  with mock.patch("openpilot.common.bluepilot.is_bluepilot", return_value=True):
    for step in range(STEPS):
      CC = structs.CarControl.new_message()
      CC.enabled = CC.latActive = True
      CC.longActive = not stock_acc
      CC.actuators.curvature = 0.002
      CC.actuators.accel = -0.3  # below the no-lead braking threshold in ford-op/opendbc#86
      CC.cruiseControl.cancel = False
      CC_SP = ext.state_control_ext(_sm(step, lead, button, path_curv)).as_reader()
      out.append(drive.step((step + 1) * 10_000_000, CC.as_reader(), convert_carControlSP(CC_SP) if convert else CC_SP))
  return out


class TestFordReadsCapnpCarControlSP(OpenpilotTestCase):
  def setup_method(self):
    params = Params()
    for key in SETTINGS:
      params.remove(key)

  def _same_as_converted(self, firmware: bool, **kw):
    self.assertEqual(_frames(firmware, {}, **kw), _frames(firmware, {}, convert=True, **kw))

  def test_classic_same_as_converted(self):
    self._same_as_converted(False)

  def test_database_tuning_same_as_converted(self):
    self._same_as_converted(True)

  def test_icbm_press_same_as_converted(self):
    self._same_as_converted(False, stock_acc=True, button="increase")

  def test_angle_mode_without_lead_same_as_converted(self):
    self.assertEqual(_frames(False, {"FordPrefLateralControl": 1}, lead=False),
                     _frames(False, {"FordPrefLateralControl": 1}, lead=False, convert=True))

  def test_the_message_reaches_the_car_code(self):
    base = _frames(False, {})
    # each of these is read from CarControlSP by the car code; an ignored field would leave the frames unchanged
    self.assertTrue(base != _frames(False, {}, lead=False), "leadOne")
    self.assertNotEqual(_frames(False, {}, stock_acc=True), _frames(False, {}, stock_acc=True, button="increase"),
                        "intelligentCruiseButtonManagement")
    # With no lead above 50 mph, only BluePilot coasts through this gentle slowdown.
    self.assertTrue(_frames(False, {}, lead=False) != _frames(False, {"disable_BP_long_UI": True}, lead=False),
                    "params: a BPx setting")
    self.assertTrue(base != _frames(False, {"FordPrefLateralControl": 1}), "params: a lateral setting (angle mode)")
    self.assertTrue(base != _frames(False, {}, path_curv=0.008), "lateralInputs: the model path")
