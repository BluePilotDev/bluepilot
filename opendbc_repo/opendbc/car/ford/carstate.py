from opendbc.can import CANDefine, CANParser
from opendbc.car import Bus, create_button_events, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.ford.fordcan import CanBus
from opendbc.car.ford.values import DBC, CarControllerParams, FordFlags
from opendbc.car.interfaces import CarStateBase

from opendbc.sunnypilot.car.ford.mads import MadsCarState
from opendbc.sunnypilot.car.ford.bluepilot.carstate_ext import CarStateExt as BluePilotCarStateExt, can_messages, \
  CLUSTER_MIN_SPEED, CLUSTER_SPEED_HYST_GAP  # BluePilot (bp-full)
from opendbc.sunnypilot.car.ford.carstate_ext import CarStateExt  # BluePilot (bp-full): Edge MK2
from opendbc.sunnypilot.car.ford.bluepilot.mads_main_off import MadsMainOffExt  # BluePilot (bp-full): TRON main ends MADS

ButtonType = structs.CarState.ButtonEvent.Type
GearShifter = structs.CarState.GearShifter
TransmissionType = structs.CarParams.TransmissionType


class CarState(CarStateBase, MadsCarState, CarStateExt):
  def __init__(self, CP, CP_SP):
    CarStateBase.__init__(self, CP, CP_SP)
    MadsCarState.__init__(self, CP, CP_SP)
    CarStateExt.__init__(self, CP, CP_SP)  # BluePilot (bp-full): Edge MK2
    self.bp = BluePilotCarStateExt(CP)  # BluePilot (bp-full)
    self.bp_mads_main_off = MadsMainOffExt(CP)  # BluePilot (bp-full): TRON main ends MADS
    self.cluster_min_speed, self.cluster_speed_hyst_gap = CLUSTER_MIN_SPEED, CLUSTER_SPEED_HYST_GAP  # BluePilot (bp-full)
    can_define = CANDefine(DBC[CP.carFingerprint][Bus.pt])
    if CP.transmissionType == TransmissionType.automatic:
      self.shifter_values = can_define.dv["PowertrainData_10"]["TrnRng_D_Rq"]

    self.distance_button = 0
    self.lc_button = 0
    # TRON camera-side ACC cancel state
    self.acc_adaptive = False        # camera adaptive cruise enabled (AccMemEnbl_B_RqDrv == 1 in ACCDATA_3, 0x18A)
    self.iacc_on = False             # Intelligent ACC active (IaccLamp_D_Rq == 1 in ACCDATA_3, 0x18A)
    self.pers_index = 0              # active driver profile index from Personality_Data_FD1 (0x3E0, default 0)
    self.pcm_cruise_enabled = False  # raw PCM cruise state (CcStat_D_Actl in 4/5) before MadsMainOffExt hides it

  def update(self, can_parsers) -> tuple[structs.CarState, structs.CarStateSP]:
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]

    ret = structs.CarState()
    ret_sp = structs.CarStateSP()

    # Occasionally on startup, the ABS module recalibrates the steering pinion offset, so we need to block engagement
    # The vehicle usually recovers out of this state within a minute of normal driving
    if not self.CP.flags & FordFlags.ALT_STEER_ANGLE:  # BluePilot (bp-full): the Edge MK2 has no SteeringPinion_Data
      ret.vehicleSensorsInvalid = cp.vl["SteeringPinion_Data"]["StePinCompAnEst_D_Qf"] != 3

    # car speed
    ret.vEgoRaw = cp.vl["BrakeSysFeatures"]["Veh_V_ActlBrk"] * CV.KPH_TO_MS
    ret.vEgo, ret.aEgo = self.update_speed_kf(ret.vEgoRaw)
    ret.yawRate = cp.vl["Yaw_Data_FD1"]["VehYaw_W_Actl"]
    ret.standstill = cp.vl["DesiredTorqBrk"]["VehStop_D_Stat"] == 1

    # gas pedal
    ret.gasPressed = cp.vl["EngVehicleSpThrottle"]["ApedPos_Pc_ActlArb"] / 100. > 1e-6

    # brake pedal
    ret.brakePressed = cp.vl["EngBrakeData"]["BpedDrvAppl_D_Actl"] == 2
    ret.parkingBrake = cp.vl["DesiredTorqBrk"]["PrkBrkStatus"] in (1, 2)

    # steering wheel
    if self.CP.flags & FordFlags.ALT_STEER_ANGLE:  # BluePilot (bp-full): Edge MK2
      ret.steeringAngleDeg = CarStateExt.update_alt_steering_angle(self, cp)
    else:
      ret.steeringAngleDeg = cp.vl["SteeringPinion_Data"]["StePinComp_An_Est"]
    ret.steeringTorque = cp.vl["EPAS_INFO"]["SteeringColumnTorque"]
    ret.steeringPressed = self.update_steering_pressed(abs(ret.steeringTorque) > CarControllerParams.STEER_DRIVER_ALLOWANCE, 5)
    ret.steerFaultTemporary = cp.vl["EPAS_INFO"]["EPAS_Failure"] == 1
    ret.steerFaultPermanent = cp.vl["EPAS_INFO"]["EPAS_Failure"] in (2, 3)
    ret.espDisabled = cp.vl["Cluster_Info1_FD1"]["DrvSlipCtlMde_D_Rq"] != 0  # 0 is default mode

    if self.CP.flags & FordFlags.CANFD:
      # this signal is always 0 on non-CAN FD cars
      ret.steerFaultTemporary |= cp.vl["Lane_Assist_Data3_FD1"]["LatCtlSte_D_Stat"] not in (1, 2, 3)

    # cruise state
    is_metric = cp.vl["INSTRUMENT_PANEL"]["METRIC_UNITS"] == 1 if not self.CP.flags & FordFlags.CANFD else self.bp.canfd_is_metric(cp_cam)  # BluePilot
    ret.cruiseState.speed = cp.vl["EngBrakeData"]["Veh_V_DsplyCcSet"] * (CV.KPH_TO_MS if is_metric else CV.MPH_TO_MS)
    ret.cruiseState.enabled = cp.vl["EngBrakeData"]["CcStat_D_Actl"] in (4, 5)
    self.pcm_cruise_enabled = ret.cruiseState.enabled  # raw PCM cruise engaged (0x165) before MadsMainOffExt hides it
    ret.cruiseState.available = cp.vl["EngBrakeData"]["CcStat_D_Actl"] in (3, 4, 5)
    ret.cruiseState.nonAdaptive = cp.vl["Cluster_Info1_FD1"]["AccEnbl_B_RqDrv"] == 0
    if self.CP.flags & FordFlags.TRON:  # read camera adaptive/IACC state and profile index on all TRON platforms:
      self.acc_adaptive = cp_cam.vl["ACCDATA_3"]["AccMemEnbl_B_RqDrv"] == 1  # adaptive cruise enabled in camera (0x18A)
      self.iacc_on = cp_cam.vl["ACCDATA_3"]["IaccLamp_D_Rq"] == 1  # Intelligent ACC active in camera (0x18A)
      self.pers_index = int(cp.vl["Personality_Data_FD1"]["MsgCntrPersIndex_D_Rq"])  # active profile index (0x3E0, default 0)
      if cp_cam.ts_nanos["ACCDATA_3"]["AccMemEnbl_B_RqDrv"] != 0:  # once 0x18A arrived, treat Normal Cruise as non-adaptive:
        ret.cruiseState.nonAdaptive = ret.cruiseState.nonAdaptive or not self.acc_adaptive
    ret.cruiseState.standstill = cp.vl["EngBrakeData"]["AccStopMde_D_Rq"] == 3
    ret.accFaulted = cp.vl["EngBrakeData"]["CcStat_D_Actl"] in (1, 2)
    if not self.CP.openpilotLongitudinalControl:
      ret.accFaulted = ret.accFaulted or cp_cam.vl["ACCDATA"]["CmbbDeny_B_Actl"] == 1
    self.bp_mads_main_off.update_carstate(ret, cp, self.acc_adaptive)  # BluePilot (bp-full): TRON main in MADS hides the truck's engage

    # gear
    if self.CP.transmissionType == TransmissionType.automatic:
      if self.CP.flags & FordFlags.ALT_STEER_ANGLE:  # BluePilot (bp-full): Edge MK2
        gear = CarStateExt.alt_gear(self, cp)
      elif self.CP.flags & FordFlags.CANFD:  # BluePilot (bp-full): the shifter's request, as in BP7
        gear = self.bp.canfd_gear(cp)
      else:
        gear = self.shifter_values.get(cp.vl["PowertrainData_10"]["TrnRng_D_Rq"])
      ret.gearShifter = self.parse_gear_shifter(gear)
    elif self.CP.transmissionType == TransmissionType.manual:
      if bool(cp.vl["BCM_Lamp_Stat_FD1"]["RvrseLghtOn_B_Stat"]):
        ret.gearShifter = GearShifter.reverse
      else:
        ret.gearShifter = GearShifter.drive

    # safety
    ret.stockFcw = bool(cp_cam.vl["ACCDATA_3"]["FcwVisblWarn_B_Rq"])
    ret.stockAeb = bool(cp_cam.vl["ACCDATA_2"]["CmbbBrkDecel_B_Rq"])

    # button presses
    ret.leftBlinker = cp.vl["Steering_Data_FD1"]["TurnLghtSwtch_D_Stat"] == 1
    ret.rightBlinker = cp.vl["Steering_Data_FD1"]["TurnLghtSwtch_D_Stat"] == 2
    # TODO: block this going to the camera otherwise it will enable stock TJA
    ret.genericToggle = bool(cp.vl["Steering_Data_FD1"]["TjaButtnOnOffPress"])
    prev_distance_button = self.distance_button
    prev_lc_button = self.lc_button
    self.distance_button = cp.vl["Steering_Data_FD1"]["AccButtnGapTogglePress"]
    self.lc_button = bool(cp.vl["Steering_Data_FD1"]["TjaButtnOnOffPress"])

    # lock info
    ret.doorOpen = any([cp.vl["BodyInfo_3_FD1"]["DrStatDrv_B_Actl"], cp.vl["BodyInfo_3_FD1"]["DrStatPsngr_B_Actl"],
                        cp.vl["BodyInfo_3_FD1"]["DrStatRl_B_Actl"], cp.vl["BodyInfo_3_FD1"]["DrStatRr_B_Actl"]])
    ret.seatbeltUnlatched = cp.vl["RCMStatusMessage2_FD1"]["FirstRowBuckleDriver"] == 2

    # blindspot sensors
    if self.CP.flags & FordFlags.HAS_BSM:
      cp_bsm = cp_cam if self.CP.flags & FordFlags.CANFD else cp
      ret.leftBlindspot = cp_bsm.vl["Side_Detect_L_Stat"]["SodDetctLeft_D_Stat"] != 0
      ret.rightBlindspot = cp_bsm.vl["Side_Detect_R_Stat"]["SodDetctRight_D_Stat"] != 0

    # Stock steering buttons so that we can passthru blinkers etc.
    self.buttons_stock_values = cp.vl["Steering_Data_FD1"]
    # Stock values from IPMA so that we can retain some stock functionality
    self.acc_tja_status_stock_values = cp_cam.vl["ACCDATA_3"]
    self.lkas_status_stock_values = cp_cam.vl["IPMA_Data"]

    MadsCarState.update_mads(self, ret, can_parsers)
    self.bp.update(ret, ret_sp, cp, cp_cam)  # BluePilot (bp-full): cruise buttons, posted limit, hybrid values

    ret.buttonEvents = [
      *create_button_events(self.distance_button, prev_distance_button, {1: ButtonType.gapAdjustCruise}),
      *create_button_events(self.lc_button, prev_lc_button, {1: ButtonType.lkas}),
      *self.bp.button_events,  # BluePilot (bp-full)
      *self.bp_mads_main_off.button_events,  # BluePilot (bp-full): TRON main ends MADS when the truck refuses
    ]
    return ret, ret_sp

  @staticmethod
  def get_can_parsers(CP, CP_SP):
    pt_messages, cam_messages = can_messages(CP)  # BluePilot (bp-full): its optional messages, before anything reads them
    if CP.flags & FordFlags.ALT_STEER_ANGLE:  # BluePilot (bp-full): Edge MK2
      pt_messages += CarStateExt.alt_steer_angle_messages()
    if CP.flags & FordFlags.TRON:  # TRON: 0x3E0 profile index (optional, 1 Hz on some trucks) for camera ACC cancel
      pt_messages.append(("Personality_Data_FD1", float('nan')))
    return {
      Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], pt_messages, CanBus(CP).main),
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], cam_messages, CanBus(CP).camera),
    }
