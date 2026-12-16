import dataclasses
from types import SimpleNamespace
from unittest import mock

import openpilot.cereal.messaging as messaging
from openpilot.cereal import custom
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from opendbc.bluepilot_lateral.host_types import ClassicStatus, LateralStatus
from opendbc.car import structs

from bluepilot.selfdrive.car import bp_card_publisher
from bluepilot.selfdrive.car.bp_card_publisher import publish_car_state_bp, publish_controller_state_bp

LateralMode = custom.ControllerStateBP.LateralMode


class _PM:
  def __init__(self):
    self.sent = {}

  def send(self, name, msg):
    self.sent[name] = messaging.log_from_bytes(msg.to_bytes())


def _ford(status=None, car_state_bp=None, fingerprint_source="fw", classic=None):
  """classic: BluePilot's own lateral's ClassicStatus while it steers (None: firmware control or the stock path)."""
  CP = structs.CarParams(carFingerprint="FORD_F_150_MK14")
  CP.fingerprintSource = getattr(structs.CarParams.FingerprintSource, fingerprint_source)
  return SimpleNamespace(CP=CP,
                         CC=SimpleNamespace(bp=SimpleNamespace(status=lambda: status or LateralStatus(), classic_status=lambda: classic)),
                         CS=SimpleNamespace(bp=SimpleNamespace(car_state_bp=car_state_bp or {})))


def _controller_state_bp(CI):
  pm = _PM()
  publish_controller_state_bp(CI, pm)
  return pm.sent["controllerStateBP"]


class TestControllerStateBP(OpenpilotTestCase):
  def test_carries_the_lateral_status(self):
    status = LateralStatus(active=True, supportLevel=2, supportReason="matched", strategy="ML3V-14D003-BD",
                           dataFile="ML34-14D007-EDL", laneMessage="path", requestState=2, pscmState=2, pscmLimit=0,
                           pscmCapability=1, pscmLimitAlert=True, commandedCurvature=0.004, pathAngle=0.01, limited=True, degraded=True,
                           degradedReason="why")
    msg = _controller_state_bp(_ford(status))
    self.assertTrue(msg.valid)
    lateral = msg.controllerStateBP.lateral
    for field, value in dataclasses.asdict(status).items():
      published = getattr(lateral, field)
      if isinstance(value, float):
        self.assertAlmostEqual(published, value, places=6, msg=field)
      else:
        self.assertEqual(published, value, field)

  def test_every_live_slot_is_written(self):
    """Every field of the schema's Lateral struct under a live name is one the library's LateralStatus writes, and the
    other way round. A slot no longer written keeps its number and is named DEPRECATED (a capnp field is never
    removed or renumbered). The health check's gain windows and sensor zeros (curvatureGain, limitedShare,
    pandaTxBlocked, standstillYawRate, standstillSteeringTorque) are no longer written, so they carry DEPRECATED names."""
    live = {f for f in custom.ControllerStateBP.Lateral.schema.fields if not f.endswith("DEPRECATED")}
    written = {f.name for f in dataclasses.fields(LateralStatus)}
    self.assertEqual(live - written, set())
    self.assertEqual(written - live, set())

  def test_lateral_mode(self):
    cases = [
      (LateralStatus(active=False), None, LateralMode.openpilot),
      (LateralStatus(active=True), None, LateralMode.curvature),
      (LateralStatus(active=True), ClassicStatus(primary_lateral_control=0), LateralMode.curvature),
      (LateralStatus(active=True), ClassicStatus(primary_lateral_control=1), LateralMode.angle),
    ]
    for status, classic, mode in cases:
      with self.subTest(status=status, classic=classic):
        self.assertEqual(_controller_state_bp(_ford(status, classic=classic)).controllerStateBP.activeLateralMode, mode)

  def test_carries_bluepilots_own_lateral_diagnostics(self):
    """While BluePilot's own lateral steers: its six diagnostics in controllerStateBP's first fields, as bp-dev has them."""
    classic = ClassicStatus(lateralUncertainty=0.25, angleRateLimited=True, curvatureRateLimited=True,
                            curvatureDeviationLimited=True, humanTurnLateralPaused=True, stallBlipActive=True,
                            primary_lateral_control=1)
    cs = _controller_state_bp(_ford(LateralStatus(active=True), classic=classic)).controllerStateBP
    self.assertAlmostEqual(cs.lateralUncertainty, 0.25)
    self.assertTrue(cs.angleRateLimited and cs.curvatureRateLimited and cs.curvatureDeviationLimited and
                    cs.humanTurnLateralPaused and cs.stallBlipActive)
    off = _controller_state_bp(_ford(LateralStatus(active=True))).controllerStateBP
    self.assertFalse(off.angleRateLimited or off.curvatureRateLimited or off.curvatureDeviationLimited or
                     off.humanTurnLateralPaused or off.stallBlipActive)

  def test_fingerprint_fields(self):
    cs = _controller_state_bp(_ford(fingerprint_source="fixed")).controllerStateBP
    self.assertTrue(cs.bmsFingerprintForced)
    self.assertEqual(cs.bmsFingerprint, "FORD_F_150_MK14")
    self.assertFalse(_controller_state_bp(_ford(fingerprint_source="fw")).controllerStateBP.bmsFingerprintForced)

  def test_settings_snapshot(self):
    # the 47 bms* fields of ControllerStateBP: 45 settings plus the two fingerprint fields (@8, the web routes server, and
    # @34, Ford radar vision-only, are retired)
    snapshot = bp_card_publisher._refresh_settings_cache()
    bms_fields = {f for f in custom.ControllerStateBP.schema.fields if f.startswith("bms") and not f.startswith("bmsRemovedSpare")}
    self.assertEqual(len(bms_fields), 47)
    self.assertEqual(set(snapshot) | {"bmsFingerprintForced", "bmsFingerprint"}, bms_fields)
    cs = _controller_state_bp(_ford()).controllerStateBP
    self.assertAlmostEqual(cs.bmsTwelveVBatteryLimit, snapshot["bmsTwelveVBatteryLimit"], places=5)
    self.assertEqual(cs.bmsShowBlindspotOverlay, snapshot["bmsShowBlindspotOverlay"])


  def test_angle_lanefull_records_the_saved_setting(self):
    # #285: the saved setting, also while Blendful runs (the override is read from the Blendful fields)
    params = Params()
    params.put_bool("Blendful", True, block=True)
    params.put("ModelRunnerTypeCache", int(custom.ModelManagerSP.Runner.tinygrad), block=True)
    for saved in (False, True):
      params.put_bool("enable_lane_full_mode_ang", saved, block=True)
      with self.subTest(saved=saved):
        self.assertEqual(bp_card_publisher._refresh_settings_cache()["bmsEnableLanefullModeAngle"], saved)

  def test_an_unreadable_pid_gain_records_the_settings_default(self):
    # the lateral controller steers by LC_PID_gain_UI_curv's own default when nothing is saved; the snapshot says the same
    default = Params().get_default_value("LC_PID_gain_UI_curv")
    with mock.patch.object(Params, "get", side_effect=RuntimeError("unreadable")):
      self.assertEqual(bp_card_publisher._refresh_settings_cache()["bmsCenteringPidGain"], default)


class TestCarStateBP(OpenpilotTestCase):
  CAR_STATE_BP = {
    "hybridDrive": {"dataAvailable": True, "throttleDemandPercent": 42.0, "throttleThresholdPercent": 60.0, "powerFlowMode": "EV",
                    "powerFlowModeValue": 3, "engineOnReason": "", "engineOnReasonValue": 0},
    "hybridBattery": {"dataAvailable": True, "voltHighLimit": 400.0, "voltLowLimit": 300.0, "voltActual": 350.0, "ampsActual": -12.5,
                      "socMinPerc": 20.0, "socMaxPerc": 80.0, "socActual": 55.0},
    "brakeLightStatus": {"dataAvailable": True, "brakeLightsOn": True},
  }

  def _send(self, CI, can_valid):
    pm = _PM()
    publish_car_state_bp(CI, pm, can_valid)
    return pm.sent

  def test_carries_the_car_state(self):
    msg = self._send(_ford(car_state_bp=self.CAR_STATE_BP), True)["carStateBP"]
    self.assertTrue(msg.valid)
    cs = msg.carStateBP
    self.assertTrue(cs.brakeLightStatus.dataAvailable)
    self.assertTrue(cs.brakeLightStatus.brakeLightsOn)
    self.assertAlmostEqual(cs.hybridDrive.throttleDemandPercent, 42.0)
    self.assertEqual(cs.hybridDrive.powerFlowMode, "EV")
    self.assertEqual(cs.hybridDrive.powerFlowModeValue, 3)
    self.assertAlmostEqual(cs.hybridBattery.ampsActual, -12.5)
    self.assertAlmostEqual(cs.hybridBattery.socActual, 55.0)

  def test_publishes_park_aid_in_the_landed_schema(self):
    park_aid = {
      "dataAvailable": True,
      "frontStatus": 1,
      "rearStatus": 1,
      "frontZones": [14, 9, 2, 15],
      "rearZones": [15, 12, 7, 4],
      "frontChime": 3,
      "rearChime": 2,
      "fault": 0,
    }
    state = dict(self.CAR_STATE_BP, parkAid=park_aid)
    msg = self._send(_ford(car_state_bp=state), True)["carStateBP"]
    report = msg.carStateBP.parkAid
    self.assertTrue(report.dataAvailable)
    self.assertEqual(list(report.frontZones), park_aid["frontZones"])
    self.assertEqual(list(report.rearZones), park_aid["rearZones"])
    self.assertEqual((report.frontStatus, report.rearStatus, report.frontChime, report.rearChime, report.fault), (1, 1, 3, 2, 0))
    self.assertTrue(msg.carStateBP.brakeLightStatus.brakeLightsOn)

  def test_asks_the_car_code_for_the_illumination_and_carries_it(self):
    CI = _ford(car_state_bp=self.CAR_STATE_BP)
    self._send(CI, True)
    self.assertTrue(CI.CS.bp.publish_illumination)
    lit = {"dataAvailable": True, "dimmingLevel": 4, "dayNight": 2, "ambientLight": 0}
    CI.CS.bp.car_state_bp = dict(self.CAR_STATE_BP, illumination=lit)
    report = self._send(CI, True)["carStateBP"].carStateBP.illumination
    self.assertEqual((report.dataAvailable, report.dimmingLevel, report.dayNight, report.ambientLight), (True, 4, 2, 0))

  def test_follows_can_validity(self):
    self.assertFalse(self._send(_ford(car_state_bp=self.CAR_STATE_BP), False)["carStateBP"].valid)

  def test_nothing_before_the_first_update(self):
    self.assertEqual(self._send(_ford(), True), {})


class TestNotBluePilotCarCode(OpenpilotTestCase):
  """A car without the BluePilot car code publishes neither message."""

  def test_no_bp(self):
    CI = SimpleNamespace(CP=structs.CarParams(), CC=SimpleNamespace(), CS=SimpleNamespace())
    pm = _PM()
    publish_controller_state_bp(CI, pm)
    publish_car_state_bp(CI, pm, True)
    self.assertEqual(pm.sent, {})

  def test_bp_without_status(self):
    CI = SimpleNamespace(CP=structs.CarParams(), CC=SimpleNamespace(bp=SimpleNamespace()), CS=SimpleNamespace(bp=SimpleNamespace()))
    pm = _PM()
    publish_controller_state_bp(CI, pm)
    publish_car_state_bp(CI, pm, True)
    self.assertEqual(pm.sent, {})

# carStateBP.longitudinal -- friction brake vs regen, from what the controller sent in ACCDATA
INACTIVE_GAS = -5.0


class TestLongitudinalIndicator(OpenpilotTestCase):
  def test_friction_and_regen_from_what_was_sent_to_the_car(self):
    cases = [
      (True, INACTIVE_GAS, True, 0.0),    # the brake flag is on: propulsion is inactive (never gas and brake together)
      (False, -0.6, False, 0.6),          # a regen request: gas is the negative propulsion request
      (False, -1.5, False, 1.5),
      (False, 0.4, False, 0.0),           # accelerating
      (False, INACTIVE_GAS, False, 0.0),  # long off / propulsion inactive without the brake flag: not braking
      (False, 0.0, False, 0.0),
    ]
    for brake, gas, friction, regen in cases:
      with self.subTest(brake=brake, gas=gas):
        got_friction, got_regen = bp_card_publisher.longitudinal_indicator(brake, gas)
        self.assertEqual(got_friction, friction)
        self.assertAlmostEqual(got_regen, regen)

  def _send(self, CC):
    CI = _ford(car_state_bp=TestCarStateBP.CAR_STATE_BP)
    CI.CC = CC
    pm = _PM()
    publish_car_state_bp(CI, pm, True)
    return pm.sent["carStateBP"].carStateBP.longitudinal

  def test_the_publisher_fills_it_from_the_controller(self):
    lng = self._send(SimpleNamespace(bp_brake_actuate=False, gas=-0.9))
    self.assertFalse(lng.frictionBrake)
    self.assertAlmostEqual(lng.regenDecel, 0.9, places=5)
    lng = self._send(SimpleNamespace(bp_brake_actuate=True, gas=INACTIVE_GAS))
    self.assertTrue(lng.frictionBrake)
    self.assertEqual(lng.regenDecel, 0.0)

  def test_a_controller_without_the_attributes_publishes_not_braking(self):
    lng = self._send(SimpleNamespace())
    self.assertFalse(lng.frictionBrake)
    self.assertEqual(lng.regenDecel, 0.0)
