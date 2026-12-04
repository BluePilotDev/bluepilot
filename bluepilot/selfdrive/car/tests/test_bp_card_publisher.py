from types import SimpleNamespace

import openpilot.cereal.messaging as messaging
from openpilot.cereal import custom
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from opendbc.bluepilot_lateral.host_types import LateralStatus
from opendbc.car import structs

from bluepilot.selfdrive.car import bp_card_publisher
from bluepilot.selfdrive.car.bp_card_publisher import publish_car_state_bp, publish_controller_state_bp

LateralMode = custom.ControllerStateBP.LateralMode


class _PM:
  def __init__(self):
    self.sent = {}

  def send(self, name, msg):
    self.sent[name] = messaging.log_from_bytes(msg.to_bytes())


def _ford(status=None, car_state_bp=None, fingerprint_source="fw"):
  CP = structs.CarParams(carFingerprint="FORD_F_150_MK14")
  CP.fingerprintSource = getattr(structs.CarParams.FingerprintSource, fingerprint_source)
  return SimpleNamespace(CP=CP,
                         CC=SimpleNamespace(bp=SimpleNamespace(status=lambda: status or LateralStatus())),
                         CS=SimpleNamespace(bp=SimpleNamespace(car_state_bp=car_state_bp or {})))


def _controller_state_bp(CI):
  pm = _PM()
  publish_controller_state_bp(CI, pm)
  return pm.sent["controllerStateBP"]


class TestControllerStateBP(OpenpilotTestCase):
  def test_carries_the_lateral_status(self):
    msg = _controller_state_bp(_ford(LateralStatus(lateralUncertainty=0.25, angleRateLimited=True, curvatureRateLimited=True,
                                                   curvatureDeviationLimited=True, humanTurnLateralPaused=True,
                                                   stallBlipActive=True, primary_lateral_control=1)))
    self.assertTrue(msg.valid)
    cs = msg.controllerStateBP
    self.assertAlmostEqual(cs.lateralUncertainty, 0.25)
    self.assertTrue(cs.angleRateLimited)
    self.assertTrue(cs.curvatureRateLimited)
    self.assertTrue(cs.curvatureDeviationLimited)
    self.assertTrue(cs.humanTurnLateralPaused)
    self.assertTrue(cs.stallBlipActive)

  def test_flags_default_off(self):
    cs = _controller_state_bp(_ford()).controllerStateBP
    self.assertFalse(cs.angleRateLimited or cs.curvatureRateLimited or cs.curvatureDeviationLimited
                     or cs.humanTurnLateralPaused or cs.stallBlipActive)

  def test_lateral_mode(self):
    cases = [
      (LateralStatus(disable_BP_lat_UI=True, primary_lateral_control=1), LateralMode.openpilot),
      (LateralStatus(primary_lateral_control=1), LateralMode.angle),
      (LateralStatus(primary_lateral_control=0), LateralMode.curvature),
    ]
    for status, mode in cases:
      with self.subTest(status=status):
        self.assertEqual(_controller_state_bp(_ford(status)).controllerStateBP.activeLateralMode, mode)

  def test_fingerprint_fields(self):
    cs = _controller_state_bp(_ford(fingerprint_source="fixed")).controllerStateBP
    self.assertTrue(cs.bmsFingerprintForced)
    self.assertEqual(cs.bmsFingerprint, "FORD_F_150_MK14")
    self.assertFalse(_controller_state_bp(_ford(fingerprint_source="fw")).controllerStateBP.bmsFingerprintForced)

  def test_settings_snapshot(self):
    # the 49 bms* fields of ControllerStateBP: 47 settings plus the two fingerprint fields
    snapshot = bp_card_publisher._refresh_settings_cache()
    bms_fields = {f for f in custom.ControllerStateBP.schema.fields if f.startswith("bms")}
    self.assertEqual(len(bms_fields), 49)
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


# BluePilot (bp-gpu): carStateBP.longitudinal -- friction brake vs regen, from what the controller sent in ACCDATA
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
