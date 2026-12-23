import math
import unittest
from unittest.mock import Mock

from openpilot.cereal import messaging
from opendbc.car.structs import car

from bluepilot.system.bluetooth import vehicle_status


class TestVehicleStatus(unittest.TestCase):
  def setUp(self):
    self.values = {}
    self.params = Mock()
    self.params.get.side_effect = lambda key: self.values.get(key)

  def test_nothing_saved_reads_as_none(self):
    self.assertIsNone(vehicle_status.vehicle(self.params))
    self.assertIsNone(vehicle_status.calibration(self.params))
    self.assertIsNone(vehicle_status.learned(self.params))
    self.assertIsNone(vehicle_status.model_timing(None))

  def test_vehicle_reads_saved_car_params_with_vin_and_firmware(self):
    cp = car.CarParams.new_message(brand="ford", carFingerprint="FORD_F_150_MK14", carVin="1FTFW1E80PFA00000",
                                   openpilotLongitudinalControl=True, wheelbase=3.69, steerRatio=17.0, radarUnavailable=False)
    fw = cp.init("carFw", 4)
    fw[0].ecu, fw[0].address, fw[0].fwVersion = "eps", 0x730, b"ML3V-14D003-BC\x00\x00"
    fw[1].ecu, fw[1].address, fw[1].fwVersion, fw[1].logging = "debug", 0x7E0, b"\x01\x02", True
    fw[2].ecu, fw[2].address, fw[2].fwVersion = "eps", 0x730, b"ML3V-14D003-BC"  # a repeat
    fw[3].ecu, fw[3].address, fw[3].subAddress, fw[3].fwVersion = "abs", 0x760, 0x2, b"ML34-2D053-EB"
    self.values["CarParamsPersistent"] = cp.to_bytes()
    info = vehicle_status.vehicle(self.params)
    self.assertEqual((info["brand"], info["fingerprint"], info["longitudinal"], info["radar"]), ("ford", "FORD_F_150_MK14", True, True))
    self.assertEqual(info["vin"], "1FTFW1E80PFA00000")
    self.assertEqual(info["firmware"], [
      {"ecu": "abs", "address": "0x760/0x2", "version": "ML34-2D053-EB", "logging": False},
      {"ecu": "eps", "address": "0x730", "version": "ML3V-14D003-BC", "logging": False},
      {"ecu": "debug", "address": "0x7E0", "version": "0102", "logging": True},
    ])

  def test_an_unread_vin_is_empty(self):
    cp = car.CarParams.new_message(brand="ford", carFingerprint="FORD_F_150_MK14", carVin="0" * 17)
    self.values["CarParamsPersistent"] = cp.to_bytes()
    self.assertIsNone(vehicle_status.vehicle(self.params)["vin"])

  def test_saved_calibration_is_in_degrees_with_limits(self):
    msg = messaging.new_message("extrinsicsCalibration")
    msg.extrinsicsCalibration.rpyCalib = [0.0, math.radians(2.0), math.radians(-1.5)]
    msg.extrinsicsCalibration.calStatus = "calibrated"
    msg.extrinsicsCalibration.calPerc = 100
    self.values["CalibrationParams"] = msg.to_bytes()
    cal = vehicle_status.calibration(self.params)
    self.assertEqual((cal["source"], cal["status"], cal["percent"]), ("saved", "calibrated", 100))
    self.assertAlmostEqual(cal["pitch"], 2.0, places=2)
    self.assertAlmostEqual(cal["yaw"], -1.5, places=2)
    self.assertLess(cal["limits"]["yaw"][0], 0)

  def test_learned_values_read_saved_params(self):
    vp = messaging.new_message("vehicleParameters")
    vp.vehicleParameters.steerRatio, vp.vehicleParameters.stiffnessFactor, vp.vehicleParameters.valid = 16.5, 0.98, True
    tp = messaging.new_message("lateralTorqueParameters")
    tp.lateralTorqueParameters.latAccelFactorFiltered, tp.lateralTorqueParameters.useParams = 2.4, True
    self.values |= {"LiveParametersV2": vp.to_bytes(), "LiveTorqueParameters": tp.to_bytes()}
    learned = vehicle_status.learned(self.params)
    self.assertEqual(learned["steering"]["steerRatio"], 16.5)
    self.assertEqual((learned["torque"]["latAccelFactor"], learned["torque"]["used"]), (2.4, True))

  def test_model_timing_is_in_milliseconds(self):
    self.assertEqual(vehicle_status.model_timing(Mock(modelExecutionTime=0.0231, frameDropPerc=1.25)),
                     {"executionMs": 23.1, "frameDrop": 1.2})


if __name__ == "__main__":
  unittest.main()
