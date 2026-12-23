"""BluePilot startup and RPCs tolerate vehicle caches from other forks."""
from copy import copy
from unittest import mock

from opendbc.car.structs import car
from openpilot.cereal import custom
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.sunnypilot.selfdrive.pandad.rivian_long_flasher import _is_rivian
from openpilot.system.athena.athenad import getNotCar, startStream
from bluepilot.selfdrive.car import cached_car_params

BAD_CACHE = b"other-fork-format"


class TestCachedCarParams(OpenpilotTestCase):
  def setUp(self):
    self.params = Params()
    self.addCleanup(cached_car_params._logged.clear)
    cached_car_params._logged.clear()

  def test_ui_keeps_last_readable_values_and_accepts_rewritten_caches(self):
    state = copy(ui_state)
    state.params = self.params
    self.params.put_bool("IntelligentCruiseButtonManagement", True, block=True)
    self.params.put("CarParamsPersistent", car.CarParams.new_message(brand="ford").to_bytes(), block=True)
    self.params.put("CarParamsSPPersistent", custom.CarParamsSP.new_message(intelligentCruiseButtonManagementAvailable=True).to_bytes(), block=True)

    with mock.patch.object(state, "_enforce_constraints"), mock.patch.object(cached_car_params, "cloudlog") as log:
      state.update_params()
      self.assertEqual(state.CP.brand, "ford")
      self.assertTrue(state.has_icbm)
      self.params.put("CarParamsPersistent", BAD_CACHE, block=True)
      self.params.put("CarParamsSPPersistent", BAD_CACHE, block=True)
      state.update_params()
      state.update_params()
      self.assertEqual(state.CP.brand, "ford")
      self.assertTrue(state.has_icbm)
      self.assertEqual(log.warning.call_count, 2)

      self.params.put("CarParamsPersistent", car.CarParams.new_message(brand="rivian").to_bytes(), block=True)
      self.params.put("CarParamsSPPersistent", custom.CarParamsSP.new_message().to_bytes(), block=True)
      state.update_params()
      self.assertEqual(state.CP.brand, "rivian")
      self.assertFalse(state.has_icbm)

  def test_unreadable_brand_cannot_trigger_the_rivian_flash(self):
    self.params.put("CarParamsPersistent", BAD_CACHE, block=True)
    self.assertFalse(_is_rivian())
    self.params.put("CarParamsPersistent", car.CarParams.new_message(brand="rivian").to_bytes(), block=True)
    self.assertTrue(_is_rivian())

  def test_athena_keeps_simulator_inputs_disabled_with_an_unreadable_cache(self):
    self.params.put_bool("IsOffroad", False, block=True)
    for data, simulated in ((BAD_CACHE, False), (car.CarParams.new_message(notCar=True).to_bytes(), True)):
      with self.subTest(simulated=simulated):
        self.params.put("CarParamsPersistent", data, block=True)
        self.assertIs(getNotCar(), simulated)
        with mock.patch("openpilot.system.webrtc.helpers.post_stream_request") as post:
          startStream("sdp", True)
        request = post.call_args.args[0]
        self.assertEqual(request.bridge_services_in, ["testJoystick"] if simulated else [])
