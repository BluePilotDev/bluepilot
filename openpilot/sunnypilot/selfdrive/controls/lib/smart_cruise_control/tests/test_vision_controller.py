"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from typing import Any, cast

import numpy as np
from openpilot.common.parameterized import parameterized

import openpilot.cereal.messaging as messaging
from openpilot.cereal import custom, log
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.car.cruise import V_CRUISE_UNSET
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control import MIN_V
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.vision_controller import SmartCruiseControlVision, _ENTERING_PRED_LAT_ACC_TH
from openpilot.common.test import OpenpilotTestCase

VisionState = custom.LongitudinalPlanSP.SmartCruiseControl.VisionState


def _th_above_f32(th: float) -> float:
  """
  Return the next representable float32 *above* `th`.
  This avoids flaky comparisons around thresholds due to float32 rounding.
  """
  th32 = np.float32(th)
  above32 = np.nextafter(th32, np.float32(np.inf), dtype=np.float32)
  return float(above32)


def _build_single_spike_filtered(n: int, base: float = 1.0) -> np.ndarray:
  """
  Create an array where max() is >= threshold but p97 is < threshold.
  This demonstrates the behavior difference vs np.amax().

  Note: We intentionally construct using float32-representable values to match
  the data path through cereal/capnp.
  """
  th = float(_ENTERING_PRED_LAT_ACC_TH)
  th32 = float(np.float32(th))

  # numpy percentile default is linear interpolation: idx=(n-1)*p/100
  idx = (n - 1) * 0.97
  w = float(idx - np.floor(idx))

  base32 = float(np.float32(base))

  # Choose spike so that p97 = base + w*(spike-base) < th
  # -> spike < base + (th-base)/w. Use a margin (0.9) and ensure spike >= th.
  if w == 0.0:
    spike = th32 + 1.0
  else:
    spike = base32 + (th32 - base32) / w * 0.9
    spike = max(spike, th32 + 0.01)

  arr = np.full(n, base32, dtype=np.float32)
  arr[-1] = np.float32(spike)
  return arr


def generate_modelV2():
  model = messaging.new_message('modelV2')
  position = log.XYZTData.new_message()
  speed = 30
  position.x = [float(x) for x in (speed + 0.5) * np.array(ModelConstants.T_IDXS)]
  model.modelV2.position = position
  orientation = log.XYZTData.new_message()
  curvature = 0.05
  orientation.x = [float(curvature) for _ in ModelConstants.T_IDXS]
  orientation.y = [0.0 for _ in ModelConstants.T_IDXS]
  model.modelV2.orientation = orientation
  orientationRate = log.XYZTData.new_message()
  orientationRate.z = [float(z) for z in ModelConstants.T_IDXS]
  model.modelV2.orientationRate = orientationRate
  velocity = log.XYZTData.new_message()
  velocity.x = [float(x) for x in (speed + 0.5) * np.ones_like(ModelConstants.T_IDXS)]
  velocity.x[0] = float(speed)  # always start at current speed
  model.modelV2.velocity = velocity
  acceleration = log.XYZTData.new_message()
  acceleration.x = [float(x) for x in np.zeros_like(ModelConstants.T_IDXS)]
  acceleration.y = [float(y) for y in np.zeros_like(ModelConstants.T_IDXS)]
  model.modelV2.acceleration = acceleration

  return model


def generate_carState():
  car_state = messaging.new_message('carState')
  speed = 30
  v_cruise = 50
  car_state.carState.vEgo = float(speed)
  car_state.carState.standstill = False
  car_state.carState.vCruise = float(v_cruise * 3.6)

  return car_state


def generate_controlsState():
  controls_state = messaging.new_message('controlsState')
  controls_state.controlsState.curvature = 0.05

  return controls_state


class TestSmartCruiseControlVision(OpenpilotTestCase):

  def setup_method(self):
    self.params = Params()
    self.reset_params()
    self.scc_v = SmartCruiseControlVision()

    mdl = generate_modelV2()
    cs = generate_carState()
    controls_state = generate_controlsState()
    self.sm: Any = {'modelV2': mdl.modelV2, 'carState': cs.carState, 'controlsState': controls_state.controlsState}

  def reset_params(self):
    self.params.put_bool("SmartCruiseControlVision", True, block=True)

  def test_initial_state(self):
    assert self.scc_v.state == VisionState.disabled
    assert not self.scc_v.is_active
    assert self.scc_v.output_v_target == V_CRUISE_UNSET
    assert self.scc_v.output_a_target == 0.

  def test_system_disabled(self):
    self.params.put_bool("SmartCruiseControlVision", False, block=True)
    self.scc_v.enabled = self.params.get_bool("SmartCruiseControlVision")

    for _ in range(int(10. / DT_MDL)):
      self.scc_v.update(self.sm, True, False, 0., 0., 0.)
    assert self.scc_v.state == VisionState.disabled
    assert not self.scc_v.is_active

  def test_disabled(self):
    for _ in range(int(10. / DT_MDL)):
      self.scc_v.update(self.sm, False, False, 0., 0., 0.)
    assert self.scc_v.state == VisionState.disabled

  def test_transition_disabled_to_enabled(self):
    for _ in range(int(10. / DT_MDL)):
      self.scc_v.update(self.sm, True, False, 0., 0., 0.)
    assert self.scc_v.state == VisionState.enabled

  @parameterized.expand([
      ("p97_just_above_threshold", True),
      ("single_spike_filtered", False),
      ("persistent_high_values", True),
    ], names=["case", "should_enter"])
  def test_max_pred_lat_acc_uses_p97_and_threshold(self, case, should_enter):
    n = len(ModelConstants.T_IDXS)
    th = float(_ENTERING_PRED_LAT_ACC_TH)

    if case == "p97_just_above_threshold":
      # Use the next representable float32 above threshold to avoid float32 rounding flakiness.
      val = _th_above_f32(th)
      pred_lat_accels = np.full(n, np.float32(val), dtype=np.float32)

    elif case == "single_spike_filtered":
      pred_lat_accels = _build_single_spike_filtered(n, base=1.0)

    elif case == "persistent_high_values":
      # Make enough "high" samples so p97 is driven by the persistent trend, not a single outlier.
      high_count = max(2, int(np.ceil(n * 0.03)) + 1)
      pred_lat_accels = np.full(n, np.float32(1.0), dtype=np.float32)
      pred_lat_accels[-high_count:] = np.float32(2.0)
      pred_lat_accels[-1] = np.float32(8.0)  # keep one big outlier too

    else:
      raise AssertionError(f"Unknown case: {case}")

    # Override model predictions so:
    # predicted_lat_accels = abs(orientationRate.z) * velocity.x == pred_lat_accels
    mdl = generate_modelV2()
    mdl.modelV2.velocity.x = [1.0 for _ in range(n)]
    mdl.modelV2.orientationRate.z = [float(x) for x in pred_lat_accels]
    self.sm["modelV2"] = mdl.modelV2

    v_ego = float(MIN_V + 5.0)

    # 1st update: disabled -> enabled
    self.scc_v.update(self.sm, True, False, v_ego, 0.0, 0.0)
    # 2nd update: evaluate entering condition from enabled state
    self.scc_v.update(self.sm, True, False, v_ego, 0.0, 0.0)

    # Controller does percentile on numpy float64 arrays (values already quantized by capnp),
    # so compute expected in float64 to match behavior and avoid interpolation/rounding deltas.
    expected_p97 = float(np.percentile(pred_lat_accels.astype(np.float64), 97))

    # allow tiny numeric differences due to float conversions/interpolation
    assert np.isclose(self.scc_v.max_pred_lat_acc, expected_p97, rtol=1e-6, atol=1e-5)

    if should_enter:
      # We assert entering primarily by state (this is the actual intended behavior).
      assert self.scc_v.state == VisionState.entering
      # Optional sanity: should be >= threshold with some margin (since we used nextafter above threshold).
      assert self.scc_v.max_pred_lat_acc > th

    else:
      # Difference vs np.amax(): max can be above threshold, but p97 stays below it.
      assert float(np.max(pred_lat_accels)) >= th
      assert self.scc_v.max_pred_lat_acc < th
      assert self.scc_v.state == VisionState.enabled

  # TODO-SP: mock modelV2 data to test other states


class TestSteeringLimitSetsTheCurveSpeed(OpenpilotTestCase):
  """BluePilot: the curve speed is planned for no more lateral acceleration than the car's steering
  gives (the Ford lateral library's limit), where that is below SCC-V's own."""

  def _target(self, reported, subscribed=True, level=2, active=True, bp_lateral_off=False, database_tuning=True,
              private_build=True):
    """private_build: Database Tuning runs only on a private build (common/bluepilot.py is_private_build)."""
    import os
    from unittest import mock
    from openpilot.common.bluepilot import PRIVATE_BUILD_ENV
    from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control import vision_controller as vc
    Params().put_bool("disable_BP_lat_UI", bp_lateral_off)
    Params().put_bool("FordPrefFirmwareLateral", database_tuning)
    env = mock.patch.dict(os.environ)
    env.start()
    self.addCleanup(env.stop)
    os.environ.pop(PRIVATE_BUILD_ENV, None)
    checkout = mock.patch("openpilot.common.bluepilot._private_checkout", return_value=private_build)
    checkout.start()
    self.addCleanup(checkout.stop)
    sm = {'modelV2': generate_modelV2().modelV2, 'carState': generate_carState().carState,
          'controlsState': generate_controlsState().controlsState}
    if subscribed:
      state = custom.ControllerStateBP.new_message()
      state.lateral.lateralAccelLimit = reported
      state.lateral.supportLevel = level
      state.lateral.active = active
      sm['controllerStateBP'] = state
    scc_v = vc.SmartCruiseControlVision()
    scc_v.update(cast(Any, sm), True, False, 30., 0., 50.)  # a dict of the services it reads
    max_curve = scc_v.max_pred_lat_acc / 30. ** 2
    return scc_v.v_target, max_curve, vc._A_LAT_REG_MAX

  def test_a_lower_steering_limit_lowers_the_target(self):
    v, max_curve, _ = self._target(1.2)
    self.assertAlmostEqual(v, (1.2 / max_curve) ** 0.5, places=4)

  def test_the_fallback_plans_for_the_lowest_module_limit(self):
    """A Ford steered on the fallback plans for the lowest of every held module's limit at its speed, not
    SCC-V's flat 2.0: at 30 m/s (108 km/h) that is 1.933, between 2.0 at 100 km/h and 1.75 at 130. The panda's
    cap (reported, 2.4 on CAN FD) is above it. A module with a row keeps SCC-V's own. With "Disable BP Lateral
    Control" on, SCC-V's own too, as before the fallback became comma's stock code."""
    from opendbc.bluepilot_lateral.core.strategy import fallback_curve_speed_lat_accel
    want = fallback_curve_speed_lat_accel(30.)
    self.assertAlmostEqual(want, 2.0 - 0.25 * 8 / 30, places=4)
    for level in (0, 3):  # fallback (openpilot's stock code steers), not supported; the setting off
      v, max_curve, _ = self._target(2.4, level=level, active=False)
      self.assertAlmostEqual(v, (want / max_curve) ** 0.5, places=4)
    for level, active, off in ((2, True, False), (1, True, False), (2, False, True), (0, False, True), (3, False, True)):
      v, max_curve, own = self._target(2.4, level=level, active=active, bp_lateral_off=off)
      self.assertAlmostEqual(v, (own / max_curve) ** 0.5, places=4, msg=(level, off))

  def test_database_tuning_off_keeps_sccvs_own(self):
    """With "Database Tuning" off (the default), the fallback's limit is not used: SCC-V plans as before."""
    for level in (0, 3):
      v, max_curve, own = self._target(2.4, level=level, active=False, database_tuning=False)
      self.assertAlmostEqual(v, (own / max_curve) ** 0.5, places=4, msg=level)

  def test_a_public_build_keeps_sccvs_own(self):
    """Off a private build, "Database Tuning" on does nothing: SCC-V plans as with the setting off."""
    for level in (0, 3):
      v, max_curve, own = self._target(2.4, level=level, active=False, database_tuning=True, private_build=False)
      self.assertAlmostEqual(v, (own / max_curve) ** 0.5, places=4, msg=level)

  def test_sccvs_own_limit_otherwise(self):
    for reported, subscribed in ((2.6, True), (0., True), (1.2, False)):
      v, max_curve, own = self._target(reported, subscribed)
      self.assertAlmostEqual(v, (own / max_curve) ** 0.5, places=4)
