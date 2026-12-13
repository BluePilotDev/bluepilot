"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from pathlib import Path
from types import SimpleNamespace
from typing import Any, cast

from openpilot.cereal import custom
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.controls.lib.drive_helpers import MAX_LATERAL_ACCEL_NO_ROLL, clip_curvature
from openpilot.sunnypilot.selfdrive.controls.controlsd_ext import ControlsExt
from opendbc.bluepilot_lateral.classic.values import BP_LATERAL_PARAMS
from opendbc.bluepilot_lateral.params.manifest import params_keys_lines

PARAMS_KEYS_H = Path(__file__).resolve().parents[4] / "common" / "params_keys.h"


def _registered(text: str) -> set[str]:
  """Every entry of params_keys.h, whitespace normalized."""
  return {" ".join(line.split()) for line in text.splitlines() if line.strip().startswith("{")}


def _bluepilot_block(text: str) -> set[str]:
  """The entries under params_keys.h's BluePilot comment, up to the next blank line or the map's end."""
  lines = text.splitlines()
  start = next(i for i, line in enumerate(lines) if line.strip().startswith("// BluePilot Ford lateral control"))
  block = set()
  for line in lines[start + 1:]:
    entry = line.strip()
    if not entry or entry == "};":
      break
    if entry.startswith("{"):
      block.add(" ".join(entry.split()))
  return block


class TestParamsKeysMatchManifest(OpenpilotTestCase):
  """BluePilot's params_keys.h entries are the library manifest's, both ways: every setting registered
  with its type and default, and nothing the manifest dropped."""

  def test_block_matches_manifest(self):
    block = _bluepilot_block(PARAMS_KEYS_H.read_text())
    manifest = {" ".join(line.split()) for line in params_keys_lines()}
    self.assertEqual(block, manifest, "paste the lines `python -m opendbc.bluepilot_lateral.params.manifest` prints")


def _published(params) -> dict[str, bytes]:
  ext = ControlsExt.__new__(ControlsExt)  # read_lateral_params only needs params and the log set
  ext.params = params
  ext._bp_unknown_keys_logged = set()
  return {e["key"]: e["value"] for e in ext.read_lateral_params()}


class _Written:
  """Params with some keys written. Writes inside the test's isolated params directory did not
  persist on a device, so written values are layered over Params instead of put()."""
  def __init__(self, params: Params, **written):
    self._params, self._written = params, written

  def get(self, key, return_default=False):
    return self._written[key] if key in self._written else self._params.get(key, return_default=return_default)


class TestReadLateralParams(OpenpilotTestCase):
  """BluePilot (#6): BluePilot's own lateral gets the value the settings UI shows, including for a param that was
  never written on the device."""

  def setup_method(self):
    self.params = Params()
    for key in BP_LATERAL_PARAMS:
      self.params.remove(key)

  def test_unset_keys_publish_the_registry_default(self):
    published = _published(self.params)
    self.assertEqual(set(published), set(BP_LATERAL_PARAMS))
    self.assertEqual(published["enable_human_turn_detection_curv"], b"1")
    self.assertEqual(published["LC_PID_gain_UI_curv"], b"1.0")

  def test_decided_defaults(self):
    self.assertTrue(self.params.get("enable_human_turn_detection_curv", return_default=True))
    self.assertEqual(self.params.get("LC_PID_gain_UI_curv", return_default=True), 1.0)

  def test_written_value_wins(self):
    published = _published(_Written(self.params, LC_PID_gain_UI_curv=2.5, enable_human_turn_detection_curv=False))
    self.assertEqual(published["LC_PID_gain_UI_curv"], b"2.5")
    self.assertEqual(published["enable_human_turn_detection_curv"], b"0")

  def test_lanefull_is_off_while_blendful_runs(self):
    """bp-dev #318: Blendful centers on the lane lines too; while it runs both Lanefull settings reach the car as off."""
    runner = custom.ModelManagerSP.Runner.tinygrad
    on = _published(_Written(self.params, Blendful=True, ModelRunnerTypeCache=runner, enable_lane_full_mode_curv=True,
                             enable_lane_full_mode_ang=True))
    self.assertEqual((on["enable_lane_full_mode_curv"], on["enable_lane_full_mode_ang"]), (b"0", b"0"))
    off = _published(_Written(self.params, Blendful=False, ModelRunnerTypeCache=runner, enable_lane_full_mode_curv=True,
                              enable_lane_full_mode_ang=True))
    self.assertEqual((off["enable_lane_full_mode_curv"], off["enable_lane_full_mode_ang"]), (b"1", b"1"))


class TestPublishedParams(OpenpilotTestCase):
  def _ext(self, params):
    ext = ControlsExt.__new__(ControlsExt)
    ext.params = params
    ext._bp_unknown_keys_logged = set()
    return ext

  def test_publishes_what_read_lateral_params_returns(self):
    published = {e["key"]: e["value"] for e in self._ext(Params()).published_params()}
    self.assertTrue(set(BP_LATERAL_PARAMS) <= set(published))

  def test_reads_are_cached_between_refreshes(self):
    calls = []

    class Counting(_Written):
      def get(self, key, return_default=False):
        calls.append(key)
        return super().get(key, return_default=return_default)

    ext = self._ext(Counting(Params()))
    first = ext.published_params()
    n = len(calls)
    for _ in range(20):
      self.assertIs(ext.published_params(), first)
    self.assertEqual(len(calls), n)
    ext._bp_params_cache_time -= 1.0
    ext.published_params()
    self.assertEqual(len(calls), 2 * n)


class _SM(dict):
  """The parts of a SubMaster fill_lateral_inputs reads."""
  def __init__(self, panda_states, seen=True):
    model = SimpleNamespace(laneLines=[], laneLineProbs=[], laneLineStds=[])
    super().__init__(pandaStates=panda_states, modelV2=model, vehicleParameters=None, lateralDelay=None)
    self.seen = {"pandaStates": seen, "modelV2": False, "vehicleParameters": False}
    self.alive = {"pandaStates": seen}


def _panda(controls_allowed=False, lateral=False, blocked=0, mode="ford"):
  return SimpleNamespace(controlsAllowed=controls_allowed, controlsAllowedLateral=lateral, safetyTxBlocked=blocked, safetyModel=mode)


class TestPandaInputs(OpenpilotTestCase):
  """What the panda allows and has blocked reaches the Ford lateral controller every frame."""

  def _fill(self, sm):
    li = custom.LateralInputs.new_message()
    ControlsExt.fill_lateral_inputs(li, sm)
    return li

  def test_allowed_until_a_panda_state_was_seen(self):
    self.assertTrue(self._fill(_SM([], seen=False)).pandaLateralAllowed)
    self.assertTrue(self._fill(_SM([])).pandaLateralAllowed)

  def test_car_safety_only_while_current_and_a_panda_runs_a_cars_mode(self):
    self.assertTrue(self._fill(_SM([], seen=False)).pandaCarSafety)
    self.assertTrue(self._fill(_SM([_panda(), _panda()])).pandaCarSafety)
    for mode in ("silent", "noOutput", "elm327", "allOutput"):
      self.assertFalse(self._fill(_SM([_panda(mode=mode)])).pandaCarSafety, mode)
      self.assertFalse(self._fill(_SM([_panda(mode=mode), _panda(mode=mode)])).pandaCarSafety, mode)
      # a second panda the car isn't on: the car's panda is the one that holds the steering frames
      self.assertTrue(self._fill(_SM([_panda(), _panda(mode=mode)])).pandaCarSafety, mode)
    sm = _SM([_panda()])
    sm.alive["pandaStates"] = False  # pandad restarting
    self.assertFalse(self._fill(sm).pandaCarSafety)

  def test_every_panda_must_allow(self):
    self.assertTrue(self._fill(_SM([_panda(controls_allowed=True)])).pandaLateralAllowed)
    self.assertTrue(self._fill(_SM([_panda(lateral=True)])).pandaLateralAllowed)
    self.assertFalse(self._fill(_SM([_panda()])).pandaLateralAllowed)
    self.assertFalse(self._fill(_SM([_panda(controls_allowed=True), _panda()])).pandaLateralAllowed)
    # a second panda in noOutput never allows: only the pandas in the car's mode count
    self.assertTrue(self._fill(_SM([_panda(controls_allowed=True), _panda(mode="noOutput")])).pandaLateralAllowed)
    self.assertFalse(self._fill(_SM([_panda(), _panda(mode="noOutput")])).pandaLateralAllowed)

  def test_blocked_messages_are_summed(self):
    self.assertEqual(self._fill(_SM([_panda(blocked=2), _panda(blocked=3)])).safetyTxBlocked, 5)


class TestLateralAccelLimit(OpenpilotTestCase):
  """The Ford steering module's own lateral acceleration limit reaches the plan's curvature clip."""

  def _limit(self, reported, seen=True):
    state = custom.ControllerStateBP.new_message()
    state.lateral.lateralAccelLimit = reported
    return ControlsExt.lateral_accel_limit(cast(Any, _Limits(state, seen)))  # the SubMaster fields it reads

  def test_reported_limit_is_used(self):
    self.assertAlmostEqual(self._limit(2.0), 2.0, places=5)
    self.assertAlmostEqual(self._limit(3.6), 3.6, places=5)

  def test_nothing_reported_is_openpilots_own(self):
    self.assertIsNone(self._limit(0.))   # the stock path, or before the first steering frame
    self.assertIsNone(self._limit(2.0, seen=False))  # not a Ford

  def test_clip_holds_the_plan_to_the_limit(self):
    v = 20.
    wanted = 2.8 / v ** 2
    curvature = 0.
    for _ in range(300):
      curvature, limited = clip_curvature(v, curvature, wanted, 0., 2.0)
    self.assertAlmostEqual(curvature, 2.0 / v ** 2)
    self.assertTrue(limited)
    for _ in range(300):
      curvature, limited = clip_curvature(v, curvature, wanted, 0.)
    self.assertAlmostEqual(curvature, wanted)
    self.assertFalse(limited)

  def test_road_roll_does_not_widen_the_steering_limit(self):
    """openpilot widens its own limit by the road's roll on the side the bank helps; the steering
    module's and the panda's limits are on the command itself, so the plan stays inside them on a
    banked curve, and the car controller has nothing left to clip."""
    v, roll = 20., 0.05  # 0.49 m/s^2 of the bank toward the turn
    for wanted in (3.4 / v ** 2, -3.4 / v ** 2):
      curvature = 0.
      for _ in range(300):
        curvature, limited = clip_curvature(v, curvature, wanted, roll, 2.0)
      self.assertAlmostEqual(abs(curvature), 2.0 / v ** 2)
      self.assertTrue(limited)
    # without a steering limit, openpilot's own roll-compensated clip, as upstream
    curvature = 0.
    for _ in range(300):
      curvature, _ = clip_curvature(v, curvature, 3.8 / v ** 2, roll)
    self.assertAlmostEqual(curvature, (MAX_LATERAL_ACCEL_NO_ROLL + roll * 9.81) / v ** 2, places=6)
    # where the bank works against the turn, openpilot's own limit is the lower one and still holds
    curvature = 0.
    for _ in range(300):
      curvature, _ = clip_curvature(v, curvature, -3.8 / v ** 2, roll, 2.9)
    self.assertAlmostEqual(curvature, (-MAX_LATERAL_ACCEL_NO_ROLL + roll * 9.81) / v ** 2, places=6)

  # BluePilot: firmware-backed steering headroom above 3.0 m/s^2 (BPLowSpeedCurvature)
  def test_steering_headroom_above_3_0_and_feature_off_untouched(self):
    v = 10.0
    steering_cap = 3.5886

    # Feature off (default allow_steering_headroom=False): strictly capped at 3.0 m/s^2
    curvature = 0.0
    for _ in range(400):
      curvature, limited = clip_curvature(v, curvature, 3.5 / v ** 2, 0.0, steering_cap)
    self.assertAlmostEqual(curvature, MAX_LATERAL_ACCEL_NO_ROLL / v ** 2, places=6)
    self.assertTrue(limited)

    # Feature on: flat road reaches 3.5 m/s^2 without accel clip
    curvature = 0.0
    for _ in range(400):
      curvature, limited = clip_curvature(v, curvature, 3.5 / v ** 2, 0.0, steering_cap, allow_steering_headroom=True)
    self.assertAlmostEqual(curvature, 3.5 / v ** 2, places=6)
    self.assertFalse(limited)

    # Feature on, off-camber: roll reduces from steering_cap instead of 3.0
    off_camber_roll = -0.04014
    curvature = 0.0
    for _ in range(400):
      curvature, limited = clip_curvature(v, curvature, 3.8 / v ** 2, off_camber_roll, steering_cap, allow_steering_headroom=True)
    self.assertAlmostEqual(curvature, (steering_cap + off_camber_roll * 9.81) / v ** 2, places=5)
    self.assertTrue(limited)

    # Feature on, banked road: never exceeds steering_cap
    curvature = 0.0
    for _ in range(400):
      curvature, limited = clip_curvature(v, curvature, 4.0 / v ** 2, 0.05, steering_cap, allow_steering_headroom=True)
    self.assertAlmostEqual(curvature, steering_cap / v ** 2, places=6)
    self.assertTrue(limited)

    # Non-Ford (steering_lat_accel=None): stays at 3.0 even with allow_steering_headroom=True
    curvature = 0.0
    for _ in range(400):
      curvature, limited = clip_curvature(v, curvature, 3.5 / v ** 2, 0.0, None, allow_steering_headroom=True)
    self.assertAlmostEqual(curvature, MAX_LATERAL_ACCEL_NO_ROLL / v ** 2, places=6)
    self.assertTrue(limited)
  # End BluePilot


class _Limits(dict):
  def __init__(self, state, seen):
    super().__init__(controllerStateBP=state)
    self.seen = {"controllerStateBP": seen}
