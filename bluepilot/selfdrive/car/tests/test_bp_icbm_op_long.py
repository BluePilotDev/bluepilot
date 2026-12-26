"""ICBM under openpilot longitudinal on a Ford (bp_icbm_op_long.py, #344): the toggle applies and is kept, Speed
Limit Assist writes the limit into openpilot's set speed, the acceleration limits use the lower set speed, and every
other car, a Ford without the toggle, and a build that is not BluePilot stay as they are."""
import contextlib
import json
import os
from types import SimpleNamespace as NS
from typing import Any
from unittest import mock

from opendbc.car import gen_empty_fingerprint
from opendbc.car.car_helpers import interfaces
from opendbc.car.ford.values import CAR as FORD
from opendbc.car.hyundai.values import CAR as HYUNDAI
from opendbc.car.structs import car
from openpilot.cereal import custom, log
from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.car.cruise import VCruiseHelper
from openpilot.selfdrive.car.helpers import convert_to_capnp
from openpilot.sunnypilot.selfdrive.car import interfaces as sunnypilot_interfaces
from openpilot.sunnypilot.selfdrive.car.intelligent_cruise_button_management.controller import IntelligentCruiseButtonManagement
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit import speed_limit_assist
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.common import Mode
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.speed_limit_assist import ACTIVE_STATES, SpeedLimitAssist
from openpilot.sunnypilot.selfdrive.selfdrived import events
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP

# imported by the path the hooks use: the module keeps this drive's CarParamsSP, and under another name Python loads a second copy
from openpilot.bluepilot.selfdrive.car import bp_icbm_op_long
from openpilot.bluepilot.selfdrive.car.bp_icbm_op_long import accel_limit_cruise_speed, icbm_manages_pcm_set_speed, icbm_manages_pcm_set_speed_this_drive

ButtonType = car.CarState.ButtonEvent.Type
SendButtonState = custom.IntelligentCruiseButtonManagement.SendButtonState
SlaState = custom.LongitudinalPlanSP.SpeedLimit.AssistState
TOGGLE = "IntelligentCruiseButtonManagement"
FORDS = (FORD.FORD_EXPEDITION_MK4, FORD.FORD_F_150_MK14, FORD.FORD_EXPLORER_MK6)
SETTINGS_UI = os.path.join(os.path.dirname(sunnypilot_interfaces.__file__), "../../sunnylink/settings_ui.json")


def setup_car(car_name, op_long: bool, icbm: bool):
  """The car interface as card builds it at the start of a drive. op_long is the alpha longitudinal toggle."""
  params = Params()
  params.put_bool(TOGGLE, icbm, block=True)
  params.put("SpeedLimitMode", int(Mode.assist), block=True)
  params.put_bool("IsMetric", False, block=True)
  CarInterface = interfaces[car_name]
  CP = CarInterface.get_params(car_name, gen_empty_fingerprint(), [], op_long, False, False)
  CP_SP = CarInterface.get_params_sp(CP, car_name, gen_empty_fingerprint(), [], op_long, False, False)
  assert CP.openpilotLongitudinalControl == op_long, car_name
  CI = CarInterface(CP, CP_SP)
  sunnypilot_interfaces.setup_interfaces(CI, params)
  return CI, params


def write_car_params(CI) -> None:
  """As card does before the other processes start."""
  params = Params()
  params.put("CarParams", CI.CP.to_bytes(), block=True)
  params.put("CarParamsSP", convert_to_capnp(CI.CP_SP).to_bytes(), block=True)


class TestToggle(OpenpilotTestCase):
  def test_a_ford_under_openpilot_longitudinal_keeps_the_toggle_and_openpilot_owns_the_set_speed(self):
    for car_name in FORDS:
      with self.subTest(car=car_name):
        CI, params = setup_car(car_name, op_long=True, icbm=True)
        self.assertFalse(CI.CP_SP.pcmCruiseSpeed)
        self.assertTrue(params.get_bool(TOGGLE))
        self.assertTrue(icbm_manages_pcm_set_speed(CI.CP, CI.CP_SP))

  def test_with_the_toggle_off_the_pcm_owns_the_set_speed_as_before(self):
    CI, params = setup_car(FORD.FORD_EXPEDITION_MK4, op_long=True, icbm=False)
    self.assertTrue(CI.CP_SP.pcmCruiseSpeed)
    self.assertFalse(params.get_bool(TOGGLE))
    self.assertFalse(icbm_manages_pcm_set_speed(CI.CP, CI.CP_SP))

  def test_a_ford_on_stock_acc_is_unchanged(self):
    CI, params = setup_car(FORD.FORD_EXPEDITION_MK4, op_long=False, icbm=True)
    self.assertFalse(CI.CP_SP.pcmCruiseSpeed)
    self.assertTrue(params.get_bool(TOGGLE))
    self.assertFalse(icbm_manages_pcm_set_speed(CI.CP, CI.CP_SP))

  def test_another_brand_under_openpilot_longitudinal_still_loses_the_toggle(self):
    CI, params = setup_car(HYUNDAI.HYUNDAI_SONATA, op_long=True, icbm=True)
    self.assertTrue(CI.CP_SP.intelligentCruiseButtonManagementAvailable)
    self.assertTrue(CI.CP_SP.pcmCruiseSpeed)
    self.assertFalse(params.get_bool(TOGGLE))

  def test_a_build_that_is_not_bluepilot_is_upstream(self):
    with mock.patch.object(sunnypilot_interfaces, "is_bluepilot", return_value=False):
      CI, params = setup_car(FORD.FORD_EXPEDITION_MK4, op_long=True, icbm=True)
    self.assertTrue(CI.CP_SP.pcmCruiseSpeed)
    self.assertFalse(params.get_bool(TOGGLE))


class TestSpeedLimitAssist(OpenpilotTestCase):
  @staticmethod
  def target_shown(sla, limit_mph, set_speed_mph=35):
    """The set speed Speed Limit Assist asks for, in mph."""
    sla._has_speed_limit = True
    sla._speed_limit_final_last = limit_mph * CV.MPH_TO_MS
    sla.update_calculations(set_speed_mph * CV.MPH_TO_MS)
    return sla.target_set_speed_conv

  def test_the_limit_is_the_target_not_70_or_80(self):
    CI, _ = setup_car(FORD.FORD_EXPEDITION_MK4, op_long=True, icbm=True)
    sla = SpeedLimitAssist(CI.CP, CI.CP_SP)
    self.assertFalse(sla.pcm_op_long)
    for limit_mph in (25, 45, 65, 75):
      self.assertEqual(self.target_shown(sla, limit_mph), limit_mph)

  def test_with_the_toggle_off_it_still_asks_for_70_or_80(self):
    CI, _ = setup_car(FORD.FORD_EXPEDITION_MK4, op_long=True, icbm=False)
    sla = SpeedLimitAssist(CI.CP, CI.CP_SP)
    self.assertTrue(sla.pcm_op_long)
    self.assertEqual(self.target_shown(sla, 45), 70)
    self.assertEqual(self.target_shown(sla, 65), 80)

  def test_a_ford_on_stock_acc_is_unchanged(self):
    CI, _ = setup_car(FORD.FORD_EXPEDITION_MK4, op_long=False, icbm=True)
    self.assertFalse(SpeedLimitAssist(CI.CP, CI.CP_SP).pcm_op_long)

  def test_a_build_that_is_not_bluepilot_is_upstream(self):
    CI, _ = setup_car(FORD.FORD_EXPEDITION_MK4, op_long=True, icbm=True)
    with mock.patch.object(speed_limit_assist, "is_bluepilot", return_value=False):
      self.assertTrue(SpeedLimitAssist(CI.CP, CI.CP_SP).pcm_op_long)


class Drive:
  """card (the cruise helper), plannerd (Speed Limit Assist) and selfdrived (ICBM) stepped the way they run, 10 ms a
  frame, against a PCM whose set speed moves 1 mph for each Set+/Set- press it gets."""

  def __init__(self, engage_mph, icbm=True, op_long=True):
    self.CI, _ = setup_car(FORD.FORD_EXPEDITION_MK4, op_long=op_long, icbm=icbm)
    self.helper = VCruiseHelper(self.CI.CP, self.CI.CP_SP)
    self.sla = SpeedLimitAssist(self.CI.CP, self.CI.CP_SP)
    self.icbm = IntelligentCruiseButtonManagement(self.CI.CP, self.CI.CP_SP)
    # card and selfdrived are separate processes, each with its own copy of sunnypilot's button timers
    self.helper.enable_button_timers = dict(self.helper.enable_button_timers)
    self.icbm.cruise_button_timers = dict(self.icbm.cruise_button_timers)
    self.pcm_mph = engage_mph
    self.v_ego = engage_mph * CV.MPH_TO_MS
    self.limit_mph = 0
    self.release_toggle = 0
    self.toggle_late = False   # the planner reads selfdrived's toggle one of its own samples late
    self.toggle_seen = 0
    self.frame = 0
    self.presses = 0
    self.plan = custom.LongitudinalPlanSP.new_message()
    self.enabled = False
    self.frames(5)        # the PCM shows its set speed before openpilot engages
    self.enabled = True
    self.frames(100)

  def clock(self):
    """Speed Limit Assist times a confirming press on the wall clock: give it the simulated one."""
    return mock.patch.object(speed_limit_assist, "time", NS(monotonic=lambda: self.frame * 0.01))

  def step(self, *button_events):
    with self.clock():
      self._step(*button_events)

  def _step(self, *button_events):
    speed = self.pcm_mph * CV.MPH_TO_MS
    CS = car.CarState.new_message(vEgo=self.v_ego, buttonEvents=[{"type": t, "pressed": p} for t, p in button_events])
    CS.cruiseState = {"available": True, "enabled": True, "speed": speed, "speedCluster": speed}

    if self.frame % 5 == 0:  # plannerd, 20 Hz
      limit = self.limit_mph * CV.MPH_TO_MS
      v_cruise_cluster = min(self.helper.v_cruise_cluster_kph, 145) * CV.KPH_TO_MS
      self.sla.update_buttons(self.toggle_seen if self.toggle_late else self.release_toggle)
      self.toggle_seen = self.release_toggle
      self.sla.update(self.enabled, False, self.v_ego, 0., v_cruise_cluster, limit, limit, self.limit_mph > 0, 0., EventsSP())
      self.plan = custom.LongitudinalPlanSP.new_message()
      self.plan.speedLimit.resolver.speedLimitValid = self.limit_mph > 0
      self.plan.speedLimit.resolver.speedLimitFinalLast = limit
      self.plan.speedLimit.assist.state = self.sla.state
      self.plan.vTarget = float(min(min(self.helper.v_cruise_kph, 145) * CV.KPH_TO_MS, self.sla.output_v_target))

    # card, 100 Hz
    self.helper.update_speed_limit_assist(False, self.plan)
    self.helper.update_v_cruise(CS, self.enabled, False)

    # selfdrived, 100 Hz: a driver's release reaches plannerd through this toggle
    for button, pressed in button_events:
      if not pressed:
        self.release_toggle ^= 1 << button
    self.icbm.run(CS, car.CarControl(enabled=self.enabled), self.plan, False)
    if self.frame % 10 == 0 and self.icbm.cruise_button != SendButtonState.none:
      self.pcm_mph += 1 if self.icbm.cruise_button == SendButtonState.increase else -1
      self.presses += 1
    self.frame += 1

  def frames(self, n):
    for _ in range(n):
      self.step()

  def tap(self, button):
    """A driver tap: the PCM moves its own set speed 1 mph on it."""
    self.step((button, True))
    self.frames(3)
    self.pcm_mph += 1 if button == ButtonType.accelCruise else -1
    self.frames(8)
    self.step((button, False))

  @property
  def target_mph(self):
    return round(self.helper.v_cruise_kph * CV.KPH_TO_MPH)


class TestLimitToCluster(OpenpilotTestCase):
  def test_engage_takes_the_pcm_set_speed_and_icbm_holds(self):
    drive = Drive(60)
    self.assertEqual((drive.target_mph, drive.pcm_mph, drive.presses), (60, 60, 0))

  def test_a_confirmed_limit_becomes_the_set_speed_and_the_cluster_is_walked_to_it(self):
    drive = Drive(60)
    drive.limit_mph = 45
    drive.frames(300)
    # asked for with the limit itself, and nothing moves before the driver's press
    self.assertEqual(drive.sla.state, SlaState.preActive)
    self.assertEqual(drive.sla.target_set_speed_conv, 45)
    self.assertEqual((drive.target_mph, drive.pcm_mph, drive.presses), (60, 60, 0))

    drive.tap(ButtonType.decelCruise)
    drive.frames(600)
    self.assertTrue(drive.sla.state in ACTIVE_STATES)
    self.assertEqual((drive.target_mph, drive.pcm_mph), (45, 45))

  def test_at_highway_speeds_the_next_limit_applies_without_a_press(self):
    # sunnypilot's own rule for a car where openpilot owns the set speed: set speed and new limit both 50 mph or more
    drive = Drive(70)
    drive.limit_mph = 65
    drive.frames(300)
    drive.tap(ButtonType.decelCruise)
    drive.frames(600)
    self.assertEqual((drive.target_mph, drive.pcm_mph), (65, 65))

    drive.limit_mph = 55
    drive.frames(1500)
    self.assertTrue(drive.sla.state in ACTIVE_STATES)
    self.assertEqual((drive.target_mph, drive.pcm_mph), (55, 55))

  def early_tap(self, engage_mph, limit_mph):
    """A Set- tap, and 100 ms after its release a lower limit appears."""
    drive = Drive(engage_mph)
    drive.tap(ButtonType.decelCruise)
    drive.v_ego = drive.pcm_mph * CV.MPH_TO_MS
    drive.frames(10)
    drive.presses = 0
    drive.limit_mph = limit_mph
    drive.frames(60)
    return drive

  def test_a_press_from_before_the_limit_appeared_does_not_confirm_it(self):
    drive = self.early_tap(45, 35)
    self.assertEqual(drive.sla.state, SlaState.preActive)   # the prompt is up, and nothing has moved
    self.assertEqual((drive.target_mph, drive.pcm_mph, drive.presses), (44, 44, 0))
    self.assertEqual(round(drive.plan.vTarget * CV.MS_TO_MPH), 44)

    drive.tap(ButtonType.decelCruise)                       # the press it asked for
    drive.frames(600)
    self.assertTrue(drive.sla.state in ACTIVE_STATES)
    self.assertEqual((drive.target_mph, drive.pcm_mph), (35, 35))

  def test_an_unconfirmed_limit_under_the_pcms_lowest_set_speed_does_not_slow_the_car(self):
    # the PCM's set speed cannot follow a limit under 20 mph, so here only openpilot's own command would act on it
    drive = self.early_tap(21, 15)
    self.assertEqual(drive.sla.state, SlaState.preActive)
    drive.frames(1940)                                      # the prompt runs out unanswered
    self.assertEqual(drive.sla.state, SlaState.inactive)
    self.assertEqual((round(drive.plan.vTarget * CV.MS_TO_MPH), drive.pcm_mph, drive.presses), (20, 20, 0))

  def test_a_press_for_one_limit_does_not_confirm_the_next(self):
    drive = Drive(21)
    drive.limit_mph = 30
    drive.frames(100)
    self.assertEqual(drive.sla.state, SlaState.preActive)   # asks for Set+
    drive.tap(ButtonType.decelCruise)                       # the driver lowers the set speed instead
    drive.v_ego = drive.pcm_mph * CV.MPH_TO_MS
    drive.frames(10)
    drive.limit_mph = 15
    drive.frames(2000)
    self.assertFalse(drive.sla.state in ACTIVE_STATES)
    self.assertEqual((round(drive.plan.vTarget * CV.MS_TO_MPH), drive.pcm_mph), (20, 20))

    # the answer to a 25 prompt, and the limit becomes 15 before the planner has seen the release
    drive = Drive(35)
    drive.limit_mph = 25
    drive.frames(100)
    drive.step((ButtonType.decelCruise, True))
    drive.frames(10)
    drive.step((ButtonType.decelCruise, False))
    drive.limit_mph = 15
    drive.frames(60)
    self.assertEqual(drive.sla.state, SlaState.preActive)   # the 15 is asked for in its own right
    self.assertEqual(round(drive.plan.vTarget * CV.MS_TO_MPH), 35)

  def test_a_release_from_before_the_prompt_that_reaches_the_planner_after_it_does_not_confirm(self):
    drive = Drive(21)
    drive.toggle_late = True
    drive.step((ButtonType.decelCruise, True))
    drive.frames(3)
    drive.pcm_mph -= 1
    drive.v_ego = drive.pcm_mph * CV.MPH_TO_MS
    while drive.frame % 5 != 1:                             # release just after a planner sample, the limit with it
      drive.step()
    drive.step((ButtonType.decelCruise, False))
    drive.limit_mph = 15
    drive.frames(4)
    self.assertEqual(drive.sla.state, SlaState.preActive)   # the planner has the limit, not yet the release
    drive.frames(2000)
    self.assertEqual(drive.sla.state, SlaState.inactive)
    self.assertEqual((round(drive.plan.vTarget * CV.MS_TO_MPH), drive.pcm_mph), (20, 20))

    # an answer to the prompt confirms it however late the planner reads it
    drive = Drive(60)
    drive.toggle_late = True
    drive.limit_mph = 45
    drive.frames(300)
    drive.tap(ButtonType.decelCruise)
    drive.frames(600)
    self.assertTrue(drive.sla.state in ACTIVE_STATES)
    self.assertEqual((drive.target_mph, drive.pcm_mph), (45, 45))

  def test_outside_the_mode_a_release_is_kept_the_way_sunnypilot_keeps_it(self):
    # sunnypilot keeps any +/- release for half a second, whether or not a prompt is showing. This test fails when
    # sunnypilot stops doing that: then the hook in update_buttons has no purpose left and goes, with this test
    for setup in ({"op_long": False}, {"icbm": False}):
      with self.subTest(setup=setup):
        drive = Drive(45, **setup)
        self.assertNotEqual(drive.sla.state, SlaState.preActive)
        drive.step((ButtonType.decelCruise, True))
        drive.step((ButtonType.decelCruise, False))
        with drive.clock():
          drive.sla.update_buttons(drive.release_toggle)
          self.assertTrue(drive.sla._get_button_release(False, True))
    # and so, with ICBM on stock ACC, a tap from just before a limit appears still confirms it
    drive = Drive(45, op_long=False)
    drive.tap(ButtonType.decelCruise)
    drive.frames(10)
    drive.limit_mph = 35
    drive.frames(60)
    self.assertTrue(drive.sla.state in ACTIVE_STATES)

  def test_a_driver_press_moves_the_set_speed_with_the_cluster(self):
    drive = Drive(60)
    drive.tap(ButtonType.accelCruise)
    drive.frames(200)
    self.assertEqual((drive.target_mph, drive.pcm_mph, drive.presses), (61, 61, 0))

  def test_with_the_toggle_off_nothing_is_pressed_and_the_prompt_asks_for_70(self):
    drive = Drive(60, icbm=False)
    drive.limit_mph = 45
    drive.frames(300)
    self.assertEqual(drive.sla.target_set_speed_conv, 70)
    self.assertEqual((drive.target_mph, drive.pcm_mph, drive.presses), (60, 60, 0))


class TestCurveTargets(OpenpilotTestCase):
  """A Smart Cruise Control curve target pressed the cluster 44 -> 29 -> 50 in 6 s on a drive. Under openpilot
  longitudinal the PCM's set speed is a ceiling, and openpilot slows for the curve with its own acceleration command."""

  def _buttons(self, target_mph, source, cluster_mph=50, set_mph=50, assist_mph=None, assist_active=True, op_long=True):
    CI, _ = setup_car(FORD.FORD_EXPEDITION_MK4, op_long=op_long, icbm=True)
    icbm = IntelligentCruiseButtonManagement(CI.CP, CI.CP_SP)
    icbm.cruise_button_timers = dict(icbm.cruise_button_timers)
    CS = car.CarState.new_message()
    CS.vEgo = 40 * CV.MPH_TO_MS
    CS.vCruise = set_mph * CV.MPH_TO_KPH
    CS.cruiseState.available = CS.cruiseState.enabled = True
    CS.cruiseState.speed = CS.cruiseState.speedCluster = cluster_mph * CV.MPH_TO_MS
    CC = car.CarControl.new_message()
    CC.enabled = True
    plan = custom.LongitudinalPlanSP.new_message()
    plan.vTarget = target_mph * CV.MPH_TO_MS
    plan.longitudinalPlanSource = source
    if assist_mph is not None:
      plan.speedLimit.assist.active = assist_active
      plan.speedLimit.assist.vTarget = assist_mph * CV.MPH_TO_MS
    buttons = []
    for _ in range(300):
      icbm.run(CS.as_reader(), CC.as_reader(), plan.as_reader(), False)
      buttons.append(icbm.cruise_button)
    return icbm.v_target, buttons

  def test_a_curve_target_presses_nothing(self):
    for source in ("sccVision", "sccMap"):
      with self.subTest(source=source):
        target, buttons = self._buttons(29, source)
        self.assertEqual(target, 50)
        self.assertEqual(set(buttons), {SendButtonState.none})

  def test_a_cluster_left_low_is_walked_back_to_the_set_speed_in_the_curve(self):
    target, buttons = self._buttons(29, "sccVision", cluster_mph=44)
    self.assertEqual(target, 50)
    self.assertEqual(buttons[-1], SendButtonState.increase)
    self.assertNotIn(SendButtonState.decrease, buttons)

  def test_speed_limit_assist_still_moves_the_cluster_in_a_curve(self):
    target, buttons = self._buttons(29, "sccVision", assist_mph=45)
    self.assertEqual(target, 45)
    self.assertEqual(buttons[-1], SendButtonState.decrease)

  def test_an_inactive_speed_limit_assist_target_is_ignored_in_a_curve(self):
    target, buttons = self._buttons(29, "sccVision", assist_mph=35, assist_active=False)
    self.assertEqual(target, 50)
    self.assertEqual(set(buttons), {SendButtonState.none})

  def test_the_set_speed_and_a_limit_move_the_cluster_as_before(self):
    for source, target_mph in (("cruise", 42), ("speedLimitAssist", 35)):
      with self.subTest(source=source):
        target, buttons = self._buttons(target_mph, source, set_mph=target_mph)
        self.assertEqual(target, target_mph)
        self.assertEqual(buttons[-1], SendButtonState.decrease)

  def test_an_unset_set_speed_in_a_curve_holds_the_cluster(self):
    target, buttons = self._buttons(29, "sccVision", set_mph=255 * CV.KPH_TO_MPH)
    self.assertEqual(target, 50)
    self.assertEqual(set(buttons), {SendButtonState.none})

  def test_entering_and_leaving_a_curve_presses_nothing_at_any_set_speed(self):
    """The plan's target is a 32-bit float, and a set speed on a half (54.5 km/h, a 50 km/h sign plus 9%) rounded
    to 55 on the straight and 54 in the curve."""
    CI, _ = setup_car(FORD.FORD_EXPEDITION_MK4, op_long=True, icbm=True)
    for metric in (True, False):
      for set_kph in (t / 10 for t in range(330, 1300)):
        icbm = IntelligentCruiseButtonManagement(CI.CP, CI.CP_SP)
        icbm.is_metric = metric
        CS = car.CarState.new_message()
        CS.vCruise = set_kph
        CS.vEgo = CS.cruiseState.speed = CS.cruiseState.speedCluster = set_kph * CV.KPH_TO_MS
        CS.cruiseState.available = CS.cruiseState.enabled = True
        CS = CS.as_reader()
        straight = custom.LongitudinalPlanSP.new_message()
        straight.vTarget = CS.vCruise * CV.KPH_TO_MS   # as the planner computes its cruise target
        straight.longitudinalPlanSource = "cruise"
        curve = custom.LongitudinalPlanSP.new_message()
        curve.vTarget = 8.
        curve.longitudinalPlanSource = "sccVision"
        icbm.update_calculations(CS, straight.as_reader())
        on_the_straight = icbm.v_target
        icbm.update_calculations(CS, curve.as_reader())
        self.assertEqual(icbm.v_target, on_the_straight, (metric, set_kph))
        self.assertEqual(on_the_straight, round(straight.as_reader().vTarget * (CV.MS_TO_KPH if metric else CV.MS_TO_MPH)), (metric, set_kph))

  def test_on_stock_acc_the_cluster_still_follows_a_curve_target(self):
    # there the car's own ACC drives to the cluster set speed, so it has to come down for the curve
    target, buttons = self._buttons(29, "sccVision", op_long=False)
    self.assertEqual(target, 29)
    self.assertEqual(buttons[-1], SendButtonState.decrease)

  def test_a_build_that_is_not_bluepilot_is_upstream(self):
    from openpilot.sunnypilot.selfdrive.car.intelligent_cruise_button_management import controller
    with mock.patch.object(controller, "is_bluepilot", return_value=False):
      target, buttons = self._buttons(29, "sccVision")
    self.assertEqual(target, 29)
    self.assertEqual(buttons[-1], SendButtonState.decrease)


class TestAccelLimits(OpenpilotTestCase):
  def test_the_lower_set_speed(self):
    CS = car.CarState.new_message()
    CS.cruiseState.speed = 20.
    self.assertEqual(accel_limit_cruise_speed(CS, 30.), 20.)   # the PCM is still being walked up
    self.assertEqual(accel_limit_cruise_speed(CS, 15.), 15.)   # openpilot's is under the PCM's
    CS.cruiseState.speed = 0.
    self.assertEqual(accel_limit_cruise_speed(CS, 30.), 30.)   # the PCM shows no set speed

  def limits_from_controlsd(self, icbm, pcm_mph, set_speed_mph=65, v_ego_mph=39.5):
    """The acceleration limits controlsd hands the accel PID, from its real control step."""
    from openpilot.selfdrive.controls.controlsd import Controls
    CI, _ = setup_car(FORD.FORD_EXPEDITION_MK4, op_long=True, icbm=icbm)
    write_car_params(CI)
    controls = Controls()
    CS = car.CarState.new_message(vEgo=v_ego_mph * CV.MPH_TO_MS, vCruise=set_speed_mph * CV.MPH_TO_KPH)
    CS.cruiseState.speed = pcm_mph * CV.MPH_TO_MS
    controls.sm.data["carState"] = CS.as_reader()
    with mock.patch.object(controls.LoC, "update", return_value=0.) as update:
      controls.state_control()
    return update.call_args.args[4]

  def test_limits_taper_at_the_pcm_set_speed_while_it_is_under_openpilots(self):
    # openpilot's set speed is 65 mph, the PCM's still 40, the car at 39.5: the PCM stops accelerating here
    _, accel_max = self.limits_from_controlsd(icbm=True, pcm_mph=40)
    self.assertAlmostEqual(accel_max, 0.2)

  def test_limits_follow_openpilots_set_speed_when_it_is_the_lower_one(self):
    _, accel_max = self.limits_from_controlsd(icbm=True, pcm_mph=70)
    self.assertGreater(accel_max, 1.)
    _, accel_max = self.limits_from_controlsd(icbm=True, pcm_mph=70, set_speed_mph=40)
    self.assertAlmostEqual(accel_max, 0.2)

  def test_with_the_toggle_off_the_limits_are_upstreams(self):
    # the PCM owns the set speed, so carState.vCruise is the PCM's: only that is used
    _, accel_max = self.limits_from_controlsd(icbm=False, pcm_mph=40)
    self.assertGreater(accel_max, 1.)


class TestPrompt(OpenpilotTestCase):
  """Speed Limit Assist's prompt on the comma four, where it is text."""

  def prompt(self, icbm, set_speed_mph=60, limit_mph=45):
    CI, _ = setup_car(FORD.FORD_EXPEDITION_MK4, op_long=True, icbm=icbm)
    write_car_params(CI)
    bp_icbm_op_long._DriveCarParamsSP.reset()
    self.addCleanup(bp_icbm_op_long._DriveCarParamsSP.reset)
    sm: Any = {"controlsState": NS(deprecated=NS(vCruise=set_speed_mph * CV.MPH_TO_KPH)),
          "longitudinalPlanSP": NS(speedLimit=NS(resolver=NS(speedLimitFinalLast=limit_mph * CV.MPH_TO_MS)))}
    CS: Any = NS(vCruiseCluster=set_speed_mph * CV.MPH_TO_KPH)
    with mock.patch.object(events, "IS_MICI", True):
      return events.speed_limit_pre_active_alert(CI.CP, CS, sm, False, 0, log.LongitudinalPersonality.standard).alert_text_1

  def test_asks_for_a_press(self):
    self.assertEqual(self.prompt(icbm=True), "Press - to confirm speed limit")
    self.assertEqual(self.prompt(icbm=True, set_speed_mph=40), "Press + to confirm speed limit")

  def test_with_the_toggle_off_it_asks_for_70(self):
    self.assertEqual(self.prompt(icbm=False), "Speed Limit Assist: set to 70 mph to engage")

  def test_a_build_that_is_not_bluepilot_is_upstream(self):
    with mock.patch.object(events, "is_bluepilot", return_value=False):
      self.assertEqual(self.prompt(icbm=True), "Speed Limit Assist: set to 70 mph to engage")


class TestThisDrive(OpenpilotTestCase):
  """The mode as selfdrived's alert callbacks see it: from CarParams and the CarParamsSP card wrote."""

  def setUp(self):
    super().setUp()
    bp_icbm_op_long._DriveCarParamsSP.reset()
    self.addCleanup(bp_icbm_op_long._DriveCarParamsSP.reset)

  def test_it_is_not_the_mode_until_card_has_written_carparamssp(self):
    CI, _ = setup_car(FORD.FORD_EXPEDITION_MK4, op_long=True, icbm=True)
    self.assertFalse(icbm_manages_pcm_set_speed_this_drive(CI.CP))
    write_car_params(CI)
    self.assertTrue(icbm_manages_pcm_set_speed_this_drive(CI.CP))  # an early "not yet" is not kept for the drive

  def test_it_matches_what_the_other_processes_see(self):
    for op_long, icbm in ((True, True), (True, False), (False, True), (False, False)):
      with self.subTest(op_long=op_long, icbm=icbm):
        CI, _ = setup_car(FORD.FORD_EXPEDITION_MK4, op_long=op_long, icbm=icbm)
        write_car_params(CI)
        bp_icbm_op_long._DriveCarParamsSP.reset()
        self.assertEqual(icbm_manages_pcm_set_speed_this_drive(CI.CP), icbm_manages_pcm_set_speed(CI.CP, CI.CP_SP))
        self.assertEqual(icbm_manages_pcm_set_speed_this_drive(CI.CP), op_long and icbm)

  def test_in_selfdrived_no_param_is_read_for_it(self):
    # a param read on selfdrived's 100 Hz loop can block it: SelfdriveD hands over the CarParamsSP it runs on
    from openpilot.selfdrive.selfdrived.selfdrived import SelfdriveD
    for icbm in (True, False):
      with self.subTest(icbm=icbm):
        CI, _ = setup_car(FORD.FORD_EXPEDITION_MK4, op_long=True, icbm=icbm)
        bp_icbm_op_long._DriveCarParamsSP.reset()
        SelfdriveD(CI.CP.as_reader(), convert_to_capnp(CI.CP_SP).as_reader())
        with mock.patch.object(bp_icbm_op_long, "Params", side_effect=AssertionError("read a param")):
          self.assertEqual(icbm_manages_pcm_set_speed_this_drive(CI.CP), icbm)


class TestSettings(OpenpilotTestCase):
  """The settings keep clearing the toggle where it does not apply: the UI's own clean-up and sunnylink's rule."""

  def ui_cleanup(self, car_name, has_long=True):
    from openpilot.selfdrive.ui.sunnypilot.ui_state import UIStateSP
    CI, params = setup_car(car_name, op_long=has_long, icbm=True)
    params.put_bool(TOGGLE, True, block=True)
    ui: Any = NS(params=params, CP=CI.CP.as_reader(), CP_SP=convert_to_capnp(CI.CP_SP).as_reader(), has_longitudinal_control=has_long, has_icbm=True)
    UIStateSP._enforce_constraints(ui)
    return params.get_bool(TOGGLE), ui.has_icbm

  def test_the_ui_keeps_the_toggle_on_a_ford_under_openpilot_longitudinal(self):
    self.assertEqual(self.ui_cleanup(FORD.FORD_EXPEDITION_MK4), (True, True))
    self.assertEqual(self.ui_cleanup(FORD.FORD_EXPEDITION_MK4, has_long=False), (True, True))

  def test_the_ui_still_clears_it_on_another_brand(self):
    self.assertEqual(self.ui_cleanup(HYUNDAI.HYUNDAI_SONATA), (False, False))

  def test_the_ui_of_a_build_that_is_not_bluepilot_is_upstream(self):
    from openpilot.selfdrive.ui.sunnypilot import ui_state
    with mock.patch.object(ui_state, "is_bluepilot", return_value=False):
      self.assertEqual(self.ui_cleanup(FORD.FORD_EXPEDITION_MK4), (False, False))

  def cruise_page(self, car_name, has_long=True, offroad=True, bluepilot=True, drove_with_long=None, cleaned_up=True):
    """The comma 3X cruise page's state update, on a page that was never drawn, after the UI's own clean-up."""
    from openpilot.selfdrive.ui.sunnypilot import ui_state as ui_state_sp
    from openpilot.selfdrive.ui.sunnypilot.layouts.settings import cruise

    class Page(cruise.CruiseLayout):
      """The page without its widgets: each one it reaches for is a stand-in that records what it is told."""
      def __init__(self):
        pass

      def __getattr__(self, name):
        widget = mock.MagicMock()
        object.__setattr__(self, name, widget)
        return widget

    with contextlib.ExitStack() as stack:
      if not bluepilot:
        for module in (sunnypilot_interfaces, ui_state_sp, cruise):
          stack.enter_context(mock.patch.object(module, "is_bluepilot", return_value=False))
      CI, params = setup_car(car_name, op_long=has_long if drove_with_long is None else drove_with_long, icbm=True)
      params.put_bool(TOGGLE, True, block=True)
      state: Any = NS(params=params, CP=CI.CP.as_reader(), CP_SP=convert_to_capnp(CI.CP_SP).as_reader(), has_icbm=True,
                      has_longitudinal_control=has_long, is_offroad=lambda: offroad)
      if cleaned_up:
        ui_state_sp.UIStateSP._enforce_constraints(state)
      page: Any = Page()
      stack.enter_context(mock.patch.object(cruise, "ui_state", state))
      stack.enter_context(mock.patch.object(cruise.Widget, "_update_state"))
      cruise.CruiseLayout._update_state(page)
    return NS(icbm_enabled=page.icbm_toggle.action_item.set_enabled.call_args.args[0],
              icbm_description=page.icbm_toggle.set_description.call_args.args[0], icbm_kept=params.get_bool(TOGGLE),
              intervals_enabled=page.custom_acc_toggle.action_item.set_enabled.call_args.args[0],
              intervals_description=page.custom_acc_toggle.set_description.call_args.args[0],
              unsupported=cruise.tr(cruise.ACC_PCMCRUISE_DISABLED_DESCRIPTION), supported=cruise.tr(cruise.ACC_ENABLED_DESCRIPTION))

  def test_the_comma_3x_page_offers_the_toggle_on_a_ford_under_openpilot_longitudinal_and_says_what_it_does(self):
    page = self.cruise_page(FORD.FORD_EXPEDITION_MK4)
    self.assertTrue(page.icbm_enabled and page.icbm_kept)
    self.assertTrue(page.icbm_description.endswith(bp_icbm_op_long.OP_LONG_NOTE))

    page = self.cruise_page(FORD.FORD_EXPEDITION_MK4, has_long=False)
    self.assertTrue(page.icbm_enabled and page.icbm_kept)
    self.assertFalse(bp_icbm_op_long.OP_LONG_NOTE in page.icbm_description)

    self.assertFalse(self.cruise_page(FORD.FORD_EXPEDITION_MK4, offroad=False).icbm_enabled)  # changed only while parked

  def test_the_comma_3x_page_still_disables_it_on_another_brand(self):
    page = self.cruise_page(HYUNDAI.HYUNDAI_SONATA)
    self.assertFalse(page.icbm_enabled or page.icbm_kept)
    self.assertFalse(bp_icbm_op_long.OP_LONG_NOTE in page.icbm_description)

  def test_the_comma_3x_page_of_a_build_that_is_not_bluepilot_is_upstream(self):
    page = self.cruise_page(FORD.FORD_EXPEDITION_MK4, bluepilot=False)
    self.assertFalse(page.icbm_enabled or page.icbm_kept)
    self.assertFalse(bp_icbm_op_long.OP_LONG_NOTE in page.icbm_description)

  def test_custom_acc_speed_intervals_stay_as_they_were(self):
    # under openpilot longitudinal with PCM cruise: unavailable and said to be, with ICBM on as on upstream
    for bluepilot in (True, False):
      for offroad in (True, False):
        with self.subTest(bluepilot=bluepilot, offroad=offroad):
          page = self.cruise_page(FORD.FORD_EXPEDITION_MK4, offroad=offroad, bluepilot=bluepilot)
          self.assertFalse(page.intervals_enabled)
          if not offroad:
            self.assertEqual(page.intervals_description, page.unsupported)
    # with ICBM on stock ACC: offered while parked
    self.assertTrue(self.cruise_page(FORD.FORD_EXPEDITION_MK4, has_long=False).intervals_enabled)
    # another brand just after alpha longitudinal is switched on, before the UI's clean-up: upstream's answer
    self.assertTrue(self.cruise_page(HYUNDAI.HYUNDAI_SONATA, drove_with_long=False, cleaned_up=False).intervals_enabled)
    page = self.cruise_page(FORD.FORD_EXPEDITION_MK4, has_long=False, offroad=False)
    self.assertEqual((page.intervals_enabled, page.intervals_description), (False, page.supported))

  @staticmethod
  def sunnylink_enabled(field, value, **caps):
    """Whether sunnylink lets the setting with that field (key or id) be changed on a parked car with these capabilities."""
    def holds(rule):
      kind = rule["type"]
      if kind == "offroad_only":
        return caps.get("offroad", True)
      if kind == "capability":
        return caps[rule["field"]] == rule["equals"]
      if kind == "not":
        return not holds(rule["condition"])
      if kind in ("any", "all"):
        return (any if kind == "any" else all)(holds(r) for r in rule["conditions"])
      raise AssertionError(f"a rule type this test does not know: {kind}")

    def find(node):
      if isinstance(node, dict):
        if node.get(field) == value:
          return node
        node = list(node.values())
      for child in node if isinstance(node, list) else []:
        found = find(child)
        if found is not None:
          return found
      return None

    with open(SETTINGS_UI) as f:
      item = find(json.load(f))
    return all(holds(rule) for rule in item["enablement"])

  def test_sunnylink_offers_the_toggle_on_a_ford_under_openpilot_longitudinal(self):
    def enabled(**caps):
      return self.sunnylink_enabled("key", TOGGLE, **caps)

    self.assertTrue(enabled(brand="ford", has_longitudinal_control=True))
    self.assertTrue(enabled(brand="ford", has_longitudinal_control=False))
    self.assertTrue(enabled(brand="hyundai", has_longitudinal_control=False))
    self.assertFalse(enabled(brand="hyundai", has_longitudinal_control=True))
    self.assertFalse(enabled(brand="ford", has_longitudinal_control=True, offroad=False))

  def test_sunnylink_keeps_custom_acc_speed_intervals_as_they_were(self):
    def enabled(has_long, pcm_cruise, has_icbm, brand="ford"):
      caps: Any = {"brand": brand, "has_longitudinal_control": has_long, "pcm_cruise": pcm_cruise, "has_icbm": has_icbm}
      section = self.sunnylink_enabled("id", "custom_acc_increments", **caps)
      self.assertEqual(self.sunnylink_enabled("key", "CustomAccIncrementsEnabled", **caps), section)  # the item's own rule agrees
      return section

    self.assertFalse(enabled(has_long=True, pcm_cruise=True, has_icbm=True))    # the new combination: a Ford in the mode
    self.assertFalse(enabled(has_long=True, pcm_cruise=True, has_icbm=False))
    self.assertTrue(enabled(has_long=True, pcm_cruise=False, has_icbm=False))
    self.assertTrue(enabled(has_long=False, pcm_cruise=True, has_icbm=True))    # ICBM on stock ACC
    self.assertFalse(enabled(has_long=False, pcm_cruise=True, has_icbm=False))
    # every other brand: upstream's rule, whatever the combination
    for has_long in (True, False):
      for pcm_cruise in (True, False):
        for has_icbm in (True, False):
          with self.subTest(has_long=has_long, pcm_cruise=pcm_cruise, has_icbm=has_icbm):
            self.assertEqual(enabled(has_long, pcm_cruise, has_icbm, brand="hyundai"), (has_long and not pcm_cruise) or has_icbm)

  def capabilities(self, car_name, op_long, alpha_now):
    """What sunnylink is told about a parked car that last drove as given, with the alpha longitudinal toggle as it is now."""
    from openpilot.sunnypilot.sunnylink.capabilities import generate_capabilities
    CI, params = setup_car(car_name, op_long=op_long, icbm=True)
    params.put("CarParamsPersistent", CI.CP.to_bytes(), block=True)
    params.put("CarParamsSPPersistent", convert_to_capnp(CI.CP_SP).to_bytes(), block=True)
    params.put_bool("AlphaLongitudinalEnabled", alpha_now, block=True)
    return generate_capabilities(params)

  def test_sunnylink_on_the_capabilities_the_device_reports(self):
    def intervals(caps):
      return self.sunnylink_enabled("id", "custom_acc_increments", **caps)

    ford = self.capabilities(FORD.FORD_EXPEDITION_MK4, op_long=True, alpha_now=True)
    self.assertEqual((ford["brand"], ford["has_longitudinal_control"], ford["pcm_cruise"], ford["has_icbm"]), ("ford", True, True, True))
    self.assertFalse(intervals(ford))
    self.assertTrue(self.sunnylink_enabled("key", TOGGLE, **ford))
    self.assertTrue(intervals(self.capabilities(FORD.FORD_EXPEDITION_MK4, op_long=False, alpha_now=False)))

    # another brand between switching alpha longitudinal on and its next drive: last drive's car, the new toggle
    sonata = self.capabilities(HYUNDAI.HYUNDAI_SONATA, op_long=False, alpha_now=True)
    self.assertEqual((sonata["brand"], sonata["has_longitudinal_control"], sonata["pcm_cruise"], sonata["has_icbm"]), ("hyundai", True, True, True))
    self.assertTrue(intervals(sonata))    # as upstream's rule has it
