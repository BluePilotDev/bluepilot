"""Coast Downhills: when it coasts, each condition that switches it off, and the PID hold that makes 0 m/s^2 a coast."""
import collections
import math
import unittest
from types import SimpleNamespace
from unittest import mock

import openpilot.cereal.messaging as messaging
from opendbc.car.ford.interface import CarInterface
from opendbc.car.ford.values import CAR
from openpilot.bluepilot.selfdrive.controls.coast_downhills import (COAST_ACTIVE_KEY, COAST_MIN_ACCEL, PARAMS_EVERY, CoastDownhills,
                                                                    CoastHold, read_surplus, speed_error, supported)
from openpilot.common.constants import CV
from openpilot.common.pid import PIDController
from openpilot.selfdrive.car.cruise import V_CRUISE_UNSET
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.selfdrive.modeld.constants import ModelConstants

SET_KPH = 100.
SET = SET_KPH * CV.KPH_TO_MS
DESCENT = -math.atan(0.04)  # 4 % descent (nose down)
DELAY = 0.2


class FakeParams:
  def __init__(self, enabled=True, surplus="10"):
    self.values = {"CoastDownhills": enabled, "DownhillSpeedSurplus": surplus}

  def get_bool(self, key):
    return bool(self.values[key])

  def get(self, key, return_default=False):
    return self.values[key]


def car(fingerprint="FORD_F_150_MK14", op_long=True):
  return SimpleNamespace(carFingerprint=fingerprint, openpilotLongitudinalControl=op_long)


def make_sm(v_ego=SET + 2., a_ego=0.3, pitch=DESCENT, lead_one=False, lead_two=False, gas=False, brake=False, standstill=False,
            set_kph=SET_KPH, orientation=True, accel=0.0):
  cs = messaging.new_message('carState').carState
  cs.vCruise, cs.vEgo, cs.aEgo = set_kph, v_ego, a_ego
  cs.gasPressed, cs.brakePressed, cs.standstill = gas, brake, standstill
  radar = messaging.new_message('radarState').radarState
  radar.leadOne.present, radar.leadTwo.present = lead_one, lead_two
  for lead in (radar.leadOne, radar.leadTwo):
    lead.dRel, lead.vLead, lead.vLeadK = 40., v_ego - 3., v_ego - 3.
    lead.vRel, lead.modelProb, lead.radar = -3., 1., True
  cc = messaging.new_message('carControl').carControl
  cc.orientationNED = [0., pitch, 0.] if orientation else []
  model = messaging.new_message('modelV2').modelV2
  model.init('leadsV3', 2)
  for mlead in model.leadsV3:
    mlead.a = [0.] * len(ModelConstants.LEAD_T_IDXS)
  model.action.desiredAcceleration = accel
  controls = messaging.new_message('controlsState').controlsState
  controls.longControlState = 'pid'
  return {'carState': cs, 'radarState': radar, 'carControl': cc, 'modelV2': model, 'controlsState': controls,
          'selfdriveState': messaging.new_message('selfdriveState').selfdriveState,
          'carStateSP': messaging.new_message('carStateSP').carStateSP,
          'liveMapDataSP': messaging.new_message('liveMapDataSP').liveMapDataSP,
          'gpsLocation': messaging.new_message('gpsLocation').gpsLocation,
          'vehicleParameters': messaging.new_message('vehicleParameters').vehicleParameters}


class TestSpeedErrorAndParams(unittest.TestCase):
  limit = SET + 10 * CV.MPH_TO_MS

  def test_speed_error_regions_and_guards(self):
    self.assertEqual(speed_error(SET, SET + 1., 0.2, DESCENT, limit=self.limit, delay=DELAY), 0.)
    self.assertEqual(speed_error(SET, SET + 1., 0.2, -math.atan(0.0101), limit=self.limit, delay=DELAY), 0.)
    err = speed_error(SET, self.limit + 1., 0.2, DESCENT, limit=self.limit, delay=DELAY)
    assert err is not None
    self.assertAlmostEqual(err, -1. - 0.2 * DELAY)
    for speed in (SET, SET + 1., self.limit, self.limit + 3.):
      for accel in (-1., 0., 1.):
        self.assertLessEqual(speed_error(SET, speed, accel, DESCENT, limit=self.limit, delay=DELAY), 0.)
    # off below SET, flat/uphill/<1%, impossible pitch, zero allowance, non-finite input
    for args in (
      (SET, SET - 0.1, 0.2, DESCENT, self.limit),
      (SET, SET + 1., 0.2, 0., self.limit),
      (SET, SET + 1., 0.2, -math.atan(0.009), self.limit),
      (SET, SET + 1., 0.2, -math.radians(25.), self.limit),
      (SET, SET + 1., 0.2, DESCENT, SET),
      (SET, float('nan'), 0.2, DESCENT, self.limit),
    ):
      self.assertIsNone(speed_error(*args[:4], limit=args[4], delay=DELAY))

  def test_read_surplus_bounds(self):
    self.assertAlmostEqual(read_surplus(FakeParams(surplus="10")), 10 * CV.MPH_TO_MS)
    self.assertAlmostEqual(read_surplus(FakeParams(surplus=25)), 25 * CV.MPH_TO_MS)
    for bad in ("26", "-1", "x", None):
      self.assertEqual(read_surplus(FakeParams(surplus=bad)), 0.)
    self.assertEqual(read_surplus(FakeParams(enabled=False)), 0.)


class TestCoastDownhills(unittest.TestCase):
  def coast(self, params=None, CP=None):
    return CoastDownhills(CP or car(), params or FakeParams())

  def update(self, cd, sm=None, v_cruise=SET, reset_state=False, fcw=False, should_stop=False, ceiling=V_CRUISE_UNSET):
    sm = sm or make_sm()
    return cd.update(sm, v_cruise, sm['carState'].vEgo, reset_state, fcw, should_stop, DELAY, ceiling)

  def test_coasts_and_stands_aside_on_every_guard(self):
    cd = self.coast()
    self.assertEqual(self.update(cd), 0.)
    self.assertTrue(cd.coasting(COAST_MIN_ACCEL))
    self.assertFalse(cd.coasting(COAST_MIN_ACCEL - 0.01))
    self.assertEqual(self.update(self.coast(), ceiling=SET + 10 * CV.MPH_TO_MS + 1.), 0.)

    # every safety/override condition turns coasting off
    off_cases = [
      ("leadOne", {"sm": make_sm(lead_one=True)}),
      ("leadTwo", {"sm": make_sm(lead_two=True)}),
      ("v_cruise_below_set", {"v_cruise": SET - 3.}),
      ("ceiling_under_allowance", {"ceiling": SET + 2.}),
      ("should_stop", {"should_stop": True}),
      ("fcw", {"fcw": True}),
      ("gas", {"sm": make_sm(gas=True)}),
      ("brake", {"sm": make_sm(brake=True)}),
      ("standstill", {"sm": make_sm(standstill=True)}),
      ("reset_state", {"reset_state": True}),
      ("no_pitch", {"sm": make_sm(orientation=False)}),
    ]
    for name, kwargs in off_cases:
      with self.subTest(guard=name):
        c = self.coast()
        self.assertIsNone(self.update(c, **kwargs))
        self.assertFalse(c.coasting(0.))

    # setting off, 0 mph, unsupported cars
    self.assertIsNone(self.update(self.coast(FakeParams(enabled=False))))
    self.assertIsNone(self.update(self.coast(FakeParams(surplus="0"))))
    for CP in (car("FORD_EXPLORER_MK6"), car("FORD_F_150_LIGHTNING_MK1"), car(op_long=False)):
      self.assertFalse(supported(CP))
      self.assertIsNone(self.update(self.coast(CP=CP)))

  def test_live_param_refresh_and_max_speed_cap(self):
    params = FakeParams(enabled=False)
    cd = self.coast(params)
    self.assertIsNone(self.update(cd))
    params.values["CoastDownhills"] = True
    self.assertEqual([self.update(cd) for _ in range(PARAMS_EVERY)][-1], 0.)

    cd_cap = self.coast(FakeParams(surplus="25"))
    sm_ok = make_sm(v_ego=140. * CV.KPH_TO_MS, set_kph=140.)
    self.assertEqual(cd_cap.update(sm_ok, 140. * CV.KPH_TO_MS, sm_ok['carState'].vEgo, False, False, False, DELAY, V_CRUISE_UNSET), 0.)
    sm_hi = make_sm(v_ego=146. * CV.KPH_TO_MS, a_ego=0., set_kph=140.)
    err = cd_cap.update(sm_hi, 140. * CV.KPH_TO_MS, sm_hi['carState'].vEgo, False, False, False, DELAY, V_CRUISE_UNSET)
    assert err is not None and err < 0.


class TestCoastHold(unittest.TestCase):
  F150_LIMITS = (-5.0, 0.0)

  def test_stop_request_ends_coasting_even_before_planner_refresh(self):
    loc = SimpleNamespace(reset=lambda: None)
    hold = CoastHold()
    self.assertEqual(hold.update(loc, self.F150_LIMITS, False, True), (0., 0.))
    self.assertEqual(hold.update(loc, self.F150_LIMITS, False, True, should_stop=True), self.F150_LIMITS)
    self.assertEqual(hold.published(), [])

  def test_hold_pins_pid_resets_on_transitions_and_publishes(self):
    loc = SimpleNamespace(resets=0)
    loc.reset = lambda: setattr(loc, 'resets', loc.resets + 1)
    hold = CoastHold()
    self.assertEqual(hold.update(loc, self.F150_LIMITS, True, True), self.F150_LIMITS)
    self.assertEqual(hold.update(loc, self.F150_LIMITS, False, False), self.F150_LIMITS)  # dead/missing plan must not hold
    self.assertEqual(hold.published(), [])

    self.assertEqual(hold.update(loc, self.F150_LIMITS, False, True), (0., 0.))
    self.assertEqual(hold.published(), [{"key": COAST_ACTIVE_KEY, "value": b"1"}])
    hold.update(loc, self.F150_LIMITS, False, True)
    hold.update(loc, self.F150_LIMITS, True, True)
    self.assertEqual(loc.resets, 2)

    pid, hold2, out = PIDController(0.0, 0.5, rate=100), CoastHold(), 1.
    for _ in range(500):
      pid.neg_limit, pid.pos_limit = hold2.update(loc, self.F150_LIMITS, False, True)
      out = pid.update(0. - 0.3, feedforward=0.)
    self.assertEqual(out, 0.)


class FakeSubMaster(dict):
  logMonoTime: dict = collections.defaultdict(int)

  def all_checks(self, service_list=None) -> bool:
    return True


class TestPlanner(unittest.TestCase):
  def planner(self) -> LongitudinalPlanner:
    CP = CarInterface.get_non_essential_params(CAR.FORD_F_150_MK14)
    CP.openpilotLongitudinalControl = True
    CP_SP = CarInterface.get_non_essential_params_sp(CP, CAR.FORD_F_150_MK14)
    planner = LongitudinalPlanner(CP, CP_SP, init_v=SET + 2.)
    planner.coast_downhills = CoastDownhills(CP, FakeParams())
    return planner

  def allow_brake(self, planner, sm, cycles=60) -> bool:
    pm = SimpleNamespace(sent={}, send=lambda name, msg: pm.sent.__setitem__(name, msg))
    sm = FakeSubMaster(sm)
    for _ in range(cycles):
      planner.update(sm)
    planner.publish(sm, pm)
    return pm.sent['longitudinalPlan'].longitudinalPlan.allowBrake

  def test_planner_coasting_lead_ceiling_and_off_by_default(self):
    p = self.planner()
    self.assertFalse(self.allow_brake(p, make_sm()))
    self.assertEqual(p.a_cruise, 0.)
    self.assertTrue(self.allow_brake(p, make_sm(lead_one=True), cycles=1))

    p_curve = self.planner()
    with mock.patch.object(p_curve.scc, 'update'):
      p_curve.scc.vision.output_v_target = SET + 2.
      self.assertTrue(self.allow_brake(p_curve, make_sm()))

    p_off = self.planner()
    p_off.coast_downhills = CoastDownhills(p_off.CP, FakeParams(enabled=False))
    self.assertTrue(self.allow_brake(p_off, make_sm()))
    self.assertLess(p_off.a_cruise, 0.)


if __name__ == "__main__":
  unittest.main()
