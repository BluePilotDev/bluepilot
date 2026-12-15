"""Coast Downhills: when it coasts, each condition that switches it off, and the PID hold that makes 0 m/s^2 a coast."""
import collections
import math
import unittest
from types import SimpleNamespace
from unittest import mock

import openpilot.cereal.messaging as messaging
from opendbc.car.ford.interface import CarInterface
from opendbc.car.ford.values import CAR
from openpilot.bluepilot.selfdrive.controls import coast_downhills as coast
from openpilot.common.constants import CV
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


class FakeSubMaster(dict):
  logMonoTime: dict = collections.defaultdict(int)

  def all_checks(self, service_list=None) -> bool:
    return True


class TestCoastDownhills(unittest.TestCase):
  def test_car_and_sender_support(self):
    with mock.patch.object(coast, "SENDER_READY", False):
      self.assertFalse(coast.supported(car()))
    with mock.patch.object(coast, "SENDER_READY", True):
      self.assertTrue(coast.supported(car()))
      self.assertFalse(coast.supported(car(op_long=False)))
      self.assertFalse(coast.supported(car("FORD_EXPLORER_MK6")))
      self.assertFalse(coast.supported(car("FORD_F_150_LIGHTNING_MK1")))

  def test_margin_and_delay(self):
    limit = SET + 5 * CV.MPH_TO_MS
    for speed, expected in ((SET, 0.), (limit, -0.1), (limit + 1., -1.1)):
      error = coast.speed_error(SET, speed, 0.5, DESCENT, limit=limit, delay=DELAY)
      assert error is not None
      self.assertAlmostEqual(error, expected)
    for surplus in ("-1", "0", "26", "bad"):
      self.assertEqual(coast.read_surplus(FakeParams(surplus=surplus)), 0.)

  @mock.patch.object(coast, "SENDER_READY", True)
  def test_coast_conditions(self):
    params = FakeParams()
    cd = coast.CoastDownhills(car(), params)

    def update(sm, speed=SET, reset=False, fcw=False, stop=False, ceiling=V_CRUISE_UNSET):
      return cd.update(sm, speed, sm['carState'].vEgo, reset, fcw, stop, DELAY, ceiling)

    self.assertEqual(update(make_sm()), 0.)
    self.assertTrue(cd.coasting(0.))
    self.assertFalse(cd.coasting(-0.1))
    for kwargs in ({"lead_one": True}, {"lead_two": True}, {"gas": True}, {"brake": True}, {"standstill": True},
                   {"pitch": 0.}, {"orientation": False}, {"v_ego": SET - 1.}):
      self.assertIsNone(update(make_sm(**kwargs)))
    for kwargs in ({"speed": SET - 1.}, {"ceiling": SET + 1.}, {"stop": True}, {"fcw": True}, {"reset": True}):
      self.assertIsNone(update(make_sm(), **kwargs))
    params.values["CoastDownhills"] = False
    for _ in range(coast.PARAMS_EVERY):
      update(make_sm())
    self.assertFalse(cd.coasting(0.))

  def test_stop_and_stale_plan_release_the_pid(self):
    for live, stop in ((True, True), (False, False), (True, False)):
      control, hold = mock.Mock(), coast.CoastHold()
      limits = (-3.5, 2.)
      for _ in range(2):
        self.assertEqual(hold.update(control, limits, False, True), (0., 0.))
      self.assertEqual(hold.published(), [{"key": "coast_downhills_active", "value": b"1"}])
      self.assertEqual(hold.update(control, limits, live and not stop, live, should_stop=stop), limits)
      self.assertEqual(control.reset.call_count, 2)
      self.assertEqual(hold.published(), [])

  @mock.patch.object(coast, "SENDER_READY", True)
  def test_published_plan(self):
    cp = CarInterface.get_non_essential_params(CAR.FORD_F_150_MK14)
    cp.openpilotLongitudinalControl = True
    sp = CarInterface.get_non_essential_params_sp(cp, CAR.FORD_F_150_MK14)
    pm = SimpleNamespace(sent={}, send=lambda name, msg: pm.sent.__setitem__(name, msg))
    for enabled in (False, True):
      planner = LongitudinalPlanner(cp, sp, init_v=SET + 2.)
      planner.coast_downhills = coast.CoastDownhills(cp, FakeParams(enabled=enabled))
      for lead in (False, True):
        sm = FakeSubMaster(make_sm(lead_one=lead))
        for _ in range(1 if lead else 60):
          planner.update(sm)
        planner.publish(sm, pm)
        self.assertEqual(pm.sent['longitudinalPlan'].longitudinalPlan.allowBrake, not enabled or lead)


if __name__ == "__main__":
  unittest.main()
