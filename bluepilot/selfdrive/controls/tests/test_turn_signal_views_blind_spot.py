"""BluePilot: Turn Signal Views with the truck's blind-spot monitoring off (tonesto7 on ford-op/opendbc#133).

openpilot reads a lane as clear from the blind-spot detection alone, and the detection reads clear while the truck has
monitoring off (Trailer_Tow_Off). With the relay's bit set, opendbc reads a side that isn't On as occupied: here the
real car code's state goes into openpilot's lane change logic, which must hold a lane change toward that side, and
selfdrived's alert must be there to say why.
"""
from types import SimpleNamespace as NS
from typing import cast

from opendbc.can import CANPacker
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.ford.carstate import CarState
from opendbc.car.ford.interface import CarInterface
from opendbc.car.ford.values import CAR, DBC
from opendbc.sunnypilot.car.ford.bluepilot.trailer_light import apply_trailer_light_safety_param
import openpilot.cereal.messaging as messaging
from openpilot.bluepilot.selfdrive.car.bp_card_publisher import publish_car_state_bp
from openpilot.bluepilot.selfdrive.selfdrived.blind_spot_off_bp import BlindSpotOffBP
from openpilot.bluepilot.selfdrive.selfdrived.events_bp import EVENTS_BP, EventNameBP, EventsBP
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper, LaneChangeState
from openpilot.sunnypilot.selfdrive.controls.lib.auto_lane_change import AutoLaneChangeMode
from openpilot.sunnypilot.selfdrive.selfdrived.events_base import ET, Alert

TRAILER_TOW_OFF, ON = 1, 2  # SodLeft_D_Stat / SodRight_D_Stat
V_EGO = 30.  # m/s


def lightning(left_status, right_status, bit=True):
  """The real Ford car code on a Lightning with blind-spot monitoring: its car state and carStateBP fields, from the
  truck's blind-spot frames with nothing detected."""
  fingerprint = gen_empty_fingerprint()
  fingerprint[0].update(dict.fromkeys((0x5A, 0x3A6, 0x3A7), 8))
  CP = CarInterface.get_params(CAR.FORD_F_150_LIGHTNING_MK1, fingerprint, [], False, False, False)
  apply_trailer_light_safety_param(CP, {"BPTrailerLightSideView": bit})  # at car init, before the interface (get_car)
  CI = CarInterface(CP, structs.CarParamsSP())
  CS = CI.CS
  assert isinstance(CS, CarState)
  CS.bp.publish_blind_spot_off = True  # what publish_car_state_bp asks for
  packer = CANPacker(DBC[CAR.FORD_F_150_LIGHTNING_MK1][Bus.pt])
  cam = CI.can_parsers[Bus.cam].bus
  msgs = [packer.make_can_msg("Side_Detect_L_Stat", cam, {"SodLeft_D_Stat": left_status, "SodDetctLeft_D_Stat": 0}),
          packer.make_can_msg("Side_Detect_R_Stat", cam, {"SodRight_D_Stat": right_status, "SodDetctRight_D_Stat": 0})]
  ret = None
  for t in (10_000_000, 20_000_000):  # the parser learns a message read for the first time on the next frame
    ret, _ = CI.update([(t, msgs)])
  return ret, CS.bp.car_state_bp


class TestLaneChangeHeld(OpenpilotTestCase):
  def lane_change(self, ret, direction, seconds=3.):
    """The driver signals and nudges the wheel toward `direction`; the furthest lane change state reached."""
    params = Params()
    params.put("AutoLaneChangeTimer", AutoLaneChangeMode.NUDGE)
    params.put_bool("AutoLaneChangeBsmDelay", False)
    DH = DesireHelper()
    left = direction == "left"
    carstate = NS(vEgo=V_EGO, leftBlinker=left, rightBlinker=not left, steeringPressed=True,
                  steeringTorque=1. if left else -1., brakePressed=False,
                  leftBlindspot=ret.leftBlindspot, rightBlindspot=ret.rightBlindspot)
    states = set()
    for _ in range(round(seconds / DT_MDL)):
      DH.update(carstate, True, 0.)
      states.add(DH.lane_change_state)
    return states

  def test_held_toward_the_side_with_monitoring_off(self):
    ret, _ = lightning(left_status=TRAILER_TOW_OFF, right_status=ON)
    self.assertNotIn(LaneChangeState.laneChangeStarting, self.lane_change(ret, "left"))
    self.assertTrue(LaneChangeState.laneChangeStarting in self.lane_change(ret, "right"))

  def test_both_sides_on_change_lanes(self):
    ret, _ = lightning(left_status=ON, right_status=ON)
    for direction in ("left", "right"):
      with self.subTest(direction=direction):
        self.assertTrue(LaneChangeState.laneChangeStarting in self.lane_change(ret, direction))


class TestAlert(OpenpilotTestCase):
  def test_car_state_says_monitoring_is_off(self):
    _, bp = lightning(left_status=TRAILER_TOW_OFF, right_status=ON)
    self.assertTrue(bp["blindSpotMonitoringOff"])
    _, bp = lightning(left_status=ON, right_status=ON)
    self.assertFalse(bp["blindSpotMonitoringOff"])

  def test_publisher_asks_for_it_and_carries_it(self):
    class PM:
      def __init__(self):
        self.sent = {}

      def send(self, name, msg):
        self.sent[name] = msg

    _, bp = lightning(left_status=TRAILER_TOW_OFF, right_status=ON)
    car_state = NS(bp=NS(car_state_bp=bp, publish_blind_spot_off=False, publish_illumination=False))
    pm = PM()
    publish_car_state_bp(NS(CS=car_state, CC=NS()), pm, True)
    self.assertTrue(car_state.bp.publish_blind_spot_off)
    self.assertTrue(pm.sent["carStateBP"].carStateBP.blindSpotMonitoringOff)

  def test_selfdrived_raises_it_from_car_state_bp(self):
    class SM:
      """selfdrived's view of carStateBP: alive or not, and the field"""
      def __init__(self, alive, off):
        self.alive = {"carStateBP": alive}
        self.state = NS(blindSpotMonitoringOff=off)

      def __getitem__(self, name):
        return self.state

      def update(self, timeout):
        pass

    for alive, off, raised in ((True, True, True), (True, False, False), (False, True, False)):
      with self.subTest(alive=alive, off=off):
        events = EventsBP()
        BlindSpotOffBP(cast(messaging.SubMaster, SM(alive, off))).update(events)
        self.assertEqual(EventNameBP.blindSpotMonitoringOff in events.names, raised)

  def test_alert_shows_in_or_out_of_control(self):
    alert = EVENTS_BP[EventNameBP.blindSpotMonitoringOff][ET.PERMANENT]
    assert isinstance(alert, Alert)
    self.assertEqual(alert.alert_text_1, "Blind Spot Monitoring Off")
