"""BluePilot (bp-full): cluster lane-change display (0x4D6), sunnypilot/car/ford/bluepilot/lane_change_ui.py."""
import unittest
from types import SimpleNamespace as NS
from unittest.mock import patch

from opendbc.can import CANPacker, CANParser
from opendbc.car import structs
from opendbc.car.ford.values import CarControllerParams, FordFlags
from opendbc.car.structs import CarParams
from opendbc.sunnypilot.car.ford.bluepilot.hud_ext import HudExt
from opendbc.sunnypilot.car.ford.tests.test_bluepilot_hud import hud as hud_stub, stock as hud_stock
from opendbc.sunnypilot.car.ford.bluepilot.lane_change_ui import (CLEAR_FRAMES, FORD_SAFETY_BP_LANE_CHANGE_UI, LANE_CHANGE_SPEED_MIN,
                                                                  LEFT, OFF, READY, RIGHT, LaneChangeUi, apply_lane_change_safety_param,
                                                                  display_state)

DBC = "ford_lincoln_base_pt"
ADDR = 0x4D6
CAN = NS(main=0, camera=2)
LC_OFF, LC_PRE, LC_STARTING, LC_FINISHING = 0, 1, 2, 3  # cereal log.LaneChangeState
NONE = 0

# every distinct 0x4D6 frame seen on a stock BlueCruise F-150, and on a Mach-E while BluePilot steers
F150_FRAMES = ['0000a60400401008', '0003a60400401008', '0000a60800401010', '0000a6070040100e',
               '0000a6060040100c', '0000a60000401000', '0000a6050040100a']
MACHE_FRAMES = ['0000a60000400000']
HIGHWAY = 30.0


def parse(hexes):
  cp = CANParser(DBC, [("LaneChange_Disp", float('nan'))], 2)
  out = []
  for i, h in enumerate(hexes):
    cp.update([(int((i + 1) * 1e9), [(ADDR, bytes.fromhex(h), 2)])])
    out.append(dict(cp.vl["LaneChange_Disp"]))
  return out


def _param(key, value):
  return NS(key=key, value=value.encode())


def step(ui, packer, stock, frame=0, hands_free=True, lat=True, state=LC_OFF, direction=NONE, v_ego=HIGHWAY, params=None, valid=True):
  if params is None:
    params = [_param("BPLaneChangeCluster", "1")]
  CC_SP = NS(params=params, lateralInputs=NS(valid=valid, laneChangeState=state, laneChangeDirection=direction))
  CS = NS(out=NS(vEgo=v_ego), bp=NS(lane_change_disp_stock=stock))
  return ui.update(hands_free, NS(latActive=lat), CC_SP, CS, packer, CAN, frame)


class TestLayout(unittest.TestCase):
  def test_round_trip_every_stock_frame(self):
    packer = CANPacker(DBC)
    frames = F150_FRAMES + MACHE_FRAMES
    for h, vals in zip(frames, parse(frames), strict=True):
      self.assertEqual(step(LaneChangeUi(), packer, vals, lat=False)[0][1].hex(), h)

  def test_state_lands_in_byte3_and_byte7(self):
    packer = CANPacker(DBC)
    stock = parse(MACHE_FRAMES)[0]
    for (state, direction), b3, b7 in (((LC_OFF, NONE), 0x04, 0x08), ((LC_PRE, LEFT), 0x05, 0x0A), ((LC_PRE, RIGHT), 0x06, 0x0C),
                                       ((LC_STARTING, LEFT), 0x07, 0x0E), ((LC_STARTING, RIGHT), 0x08, 0x10)):
      dat = step(LaneChangeUi(), packer, stock, state=state, direction=direction)[0][1]
      self.assertEqual((dat[3], dat[7]), (b3, b7))
      self.assertEqual(dat[:3] + dat[4:7], bytes.fromhex('0000a6004000'))


class TestStateMapping(unittest.TestCase):
  def test_display_state(self):
    self.assertEqual(display_state(LC_OFF, NONE, True), READY)
    self.assertEqual(display_state(LC_OFF, NONE, False), OFF)
    self.assertEqual(display_state(LC_PRE, NONE, True), READY)
    self.assertEqual(display_state(LC_PRE, LEFT, True), 5)
    self.assertEqual(display_state(LC_PRE, RIGHT, True), 6)
    self.assertEqual(display_state(LC_STARTING, LEFT, True), 7)
    self.assertEqual(display_state(LC_FINISHING, LEFT, True), 7)
    self.assertEqual(display_state(LC_STARTING, RIGHT, True), 8)
    self.assertEqual(display_state(LC_FINISHING, RIGHT, False), 8)

  def test_sequence_with_clear_frames(self):
    ui = LaneChangeUi()
    seq = [(LC_OFF, NONE)] * 3 + [(LC_PRE, RIGHT)] * 3 + [(LC_STARTING, RIGHT)] * 3 + [(LC_FINISHING, RIGHT)] * 3 + \
          [(LC_OFF, NONE)] * (CLEAR_FRAMES + 2)
    out = [ui.display(s, dr, HIGHWAY) for s, dr in seq]
    self.assertEqual(out, [4] * 3 + [6] * 3 + [8] * 6 + [0] * CLEAR_FRAMES + [4] * 2)

  def test_ready_only_at_lane_change_speed(self):
    ui = LaneChangeUi()
    self.assertEqual(ui.display(LC_OFF, NONE, LANE_CHANGE_SPEED_MIN - 0.01), OFF)
    self.assertEqual(ui.display(LC_OFF, NONE, LANE_CHANGE_SPEED_MIN), READY)


class TestSending(unittest.TestCase):
  def setUp(self):
    self.packer = CANPacker(DBC)
    self.stock = parse(MACHE_FRAMES)[0]

  def send(self, ui=None, **kw):
    return step(ui or LaneChangeUi(), self.packer, self.stock, **kw)

  def test_nothing_without_a_camera_frame(self):
    self.assertEqual(step(LaneChangeUi(), self.packer, None), [])

  def test_setting_off_relays_camera_frame(self):
    msgs = self.send(params=[_param("BPLaneChangeCluster", "0")], state=LC_PRE, direction=LEFT)
    self.assertEqual(msgs[0][1].hex(), MACHE_FRAMES[0])

  def test_missing_setting_is_off(self):
    self.assertEqual(self.send(params=[], state=LC_PRE, direction=LEFT)[0][1].hex(), MACHE_FRAMES[0])

  def test_invalid_inputs_hold_the_last_state(self):
    ui = LaneChangeUi()
    self.assertEqual(self.send(ui, frame=0, state=LC_PRE, direction=LEFT)[0][1][3], 5)
    self.assertEqual(self.send(ui, frame=1, valid=False), [])  # no change: nothing to send
    self.assertEqual(self.send(ui, frame=CarControllerParams.LKAS_UI_STEP, valid=False)[0][1][3], 5)
    self.assertEqual(self.send(ui, frame=3, state=LC_OFF, direction=NONE)[0][1][3], 4)

  def test_hands_free_off_relays_camera_frame(self):
    self.assertEqual(self.send(hands_free=False, state=LC_PRE, direction=LEFT)[0][1].hex(), MACHE_FRAMES[0])

  def test_lat_inactive_relays_camera_frame(self):
    self.assertEqual(self.send(lat=False, state=LC_PRE, direction=LEFT)[0][1].hex(), MACHE_FRAMES[0])

  def test_lane_change_shown_and_rate(self):
    ui = LaneChangeUi()
    self.assertEqual(self.send(ui, frame=0)[0][1][3], 4)
    self.assertEqual(self.send(ui, frame=1), [])
    self.assertEqual(self.send(ui, frame=2, state=LC_PRE, direction=LEFT)[0][1][3], 5)
    self.assertEqual(self.send(ui, frame=CarControllerParams.LKAS_UI_STEP, state=LC_PRE, direction=LEFT)[0][1][3], 5)


class TestStartupBit(unittest.TestCase):
  def bit(self, params_dict, canfd=True, brand="ford"):
    CP = CarParams(brand=brand, flags=int(FordFlags.CANFD) if canfd else 0, safetyConfigs=[CarParams.SafetyConfig()])
    apply_lane_change_safety_param(CP, params_dict)
    return CP.safetyConfigs[-1].safetyParam & FORD_SAFETY_BP_LANE_CHANGE_UI

  def test_both_settings_on(self):
    for on in (True, b"1", "1"):
      self.assertTrue(self.bit({"send_hands_free_cluster_msg": on, "BPLaneChangeCluster": on}))

  def test_off_unless_both_on(self):
    self.assertFalse(self.bit({}))
    self.assertFalse(self.bit({"send_hands_free_cluster_msg": True}))
    self.assertFalse(self.bit({"BPLaneChangeCluster": True}))
    self.assertFalse(self.bit({"send_hands_free_cluster_msg": True, "BPLaneChangeCluster": False}))

  def test_canfd_fords_only(self):
    on = {"send_hands_free_cluster_msg": True, "BPLaneChangeCluster": True}
    self.assertFalse(self.bit(on, canfd=False))
    self.assertFalse(self.bit(on, brand="toyota"))


class TestHudGating(unittest.TestCase):
  def hands_free_seen(self, canfd, hands_free, bit=True):
    CP = structs.CarParams()
    CP.flags = int(FordFlags.CANFD) if canfd else 0
    CP.safetyConfigs = [structs.CarParams.SafetyConfig(safetyParam=FORD_SAFETY_BP_LANE_CHANGE_UI if bit else 0)]
    hud = HudExt(CP)
    seen = []
    CC = NS(latActive=True, hudControl=hud_stub())
    CC_SP = NS(params=[_param("send_hands_free_cluster_msg", "1" if hands_free else "0")])
    CS = NS(out=NS(cruiseState=NS(standstill=False)), acc_tja_status_stock_values=hud_stock("ACCDATA_3"),
            lkas_status_stock_values=hud_stock("IPMA_Data"))
    with patch.object(hud.lane_change_ui, "update", side_effect=lambda hf, *args: seen.append(hf) or []):
      hud.update(CC, CC_SP, CS, True, False, False, CANPacker(DBC), CAN, 0)
    return seen[0] if seen else None

  def test_hands_free_passed_on_canfd_only(self):
    self.assertTrue(self.hands_free_seen(canfd=True, hands_free=True))
    self.assertFalse(self.hands_free_seen(canfd=True, hands_free=False))
    self.assertFalse(self.hands_free_seen(canfd=False, hands_free=True))

  def test_nothing_sent_without_the_safety_bit(self):
    self.assertEqual(self.hands_free_seen(canfd=True, hands_free=True, bit=False), None)


if __name__ == "__main__":
  unittest.main()
