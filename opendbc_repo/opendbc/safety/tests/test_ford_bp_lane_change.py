#!/usr/bin/env python3
# BluePilot (bp-full): the CAN FD cluster lane-change display (0x4D6). With BluePilot's safety-param bit the panda blocks
# the camera's 0x4D6 and openpilot may send it; without the bit the camera's own 0x4D6 reaches the cluster.
import unittest

import opendbc.safety.tests.test_ford as ford
from opendbc.car.ford.values import FordSafetyFlags
from opendbc.sunnypilot.car.ford.bluepilot.lane_change_ui import FORD_SAFETY_BP_LANE_CHANGE_UI

MSG_LaneChange_Disp = 0x4D6


class TestFordCANFDLaneChangeSafety(ford.TestFordCANFDStockSafety):
  SAFETY_PARAM = FordSafetyFlags.CANFD | FORD_SAFETY_BP_LANE_CHANGE_UI

  TX_MSGS = ford.TestFordCANFDStockSafety.TX_MSGS + [[MSG_LaneChange_Disp, 0]]
  RELAY_MALFUNCTION_ADDRS = {0: ford.TestFordCANFDStockSafety.RELAY_MALFUNCTION_ADDRS[0] + (MSG_LaneChange_Disp,)}
  FWD_BLACKLISTED_ADDRS = {2: ford.TestFordCANFDStockSafety.FWD_BLACKLISTED_ADDRS[2] + [MSG_LaneChange_Disp]}


class TestFordCANFDLongitudinalLaneChangeSafety(ford.TestFordCANFDLongitudinalSafety):
  SAFETY_PARAM = FordSafetyFlags.LONG_CONTROL | FordSafetyFlags.CANFD | FORD_SAFETY_BP_LANE_CHANGE_UI

  TX_MSGS = ford.TestFordCANFDLongitudinalSafety.TX_MSGS + [[MSG_LaneChange_Disp, 0]]
  RELAY_MALFUNCTION_ADDRS = {0: ford.TestFordCANFDLongitudinalSafety.RELAY_MALFUNCTION_ADDRS[0] + (MSG_LaneChange_Disp,)}
  FWD_BLACKLISTED_ADDRS = {2: ford.TestFordCANFDLongitudinalSafety.FWD_BLACKLISTED_ADDRS[2] + [MSG_LaneChange_Disp]}


class TestFordCANFDWithoutLaneChangeBit(ford.TestFordCANFDStockSafety):
  def test_camera_lane_change_display_passes(self):
    self.assertFalse(self._tx(self.packer.make_can_msg_safety("LaneChange_Disp", 0, {})))
    self.assertEqual(0, self.safety.safety_fwd_hook(2, MSG_LaneChange_Disp))  # the camera's reaches the cluster


if __name__ == "__main__":
  unittest.main()
