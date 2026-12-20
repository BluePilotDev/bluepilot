"""BluePilot: the lane change smoother on controlsd's plan (lane_change_smoother_bp.BPLaneChangeSmoother)."""
from itertools import pairwise
from types import SimpleNamespace as NS

from openpilot.cereal import log
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.bluepilot.selfdrive.controls.lane_change_smoother_bp import BPLaneChangeSmoother

V = 30.  # m/s
STARTING, OFF = log.LaneChangeState.laneChangeStarting, log.LaneChangeState.off


class TestBPLaneChangeSmoother(OpenpilotTestCase):
  def plan(self, brand, state, n=50, on=True):
    Params().put_bool("BPLaneChangeSmoother", on)
    s = BPLaneChangeSmoother(NS(brand=brand))
    return [s.update((0. if k == 0 else 0.9) / V ** 2, V, state, True) * V ** 2 for k in range(n)]

  def test_a_fords_lane_change_builds_gently_per_controlsd_frame(self):
    eased = self.plan("ford", STARTING)
    self.assertLess(eased[20], 0.4)  # 0.2 s in at 1.5 m/s^3: about 0.3, not the plan's 0.9
    self.assertGreater(eased[20], 0.)
    self.assertLessEqual(max(b - a for a, b in pairwise(eased)), 1.5 * 0.01 + 1e-9)

  def test_lane_keeping_and_other_brands_are_unchanged(self):
    self.assertEqual(self.plan("ford", OFF), [0.] + [0.9] * 49)
    self.assertEqual(self.plan("toyota", STARTING), [0.] + [0.9] * 49)

  def test_off_by_default_the_plan_passes_through(self):
    Params().remove("BPLaneChangeSmoother")
    s = BPLaneChangeSmoother(NS(brand="ford"))
    self.assertEqual([s.update((0. if k == 0 else 0.9) / V ** 2, V, STARTING, True) * V ** 2 for k in range(50)],
                     [0.] + [0.9] * 49)
    self.assertEqual(self.plan("ford", STARTING, on=False), [0.] + [0.9] * 49)
