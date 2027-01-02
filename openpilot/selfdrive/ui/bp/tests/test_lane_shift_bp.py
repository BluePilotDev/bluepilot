"""BluePilot: Move Over for Trucks' shift on the comma 3X onroad view (onroad/lane_shift_bp.py)."""
import unittest

import numpy as np
import raylib_nb as rl

from openpilot.cereal import messaging
from openpilot.selfdrive.ui.bp.onroad.lane_shift_bp import (AMBER, EDGE_W, FADE_IN_S, HOLD_S, RIBBON_LEAD_GAP, RIBBON_PAD,
                                                             SIDE_LEFT, SIDE_RIGHT, STATE_BLOCKED, STATE_HOLD,
                                                             STATE_NUDGE, SWEEP_S, GAP_BELOW_WHEEL, DEV_UI_RIGHT_W,
                                                             LaneShift, LaneShiftIndicator, amount_text, panel_rect,
                                                             panel_size, shift_from_msg, shift_px, shift_ribbons)


class FakeParams:
  def __init__(self, on: bool):
    self.on = on

  def get(self, key, return_default=False):
    assert key == "BPShowLaneShift"
    return self.on


class FakeSM:
  def __init__(self, **fill):
    self.msg = messaging.new_message("laneNudgeBP")
    for key, value in fill.items():
      setattr(self.msg.laneNudgeBP, key, value)
    self.data = {"laneNudgeBP": self.msg.laneNudgeBP}
    self.recv_frame = {"laneNudgeBP": 10}
    self.alive = {"laneNudgeBP": True}
    self.valid = {"laneNudgeBP": True}

  def __getitem__(self, key):
    return self.data[key]


NUDGING_LEFT = {"enabled": True, "offset": 0.25, "target": 0.375, "threatSide": SIDE_RIGHT, "state": STATE_NUDGE, "largeRight": True}


class TestLaneShift(unittest.TestCase):
  def test_from_message(self):
    shift = shift_from_msg(FakeSM(**NUDGING_LEFT)["laneNudgeBP"])
    self.assertEqual(shift, LaneShift(0.25, 0.375, SIDE_RIGHT, STATE_NUDGE, False, True))
    self.assertTrue(shift.active)
    # not enabled: a shadow computation (Move Over for Trucks or Blendful off), nothing moves
    self.assertEqual(shift_from_msg(FakeSM(**{**NUDGING_LEFT, "enabled": False})["laneNudgeBP"]), LaneShift())

  def test_which_vehicles_are_drawn(self):
    self.assertEqual(LaneShift(0.3, 0.3, SIDE_RIGHT, STATE_NUDGE, False, True).vehicles(), [(SIDE_RIGHT, True)])
    self.assertEqual(LaneShift(-0.2, -0.2, SIDE_LEFT, STATE_HOLD, False, True).vehicles(), [(SIDE_LEFT, False)])
    # boxed in: laneNudgeBP names no side then; a vehicle on each, truck or car each
    self.assertEqual(LaneShift(state=STATE_BLOCKED, large_left=True).vehicles(), [(SIDE_LEFT, True), (SIDE_RIGHT, False)])
    # moving back to the middle once the vehicle is gone: the car alone
    back = LaneShift(0.12)
    self.assertEqual(back.vehicles(), [])
    self.assertTrue(back.active)
    self.assertFalse(LaneShift(0.004).active)

  def test_which_way_it_moves(self):
    # left-positive offsets; screen directions: -1 left, +1 right
    self.assertEqual((LaneShift(0.25, 0.375).motion, LaneShift(0.25, 0.375).toward), (-1, -1))  # moving left
    self.assertEqual((LaneShift(-0.1, -0.3).motion, LaneShift(-0.1, -0.3).toward), (1, 1))      # moving right
    self.assertEqual((LaneShift(0.3, 0.3).motion, LaneShift(0.3, 0.3).toward), (0, -1))         # holding, moved left
    self.assertEqual((LaneShift(0.2, 0.0).motion, LaneShift(0.2, 0.0).toward), (1, 1))          # back to the middle
    self.assertEqual(LaneShift(state=STATE_BLOCKED).toward, 0)                                   # boxed in: stays

  def test_drawn_move(self):
    # left-positive offset, screen x grows to the right: a move left draws the car left of the lane's middle
    self.assertLess(shift_px(0.4), 0)
    self.assertGreater(shift_px(-0.4), 0)
    self.assertEqual(shift_px(0.0), 0.0)
    self.assertAlmostEqual(shift_px(0.2), shift_px(0.4) / 2)
    self.assertEqual(shift_px(0.9), shift_px(0.4))  # no farther than the largest move
    self.assertAlmostEqual(shift_px(0.4, 0.5), shift_px(0.4) / 2)

  def test_amount_text(self):
    self.assertEqual(amount_text(0.4, metric=True), "40 cm")
    self.assertEqual(amount_text(-0.4, metric=False), "16 in")
    self.assertEqual(amount_text(0.127, metric=False), "5 in")

  def test_panel_sits_under_the_wheel_and_clears_the_developer_ui(self):
    wheel = rl.Rectangle(1908, 60, 192, 192)
    w, h = panel_size()
    panel = panel_rect(wheel, dev_ui_right=False)
    self.assertEqual((panel.x + panel.width, panel.y, panel.width, panel.height), (2100, 60 + 192 + GAP_BELOW_WHEEL, w, h))
    self.assertEqual(panel_rect(wheel, dev_ui_right=True).x, panel.x - DEV_UI_RIGHT_W)
    self.assertGreaterEqual(h, 48)  # room for the 48 px amount


PATH = np.stack([np.linspace(0.0, 80.0, 33), np.zeros(33), np.zeros(33)], axis=-1).astype(np.float32)
HALF_W = 0.9


def _spans(shapes):
  """Each shape's span across the road, m right of the path: (lo, hi) at its nearest point."""
  return [(float(s.left[0, 1]), float(s.right[0, 1])) for s in shapes]


def _light_middle(shapes):
  """Where the crossing light is brightest, m right of the path."""
  bands = shapes[1:-1]
  best = max(bands, key=lambda s: s.color[3])
  return (float(best.left[0, 1]) + float(best.right[0, 1])) / 2


class TestRibbon(unittest.TestCase):
  def test_moving_left(self):
    shapes = shift_ribbons(LaneShift(0.25, 0.375), 1.0, SWEEP_S / 2, PATH, HALF_W)
    hw = HALF_W + RIBBON_PAD
    spans = _spans(shapes)
    np.testing.assert_allclose(spans[0], (-hw, hw), rtol=1e-6)  # the strip, a little wider than the path
    self.assertAlmostEqual(spans[-1][0], -hw, places=5)     # the edge on the left, where the car moves
    self.assertAlmostEqual(spans[-1][1], -hw + EDGE_W, places=5)
    self.assertGreater(len(shapes), 2)                      # the light crossing it
    self.assertTrue(all(s.over_path and s.color[:3] == AMBER for s in shapes))

  def test_the_light_crosses_toward_the_side_it_moves_to(self):
    left = LaneShift(0.25, 0.375)
    early, late = (shift_ribbons(left, 1.0, SWEEP_S * f, PATH, HALF_W) for f in (0.3, 0.7))
    self.assertGreater(_light_middle(early), _light_middle(late))  # moving left: the light goes left
    right = LaneShift(-0.1, -0.3)
    early, late = (shift_ribbons(right, 1.0, SWEEP_S * f, PATH, HALF_W) for f in (0.3, 0.7))
    self.assertLess(_light_middle(early), _light_middle(late))

  def test_steady_while_holding(self):
    shapes = shift_ribbons(LaneShift(-0.3, -0.3), 1.0, 0.4, PATH, HALF_W)
    hw = HALF_W + RIBBON_PAD
    self.assertEqual(len(shapes), 2)                        # the strip and the edge, no light
    self.assertAlmostEqual(_spans(shapes)[-1][1], hw, places=5)  # moved right: the edge on the right

  def test_none_in_the_middle_or_hidden(self):
    self.assertEqual(shift_ribbons(LaneShift(state=STATE_BLOCKED), 1.0, 0.0, PATH, HALF_W), [])
    self.assertEqual(shift_ribbons(LaneShift(0.25, 0.375), 0.0, 0.0, PATH, HALF_W), [])
    self.assertEqual(shift_ribbons(LaneShift(0.25, 0.375), 1.0, 0.0, PATH[:1], HALF_W), [])

  def test_ends_short_of_the_lead_and_fades_with_the_panel(self):
    shapes = shift_ribbons(LaneShift(0.25, 0.375), 0.5, 0.0, PATH, HALF_W, lead_d=20.0)
    self.assertAlmostEqual(float(shapes[0].left[-1, 0]), 20.0 - RIBBON_LEAD_GAP, places=4)
    full = shift_ribbons(LaneShift(0.25, 0.375), 1.0, 0.0, PATH, HALF_W)
    self.assertLess(shapes[0].color[3], full[0].color[3])  # half faded in: half as strong
    self.assertEqual(shift_ribbons(LaneShift(0.25, 0.375), 1.0, 0.0, PATH, HALF_W, lead_d=4.0), [])  # lead too near


class TestIndicator(unittest.TestCase):
  def test_shows_while_moving_and_fades_after(self):
    ind = LaneShiftIndicator(FakeParams(True))
    sm = FakeSM(**NUDGING_LEFT)
    ind.update(sm, 0, now=0.0)
    ind.update(sm, 0, now=FADE_IN_S)
    self.assertTrue(ind.visible)
    self.assertEqual(ind.shown.side, SIDE_RIGHT)
    # back in the middle: it stays HOLD_S, keeps the last move while it fades out, then hides
    done = FakeSM(enabled=True)
    t = FADE_IN_S + 0.05
    while t < FADE_IN_S + HOLD_S + 1.0:
      ind.update(done, 0, now=t)
      t += 0.05
    self.assertFalse(ind.visible)
    self.assertEqual(ind.shown.offset, 0.25)
    self.assertEqual(ind.ribbons(PATH, HALF_W), [])  # hidden: no ribbon either

  def test_hidden_with_the_setting_off_or_stale_data(self):
    off = LaneShiftIndicator(FakeParams(False))
    sm = FakeSM(**NUDGING_LEFT)
    for t in (0.0, 0.1, 0.2, 0.3):
      off.update(sm, 0, now=t)
    self.assertFalse(off.visible)

    stale = FakeSM(**NUDGING_LEFT)
    stale.recv_frame["laneNudgeBP"] = 5  # from before this drive started
    ind = LaneShiftIndicator(FakeParams(True))
    for t in (0.0, 0.1, 0.2, 0.3):
      ind.update(stale, 10, now=t)
    self.assertFalse(ind.visible)

    invalid = FakeSM(**NUDGING_LEFT)
    invalid.valid["laneNudgeBP"] = False  # radard_bp's message after the policy failed
    ind = LaneShiftIndicator(FakeParams(True))
    for t in (0.0, 0.1, 0.2, 0.3):
      ind.update(invalid, 0, now=t)
    self.assertFalse(ind.visible)

  def test_no_service_in_the_submaster(self):
    sm = FakeSM(**NUDGING_LEFT)
    sm.data = {}
    ind = LaneShiftIndicator(FakeParams(True))
    for t in (0.0, 0.1, 0.2):
      ind.update(sm, 0, now=t)
    self.assertFalse(ind.visible)


if __name__ == "__main__":
  unittest.main()
