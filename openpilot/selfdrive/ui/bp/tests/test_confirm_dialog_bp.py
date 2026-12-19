"""ConfirmDialogBP's layout on the comma 3X screen (2160x1080): the message size, the card and the pill buttons. The
drawing itself needs a window; these are the numbers it draws from."""
import os
import pathlib
import re
import unittest

os.environ.setdefault("SCALE", "1")  # importing application.py otherwise opens a probe window

from openpilot.selfdrive.ui.bp.widgets import confirm_dialog_bp as cd

W, H = 2160, 1080
BP_UI = pathlib.Path(__file__).resolve().parents[1]


def inside(inner, outer) -> bool:
  return (inner.x >= outer.x and inner.y >= outer.y and inner.x + inner.width <= outer.x + outer.width
          and inner.y + inner.height <= outer.y + outer.height)


class TestMessageLayout(unittest.TestCase):
  def test_largest_size_that_fits(self):
    lines = {62: ["a"] * 8, 56: ["a"] * 6, 50: ["a"] * 5, 44: ["a"] * 4}
    size, got = cd.message_layout("x", 1000, 6 * 56 * cd.LINE, measure=lambda t, s: lines[s])
    self.assertEqual((size, len(got)), (56, 6))

  def test_short_message_keeps_the_largest_size(self):
    size, _ = cd.message_layout("x", 1000, 500, measure=lambda t, s: ["one line"])
    self.assertEqual(size, cd.TEXT_SIZES[0])

  def test_nothing_fits_uses_the_smallest(self):
    size, got = cd.message_layout("x", 1000, 10, measure=lambda t, s: ["a"] * 30)
    self.assertEqual((size, len(got)), (cd.TEXT_SIZES[-1], 30))


class TestCard(unittest.TestCase):
  def test_plain_card_is_centered_and_capped(self):
    card = cd.card_rect(W, H, 2 * 62 * cd.LINE, rich=False)
    self.assertEqual(card.width, cd.CARD_MAX_W)
    self.assertAlmostEqual(card.x, (W - card.width) / 2)
    self.assertAlmostEqual(card.y, (H - card.height) / 2)

  def test_card_grows_with_the_message_up_to_the_screen(self):
    short = cd.card_rect(W, H, 62 * cd.LINE, rich=False)
    longer = cd.card_rect(W, H, 4 * 62 * cd.LINE, rich=False)
    huge = cd.card_rect(W, H, 5000, rich=False)
    self.assertLess(short.height, longer.height)
    self.assertEqual(huge.height, H - 2 * cd.EDGE)

  def test_rich_card_fills_the_screen_inside_its_margins(self):
    card = cd.card_rect(W, H, 0, rich=True)
    self.assertEqual((card.x, card.y, card.width, card.height), (cd.RICH_SIDE, cd.EDGE, W - 2 * cd.RICH_SIDE, H - 2 * cd.EDGE))


class TestButtons(unittest.TestCase):
  def test_two_buttons_cancel_left_confirm_right(self):
    card = cd.card_rect(W, H, 2 * 62 * cd.LINE, rich=False)
    cancel, confirm = cd.button_rects(card, two=True)
    self.assertLess(cancel.x + cancel.width, confirm.x)
    self.assertEqual(cancel.width, confirm.width)
    self.assertAlmostEqual(confirm.x - (cancel.x + cancel.width), cd.BUTTON_GAP)
    for b in (cancel, confirm):
      self.assertTrue(inside(b, card), b)
      self.assertEqual(b.height, cd.BUTTON_H)

  def test_one_button_spans_the_card(self):
    card = cd.card_rect(W, H, 62 * cd.LINE, rich=False)
    (ok,) = cd.button_rects(card, two=False)
    self.assertEqual(ok.width, card.width - 2 * cd.PAD)
    self.assertTrue(inside(ok, card))

  def test_message_ends_above_the_buttons(self):
    text_h = 3 * 62 * cd.LINE
    card = cd.card_rect(W, H, text_h, rich=False)
    (ok,) = cd.button_rects(card, two=False)
    self.assertAlmostEqual(ok.y - (card.y + cd.TEXT_TOP + text_h), cd.TEXT_GAP)


class TestCallSites(unittest.TestCase):
  def test_3x_bluepilot_ui_uses_the_bluepilot_dialog(self):
    """Every BluePilot comma 3X screen asks through ConfirmDialogBP; the comma four (mici) has its own dialogs."""
    stock = re.compile(r"from openpilot\.system\.ui\.widgets\.confirm_dialog import|\b(ConfirmDialog|alert_dialog)\(")
    found = [str(p.relative_to(BP_UI)) for p in BP_UI.rglob("*.py")
             if "mici" not in p.parts and "tests" not in p.parts and p.name != "confirm_dialog_bp.py"
             and stock.search(p.read_text())]
    self.assertEqual(found, [])


if __name__ == "__main__":
  unittest.main()
