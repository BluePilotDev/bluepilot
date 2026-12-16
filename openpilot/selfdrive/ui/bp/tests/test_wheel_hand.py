import math
import os
import tempfile
import unittest

from openpilot.common.basedir import BASEDIR
from openpilot.selfdrive.ui.bp.lib import theme_pack, wheel_hand

HAND_PNG = os.path.join(BASEDIR, "bluepilot", "assets", "icons_mici", "onroad", "wheel_hand.png")


class FakePack:
  def __init__(self, wheel, hand):
    self._wheel, self._hand = wheel, hand
    self.hand_sizes = []

  def wheel_texture(self, size):
    return self._wheel

  def hand_texture(self, size):
    self.hand_sizes.append(size)
    return self._hand


class TestWheelHand(unittest.TestCase):
  def test_the_hand_is_drawn_176_128_of_the_wheel(self):
    self.assertEqual(wheel_hand.hand_size(144), 198)  # comma 3X
    self.assertEqual(wheel_hand.hand_size(52), 71)    # comma four

  def test_the_hand_is_opaque_once_it_has_faded_in(self):
    self.assertEqual(wheel_hand.hand_alpha(1.0, 1.0, 1.0), 255)
    self.assertEqual(wheel_hand.hand_alpha(1.0, 255 * 0.9, 255 * 0.9), 255)
    self.assertEqual(wheel_hand.hand_alpha(0.0, 255 * 0.9, 255 * 0.9), 0)
    self.assertEqual(wheel_hand.hand_alpha(0.5, 1.0, 1.0), 128)

  def test_the_hand_fades_out_with_the_wheel(self):
    full = 255 * 0.9
    self.assertEqual(wheel_hand.hand_alpha(1.0, full / 2, full), 128)
    self.assertEqual(wheel_hand.hand_alpha(1.0, 0.0, full), 0)
    self.assertEqual(wheel_hand.hand_alpha(1.0, 255, full), 255)  # the critical wheel is brighter: still capped
    self.assertEqual(wheel_hand.hand_alpha(1.5, 1.0, 1.0), 255)
    self.assertEqual(wheel_hand.hand_alpha(-0.5, 1.0, 1.0), 0)
    self.assertEqual(wheel_hand.hand_alpha(1.0, 1.0, 0.0), 0)

  def test_the_built_in_hand_without_a_theme_pack_wheel(self):
    default = object()
    self.assertIs(wheel_hand.hand_texture(None, 144, default), default)
    self.assertIs(wheel_hand.hand_texture(FakePack(wheel=None, hand=object()), 144, default), default)  # colors-only pack

  def test_a_pack_wheel_gets_the_packs_hand_or_none(self):
    default, pack_hand = object(), object()
    with_hand = FakePack(wheel=object(), hand=pack_hand)
    self.assertIs(wheel_hand.hand_texture(with_hand, 144, default), pack_hand)
    self.assertEqual(with_hand.hand_sizes, [198])
    self.assertIsNone(wheel_hand.hand_texture(FakePack(wheel=object(), hand=None), 144, default))

  def test_a_theme_pack_finds_its_hand(self):
    with tempfile.TemporaryDirectory() as root:
      pack = theme_pack.ThemePack("test", root)
      self.assertIsNone(pack.hand_png)
      os.makedirs(os.path.join(root, "steering_wheel"))
      path = os.path.join(root, "steering_wheel", "hand.png")
      open(path, "wb").close()
      self.assertEqual(pack.hand_png, path)

  def test_the_hand_image_stays_inside_the_comma_3x_wheels_circle(self):
    from PIL import Image
    img = Image.open(HAND_PNG).convert("RGBA")
    self.assertEqual(img.size, (512, 512))
    alpha = img.getchannel("A").tobytes()
    w = img.width
    px_per_radius = w / 2 / wheel_hand.SCALE
    furthest = max(math.hypot(x + 0.5 - w / 2, y + 0.5 - w / 2) for y in range(w) for x in range(w) if alpha[y * w + x] > 40)
    self.assertLess(furthest / px_per_radius, 192 / 144)  # the 192 px dark circle around the 144 px wheel
    self.assertGreater(furthest / px_per_radius, 1.0)  # the knuckles reach past the rim

  def test_the_hand_is_white_with_a_dark_outline(self):
    from PIL import Image
    data = Image.open(HAND_PNG).convert("RGBA").tobytes()
    pixels = [tuple(data[i:i + 4]) for i in range(0, len(data), 4)]
    self.assertTrue(any(p == (255, 255, 255, 255) for p in pixels), "no white fill: the wheel's tint needs white")
    self.assertTrue(any(p[3] > 150 and max(p[:3]) < 40 for p in pixels), "no dark outline")

if __name__ == "__main__":
  unittest.main()
