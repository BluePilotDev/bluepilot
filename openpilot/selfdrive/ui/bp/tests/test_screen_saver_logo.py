"""The screensaver bounces the BP letters logo (bp/widgets/screen_saver_logo.py) in place of sunnypilot's text: the
logo's box is the one that bounces, and the asset is the letters cropped tight."""
import os
from unittest import mock

from openpilot.common.basedir import BASEDIR
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.ui.bp.widgets import screen_saver_logo as ssl


class TestScreenSaverLogo(OpenpilotTestCase):
  def test_the_asset_is_the_size_the_code_says(self):
    from PIL import Image
    with Image.open(os.path.join(BASEDIR, "bluepilot/assets/images/screensaver_bp.png")) as im:
      self.assertEqual(im.size, ssl.LOGO_SIZE)
      self.assertEqual(im.getchannel("A").getbbox(), (2, 2, ssl.LOGO_SIZE[0] - 2, ssl.LOGO_SIZE[1] - 2))  # letters, 2 px pad

  def test_sizes_keep_the_letters_shape_and_never_scale_up(self):
    for is_mici, height in ((True, ssl.HEIGHT_MICI), (False, ssl.HEIGHT_TICI)):
      w, h = ssl.ScreenSaverLogo(is_mici).size
      self.assertEqual(h, height)
      self.assertAlmostEqual(w / h, ssl.LOGO_SIZE[0] / ssl.LOGO_SIZE[1], places=2)
      self.assertLessEqual(h, ssl.LOGO_SIZE[1])

  def test_the_screensaver_bounces_the_logo_and_draws_it_in_its_color(self):
    from openpilot.system.ui.sunnypilot.widgets import screen_saver as ss
    with mock.patch.object(ss, "is_bluepilot", return_value=True):
      saver = ss.ScreenSaverSP(params=mock.Mock())
    logo = saver._bp_logo
    assert logo is not None
    with (mock.patch.object(ss.gui_app, "font"), mock.patch.object(ss, "measure_text_cached", return_value=mock.Mock(x=999, y=99)),
          mock.patch.object(ss.rl, "get_frame_time", return_value=0.0)):
      saver._update_state()
    self.assertEqual((saver.logo_width, saver.logo_height), logo.size)
    with mock.patch.object(logo, "draw") as draw, mock.patch.object(ss.rl, "clear_background"), \
         mock.patch.object(ss.rl, "draw_text_ex") as text:
      saver._render(saver.rect)
    draw.assert_called_once_with(saver.x, saver.y, saver.color)
    text.assert_not_called()
    with mock.patch.object(ss, "is_bluepilot", return_value=False):
      self.assertIsNone(ss.ScreenSaverSP(params=mock.Mock())._bp_logo)  # upstream's text
