"""BluePilot: the screensaver's logo, BluePilot's blue and white "bp" mark (bluepilot/assets/images/spinner_bluepilot.png,
the boot spinner's) in place of sunnypilot's bouncing "BluePilot" text, on both devices, drawn in its own colors. The
asset is the mark cropped to its letters, so the logo bounces off the screen's edges where the letters touch them."""
import raylib_nb as rl

from openpilot.system.ui.lib.application import gui_app

LOGO = "../../../bluepilot/assets/images/screensaver_bp.png"  # for gui_app.texture(), from openpilot/selfdrive/assets
LOGO_SIZE = (565, 388)  # the asset's pixels
HEIGHT_MICI = 96        # 40% of the comma four's 240 px screen
HEIGHT_TICI = 280       # about a quarter of the 3X's 1080 px; below the asset's height, so it is never scaled up


class ScreenSaverLogo:
  def __init__(self, is_mici: bool):
    height = HEIGHT_MICI if is_mici else HEIGHT_TICI
    self.size = (round(height * LOGO_SIZE[0] / LOGO_SIZE[1]), height)
    self._texture: rl.Texture | None = None  # loaded at the first draw: the screensaver is made before the window

  def draw(self, x: float, y: float) -> None:
    if self._texture is None:
      self._texture = gui_app.texture(LOGO, *self.size)
    rl.draw_texture_v(self._texture, rl.Vector2(int(x), int(y)), rl.WHITE)
