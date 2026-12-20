"""BluePilot: the screensaver's logo, the letters BP (bluepilot/assets/offroad/icon_bp.png, the comma four home's
BluePilot shortcut) in place of sunnypilot's bouncing "BluePilot" text, on both devices. The asset is the icon cropped
to its letters, so the logo bounces off the screen's edges where the letters touch them. White on transparent, it is
drawn tinted with the screensaver's color, which changes at each bounce as the text's does."""
import raylib_nb as rl

from openpilot.system.ui.lib.application import gui_app

LOGO = "../../../bluepilot/assets/images/screensaver_bp.png"  # for gui_app.texture(), from openpilot/selfdrive/assets
LOGO_SIZE = (449, 218)  # the asset's pixels
HEIGHT_MICI = 72        # about the height of the comma four's 50 px text it replaces, a little larger to read as a mark
HEIGHT_TICI = 200       # the 3X's 200 px text; below the asset's height, so it is never scaled up


class ScreenSaverLogo:
  def __init__(self, is_mici: bool):
    height = HEIGHT_MICI if is_mici else HEIGHT_TICI
    self.size = (round(height * LOGO_SIZE[0] / LOGO_SIZE[1]), height)
    self._texture: rl.Texture | None = None  # loaded at the first draw: the screensaver is made before the window

  def draw(self, x: float, y: float, color: rl.Color) -> None:
    if self._texture is None:
      self._texture = gui_app.texture(LOGO, *self.size)
    rl.draw_texture_v(self._texture, rl.Vector2(int(x), int(y)), color)
