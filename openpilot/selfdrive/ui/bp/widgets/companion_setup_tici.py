"""The comma 3X's first-boot Companion page: the Companion settings panel, full screen, with a line on where it lives."""
import raylib_nb as rl

from openpilot.selfdrive.ui.bp.layouts.settings.companion_panel import CompanionPanel
from openpilot.selfdrive.ui.bp.widgets.fullscreen_page import FullscreenPage
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.widgets.label import gui_label

from bluepilot.ui.lib.colors import BPColors

NOTE_H = 60


class CompanionSetupTici(FullscreenPage):
  def __init__(self, intro: bool = False):
    super().__init__(tr("BluePilot Companion"))
    self._intro = intro
    self._panel = self._child(CompanionPanel(intro=intro))

  def _render_body(self, rect: rl.Rectangle) -> None:
    body = rect
    if self._intro:
      gui_label(rl.Rectangle(rect.x, rect.y + rect.height - NOTE_H, rect.width, NOTE_H),
                tr("You can come back to this any time in Settings > Companion."), font_size=40, color=BPColors.TEXT_SECONDARY)
      body = rl.Rectangle(rect.x, rect.y, rect.width, rect.height - NOTE_H - 10)
    self._panel.render(body)


def open_companion_setup_tici() -> None:
  gui_app.push_widget(CompanionSetupTici())
