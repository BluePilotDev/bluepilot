from openpilot.system.ui.widgets.scroller_tici import Scroller


class SettingsNavScrollerBP(Scroller):
  _row_to_reveal_bottom: float | None = None

  def show_event(self):
    super().show_event()
    self._row_to_reveal_bottom = None

  def reveal_row_on_next_frame(self, row_bottom: float) -> None:
    self._row_to_reveal_bottom = row_bottom

  def _render(self, _):
    if self._row_to_reveal_bottom is not None:
      self.scroll_panel.set_offset(min(0, self.rect.height - self._row_to_reveal_bottom))
      self._row_to_reveal_bottom = None
    super()._render(_)
