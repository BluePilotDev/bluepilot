"""The fan slider cases for ui_frames_child.py (a separate file keeps that one under the 120 KB limit): the comma 3X's
card over the home screen and the comma four's page, at Auto and at a least speed, and the four's home row with its fan
at the right end and the alerts pill left of it."""

FAN_CASES = {"tici": 2, "mici": 3}  # the cases draw_fan_control draws on each device
LEAST = 60  # the least speed the second case sets


def draw_fan_control(family: str, layout, draw, attempt, snap=lambda name: None) -> None:
  from openpilot.bluepilot.system.hardware import fan_speed
  from openpilot.common.params import Params
  from openpilot.system.ui.widgets import Widget

  params = Params()

  class Over(Widget):
    """The screen the slider opens over, then the slider, in one frame."""

    def __init__(self, under, over):
      super().__init__()
      self._under, self._over = under, over

    def _render(self, rect):
      self._under.render(rect)
      self._over.render(rect)

  def slider_cases(view, under, label: str, check=lambda: None) -> None:
    for least in (0, LEAST):
      def run(least=least):
        params.put(fan_speed.MIN_SPEED, least, block=True)
        view.show_event()  # reads the saved value, as opening it does
        if view._slider.value != least:
          raise AssertionError(f"slider at {view._slider.value}, saved {least}")
        name = f"fan/{label}, {'auto' if least == 0 else f'at least {least}%'}"
        draw(Over(under, view) if under is not None else view, 60, last_frame=lambda: snap(name))
        check()
      attempt(f"fan/{label}, {'auto' if least == 0 else f'at least {least}%'}", run)
    params.put(fan_speed.MIN_SPEED, 0, block=True)

  if family == "tici":
    from openpilot.selfdrive.ui.bp.widgets import fan_control_tici as tici
    from openpilot.system.ui.lib.application import FontWeight, gui_app
    from openpilot.system.ui.lib.text_measure import measure_text_cached
    dialog = tici.FanControlDialogTici()

    def fits():
      """The hint wraps inside the card, and the card inside the screen."""
      card, room = dialog._card(), tici.CARD_W - 2 * tici.PAD
      widest = max(measure_text_cached(gui_app.font(FontWeight.MEDIUM), line, tici.LABEL_FONT).x for line in dialog._hint_lines())
      if widest > room or card.y < 0 or card.y + card.height > gui_app.height:
        raise AssertionError(f"hint {widest:.0f} px in {room} px, card {card}")
    slider_cases(dialog, layout, "3X card", fits)
    return

  from openpilot.selfdrive.ui.bp.mici.widgets.fan_control_mici import FanControlMici
  slider_cases(FanControlMici(), None, "four page")

  def home_row():
    home = layout._home_layout
    home._wake_pending, home._wake_start = False, None
    pill = home._alerts_pill
    count, icon = pill._alert_count_callback, pill._alert_icon_callback
    pill.set_alert_count_callback(lambda: 2, icon)
    try:
      draw(home, 3, last_frame=lambda: snap("fan/four home row, alerts"))
    finally:
      pill.set_alert_count_callback(count, icon)
    fan, rect = home._fan_icon.rect, home.rect
    if fan.x + fan.width > rect.x + rect.width or pill.rect.x + pill.rect.width > fan.x:
      raise AssertionError(f"fan {fan}, pill {pill.rect}: the fan must end the row, right of the pill")
  attempt("fan/four home row, alerts", home_row)
