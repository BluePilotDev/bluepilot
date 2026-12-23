import raylib_nb as rl
from openpilot.cereal import log
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.selfdrive.ui.mici.onroad.long_indicator import LongIndicator
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app
from openpilot.bluepilot.selfdrive.controls.personality_bp import lead_distance_bars  # three arcs for five personalities (#572)

HIGHLIGHT_TIME = 2.5  # seconds
COLUMN_CENTER = 46  # px from the camera view's left edge
SCALE = 0.55  # shrunk so the HV battery icon fits under it in the left column
CAR_Y = 83
BAR_Y = (95, 103, 112)


def _px(n: int) -> int:
  return max(1, round(n * SCALE))


class LongIndicatorBP(LongIndicator):
  """The comma four longitudinal indicator as 7.1 drew it, on upstream's class so the road view's calls still fit:
  only while engaged with openpilot longitudinal, in a column at the camera view's left edge, the car lit by the
  planner's lead and green on an end-to-end plan, the bars blinking while the gas overrides and green for a moment
  after the personality changes. Upstream redesigned its indicator (white icons and a speed dial in its side panel)
  and deleted the green icons; BluePilot keeps those under bluepilot/assets."""

  def __init__(self):
    super().__init__()
    self._txt_lead_car = (gui_app.texture('icons_mici/longitudinal/car.png', _px(35), _px(27), keep_aspect_ratio=False),
                          gui_app.texture('../../../bluepilot/assets/icons_mici/longitudinal/car_green.png', _px(50), _px(42), keep_aspect_ratio=False))
    self._txt_distance = [
      (gui_app.texture('icons_mici/longitudinal/distance_1.png', _px(32), _px(7), keep_aspect_ratio=False),
       gui_app.texture('../../../bluepilot/assets/icons_mici/longitudinal/distance_1_green.png', _px(60), _px(35), keep_aspect_ratio=False)),
      (gui_app.texture('icons_mici/longitudinal/distance_2.png', _px(40), _px(9), keep_aspect_ratio=False),
       gui_app.texture('../../../bluepilot/assets/icons_mici/longitudinal/distance_2_green.png', _px(68), _px(37), keep_aspect_ratio=False)),
      (gui_app.texture('icons_mici/longitudinal/distance_3.png', _px(48), _px(11), keep_aspect_ratio=False),
       gui_app.texture('../../../bluepilot/assets/icons_mici/longitudinal/distance_3_green.png', _px(76), _px(39), keep_aspect_ratio=False)),
    ]
    self._fade = FirstOrderFilter(0.0, 0.05, 1 / gui_app.target_fps)
    # crossfade between states, a white and a green filter per icon
    self._lead_car_filters = (FirstOrderFilter(0.0, 0.1, 1 / gui_app.target_fps), FirstOrderFilter(0.0, 0.1, 1 / gui_app.target_fps))
    self._distance_filters = [(FirstOrderFilter(0.0, 0.1, 1 / gui_app.target_fps), FirstOrderFilter(0.0, 0.1, 1 / gui_app.target_fps))
                              for _ in range(3)]
    self._personality: int | None = None
    self._personality_changed_time = -HIGHLIGHT_TIME

  def _render(self, rect: rl.Rectangle) -> None:
    sm = ui_state.sm
    if not ui_state.received_since_started('selfdriveState') or not sm['selfdriveState'].enabled or not ui_state.has_longitudinal_control:
      self._personality = None
      self._personality_changed_time = -HIGHLIGHT_TIME
      self._fade.x = 0.0  # fades in again on the next engage
      return

    # the road view hides it under alerts and the set speed
    visible = self._should_draw
    alpha = self._fade.update(visible)
    self._draw_lead_car(rect, alpha)
    self._draw_distance_bars(rect, alpha, visible)

  def _draw_lead_car(self, rect: rl.Rectangle, alpha: float) -> None:
    sm = ui_state.sm
    plan = sm['longitudinalPlan']
    has_lead = sm.alive['longitudinalPlan'] and plan.hasLead

    e2e = has_lead and plan.longitudinalPlanSource == log.LongitudinalPlan.LongitudinalPlanSource.e2e
    white_f, green_f = self._lead_car_filters
    white_alpha = white_f.update(0.0 if e2e else 0.9 if has_lead else 0.35)
    green_alpha = green_f.update(float(e2e))

    white, green = self._txt_lead_car
    self._draw_in_column(white, rect, CAR_Y, white_alpha * alpha)
    self._draw_in_column(green, rect, CAR_Y, green_alpha * alpha)

  def _draw_distance_bars(self, rect: rl.Rectangle, alpha: float, visible: bool) -> None:
    sm = ui_state.sm
    now = rl.get_time()
    personality = sm['selfdriveState'].personality.raw
    if self._personality is not None and personality != self._personality:
      self._personality_changed_time = now
    self._personality = personality
    # the personality alert covers the bars, hold the highlight until they show
    if not visible and now - self._personality_changed_time < HIGHLIGHT_TIME:
      self._personality_changed_time = now
    highlight = now - self._personality_changed_time < HIGHLIGHT_TIME

    # blink at double the turn signal rate (2.67 Hz) while overriding the gas
    overriding = any(e.name == log.OnroadEvent.EventName.gasPressedOverride for e in sm['onroadEvents'])
    blink = 0.35 / 0.9 if overriding and now % 0.375 > 0.1875 else 1.0

    count = lead_distance_bars(personality, five_bars=False)  # YOLO and Texas share aggressive's one (#572)
    for i, ((white, green), y, (active_f, green_f)) in enumerate(zip(self._txt_distance, BAR_Y, self._distance_filters, strict=True)):
      active = active_f.update(float(i < count))
      green_alpha = green_f.update(float(highlight and i == count - 1))
      # only lit bars blink on override
      self._draw_in_column(white, rect, y, (0.35 * (1 - active) + 0.9 * (active - green_alpha) * blink) * alpha)
      self._draw_in_column(green, rect, y, green_alpha * blink * alpha)

  @staticmethod
  def _draw_in_column(texture: rl.Texture, rect: rl.Rectangle, y: float, alpha: float) -> None:
    pos = rl.Vector2(rect.x + COLUMN_CENTER - texture.width / 2, rect.y + y - texture.height / 2)
    rl.draw_texture_ex(texture, pos, 0.0, 1.0, rl.Color(255, 255, 255, round(255 * alpha)))
