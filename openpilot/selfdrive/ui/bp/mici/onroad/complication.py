import raylib_nb as rl
import numpy as np
import time
from openpilot.common.constants import CV
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget
from openpilot.common.params import Params
from opendbc.car import structs
from openpilot.sunnypilot import IntEnumBase
from openpilot.selfdrive.ui.bp.lib.ui_debug_logger import bp_ui_log
from openpilot.selfdrive.ui.mici.onroad.hud_renderer import SET_SPEED_NA

FONT_SIZE = 68
DIST_FONT_SIZE = 55
TIME_FONT_SIZE = 50
UNIT_FONT_SIZE = 24
WIDTH = 80
COLOR_DELTA_MS = 4.5  # ~ 10MPH
SHADOW_DEPTH = 3
DELAY = 3.0 #seconds to remove last lead car speed

class ComplicationType(IntEnumBase):
  off = 0
  lead_car_speed = 1
  speed = 2
  lead_car_dist = 3
  lead_car_time = 4
  set_speed = 5  # BluePilot: the cruise set speed, blank when none is set

class MiciComplication(Widget):
  def __init__(self):
    super().__init__()
    self.speed: float = 0.0
    self.vRel: float = 0.0
    self._font_bold: rl.Font = gui_app.font(FontWeight.BOLD)
    self._color = np.array([255, 255, 255], dtype=float)
    self._slower_color = np.array([255,  160,  0], dtype=float) #orangish
    self._faster_color = np.array([0, 255,  0], dtype=float) #green
    self._font_color: rl.Color = rl.Color(255, 255, 255, 180)
    self._car_state = None
    self._render_type = 1
    self._engaged_only = False  # BluePilot: draw nothing while disengaged
    self._last_active_time = 0.0

    self.params = Params()

  def _update_state(self):
    self._render_type = self.params.get("mici_complication")
    self._engaged_only = self.params.get_bool("BPComplicationEngagedOnly")
    bp_ui_log.state("MiciComplication", "render_type", self._render_type)

  def _render(self, rect: rl.Rectangle) -> None:
    """Draw the first lead vehicle speed and unit."""
    if self._render_type == ComplicationType.off:
      return
    # BluePilot: "Lower Right Only When Engaged" hides every readout while openpilot is disengaged
    if self._engaged_only and not ui_state.engaged:
      return

    self.sm = ui_state.sm
    self._car_state = self.sm['carState']

    in_gear = self._car_state.gearShifter != structs.CarState.GearShifter.park and \
      self._car_state.gearShifter != structs.CarState.GearShifter.reverse
    self._radar_state = self.sm['radarState'] if self.sm.valid['radarState'] else None
    self._lead_one = self._radar_state.leadOne if self._radar_state else None
    has_lead_one = self._lead_one.present if self._lead_one else False
    self._render_lead_indicator = self._radar_state is not None and has_lead_one and in_gear

    match self._render_type:
      case ComplicationType.lead_car_speed:
        self._render_lead_speed(rect)
      case ComplicationType.speed:
        # BluePilot: Respect "Speedometer: Hide from Onroad Screen" (HideVEgoUI) from Visuals.
        # Read param directly for immediate response (ui_state.hide_v_ego_ui refreshes every 5s).
        if not self.params.get_bool("HideVEgoUI"):
          self._render_current_speed(rect)
      case ComplicationType.lead_car_dist:
        self._render_lead_dist(rect)
      case ComplicationType.lead_car_time:
        self._render_lead_time(rect)
      case ComplicationType.set_speed:
        self._render_set_speed(rect)


  def _render_lead_speed(self,rect: rl.Rectangle):
    if self._render_lead_indicator:
      assert self._lead_one is not None and self._car_state is not None  # set by _render; the indicator means a lead
      self._last_active_time = time.monotonic()
      speed_conversion = CV.MS_TO_KPH if ui_state.is_metric else CV.MS_TO_MPH
      speed_delta = self._lead_one.vRel * speed_conversion
      self.speed = max(0.0, self._car_state.vEgoCluster * speed_conversion + speed_delta)
      self.vRel = self._lead_one.vRel
      fade_ratio = 1.0
    else:
      delay_time = time.monotonic() - self._last_active_time
      if delay_time > DELAY:
        return
      else:
        fade_ratio = 1.0 - (delay_time / DELAY)

    v_delta = np.clip(self.vRel, -COLOR_DELTA_MS, COLOR_DELTA_MS)
    if v_delta <= 0:
      t = (v_delta + COLOR_DELTA_MS) / COLOR_DELTA_MS
      result = (1 - t) * self._slower_color + t * self._color
    else:
      t = v_delta / COLOR_DELTA_MS
      result = (1 - t) * self._color + t * self._faster_color

    color = result.astype(int)
    self._font_color = rl.Color(color[0], color[1], color[2], int(220 * fade_ratio))
    shadow_color = rl.Color(0, 0, 0, int(180 * fade_ratio))

    unit_text = tr("km/h") if ui_state.is_metric else tr("mph")
    pos_x, text_y = self._draw_readout(rect, str(round(self.speed)), FONT_SIZE, unit_text, 15, shadow_color)

    size = 20
    x = pos_x + WIDTH / 2
    y = text_y - 10
    chevron = [(x + (size * 1.25), y + size), (x, y), (x - (size * 1.25), y + size)]
    rl.draw_triangle_fan(chevron, len(chevron), rl.Color(201, 34, 49, int(150 * fade_ratio)))

  def _render_current_speed(self, rect: rl.Rectangle) -> None:
    # BluePilot: Respect "Speedometer: Hide from Onroad Screen" (HideVEgoUI) from Visuals
    if ui_state.hide_v_ego_ui:
      return
    self._font_color = rl.Color(255, 255, 255, 220)
    shadow_color = rl.Color(0, 0, 0, 180)

    speed_conversion = CV.MS_TO_KPH if ui_state.is_metric else CV.MS_TO_MPH
    assert self._car_state is not None  # set by _render
    speed_text = str(round(max(0.0, self._car_state.vEgoCluster * speed_conversion)))
    unit_text = tr("km/h") if ui_state.is_metric else tr("mph")
    self._draw_readout(rect, speed_text, FONT_SIZE, unit_text, 15, shadow_color)

  def _render_lead_dist(self,rect: rl.Rectangle):
    if self._render_lead_indicator:
      assert self._lead_one is not None  # the indicator means a lead
      self._last_active_time = time.monotonic()
      self.dist = self._lead_one.dRel
      if not ui_state.is_metric:
        self.dist *= 3.28084
      fade_ratio = 1.0
    else:
      delay_time = time.monotonic() - self._last_active_time
      if delay_time > DELAY:
        return
      else:
        fade_ratio = 1.0 - (delay_time / DELAY)

    self._font_color = rl.Color(255, 255, 255, int(220 * fade_ratio))
    shadow_color = rl.Color(0, 0, 0, int(180 * fade_ratio))

    unit_text = tr("m") if ui_state.is_metric else tr("ft")
    self._draw_readout(rect, str(round(self.dist)), DIST_FONT_SIZE, unit_text, 8, shadow_color)

  def _render_lead_time(self,rect: rl.Rectangle):
    if self._render_lead_indicator and self._lead_one is not None and self._lead_one.vRel > 0:
      assert self._car_state is not None  # set by _render
      self._last_active_time = time.monotonic()
      self.dist = self._lead_one.dRel
      self.ttc = (self.dist / self._car_state.vEgoCluster) if (self._car_state.vEgoCluster > 0) else 0.0
      fade_ratio = 1.0
    else:
      delay_time = time.monotonic() - self._last_active_time
      if delay_time > DELAY:
        return
      else:
        fade_ratio = 1.0 - (delay_time / DELAY)

    self._font_color = rl.Color(255, 255, 255, int(220 * fade_ratio))
    shadow_color = rl.Color(0, 0, 0, int(180 * fade_ratio))

    time_text = f"{self.ttc:.1f}" if (0 < self.ttc < 200) else "---"
    self._draw_readout(rect, time_text, TIME_FONT_SIZE, "sec", 10, shadow_color)

  def _render_set_speed(self, rect: rl.Rectangle) -> None:
    """BluePilot: the cruise set speed, the MAX number's rule (hud_renderer: 0 < vCruiseCluster < 255); nothing when unset."""
    assert self._car_state is not None  # set by _render
    v_cruise = self._car_state.vCruiseCluster  # km/h; 255 means no set speed
    if not 0 < v_cruise < SET_SPEED_NA:
      return
    self._font_color = rl.Color(255, 255, 255, 220)
    shadow_color = rl.Color(0, 0, 0, 180)

    set_speed_text = str(round(v_cruise if ui_state.is_metric else v_cruise * CV.KPH_TO_MPH))
    self._draw_readout(rect, set_speed_text, FONT_SIZE, tr("SET"), 15, shadow_color)

  def _draw_readout(self, rect: rl.Rectangle, text: str, font_size: int, unit: str, unit_rise: float,
                    shadow_color: rl.Color) -> tuple[float, float]:
    """BluePilot: a readout's number and its unit below it, each over a drop shadow, in self._font_color, centered in the
    WIDTH-wide column at the view's right edge, 0.66 of the way down. unit_rise pulls the unit up into the number's line
    height. Returns the column's left edge and the number's top, for marks drawn around it."""
    text_size = measure_text_cached(self._font_bold, text, font_size)
    pos_x = rect.x + rect.width - WIDTH - 5
    text_pos = rl.Vector2(pos_x + ((WIDTH - text_size.x) / 2), rect.y + rect.height * 0.66 - text_size.y / 2)
    rl.draw_text_ex(self._font_bold, text, text_pos, font_size, 0, shadow_color)
    text_pos.x -= SHADOW_DEPTH
    text_pos.y -= SHADOW_DEPTH
    rl.draw_text_ex(self._font_bold, text, text_pos, font_size, 0, self._font_color)

    unit_size = measure_text_cached(self._font_bold, unit, UNIT_FONT_SIZE)
    unit_pos = rl.Vector2(pos_x + WIDTH / 2 - unit_size.x / 2, text_pos.y + text_size.y - unit_rise)
    rl.draw_text_ex(self._font_bold, unit, unit_pos, UNIT_FONT_SIZE, 0, shadow_color)
    unit_pos.x -= SHADOW_DEPTH
    unit_pos.y -= SHADOW_DEPTH
    rl.draw_text_ex(self._font_bold, unit, unit_pos, UNIT_FONT_SIZE, 0, self._font_color)
    return pos_x, text_pos.y
