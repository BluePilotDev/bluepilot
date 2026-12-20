import raylib_nb as rl
from typing import Union
from collections.abc import Callable
from openpilot.selfdrive.ui.mici.widgets.button import BigButton, BigParamControl, BigToggle, BigMultiToggle, BigMultiParamToggle
from openpilot.system.ui.widgets.scroller import DO_ZOOM
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.selfdrive.ui.bp.lib.setting_icons import ROW_ICON_SIZE, param_icon

SCROLLING_SPEED_PX_S = 50
COMPLICATION_SIZE    = 36
LABEL_COLOR          = rl.WHITE
LABEL_HORIZONTAL_PADDING = 40
PRESSED_SCALE = 1.15 if DO_ZOOM else 1.07
MIN_LABEL_FONT = 26   # a title shrinks no further than this to fit its card
ICON_GAP = 20         # between the title and an icon beside it
ROW_ICON_PAD = 30     # a row icon's distance from the card's bottom and right edges, as upstream's top-right icon
DISABLED_ALPHA = 0.35  # upstream's grayed title


class BigButtonBP(BigButton):
  MIN_LABEL_FONT = MIN_LABEL_FONT
  # BluePilot: a toggle, selector or stepper's icon (setting_icons.py), drawn where its pill or +/- leaves room, and the
  # title's fitted size. Class defaults: BigToggle runs BigButton.__init__ a second time after ours.
  _row_icon: rl.Texture | None = None
  _fit_key: tuple | None = None
  _fit_size = 0

  def __init__(self, text: str, value: str = "", icon: Union[str, rl.Texture, None] = None,
               scroll: bool = False, tint: rl.Color = rl.WHITE, is_active: Callable[[], bool] | None = None,
               value_size: int = COMPLICATION_SIZE, icon_size: int | None = None):
    # BluePilot: Convert string icon paths to pre-loaded textures (upstream removed string support)
    if isinstance(icon, str) and icon:
      if icon_size is not None:
        icon = gui_app.texture(icon, icon_size, icon_size)
      else:
        icon = gui_app.texture(icon)
    elif isinstance(icon, str):
      icon = None
    BigButton.__init__(self, text, value, icon, scroll)
    self.tint = tint
    self.get_is_active = is_active

    self._sub_label.set_font_size(value_size)

  def set_row_icon(self, path: str | None) -> None:
    """Show this icon (a gui_app.texture path) on a row whose top right holds its control; None for none."""
    self._row_icon = gui_app.texture(path, ROW_ICON_SIZE, ROW_ICON_SIZE) if path else None

  def _icon_room(self) -> int:
    icon = self._txt_icon or self._row_icon
    return int(icon.width + ICON_GAP) if icon else 0

  def _width_hint(self) -> int:
    # Shrink label area so wrapped text never overlaps the icon
    return int(self._rect.width - self.LABEL_HORIZONTAL_PADDING * 2 - self._icon_room())

  # BluePilot: upstream split BP7's _width_hint into title and subtitle widths; keep BP7's single width for both
  def _title_width_hint(self) -> int:
    return self._width_hint()

  def _subtitle_width_hint(self) -> int:
    return self._width_hint()

  def _widest_word(self, size: int) -> float:
    spacing = size * getattr(self._label, "_letter_spacing", 0.0)
    return max((measure_text_cached(self._label._font, word, size, spacing).x for word in self.text.split()), default=0.0)

  def _fit_label(self) -> None:
    """BluePilot: the title's largest size (from _get_label_font_size down to MIN_LABEL_FONT) at which no word is wider
    than its width, so none breaks mid-word, and it fits above the value. A scrolling title stays one line."""
    if self._scroll:
      return
    w = self._width_hint()
    room = self._rect.height - self.LABEL_VERTICAL_PADDING * 2
    if self.value:
      room -= self._sub_label.get_content_height(w)
    start = self._get_label_font_size()
    key = (self.text, w, int(room), start)
    if key != self._fit_key:
      size = start
      self._label.set_font_size(size)
      while size > MIN_LABEL_FONT and (self._widest_word(size) > w or (room > 0 and self._label.get_content_height(w) > room)):
        size -= 1
        self._label.set_font_size(size)
      self._fit_key, self._fit_size = key, size
    if self._label.font_size != self._fit_size:
      self._label.set_font_size(self._fit_size)

  def _row_icon_position(self, btn_y: float) -> tuple[float, float]:
    """Bottom right: a toggle's pill and a stepper's + are top right."""
    icon = self._row_icon
    assert icon is not None
    return (self._rect.x + self._rect.width - ROW_ICON_PAD - icon.width,
            btn_y + self._rect.height - ROW_ICON_PAD - icon.height)

  def _draw_row_icon(self, btn_y: float) -> None:
    if self._row_icon is None:
      return
    x, y = self._row_icon_position(btn_y)
    alpha = 0.9 if self.enabled else DISABLED_ALPHA
    rl.draw_texture_ex(self._row_icon, rl.Vector2(int(x), int(y)), 0.0, 1.0, rl.Color(255, 255, 255, int(255 * alpha)))

  def _draw_content(self, btn_y: float):
    self._fit_label()
    super()._draw_content(btn_y)
    self._draw_row_icon(btn_y)

  def set_checked(self, checked: bool):
    self._checked = checked

  def _load_images(self):
    BigButton._load_images(self)
    self._is_active = gui_app.texture("icons_mici/buttons/toggle_pill_enabled.png", 120, 66, keep_aspect_ratio=False)
    self._is_non_active = gui_app.texture("icons_mici/buttons/toggle_pill_disabled.png", 120, 66, keep_aspect_ratio=False)

  def _render(self, _):
    # draw _txt_default_bg
    txt_bg = self._txt_default_bg
    if not self.enabled:
      txt_bg = self._txt_disabled_bg
    elif self.is_pressed:
      txt_bg = self._txt_pressed_bg

    scale = self._scale_filter.update(PRESSED_SCALE if self.is_pressed else 1.0)
    btn_x = self._rect.x + (self._rect.width * (1 - scale)) / 2
    btn_y = self._rect.y + (self._rect.height * (1 - scale)) / 2
    rl.draw_texture_ex(txt_bg, rl.Vector2(btn_x, btn_y), 0, scale, self.tint)

    self._draw_content(btn_y)

    self._draw_active_indicator()

  def _draw_active_indicator(self):
    if self.get_is_active is not None:
      x = self._rect.x + self._rect.width / 2 - self._is_active.width / 2
      y = self._rect.y

      active = self.get_is_active()
      if active:
        rl.draw_texture_ex(self._is_active, rl.Vector2(int(x), int(y)), 0.0, 1.0, rl.GREEN)
      else:
        rl.draw_texture_ex(self._is_non_active, rl.Vector2(int(x), int(y)), 0.0, 1.0, rl.WHITE)

class BigToggleBP(BigButtonBP, BigToggle):
  def __init__(self, text: str, value: str = "", initial_state: bool = False, toggle_callback: Callable | None = None,
               tint: rl.Color = rl.WHITE, is_active: Callable[[], bool] | None = None):
    BigButtonBP.__init__(self, text, value, None, tint=tint, is_active=is_active)
    BigToggle.__init__(self, text, value, initial_state=initial_state, toggle_callback=toggle_callback)

  def _load_images(self):
    BigButtonBP._load_images(self)
    BigToggle._load_images(self)

class BigMultiToggleBP(BigToggleBP, BigMultiToggle):
  def __init__(self, text: str, options: list[str], toggle_callback: Callable | None = None,
               select_callback: Callable | None = None, is_active: Callable[[], bool] | None = None):
    BigToggleBP.__init__(self, text, "", toggle_callback=toggle_callback, is_active=is_active)
    BigMultiToggle.__init__(self, text, options, toggle_callback=toggle_callback, select_callback=select_callback)

  def _load_images(self):
    BigToggleBP._load_images(self)
    BigMultiToggle._load_images(self)

  def _width_hint(self) -> int:
    # BluePilot: keep the label clear of the pill column (BP7's BigMultiToggle did this upstream), and of the row icon
    # beside it
    icon = int(self._row_icon.width + ICON_GAP) if self._row_icon else 0
    return int(self._rect.width - self.LABEL_HORIZONTAL_PADDING * 2 - self._txt_enabled_toggle.width - icon)

  def _row_icon_position(self, btn_y: float) -> tuple[float, float]:
    """Bottom, just left of the pill column, which can run the card's full height."""
    icon = self._row_icon
    assert icon is not None
    return (self._rect.x + self._rect.width - self._txt_enabled_toggle.width - ICON_GAP / 2 - icon.width,
            btn_y + self._rect.height - ROW_ICON_PAD - icon.height)

  def _get_label_font_size(self):
    # Multi-toggle has a narrower label area (pill column on the right takes ~84 px).
    # Drop a couple points so the label starts at a size that usually fits in one wrap;
    # auto-shrink in BigButton._draw_content handles anything still too long.
    return BigMultiToggle._get_label_font_size(self) - 4

  def _draw_content(self, btn_y: float):
    # don't draw pill from BigToggle
    self._fit_label()
    BigButton._draw_content(self, btn_y)
    self._draw_row_icon(btn_y)

    checked_idx = self._options.index(self.value)

    x = self._rect.x + self._rect.width - self._txt_enabled_toggle.width
    y = self._rect.y

    num_options = len(self._options)
    for i in range(num_options):
      dist = 35
      if num_options > 4:
        dist = self._rect.height / int(num_options + 1)
      self._draw_pill(x, y, checked_idx == i)
      y += dist

class BigMultiParamToggleBP(BigMultiToggleBP, BigMultiParamToggle):
  def __init__(self, text: str, param: str, options: list[str], toggle_callback: Callable | None = None,
               select_callback: Callable | None = None, value_size: int = 30, is_active: Callable[[], bool] | None = None):
    BigMultiToggleBP.__init__(self, text, options, toggle_callback, select_callback, is_active=is_active)
    BigMultiParamToggle.__init__(self, text, param, options, toggle_callback, select_callback)
    self._sub_label.set_font_size(value_size)
    self.set_row_icon(param_icon(param))


  def _load_images(self):
    BigMultiToggleBP._load_images(self)
    BigMultiParamToggle._load_images(self) if hasattr(BigMultiParamToggle, '_load_images') else None


class BigMultiParamToggleBoolBP(BigMultiParamToggleBP):
  """Like BigMultiParamToggleBP but for a BOOL param: index 0 = False, index 1 = True."""

  def _load_value(self):
    idx = 1 if self._params.get_bool(self._param) else 0
    self.set_value(self._options[idx])

  def _handle_mouse_release(self, mouse_pos):
    # Advance option and update display (BigMultiToggle), but do NOT call BigMultiParamToggle's
    # put(self._param, new_idx) — param is BOOL, so we must use put_bool.
    BigMultiToggle._handle_mouse_release(self, mouse_pos)
    new_idx = self._options.index(self.value)
    self._params.put_bool(self._param, bool(new_idx), block=False)


class BigMultiParamToggleStrBP(BigMultiParamToggleBP):
  """Like BigMultiParamToggleBP but for a STRING param, with display labels decoupled from
  stored values via `values` (parallel to `options`; defaults to the labels themselves,
  with option index 0 stored as ""). Dynamic option lists (e.g. theme packs discovered on
  disk) stay stable when entries come and go.
  """

  def __init__(self, text: str, param: str, options: list[str], values: list[str] | None = None, **kwargs):
    # _values must exist before super().__init__ — parent construction calls _load_value()
    self._values = values if values is not None else [""] + options[1:]
    assert len(self._values) == len(options)
    super().__init__(text, param, options, **kwargs)

  def _load_value(self):
    stored = self._params.get(self._param) or ""
    if isinstance(stored, bytes):
      stored = stored.decode("utf-8", errors="replace")
    # Case-insensitive value match so entries written by scripts still light up their option
    idx = next((i for i, v in enumerate(self._values) if v and v.lower() == stored.lower()), 0)
    self.set_value(self._options[idx])

  def _handle_mouse_release(self, mouse_pos):
    # Advance option and update display (BigMultiToggle), but store the option's VALUE, not its label.
    BigMultiToggle._handle_mouse_release(self, mouse_pos)
    self._params.put(self._param, self._values[self._options.index(self.value)], block=False)



class BigParamControlBP(BigToggleBP, BigParamControl):
  def __init__(self, text: str, param: str, is_active_param: str | None = None, toggle_callback: Callable | None = None,
               tint: rl.Color = rl.WHITE):
    BigToggleBP.__init__(self, text, "", toggle_callback=toggle_callback, tint=tint,
                         is_active=(lambda: self.params.get_bool(is_active_param)) if is_active_param is not None else None)
    BigParamControl.__init__(self, text, param, toggle_callback=toggle_callback)
    self.set_checked(self.params.get_bool(self.param, False))
    self.set_row_icon(param_icon(param))

  def _load_images(self):
    BigToggleBP._load_images(self)
    BigParamControl._load_images(self) if hasattr(BigParamControl, '_load_images') else None
