"""
BluePilot: stand-ins for the raylib calls BluePilot's UI used that raylib_nb doesn't bind.

Upstream moved the UI to raylib_nb (CPU drawing, no shaders, a smaller API). These keep the 7.1 result.
"""

import math

import numpy as np
import raylib_nb as rl

from openpilot.system.ui.lib.application import FONT_SCALE
from openpilot.system.ui.lib.text_measure import measure_text_cached


def texture_from_rgba(rgba: np.ndarray, bilinear: bool = True) -> rl.Texture:
  """A texture from an (h, w, 4) uint8 RGBA array, rows top down: stands in for load_image_from_memory and
  image_draw_pixel (build the pixels in numpy, then upload once)."""
  rgba = np.ascontiguousarray(rgba, dtype=np.uint8)
  tex = rl.load_texture_from_image(rl.Image(rgba, rgba.shape[1], rgba.shape[0], 1, rl.PixelFormat.PIXELFORMAT_UNCOMPRESSED_R8G8B8A8))
  rl.set_texture_filter(tex, rl.TextureFilter.TEXTURE_FILTER_BILINEAR if bilinear else rl.TextureFilter.TEXTURE_FILTER_POINT)
  return tex


# ── rotated text ──────────────────────────────────────────────────────────────
# Each glyph is drawn once into one shared render texture, then placed with draw_texture_pro, which rotates. One
# texture for all of them: the software renderer has only 7 framebuffers, so one per string (upstream's
# draw_text_rotated in sunnypilot's developer_ui) runs out and then draws unrotated at the top left.
_ATLAS = 1024
_atlas: rl.RenderTexture | None = None
_glyphs: dict[tuple[int, str, int], tuple[rl.Rectangle, float, int]] = {}  # (font, char, size) -> source, advance, pad
_pen = [0, 0, 0]  # the next free slot: x, y, and the tallest slot in its row

# A render texture is clipped by the screen's scissor, so glyphs are drawn with it off. raylib can't say what the
# scissor is: track it (both paths, so this stays right whether it wraps gui_app's scaled version or is wrapped by it).
_scissor: tuple[int, int, int, int] | None = None
_begin_scissor, _end_scissor = rl.begin_scissor_mode, rl.end_scissor_mode


def _begin_scissor_tracked(x: int, y: int, width: int, height: int) -> None:
  global _scissor
  _scissor = (x, y, width, height)
  _begin_scissor(x, y, width, height)


def _end_scissor_tracked() -> None:
  global _scissor
  _scissor = None
  _end_scissor()


vars(rl).update(begin_scissor_mode=_begin_scissor_tracked, end_scissor_mode=_end_scissor_tracked)


def _glyph(font: rl.Font, ch: str, size: int) -> tuple[rl.Rectangle, float, int]:
  global _atlas
  key = (font.texture.id, ch, size)
  if (glyph := _glyphs.get(key)) is not None:
    return glyph
  advance = measure_text_cached(font, ch, size).x / FONT_SCALE  # draw_text_pro drew at the unscaled size
  pad = math.ceil(size / 4)  # room for glyphs that reach past their advance
  w, h = math.ceil(advance) + 2 * pad, size + 2 * pad
  x, y, row_h = _pen
  if x + w > _ATLAS:
    x, y, row_h = 0, y + row_h, 0
  fresh = _atlas is None or y + h > _ATLAS
  if fresh:  # first glyph, or the atlas is full: start over
    _glyphs.clear()
    x, y, row_h = 0, 0, 0
    if _atlas is None:
      _atlas = rl.load_render_texture(_ATLAS, _ATLAS)  # noqa: TID251  # one for the whole UI, drawn into once per glyph
      rl.set_texture_filter(_atlas.texture, rl.TextureFilter.TEXTURE_FILTER_BILINEAR)
  assert _atlas is not None

  scissor = _scissor
  if scissor is not None:
    _end_scissor()
  rl.begin_texture_mode(_atlas)
  if fresh:
    rl.clear_background(rl.BLANK)
  getattr(rl, "_orig_draw_text_ex", rl.draw_text_ex)(font, ch, rl.Vector2(x + pad, y + pad), size, 0, rl.WHITE)
  rl.end_texture_mode()
  if scissor is not None:
    _begin_scissor(*scissor)

  _pen[:] = [x + w, y, max(row_h, h)]
  glyph = (rl.Rectangle(x, _ATLAS - y - h, w, -h), advance, pad)  # render textures are stored bottom up: flip
  _glyphs[key] = glyph
  return glyph


def draw_text_pro(font: rl.Font, text: str, position: rl.Vector2, origin: rl.Vector2, rotation: float, font_size: float,
                  spacing: float, tint: rl.Color) -> None:
  """rl.draw_text_pro: text rotated by `rotation` degrees about `origin` (in the text's own coordinates), which lands
  on `position`. Glyph by glyph, each rotated about the same origin."""
  size = int(font_size)
  pen = 0.0
  for ch in text:
    src, advance, pad = _glyph(font, ch, size)
    assert _atlas is not None
    rl.draw_texture_pro(_atlas.texture, src, rl.Rectangle(position.x, position.y, src.width, -src.height),
                        rl.Vector2(origin.x - pen + pad, origin.y + pad), rotation, tint)
    pen += advance + spacing
