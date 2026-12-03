"""
BluePilot: stand-ins for the raylib calls BluePilot's UI used that raylib_nb doesn't bind.

Upstream moved the UI to raylib_nb (CPU drawing, no shaders, a smaller API). These keep the 7.1 result.
"""

import math

import numpy as np
import raylib_nb as rl

from openpilot.system.ui.lib.application import FONT_SCALE, gui_app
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


def draw_texture_additive(pixels: np.ndarray, dest: rl.Rectangle, origin: rl.Vector2, rotation: float, tint: rl.Color,
                          clip: rl.Rectangle) -> None:
  """rl.draw_texture_pro of a whole texture inside rl.begin_blend_mode(BLEND_ADDITIVE): screen += texel * tint * alpha,
  which rl.cpu can't blend. Adds straight into the screen with numpy, so it only clips to `clip` (pass the scissor
  rect) and ignores any rl_translatef. `pixels` = the texture as premultiplied RGBA, uint8, (h, w, 4).
  Samples the nearest texel (the 7.1 texture was bilinear)."""
  if dest.width <= 0 or dest.height <= 0:
    return
  screen = rl.cpu.screen()  # rows bottom up; reading it lands every raylib draw so far, so this adds on top of them
  sh, sw = screen.shape[:2]
  scale = sw / gui_app.width
  r = math.radians(rotation)
  c, s = math.cos(r), math.sin(r)
  # the drawn quad: (0, 0)..(width, height) less origin, rotated about (dest.x, dest.y)
  xs, ys = [], []
  for qx, qy in ((0, 0), (dest.width, 0), (0, dest.height), (dest.width, dest.height)):
    dx, dy = qx - origin.x, qy - origin.y
    xs.append(dest.x + dx * c - dy * s)
    ys.append(dest.y + dx * s + dy * c)
  x0 = max(0, math.floor(max(min(xs), clip.x) * scale))
  x1 = min(sw, math.ceil(min(max(xs), clip.x + clip.width) * scale))
  y0 = max(0, math.floor(max(min(ys), clip.y) * scale))
  y1 = min(sh, math.ceil(min(max(ys), clip.y + clip.height) * scale))
  if x0 >= x1 or y0 >= y1:
    return

  # each screen pixel's center back into the quad's own coordinates, then to the nearest texel. Texels move as one
  # uint32 each and the math stays in small integers: numpy is slow at per-channel broadcasts and float conversions
  th, tw = pixels.shape[:2]
  texels = np.ascontiguousarray(pixels, dtype=np.uint8).view(np.uint32)[..., 0]
  dx = (np.arange(x0, x1, dtype=np.float32) + 0.5) / scale - dest.x
  dy = (np.arange(y1 - 1, y0 - 1, -1, dtype=np.float32) + 0.5) / scale - dest.y  # bottom up, like the screen
  if rotation % 360 == 0:  # unrotated (all but spinning particles): columns and rows map on their own
    u = np.floor((dx + origin.x) * (tw / dest.width)).astype(np.int32)
    v = np.floor((dy + origin.y) * (th / dest.height)).astype(np.int32)
    texel = np.take(texels[v.clip(0, th - 1)], u.clip(0, tw - 1), axis=1)
    texel[(v < 0) | (v >= th)] = 0
    texel[:, (u < 0) | (u >= tw)] = 0
  else:
    qx = dx[None, :] * c + dy[:, None] * s + origin.x
    qy = dy[:, None] * c - dx[None, :] * s + origin.y
    u = np.floor(qx * (tw / dest.width)).astype(np.int32)
    v = np.floor(qy * (th / dest.height)).astype(np.int32)
    texel = texels[v.clip(0, th - 1), u.clip(0, tw - 1)]
    texel[(u < 0) | (u >= tw) | (v < 0) | (v >= th)] = 0

  h, w = texel.shape
  # texel * tint * alpha in 8.8 fixed point; the screen's alpha is left alone
  k = np.array([tint.r, tint.g, tint.b, 0], np.float32) * (tint.a * 256 / 65025)
  add = np.ascontiguousarray(texel).view(np.uint8).reshape(h, w * 4).astype(np.uint16)
  add *= np.tile(np.rint(k).astype(np.uint16), w)
  add += 128
  add >>= 8
  add8 = add.astype(np.uint8).reshape(h, w, 4)
  region = screen[sh - y1:sh - y0, x0:x1]
  np.minimum(region, 255 - add8, out=region)  # saturating add
  np.add(region, add8, out=region)
