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
# Each glyph is drawn once into one shared atlas texture, then placed with draw_texture_pro, which rotates. One
# texture for all of them: upstream's draw_text_rotated (sunnypilot's developer_ui) draws each string into a render
# texture, but alpha blending into a render texture stores coverage squared (glyph edges thin out), and the software
# renderer has only 7 framebuffers. So the atlas is a plain texture kept in numpy, straight alpha: white, alpha =
# the glyph's coverage, read off the screen (_coverage).
_ATLAS = 1024
_atlas: rl.Texture | None = None
_atlas_px = np.zeros((_ATLAS, _ATLAS, 4), np.uint8)
_atlas_px[..., :3] = 255
_glyphs: dict[tuple[int, str, int], tuple[rl.Rectangle, float, int]] = {}  # (font, char, size) -> source, advance, pad
_pen = [0, 0, 0]  # the next free slot: x, y, and the tallest slot in its row
_identity: rl.RenderTexture | None = None

# Glyphs are read off the screen with the scissor off (_coverage draws each one into the screen's top-left corner,
# which an active scissor would clip), then the scissor is put back. raylib_nb has no getter for the active scissor
# rect, so this module tracks it itself.
#
# PROCESS-WIDE PATCH: importing bp_draw replaces rl.begin_scissor_mode and rl.end_scissor_mode on the shared raylib_nb
# module (the vars(rl).update below). From then on every raylib user in the process, upstream code included, goes
# through these wrappers. They only record the rect (or clear it) and call the original; nothing else changes. The
# order against gui_app's own scaling patch doesn't matter: whichever wraps the other, the rect recorded here is the
# one the function below it takes, so putting it back with _begin_scissor restores the same clip.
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


def _coverage(font: rl.Font, ch: str, size: int, w: int, h: int, pad: int) -> np.ndarray:
  """The glyph's coverage, (h, w) uint8, rows top down: drawn white on black into the screen's top-left corner with no
  transform, read back, and the corner put back as it was."""
  # ponytail: assumes one framebuffer pixel per unit with no transform, as on the devices; a HiDPI desktop window would
  # read part of a larger glyph. Scale the read region by the framebuffer's scale if that ever matters.
  global _identity
  if _identity is None:
    _identity = rl.load_render_texture(1, 1)  # noqa: TID251  # only to reset the transform, never drawn
  scissor = _scissor
  if scissor is not None:
    _end_scissor()
  rl.rl_push_matrix()
  rl.begin_texture_mode(_identity)  # leaves the transform at identity until the pop
  rl.end_texture_mode()
  screen = rl.cpu.screen()  # rows bottom up; reading it lands every draw so far
  corner = screen[-h:, :w].copy()
  rl.draw_rectangle(0, 0, w, h, rl.BLACK)
  getattr(rl, "_orig_draw_text_ex", rl.draw_text_ex)(font, ch, rl.Vector2(pad, pad), size, 0, rl.WHITE)
  coverage = rl.cpu.screen()[-h:, :w, 0][::-1].copy()
  screen[-h:, :w] = corner
  rl.rl_pop_matrix()
  if scissor is not None:
    _begin_scissor(*scissor)
  return coverage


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
  if y + h > _ATLAS:  # the atlas is full: start over
    _glyphs.clear()
    _atlas_px[..., 3] = 0
    x, y, row_h = 0, 0, 0

  _atlas_px[y:y + h, x:x + w, 3] = _coverage(font, ch, size, w, h, pad)
  if _atlas is None:
    _atlas = texture_from_rgba(_atlas_px)
  else:
    rl.update_texture(_atlas, _atlas_px)

  _pen[:] = [x + w, y, max(row_h, h)]
  glyph = (rl.Rectangle(x, y, w, h), advance, pad)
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
    rl.draw_texture_pro(_atlas, src, rl.Rectangle(position.x, position.y, src.width, src.height),
                        rl.Vector2(origin.x - pen + pad, origin.y + pad), rotation, tint)
    pen += advance + spacing


def draw_texture_additive(pixels: np.ndarray, dest: rl.Rectangle, origin: rl.Vector2, rotation: float, tint: rl.Color,
                          clip: rl.Rectangle) -> None:
  """rl.draw_texture_pro of a whole texture inside rl.begin_blend_mode(BLEND_ADDITIVE): screen += texel * tint * alpha,
  which rl.cpu can't blend. Adds straight into the screen with numpy, so it only clips to `clip` (pass the scissor
  rect) and ignores any rl_translatef. `pixels` = the texture as premultiplied RGBA, uint8, (h, w, 4).
  Samples the nearest texel (the 7.1 texture was bilinear)."""
  if dest.width <= 0 or dest.height <= 0 or pixels.size == 0:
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
  # unrotated (bursts and the ball-drop glow; particle layers always rotate, seeded with a random angle): columns and
  # rows map on their own
  if rotation % 360 == 0:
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
