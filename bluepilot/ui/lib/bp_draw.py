"""
BluePilot: stand-ins for the raylib calls BluePilot's UI used that raylib_nb doesn't bind.

Upstream moved the UI to raylib_nb (CPU drawing, no shaders, a smaller API). These keep the 7.1 result.
"""

import numpy as np
import raylib_nb as rl


def texture_from_rgba(rgba: np.ndarray, bilinear: bool = True) -> rl.Texture:
  """A texture from an (h, w, 4) uint8 RGBA array, rows top down: stands in for load_image_from_memory and
  image_draw_pixel (build the pixels in numpy, then upload once)."""
  rgba = np.ascontiguousarray(rgba, dtype=np.uint8)
  tex = rl.load_texture_from_image(rl.Image(rgba, rgba.shape[1], rgba.shape[0], 1, rl.PixelFormat.PIXELFORMAT_UNCOMPRESSED_R8G8B8A8))
  rl.set_texture_filter(tex, rl.TextureFilter.TEXTURE_FILTER_BILINEAR if bilinear else rl.TextureFilter.TEXTURE_FILTER_POINT)
  return tex
