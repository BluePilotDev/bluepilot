#!/usr/bin/env python3
"""
BluePilot: draws the Dashboard theme's steering wheel (bluepilot/assets/icons_mici/dashboard_wheel.png).

Ford's cluster wheel, flat: a rim, an airbag hub with the oval badge, wide paddle spokes at 3 and 9 o'clock, and a
lower spoke framing a slot. White and greys on transparent; the UI tints it (the wheel's grey) and rotates it. The rim
runs from RIM_INNER to the image's edge, which dashboard_mici.py's blue rim fill matches.

  python bluepilot/assets/icons_mici/make_dashboard_wheel.py [out.png]   (needs Pillow; run on the Mac, commit the PNG)
"""
import os
import sys

from PIL import Image, ImageDraw

RIM_INNER = 0.84  # keep equal to dashboard_mici.RIM_INNER
SIZE = 512
SS = 4            # supersampling

BODY = 255
DETAIL = 205      # the paddles' button panels
BADGE = 110       # the oval badge's face


def main(out: str) -> None:
  n = SIZE * SS
  img = Image.new("LA", (n, n), (0, 0))
  d = ImageDraw.Draw(img)
  half = n / 2

  def px(x: float, y: float) -> tuple[float, float]:
    return half + x * half, half + y * half

  def ellipse(cx, cy, rx, ry, fill, outline=None, width=0):
    d.ellipse([px(cx - rx, cy - ry), px(cx + rx, cy + ry)], fill=fill, outline=outline, width=int(width * half))

  def rounded_poly(points, r, fill):
    """A convex polygon with its corners rounded by r: the polygon inset by r, grown back by r (Minkowski sum)."""
    cx = sum(p[0] for p in points) / len(points)
    cy = sum(p[1] for p in points) / len(points)
    inset = []
    for x, y in points:  # pull each corner toward the middle; good enough for these near-regular shapes
      dx, dy = x - cx, y - cy
      dist = (dx * dx + dy * dy) ** 0.5
      k = max(dist - r * 1.35, 0.0) / dist
      inset.append((cx + dx * k, cy + dy * k))
    d.polygon([px(*p) for p in inset], fill=fill)
    for i, p in enumerate(inset):
      q = inset[(i + 1) % len(inset)]
      d.line([px(*p), px(*q)], fill=fill, width=int(2 * r * half))
      ellipse(p[0], p[1], r, r, fill)

  def rounded_rect(x0, y0, x1, y1, r, fill):
    d.rounded_rectangle([px(x0, y0), px(x1, y1)], radius=int(r * half), fill=fill)

  clear = (0, 0)
  body = (BODY, 255)

  # rim
  ellipse(0, 0, 1.0, 1.0, body)
  ellipse(0, 0, RIM_INNER, RIM_INNER, clear)

  # paddle spokes at 3 and 9, one bar under the hub, its ends inside the rim
  rounded_rect(-0.93, -0.10, 0.93, 0.25, 0.09, body)
  for s in (-1, 1):
    x0, x1 = sorted((s * 0.50, s * 0.78))
    rounded_rect(x0, -0.03, x1, 0.18, 0.05, (DETAIL, 255))

  # lower spoke: a frame from the hub down into the rim, with a slot
  d.polygon([px(-0.30, 0.30), px(0.30, 0.30), px(0.42, 0.97), px(-0.42, 0.97)], fill=body)
  rounded_rect(-0.20, 0.60, 0.20, 0.75, 0.05, clear)

  # airbag hub, set off from the spokes by a thin gap
  hub = [(-0.47, -0.31), (0.47, -0.31), (0.31, 0.47), (-0.31, 0.47)]
  rounded_poly(hub, 0.17, clear)
  rounded_poly([(x * 0.93, y * 0.93 + 0.005) for x, y in hub], 0.14, body)

  # the oval badge
  ellipse(0, 0.07, 0.175, 0.078, (BADGE, 255), outline=(BODY, 255), width=0.018)

  # nothing past the rim
  mask = Image.new("L", (n, n), 0)
  ImageDraw.Draw(mask).ellipse([0, 0, n - 1, n - 1], fill=255)
  lum, alpha = img.split()
  img = Image.merge("LA", (lum, Image.composite(alpha, mask, mask)))

  img = img.resize((SIZE, SIZE), Image.LANCZOS)
  img.convert("RGBA").save(out, optimize=True)


if __name__ == "__main__":
  main(sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(os.path.abspath(__file__)), "dashboard_wheel.png"))
