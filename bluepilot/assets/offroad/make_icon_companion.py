#!/usr/bin/env python3
"""
BluePilot: draws the BluePilot Companion icon (bluepilot/assets/offroad/icon_companion.png).

A phone with two link arcs off its right side: the phone app that talks to the comma. White on transparent, 512 px
square, as bp_icon.py describes; the settings sidebar, the comma four's companion button and the BP sidebar's shortcut
scale it to their own sizes.

  python bluepilot/assets/offroad/make_icon_companion.py [out.png]   (needs Pillow; run on the Mac, commit the PNG)
"""
import math
import os
import sys

from PIL import Image, ImageDraw

SIZE = 512
SS = 4  # supersampling

STROKE = 48  # the phone's frame and the arcs, in 512 px units
PHONE = (52, 36, 284, 476)  # x0, y0, x1, y1
PHONE_RADIUS = 64
HOME_BAR = (130, 400, 206, 426)
ARC_CENTER = (292, 256)
ARC_RADII = (120, 202)
ARC_SWEEP = 48  # degrees each side of horizontal


def _s(v: float) -> float:
  return v * SS


def _box(x0: float, y0: float, x1: float, y1: float) -> list[float]:
  return [_s(x0), _s(y0), _s(x1), _s(y1)]


def _arc(d: ImageDraw.ImageDraw, r: float) -> None:
  """A stroked arc around ARC_CENTER with round ends."""
  cx, cy = ARC_CENTER
  d.arc(_box(cx - r, cy - r, cx + r, cy + r), -ARC_SWEEP, ARC_SWEEP, fill=255, width=int(_s(STROKE)))
  mid = r - STROKE / 2
  for a in (-ARC_SWEEP, ARC_SWEEP):
    x, y = cx + mid * math.cos(math.radians(a)), cy + mid * math.sin(math.radians(a))
    d.ellipse(_box(x - STROKE / 2, y - STROKE / 2, x + STROKE / 2, y + STROKE / 2), fill=255)


def draw() -> Image.Image:
  n = SIZE * SS
  mask = Image.new("L", (n, n), 0)
  d = ImageDraw.Draw(mask)

  x0, y0, x1, y1 = PHONE
  d.rounded_rectangle(_box(x0, y0, x1, y1), _s(PHONE_RADIUS), fill=255)
  d.rounded_rectangle(_box(x0 + STROKE, y0 + STROKE, x1 - STROKE, y1 - STROKE), _s(PHONE_RADIUS - STROKE * 0.75), fill=0)
  hx0, hy0, hx1, hy1 = HOME_BAR
  d.rounded_rectangle(_box(hx0, hy0, hx1, hy1), _s((hy1 - hy0) / 2), fill=255)

  for r in ARC_RADII:
    _arc(d, r)

  icon = Image.new("RGBA", (SIZE, SIZE), (255, 255, 255, 0))
  icon.putalpha(mask.resize((SIZE, SIZE), Image.Resampling.LANCZOS))
  return icon


def main(out: str) -> None:
  draw().save(out, optimize=True)


if __name__ == "__main__":
  main(sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(os.path.abspath(__file__)), "icon_companion.png"))
