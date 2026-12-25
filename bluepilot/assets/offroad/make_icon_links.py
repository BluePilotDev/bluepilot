#!/usr/bin/env python3
"""
BluePilot: draws the BP sidebar's Companion link icons (bluepilot/assets/offroad/icon_link_*.png).

One icon for each way a paired phone reaches the comma (bluetooth/links.py): the Bluetooth rune, Wi-Fi's arcs over a
dot, and Tailscale's three by three dots, the middle row and bottom center solid and the rest faint. White on
transparent, 512 px square, as bp_icon.py describes; the sidebar scales and tints them.

  python bluepilot/assets/offroad/make_icon_links.py [out folder]   (needs Pillow; run on the Mac, commit the PNGs)
"""
import os
import sys

from PIL import Image, ImageDraw

SIZE = 512
SS = 4  # supersampling
STROKE = 48  # in 512 px units

# Bluetooth: the spine, then the zigzag from bottom left through both points
RUNE_SPINE = ((256, 40), (256, 472))
RUNE_ZIGZAG = ((132, 160), (380, 364), (256, 472), (256, 40), (380, 148), (132, 352))

# Wi-Fi: arcs around a dot, opening upward
WIFI_CENTER = (256, 412)
WIFI_RADII = (150, 280)
WIFI_SWEEP = 45  # degrees each side of straight up
WIFI_DOT = 46

# Tailscale: a 3 x 3 grid; the logo's solid dots are the middle row and the bottom center
TAILSCALE_PITCH = 160
TAILSCALE_DOT = 60
TAILSCALE_FAINT = 0.35
TAILSCALE_SOLID = {(0, 1), (1, 1), (2, 1), (1, 2)}  # (column, row)


def _s(v: float) -> float:
  return v * SS


def _box(x0: float, y0: float, x1: float, y1: float) -> list[float]:
  return [_s(x0), _s(y0), _s(x1), _s(y1)]


def _dot(d: ImageDraw.ImageDraw, x: float, y: float, r: float, fill: int = 255) -> None:
  d.ellipse(_box(x - r, y - r, x + r, y + r), fill=fill)


def _stroke(d: ImageDraw.ImageDraw, points) -> None:
  """A polyline with round joins and ends."""
  d.line([(_s(x), _s(y)) for x, y in points], fill=255, width=int(_s(STROKE)), joint="curve")
  for x, y in (points[0], points[-1]):
    _dot(d, x, y, STROKE / 2)


def bluetooth(d: ImageDraw.ImageDraw) -> None:
  _stroke(d, RUNE_SPINE)
  _stroke(d, RUNE_ZIGZAG)


def wifi(d: ImageDraw.ImageDraw) -> None:
  cx, cy = WIFI_CENTER
  for r in WIFI_RADII:
    d.arc(_box(cx - r, cy - r, cx + r, cy + r), 270 - WIFI_SWEEP, 270 + WIFI_SWEEP, fill=255, width=int(_s(STROKE)))
    mid = r - STROKE / 2
    for sign in (-1, 1):
      # round ends: the arc's ends lie WIFI_SWEEP either side of straight up
      x = cx + sign * mid * 0.7071067811865476
      y = cy - mid * 0.7071067811865476
      _dot(d, x, y, STROKE / 2)
  _dot(d, cx, cy, WIFI_DOT)


def tailscale(d: ImageDraw.ImageDraw) -> None:
  for column in range(3):
    for row in range(3):
      x, y = SIZE / 2 + (column - 1) * TAILSCALE_PITCH, SIZE / 2 + (row - 1) * TAILSCALE_PITCH
      _dot(d, x, y, TAILSCALE_DOT, 255 if (column, row) in TAILSCALE_SOLID else int(255 * TAILSCALE_FAINT))


ICONS = {"icon_link_bluetooth.png": bluetooth, "icon_link_wifi.png": wifi, "icon_link_tailscale.png": tailscale}


def draw(shape) -> Image.Image:
  n = SIZE * SS
  mask = Image.new("L", (n, n), 0)
  shape(ImageDraw.Draw(mask))
  icon = Image.new("RGBA", (SIZE, SIZE), (255, 255, 255, 0))
  icon.putalpha(mask.resize((SIZE, SIZE), Image.Resampling.LANCZOS))
  return icon


def main(folder: str) -> None:
  for name, shape in ICONS.items():
    draw(shape).save(os.path.join(folder, name), optimize=True)


if __name__ == "__main__":
  main(sys.argv[1] if len(sys.argv) > 1 else os.path.dirname(os.path.abspath(__file__)))
