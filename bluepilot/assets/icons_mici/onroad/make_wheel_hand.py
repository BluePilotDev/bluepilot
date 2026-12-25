#!/usr/bin/env python3
"""
BluePilot: draws the hand on the steering wheel icon (bluepilot/assets/icons_mici/onroad/wheel_hand.png).

A hand on the top of the rim as the driver sees their own, as one shape: the knuckles of the curled fingers along the
top edge (the fingers wrap over and behind the rim), the back of the hand over the rim, and the thumb tucked along the
rim's inner edge. White fill with one dark outline around the whole hand: the onroad wheel tints it with the wheel's own
color, and the outline keeps it apart from the rim whatever that color is.

The canvas is HAND_SCALE (176/128) times the wheel, centered on it, so the hand reaches past the rim; steering_wheel_bp
and the comma four HUD draw it at that size, centered on the wheel. Its furthest pixel stays inside the comma 3X wheel's
dark circle (192 px around a 144 px wheel, 1.33 wheel radii).

  python bluepilot/assets/icons_mici/onroad/make_wheel_hand.py [out.png]   (needs Pillow; run on the Mac, commit the PNG)
"""
import os
import sys

from PIL import Image, ImageDraw

SIZE = 512
SS = 4  # supersampling
HAND_SCALE = 176 / 128  # the canvas, in wheel diameters
OUTLINE = 0.05  # in wheel radii
INK = (0, 0, 0, 215)
FILL = (255, 255, 255, 255)

# In wheel radii from the wheel's center, y down: the rim's top is at y = -1
FINGERS = ((-0.27, -1.10), (-0.09, -1.17), (0.09, -1.16), (0.27, -1.09))  # x, top of each knuckle
FINGER_BOTTOM = -0.93
FINGER_WIDTH = 0.18
BACK = (-0.39, -1.00, 0.39, -0.76)  # the back of the hand: x0, y0, x1, y1
BACK_RADIUS = 0.12
THUMB = ((-0.33, -0.74), (0.08, -0.70))
THUMB_WIDTH = 0.14


def main() -> None:
  out = sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(os.path.abspath(__file__)), "wheel_hand.png")
  n = SIZE * SS
  scale = n / (2 * HAND_SCALE)  # px per wheel radius

  def pt(x: float, y: float) -> tuple[float, float]:
    return n / 2 + x * scale, n / 2 + y * scale

  img = Image.new("RGBA", (n, n), (0, 0, 0, 0))
  draw = ImageDraw.Draw(img)

  def capsule(a, b, width, grow, fill):
    (x1, y1), (x2, y2) = pt(*a), pt(*b)
    r = (width / 2 + grow) * scale
    draw.line([(x1, y1), (x2, y2)], fill=fill, width=int(2 * r))
    for x, y in ((x1, y1), (x2, y2)):
      draw.ellipse([x - r, y - r, x + r, y + r], fill=fill)

  def hand(grow: float, fill) -> None:
    """The hand's pieces, each grown by `grow`: their union is the hand."""
    for x, top in FINGERS:
      capsule((x, top), (x, FINGER_BOTTOM), FINGER_WIDTH, grow, fill)
    x0, y0, x1, y1 = BACK
    (a, b), (c, d) = pt(x0 - grow, y0 - grow), pt(x1 + grow, y1 + grow)
    draw.rounded_rectangle([a, b, c, d], radius=(BACK_RADIUS + grow) * scale, fill=fill)
    capsule(THUMB[0], THUMB[1], THUMB_WIDTH, grow, fill)

  hand(OUTLINE, INK)  # every outline first,
  hand(0.0, FILL)     # then every fill over them: one outline around the whole hand, no lines inside it
  img.resize((SIZE, SIZE), Image.Resampling.LANCZOS).save(out)


if __name__ == "__main__":
  main()
