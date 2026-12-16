"""BluePilot: the hand drawn on the onroad steering wheel icon while the driver steers (BPShowWheelHand).

Both wheels use these: the comma 3X (onroad/steering_wheel_bp.py) and the comma four HUD (mici/onroad/hud_renderer_bp.py).
The hand image (bluepilot/assets/icons_mici/onroad/make_wheel_hand.py draws it) is white with a dark outline and is
tinted with the wheel's own color, so it turns red or orange with the wheel while braking.
"""

PARAM = "BPShowWheelHand"
TEXTURE = "../../../bluepilot/assets/icons_mici/onroad/wheel_hand.png"
SCALE = 176 / 128  # the hand's canvas, in wheel sizes, centered on the wheel: the knuckles reach past the rim


def hand_size(wheel_size: float) -> int:
  return int(wheel_size * SCALE)


def hand_texture(theme_pack, wheel_size: float, default):
  """The hand to draw over the wheel. While a theme pack's own wheel shows, its steering_wheel/hand.png, or no hand if
  it has none: the plain hand doesn't fit a pack's drawing. Otherwise the built-in hand."""
  if theme_pack is not None and theme_pack.wheel_texture(wheel_size) is not None:
    return theme_pack.hand_texture(hand_size(wheel_size))
  return default


def hand_alpha(fade: float, wheel_alpha: float, wheel_full_alpha: float) -> int:
  """The hand's alpha, 0-255. It is drawn opaque, so the rim never shows through it, and fades with its own fade (0-1,
  as the driver starts or stops steering) and with the wheel when the wheel fades out: wheel_alpha against the wheel's
  alpha when fully shown (wheel_full_alpha). The comma 3X's wheel never fades out, only dims while openpilot can't
  engage, so it passes 1 and 1: a hand dimmed with it would let the rim show through."""
  shown = min(1.0, max(0.0, wheel_alpha / wheel_full_alpha)) if wheel_full_alpha > 0 else 0.0
  return int(round(255 * max(0.0, min(1.0, fade)) * shown))
