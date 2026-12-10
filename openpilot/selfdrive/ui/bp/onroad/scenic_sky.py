"""
BluePilot: the scenic road's colors, and the sun that picks them.

The scenic scene (BPDrivingScene 2) is the rendered world with grass, hills, trees and a sky. Its colors come from
three palettes, day, dusk and night, blended by the sun's elevation where you are: full night below NIGHT_BELOW
degrees, dusk around the horizon, full day above DAY_ABOVE. BPSceneSky can hold one palette instead.

Where the sun is comes from the GPS fix (its position and its UTC time). Without a fix it is worked out from the last
saved position (LastGPSPositionFused) and the device clock, once that clock is set. With neither, the road camera's
light level stands in for the sun, and with no light level either the sky stays at day.
"""
import datetime
import json
import math
import time
from dataclasses import dataclass, fields
from typing import Any

RGB = tuple[int, ...]  # r, g, b

SKY_AUTO, SKY_DAY, SKY_DUSK, SKY_NIGHT = 0, 1, 2, 3  # BPSceneSky values

NIGHT_BELOW = -9.0     # degrees of sun elevation: full night at and below
DUSK_FROM, DUSK_TO = -3.0, 3.0  # full dusk between
DAY_ABOVE = 10.0       # full day at and above

LIGHT_NIGHT, LIGHT_DAY = 10.0, 50.0  # the road camera's light level (ui_state.light_sensor, 0-100) for night and day
REFRESH_S = 10.0       # s between looks at the sun: it moves about a degree in four minutes
RETRY_S = 1.0          # ...and while nothing has said where it is yet
POSITION_REFRESH_S = 300.0
ELEVATION_TAU = 20.0   # s: how slowly the sky follows a change (a fix arriving, a tunnel's light)


@dataclass(frozen=True)
class Palette:
  sky_top: RGB
  sky_bottom: RGB
  fog: RGB               # the color far things fade to
  fog_start: float       # m where the fade starts
  fog_end: float         # m where it is complete
  fog_max: float         # how far toward the fog color the farthest things go
  ground: RGB            # the plain ground (the rendered scene without grass)
  grass: RGB
  grass_stripe: RGB
  shoulder: RGB
  road: RGB
  line: RGB
  seam: RGB
  seam_alpha: float
  post: RGB
  car: RGB
  glass: RGB
  hills: RGB
  trunk: RGB
  tree: RGB
  stars: float           # 0-1: how bright the stars are
  night: float           # 0-1: lights glow (reflectors, tail lights) and your headlights light the road

  def blend(self, other: "Palette", t: float) -> "Palette":
    """This palette moved toward other by t (0 this, 1 other)."""
    t = min(1.0, max(0.0, t))
    out: dict[str, Any] = {}
    for f in fields(self):
      a, b = getattr(self, f.name), getattr(other, f.name)
      if isinstance(a, tuple):
        out[f.name] = tuple(int(round(a[i] + (b[i] - a[i]) * t)) for i in range(3))
      else:
        out[f.name] = a + (b - a) * t
    return Palette(**out)


DAY = Palette(
  sky_top=(74, 126, 196), sky_bottom=(190, 214, 236), fog=(196, 214, 230), fog_start=25.0, fog_end=260.0, fog_max=0.8,
  ground=(82, 122, 60), grass=(78, 118, 58), grass_stripe=(90, 132, 66), shoulder=(150, 144, 130),
  road=(82, 84, 90), line=(242, 242, 238), seam=(0, 0, 0), seam_alpha=0.06,
  post=(236, 236, 232), car=(176, 182, 190), glass=(40, 50, 62),
  hills=(92, 124, 104), trunk=(92, 70, 50), tree=(46, 88, 50), stars=0.0, night=0.0,
)
DUSK = Palette(
  sky_top=(40, 44, 92), sky_bottom=(238, 150, 102), fog=(176, 128, 118), fog_start=20.0, fog_end=240.0, fog_max=0.85,
  ground=(54, 74, 46), grass=(52, 72, 44), grass_stripe=(60, 82, 50), shoulder=(110, 100, 94),
  road=(62, 62, 70), line=(236, 230, 224), seam=(0, 0, 0), seam_alpha=0.07,
  post=(214, 210, 206), car=(150, 146, 152), glass=(34, 36, 48),
  hills=(72, 66, 92), trunk=(60, 46, 40), tree=(34, 52, 40), stars=0.15, night=0.35,
)
NIGHT = Palette(
  sky_top=(3, 5, 12), sky_bottom=(16, 24, 42), fog=(10, 14, 24), fog_start=12.0, fog_end=170.0, fog_max=0.92,
  ground=(22, 30, 24), grass=(22, 32, 24), grass_stripe=(26, 38, 28), shoulder=(44, 44, 46),
  road=(64, 66, 72), line=(214, 218, 224), seam=(0, 0, 0), seam_alpha=0.08,
  post=(200, 202, 206), car=(96, 98, 106), glass=(14, 16, 22),
  hills=(16, 22, 32), trunk=(30, 26, 22), tree=(18, 28, 22), stars=1.0, night=1.0,
)
FIXED = {SKY_DAY: DAY, SKY_DUSK: DUSK, SKY_NIGHT: NIGHT}


def palette_for_elevation(elevation: float) -> Palette:
  """The sky for a sun this many degrees above the horizon (below it: negative)."""
  e = float(elevation)
  if e <= NIGHT_BELOW:
    return NIGHT
  if e < DUSK_FROM:
    return NIGHT.blend(DUSK, (e - NIGHT_BELOW) / (DUSK_FROM - NIGHT_BELOW))
  if e <= DUSK_TO:
    return DUSK
  if e < DAY_ABOVE:
    return DUSK.blend(DAY, (e - DUSK_TO) / (DAY_ABOVE - DUSK_TO))
  return DAY


def sun_elevation(lat: float, lon: float, unix_s: float) -> float:
  """The sun's elevation in degrees at a place and time (the low-precision solar position from the Astronomical
  Almanac: good to about a hundredth of a degree in this century, far finer than the sky needs)."""
  d = unix_s / 86400.0 - 10957.5                     # days since J2000.0 (2000-01-01 12:00 UT)
  g = math.radians((357.529 + 0.98560028 * d) % 360.0)  # mean anomaly
  q = (280.459 + 0.98564736 * d) % 360.0                # mean longitude
  ecl_lon = math.radians(q + 1.915 * math.sin(g) + 0.020 * math.sin(2 * g))
  obliquity = math.radians(23.439 - 0.00000036 * d)
  ra = math.atan2(math.cos(obliquity) * math.sin(ecl_lon), math.cos(ecl_lon))
  dec = math.asin(math.sin(obliquity) * math.sin(ecl_lon))
  gmst_h = (18.697374558 + 24.06570982441908 * d) % 24.0
  hour_angle = math.radians(gmst_h * 15.0 + lon) - ra
  la = math.radians(lat)
  s = math.sin(la) * math.sin(dec) + math.cos(la) * math.cos(dec) * math.cos(hour_angle)
  return math.degrees(math.asin(max(-1.0, min(1.0, s))))


def light_elevation(light: float) -> float:
  """An elevation that stands in for the sun when only the road camera's light level is known."""
  t = min(1.0, max(0.0, (light - LIGHT_NIGHT) / (LIGHT_DAY - LIGHT_NIGHT)))
  return NIGHT_BELOW - 3.0 + t * (DAY_ABOVE + 3.0 - (NIGHT_BELOW - 3.0))


def _time_valid(unix_s: float) -> bool:
  from openpilot.common.time_helpers import system_time_valid
  return unix_s > 0 and system_time_valid()


class SkyClock:
  """Follows the sun where you are. update() every frame (it looks at most every REFRESH_S), then palette()."""

  def __init__(self, params=None):
    self._params = params
    self._checked = -1e9
    self._position: tuple[float, float] | None = None
    self._position_checked = -1e9
    self._target: float | None = None    # the latest sun elevation, degrees
    self._elevation: float | None = None  # followed slowly toward _target
    self._t: float | None = None
    self._cached: tuple[int, float, Palette] | None = None  # (sky, elevation, palette): the blend, made once a step

  @property
  def elevation(self) -> float | None:
    return self._elevation

  def _saved_position(self, now: float) -> tuple[float, float] | None:
    if now - self._position_checked >= POSITION_REFRESH_S:
      self._position_checked = now
      try:
        if self._params is None:
          from openpilot.common.params import Params
          self._params = Params()
        raw = self._params.get("LastGPSPositionFused")
        pos = json.loads(raw) if isinstance(raw, (str, bytes)) else raw
        if pos:
          self._position = (float(pos["latitude"]), float(pos["longitude"]))
      except Exception:
        pass
    return self._position

  @staticmethod
  def _fix(sm) -> tuple[float, float, float] | None:
    for svc in ("gpsLocation", "gpsLocationExternal"):
      try:
        if not (sm.seen.get(svc, False) and sm.alive.get(svc, False)):
          continue
        g = sm[svc]
        if g.hasFix and g.unixTimestampMillis > 0 and (g.latitude != 0.0 or g.longitude != 0.0):
          return g.latitude, g.longitude, g.unixTimestampMillis / 1000.0
      except Exception:
        continue
    return None

  def look(self, sm, light: float = -1.0, now: float | None = None, wall: float | None = None) -> float | None:
    """The sun's elevation now, from the best source there is (see the module notes); None when nothing says."""
    now = time.monotonic() if now is None else now
    fix = self._fix(sm)
    if fix is not None:
      self._position = (fix[0], fix[1])
      self._position_checked = now
      return sun_elevation(*fix)
    wall = datetime.datetime.now(datetime.UTC).timestamp() if wall is None else wall  # the wall clock: the sun goes by it
    pos = self._saved_position(now)
    if pos is not None and _time_valid(wall):
      return sun_elevation(pos[0], pos[1], wall)
    if light is not None and light >= 0:
      return light_elevation(light)
    return None

  def update(self, sm, light: float = -1.0, now: float | None = None) -> None:
    now = time.monotonic() if now is None else now
    if now - self._checked >= (REFRESH_S if self._target is not None else RETRY_S):
      self._checked = now
      self._target = self.look(sm, light, now)
    dt = 0.0 if self._t is None else max(0.0, now - self._t)
    self._t = now
    if self._target is None:
      return
    if self._elevation is None:
      self._elevation = self._target
    else:
      self._elevation += (dt / (ELEVATION_TAU + dt)) * (self._target - self._elevation)

  def palette(self, sky: int = SKY_AUTO) -> Palette:
    if sky in FIXED:
      return FIXED[sky]
    if self._elevation is None:
      return DAY
    e = round(self._elevation, 1)
    if self._cached is None or self._cached[:2] != (sky, e):
      self._cached = (sky, e, palette_for_elevation(e))
    return self._cached[2]
