"""BluePilot: the wattage eGPU icon's pure helpers (mici/onroad/egpu_watts_icon.py), restored from bp-db3.

States are the values of ui_state.ChestnutState."""
from itertools import pairwise

from openpilot.selfdrive.ui.bp.lib.egpu_badge import Level


def badge_mode(state: str, watts_enabled: bool) -> str | None:
  """'watts' (big model running), 'loading', 'failed' (the big model tried to load and failed, so the small model is
  driving), or None. A failure shows even with the wattage badge turned off."""
  if state == "failed":
    return "failed"
  if not watts_enabled:
    return None
  if state == "active":
    return "watts"
  if state == "loading":
    return "loading"
  return None


def jetlink_mode(badge) -> str:
  """What the icon shows for a JetLink badge (egpu_badge.jetlink_badge): 'failed' for a fault, 'loading' while it
  prepares or connects, else 'link' (driving, waiting for a re-engage, ready)."""
  if badge.level == Level.FAULT:
    return "failed"
  if badge.label in ("PREPARING", "CONNECTING"):
    return "loading"
  return "link"


def loading_text(link) -> str:
  """What the icon says in its screen while JetLink connects: the badge's text, what it is set to connect to (USB or iOS).
  Empty for the art's own lettering: a chestnut (link None) or JetLink preparing."""
  return link.text if link is not None and link.label == "CONNECTING" else ""


# JetLink's USB line by badge level, in the temperature's slot: green, orange, blue, gray
LINK_COLORS = {Level.GOOD: (60, 220, 100), Level.WARN: (255, 140, 0), Level.READY: (120, 180, 255), Level.IDLE: (255, 255, 255)}


def watts_text(watts: float | None) -> str:
  """The GPU's power draw where the logo's "GPU" lettering goes."""
  return f"{round(watts)}W" if watts is not None else "--W"


def icon_view(mode: str | None, link, watts: float | None, temp_c: float | None, usage: float | None, reason: str) -> dict | None:
  """What the eGPU icon shows, for BP view (bluetooth/egpu_share.py IconShare): mode from badge_mode or jetlink_mode,
  link JetLink's badge or None. None when it shows nothing."""
  if mode is None:
    return None
  is_link = link is not None
  if mode in ("failed", "loading"):
    caption = link.label if is_link else (reason if mode == "failed" else "LOADING")
    text = loading_text(link) if mode == "loading" else ""
    return {"mode": mode, "link": is_link, "text": text, "temp": "", "tempColor": "#ffffff", "usage": None, "caption": caption}
  color = LINK_COLORS.get(link.level, (255, 255, 255)) if is_link else temp_color(temp_c)
  return {"mode": "running", "link": is_link, "text": "LINK" if is_link else watts_text(watts),
          "temp": link.label if is_link else temp_text(temp_c), "tempColor": "#{:02x}{:02x}{:02x}".format(*color),
          "usage": None if is_link else round(usage_fraction(usage), 3), "caption": ""}


def usage_fraction(percent: float | None) -> float:
  """How full the badge's utilization bar is (0..1) for chestnutState.gpuUsagePercent; empty with no data."""
  if percent is None:
    return 0.0
  return min(max(float(percent) / 100.0, 0.0), 1.0)


def temp_text(temp_c: float | None) -> str:
  """The GPU hotspot temperature printed under the badge, whole degrees (C, unit left off to keep it short)."""
  return f"{round(temp_c)}°" if temp_c is not None and temp_c > 0 else "--°"


# Temperature color: green up to 60 C, then through yellow and orange to red at 90 C, red above.
TEMP_COLOR_STOPS = (
  (60.0, (60, 220, 100)),   # green
  (70.0, (255, 220, 0)),    # yellow
  (80.0, (255, 140, 0)),    # orange
  (90.0, (255, 45, 35)),    # red
)


def temp_color(temp_c: float | None) -> tuple[int, int, int]:
  """RGB for the temperature text; white when there's no reading."""
  if temp_c is None or temp_c <= 0:
    return (255, 255, 255)
  if temp_c <= TEMP_COLOR_STOPS[0][0]:
    return TEMP_COLOR_STOPS[0][1]
  for (t0, c0), (t1, c1) in pairwise(TEMP_COLOR_STOPS):
    if temp_c <= t1:
      f = (temp_c - t0) / (t1 - t0)
      return tuple(round(a + (b - a) * f) for a, b in zip(c0, c1, strict=True))  # ty: ignore[invalid-explicit-return]
  return TEMP_COLOR_STOPS[-1][1]


# the stock chestnut status code (system/hardware/chestnut/status.py) treats the supply as powered at 5 V and above
POWERED_MV = 5000
PCIE_L0 = 0x78          # LTSSM value for a trained PCIe link


def failure_reason(present: bool, supply_mv: int, supply_fault: bool, ltssm: int, state_alive: bool) -> str:
  """A short label for why the big model failed, from what the eGPU board reports (routes 574-582: a bridge that never
  enumerated, a board reading 0 V at its input with the car's 12 V fine, a powered board whose GPU link was down).
  Short enough to sit under the icon."""
  if not present:
    return "NO USB"
  if not state_alive:
    return "FAILED"
  if supply_fault or supply_mv < POWERED_MV:
    return "NO 12V"
  if ltssm != PCIE_L0:
    return "GPU LINK"
  return "MODEL"
