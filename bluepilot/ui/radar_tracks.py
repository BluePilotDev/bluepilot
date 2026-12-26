"""Display-only radar returns. Never add these to radarState, the path cutoff or lead readouts."""
import math

MAX_AGE_NS = 250_000_000
MAX_TRACKS = 24
MAX_SCAN_POINTS = 1024  # Bound the optional diagnostic packet, including coasting tracks.


def _healthy(scan) -> bool:
  if scan is None:
    return False
  errors = scan.errors
  return not (errors.canError or errors.radarFault or errors.wrongConfig or errors.radarUnavailableTemporary)


def diagnostic_scan(scan) -> list[tuple[float, float]] | None:
  """All published tracks, including selected leads. Never pass off a truncated scan as complete."""
  if not _healthy(scan) or len(scan.points) > MAX_SCAN_POINTS:
    return None
  points = []
  for point in scan.points:
    d, y = point.dRel, point.yRel
    if not (abs(d) <= 1000 and abs(y) <= 1000 and math.isfinite(point.vRel)):
      return None
    points.append((round(d, 2), round(-y, 2)))
  return points


def extra_tracks(scan, radar, *, hide_close_second=False) -> list[tuple[float, float]]:
  """Closest additional returns, in metres forward and right. Radar points can include roadside objects."""
  if not _healthy(scan):
    return []

  leads = [lead for lead in (radar.leadOne, radar.leadTwo) if lead.present] if radar is not None else []
  # Some overlays hide the second lead by range alone. Keep a distinct neighboring return in that case.
  if hide_close_second and len(leads) == 2 and abs(leads[0].dRel - leads[1].dRel) <= 3 and abs(leads[0].yRel - leads[1].yRel) >= 1.5:
    leads.pop()
  selected = {lead.radarTrackId for lead in leads if lead.radar}
  points = []
  seen = set()
  for point in scan.points:
    d, y = point.dRel, point.yRel
    if point.trackId in selected or point.trackId in seen or not (2 <= d <= 150 and abs(y) <= 12 and math.isfinite(point.vRel)):
      continue
    # Older logs lack a track ID. A vision lead can also coincide with a radar return.
    if any((not lead.radar or lead.radarTrackId < 0) and abs(lead.dRel - d) < 2 and abs(lead.yRel - y) < 1 for lead in leads):
      continue
    seen.add(point.trackId)
    points.append((round(d, 2), round(-y, 2)))
  points.sort()
  return points[:MAX_TRACKS]
