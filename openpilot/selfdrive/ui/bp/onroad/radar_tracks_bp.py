"""Project secondary radar returns independently of the two lead indicators."""
import time

import numpy as np
import raylib_nb as rl

from openpilot.bluepilot.ui.radar_tracks import MAX_AGE_NS, extra_tracks


def current_tracks(state, *, hide_close_second=False):
  sm = state.sm
  if not sm.valid.get("radarTracks") or not state.received_since_started("radarTracks"):
    return []
  now = time.monotonic()
  if any(not sm.valid[name] or not 0 <= now - sm.recv_time[name] <= MAX_AGE_NS / 1e9 for name in ("radarTracks", "modelV2")):
    return []
  if abs(sm.logMonoTime["modelV2"] - sm.logMonoTime["radarTracks"]) > MAX_AGE_NS:
    return []
  radar = sm["radarState"] if sm.valid["radarState"] else None
  return extra_tracks(sm["radarTracks"], radar, hide_close_second=hide_close_second)


def camera_points(tracks, path, transform, camera_offset, height):
  """Use the same road height and camera transform as the path."""
  if not tracks or len(path) < 2:
    return []
  d, right = np.asarray(tracks).T
  z = np.interp(d, path[:, 0], path[:, 2]) + height
  screen = transform @ np.vstack((d, right + camera_offset, z))
  front = screen[2] > .001
  return (screen[:2, front] / screen[2, front]).T


def draw_tracks(renderer, state, *, world=None, local=False, hide_close_second=False):
  tracks = current_tracks(state, hide_close_second=hide_close_second)
  if not tracks:
    return
  rect = renderer._rect
  if world is not None:
    camera = world.camera(rect)
    points = [camera.project(d, y + renderer._camera_offset, 0.) for d, y in tracks if world.lead_drawn(d)]
  else:
    points = camera_points(tracks, renderer._path.raw_points, renderer._car_space_transform,
                           renderer._camera_offset, renderer._path_offset_z)

  # The comma four's camera matrix is relative to the road widget. The 3X uses screen coordinates.
  r = max(4., min(10., rect.height * .009))
  for x, y in points:
    if local:
      x, y = x + rect.x, y + rect.y
    if rect.x + r <= x <= rect.x + rect.width - r and rect.y + r <= y <= rect.y + rect.height - r:
      center = rl.Vector2(float(x), float(y))
      rl.draw_ring(center, .38 * r, r, 0, 360, 16, rl.Color(6, 20, 35, 185))
      rl.draw_ring(center, .55 * r, .85 * r, 0, 360, 16, rl.Color(116, 222, 244, 220))
