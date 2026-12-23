"""
BluePilot: the map's side roads for the comma 3X rendered world, from bp_map_ahead's mapAheadBP.

The message comes twice a second with each road's distance as of the GPS fix. A road fades in over FADE_S when it is
first sent and out when it no longer is (or the messages stop), rather than popping. Between messages each road comes
closer as you drive, and the correction a new message brings is eased out over TAU, so a road glides rather than
jumping by the GPS error, without lagging behind as you drive. Your own road ahead (road) is moved on the same way:
the stretch you have covered since the message is cut off its start. RenderedWorld lines it up with the model.

Each road is held in a frame fixed to the ground: its junction and shape are along and to the right of your heading
when it was LOCK_X or more ahead (a message sends them along your road's heading at the junction, which you are
still driving along there). Your heading and position since then come from the model's yaw rate and your speed, so
as you turn into a road it swings round under the front of the car, as the real one does, rather than staying
square to a heading you have turned away from. SceneSideRoad.turn says how far you have turned from its frame.

Nothing from the map is drawn while the GPS fix is more than OFF_ROAD_M past the matched road's edge: the fix has
drifted (in a roundabout, or under trees), so the map may have you on the wrong road, or going the wrong way along it.
It is drawn again once the fix is back within ON_ROAD_M. The socket is opened only while the rendered world's map roads
setting is on (ModelRendererBP calls update), and closed by stop().

status says why nothing from the map can be drawn, once that has lasted STATUS_DELAY_S (so a tile loading or the
process starting does not flash it): no messages (bp_map_ahead is not started without downloaded maps, so whether
there are any is looked at, every MAPS_CHECK_S), no GPS fix, no tile, no road, or the fix off the road. None while
the map is matched, or for the first STATUS_DELAY_S of any of those.
"""
import numpy as np
import raylib_nb as rl

import openpilot.cereal.messaging as messaging
from openpilot.common.swaglog import cloudlog
from openpilot.system.ui.lib.application import FontWeight, gui_app
from openpilot.system.ui.lib.text_measure import measure_text_cached

from openpilot.bluepilot.selfdrive.map_ahead.gate import maps_downloaded
from openpilot.selfdrive.ui.bp.onroad.rendered_world import MapRoad, SceneSideRoad

LOCK_X = 25.0        # m: a road's frame takes your heading while its junction is at least this far ahead
TAU = 0.4            # s: how slowly a road's drawn distance follows a new message
FADE_S = 0.4         # s a road takes to fade in when it is first sent, and out when it no longer is
STALE_S = 2.0        # s without a message (the process stopped, or no fix): no roads drawn
LANE_W = 3.4
ONE_WAY_W = 4.2      # m: an untagged one-way road (a ramp): one wide lane
TWO_WAY_W = 6.8      # m: an untagged two-way road
OFF_ROAD_M = 8.0     # m: a fix this far past your road's edge draws nothing from the map...
ON_ROAD_M = 5.0      # ...until it is back within this
STATUS_DELAY_S = 4.0  # s a reason must last before status shows it
MAPS_CHECK_S = 5.0   # s between looks for downloaded maps while no messages come

NO_MAPS = "Map roads: no downloaded maps (Settings > OSM)"
NOT_RUNNING = "Map roads: map service not running"
STATUS_TEXT = {
  "noMaps": NO_MAPS,
  "noFix": "Map roads: waiting for GPS",
  "noTile": "Map roads: no map tile here",
  "noRoad": "Map roads: no mapped road here",
}
OFF_ROAD = "Map roads: GPS is off the mapped road"

# status goes where sunnypilot's road name goes (RoadNameRenderer), top center above the speed, in its style
STATUS_TEXT_SIZE = 40
STATUS_PAD_X = 40
STATUS_TOP, STATUS_H = -4, 60   # px from the HUD's top, as the road name's box
STATUS_GAP = 4                  # px under the road name, when both show
STATUS_BG = rl.Color(0, 0, 0, 120)
STATUS_FG = rl.Color(225, 225, 225, 200)


def draw_map_status(rect: rl.Rectangle, text: str, below_road_name: bool = False) -> None:
  """MapRoads.status in the road name's place at the HUD's top center (rect: the HUD's), or under the road name
  while that shows."""
  font = gui_app.font(FontWeight.MEDIUM)
  size = measure_text_cached(font, text, STATUS_TEXT_SIZE)
  w = min(size.x + STATUS_PAD_X, rect.width - 40)
  y = rect.y + STATUS_TOP + (STATUS_H + STATUS_GAP if below_road_name else 0)
  box = rl.Rectangle(rect.x + (rect.width - w) / 2, y, w, STATUS_H)
  rl.draw_rectangle_rounded(box, 0.2, 10, STATUS_BG)
  origin = rl.Vector2(box.x + (w - size.x) / 2, box.y + (STATUS_H - size.y) / 2)
  rl.draw_text_ex(font, text, origin, STATUS_TEXT_SIZE, 0, STATUS_FG)


RoadKey = tuple[int, bool, bool]   # the road's id, right side, a roundabout's (drawn from where your road meets it)


def road_width(lanes: int, one_way: bool) -> float:
  if lanes > 0:
    return max(lanes * LANE_W, ONE_WAY_W)
  return ONE_WAY_W if one_way else TWO_WAY_W


class MapRoads:
  def __init__(self):
    self._sm: messaging.SubMaster | None = None
    self._odo = 0.0                       # m traveled since this was made
    self._pos = np.zeros(2)               # m forward and right of where you were when this was made...
    self._yaw = 0.0                       # ...and radians turned right since
    self._last_msg = -1e9
    # by RoadKey: the junction (in the frame of _pos), its frame's heading, angle, width, shape; and the distance drawn
    self._roads: dict[RoadKey, tuple[np.ndarray, float, float, float, np.ndarray | None]] = {}
    self._shown: dict[RoadKey, float] = {}
    self._err: dict[RoadKey, float] = {}  # drawn minus where the newest message puts it: eased out
    self._fading: dict[RoadKey, tuple[np.ndarray, float, float, float, np.ndarray | None]] = {}  # no longer sent
    self._alpha: dict[RoadKey, float] = {}
    self._ahead: tuple[np.ndarray, np.ndarray, float, float] | None = None  # your road: points, arc length, width, odo
    self._off_road = False   # the fix too far off the matched road to trust the map
    self._last_status = ""   # the newest message's status
    self._reason: str | None = None    # why nothing from the map can be drawn now, and since when
    self._reason_since = 0.0
    self._reason_age = 0.0
    self._maps: bool | None = None     # whether maps are downloaded, as last looked at...
    self._maps_checked = -1e9          # ...and when
    self.road: MapRoad | None = None   # your road ahead from where you are now

  def poll(self):
    """The newest mapAheadBP since the last call, or None."""
    if self._sm is None:
      self._sm = messaging.SubMaster(['mapAheadBP'])
    self._sm.update(0)
    return self._sm['mapAheadBP'] if self._sm.updated['mapAheadBP'] else None

  @property
  def active(self) -> bool:
    return self._sm is not None

  def stop(self) -> None:
    self._sm = None
    self._roads.clear()
    self._shown.clear()
    self._fading.clear()
    self._alpha.clear()
    self._ahead, self.road = None, None
    self._off_road = False
    self._last_status, self._reason, self._maps = "", None, None
    self._last_msg = -1e9

  @property
  def status(self) -> str | None:
    """Why nothing from the map is drawn, once that has lasted STATUS_DELAY_S; None otherwise."""
    return self._reason if self._reason is not None and self._reason_age >= STATUS_DELAY_S else None

  def _update_reason(self, now: float) -> None:
    if now - self._last_msg > STALE_S:
      if now - self._maps_checked >= MAPS_CHECK_S:
        self._maps_checked = now
        try:
          self._maps = maps_downloaded()
        except OSError:
          self._maps = None
      reason = NO_MAPS if self._maps is False else NOT_RUNNING
    elif self._last_status != "matched":
      reason = STATUS_TEXT.get(self._last_status, NOT_RUNNING)
    elif self._off_road:
      reason = OFF_ROAD
    else:
      reason = None
    if reason != self._reason:
      self._reason, self._reason_since = reason, now
    self._reason_age = now - self._reason_since

  def _on_road(self, msg) -> bool:
    """Whether the fix is near enough the matched road to draw the map's roads, with OFF_ROAD_M / ON_ROAD_M as the
    hysteresis, so an offset near the limit does not fade the roads in and out."""
    if str(msg.status) != "matched":
      return False
    margin = ON_ROAD_M if self._off_road else OFF_ROAD_M
    self._off_road = float(msg.matchOffset) > road_width(int(msg.roadLanes), bool(msg.roadOneWay)) / 2 + margin
    return not self._off_road

  def _read(self, msg) -> dict:
    roads = {}
    if str(msg.status) != "matched":
      return roads
    for sr in msg.sideRoads:
      along, right = list(sr.shapeAlong), list(sr.shapeRight)
      n = min(len(along), len(right))
      shape = np.array([along[:n], right[:n]], dtype=np.float64).T if n >= 2 else None
      rid = (int(sr.id), sr.angleDeg >= 0, bool(sr.roundabout))
      d = float(sr.distance)
      known = self._roads.get(rid) or self._fading.get(rid)
      if known is not None and d < LOCK_X:
        # the frame is held: the message moves the junction along it, and keeps where it lies across it. Turning,
        # you have left the line through the junction, so putting it back on a line through you would jump the road
        # sideways at each fix
        heading = known[1]
        u = np.array([np.cos(heading), np.sin(heading)])
        n = np.array([-u[1], u[0]])
        junction = self._pos + d * u + float((known[0] - self._pos) @ n) * n
      else:
        heading = self._yaw
        junction = self._pos + d * np.array([np.cos(heading), np.sin(heading)])
      roads[rid] = (junction, heading, float(sr.angleDeg), road_width(int(sr.lanes), bool(sr.oneWay)), shape)
    return roads

  def _read_ahead(self, msg):
    if str(msg.status) != "matched":
      return None
    along, right = list(msg.aheadAlong), list(msg.aheadRight)
    n = min(len(along), len(right))
    if n < 2:
      return None
    pts = np.array([along[:n], right[:n]], dtype=np.float64).T
    s = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(pts, axis=0).T))])
    return pts, s, road_width(int(msg.roadLanes), bool(msg.roadOneWay)), self._odo

  def _set_roads(self, roads: dict) -> None:
    """The roads of the newest message. One it no longer has fades out where it was going; one it has again comes
    back from where its fade had got to."""
    for rid, data in self._roads.items():
      if rid not in roads:
        self._fading[rid] = data
    for rid in roads:
      self._fading.pop(rid, None)
    self._roads = roads

  def _road_now(self) -> MapRoad | None:
    """Your road from where you are now: the stretch covered since the message cut off, starting at (0, 0)."""
    if self._ahead is None:
      return None
    pts, s, width, odo = self._ahead
    gone = self._odo - odo
    if gone >= s[-1] - 2.0:
      return None
    start = np.array([np.interp(gone, s, pts[:, 0]), np.interp(gone, s, pts[:, 1])])
    rest = pts[s > gone]
    return MapRoad(np.vstack([start, rest]) - start, width)

  def update(self, v_ego: float, dt: float, now: float, yaw_rate: float = 0.0) -> list[SceneSideRoad]:
    """yaw_rate: rad/s, positive turning right (the model's orientationRate.z)."""
    step = max(0.0, v_ego) * dt
    self._odo += step
    self._yaw += yaw_rate * dt / 2   # the heading halfway through the step
    self._pos = self._pos + step * np.array([np.cos(self._yaw), np.sin(self._yaw)])
    self._yaw += yaw_rate * dt / 2
    msg = self.poll()
    if msg is not None:
      self._last_msg = now
      self._last_status = ""
      roads, self._ahead = {}, None
      try:
        self._last_status = str(msg.status)
        if self._on_road(msg):
          roads = self._read(msg)
          self._ahead = self._read_ahead(msg)
      except Exception:  # never let a message the drawing can't read take the UI down: draw no roads instead
        cloudlog.exception("map roads: unreadable mapAheadBP")
      self._set_roads(roads)
    if now - self._last_msg > STALE_S:
      self._set_roads({})
      self._ahead = None
    self._update_reason(now)
    self.road = self._road_now()
    k = min(1.0, dt / TAU) if dt > 0 else 1.0
    fade = dt / FADE_S if dt > 0 else 1.0
    out = []
    shown: dict[RoadKey, float] = {}
    err: dict[RoadKey, float] = {}
    for rid, (junction, heading, angle, width, shape) in [*self._roads.items(), *self._fading.items()]:
      live = rid in self._roads
      a = self._alpha.get(rid, 0.0)
      a = min(1.0, a + fade) if live else a - fade
      if a <= 0.0:
        self._alpha.pop(rid, None)
        self._fading.pop(rid, None)
        continue
      self._alpha[rid] = a
      rel = junction - self._pos
      c, s = np.cos(heading), np.sin(heading)
      target = float(rel[0] * c + rel[1] * s)    # m ahead of you along the road's frame
      side = float(-rel[0] * s + rel[1] * c)     # m right of you
      if msg is not None and rid in self._shown:  # a new fix: carry on from where it is drawn
        e = self._shown[rid] - target
      else:
        e = self._err.get(rid, 0.0)
      err[rid] = e * (1.0 - k)
      x = shown[rid] = target + err[rid]
      turn = (self._yaw - heading + np.pi) % (2 * np.pi) - np.pi
      out.append(SceneSideRoad(x, angle, width, shape, a, rid[2], side, float(turn)))
    self._shown, self._err = shown, err
    return out
